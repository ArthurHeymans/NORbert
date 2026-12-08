// Full 4-bit Native SD (SDHC/SDXC) Memory Card Emulator for NORbert
//
// Two-domain architecture matching NORbert's spi_trx + spi_program split:
//   - sd_clk domain: CMD receivers (sd_cmd_rx) and responder, 1-bit/4-bit
//     DAT engine (4x parallel CRC16-CCITT), SD card state machine, and
//     register/status block generators.  Every pin is sampled and driven by
//     registers that the board constraints place next to its pad.
//   - clk (sys_clk) domain: 64-bit burst DRAM DMA engine (reads, writes,
//     and sector erase) connected to sdram_client_mux, decoupled from sd_clk
//     by two 2 x 512 B (1 KiB) dual-clock simple dual-port BSRAMs.
//
// Supported at 3.3 V (Default Speed 25 MHz & High Speed 50 MHz):
//   Init/Ident:  CMD0, CMD8, CMD55+ACMD41, CMD2, CMD3, CMD9, CMD10, CMD7, CMD13
//   Config/Info: ACMD51 (SCR), ACMD6 (1/4-bit), ACMD42, ACMD13 (SD_STATUS),
//                CMD6 (SWITCH_FUNC HS), ACMD22 (NUM_WR_BLOCKS), ACMD23
//   Transfers:   CMD16, CMD17, CMD18, CMD12, CMD23, CMD24, CMD25,
//                CMD32, CMD33, CMD38 (erase)
//
// Compatibility note: 128 MiB (262,144 sectors) is below the strict SDHC
// 2 GiB floor; CSD v2.0 C_SIZE is intentionally used as a compatibility
// geometry accepted by embedded boot ROMs, U-Boot, and Linux mmc.
`default_nettype none

module sd_card #(
    parameter [23:0] DEFAULT_SECTORS = 24'd262144  // 128 MiB (262144 x 512B)
) (
    // System clock domain (DRAM DMA + host config)
    input  wire        clk,
    input  wire        reset,
    input  wire        sd_enable,          // 1 when running in SD mode

    // Quasi-static configuration (written while stopped)
    input  wire [23:0] cfg_sectors,        // 0 -> DEFAULT_SECTORS; 1024-sector units
    input  wire        cfg_readonly,       // 1 -> write-protect
    input  wire        cfg_hs_enable,      // 1 -> allow CMD6 High Speed (50 MHz)
    input  wire        cfg_fall_launch,    // 1 -> Default Speed drives on the falling edge

    // System-domain DRAM client interface (to sdram_client_mux)
    output reg  [1:0]  ram_access_cmd,     // 00=nop, 01=read, 10=write
    output reg  [25:0] ram_access_addr,    // {burst_addr[23:0], 2'b00}
    output reg  [63:0] ram_write_data,
    output wire        ram_inhibit_refresh,
    input  wire        ram_cmd_busy,
    input  wire        ram_access_accept,
    input  wire        ram_read_busy,
    input  wire [63:0] ram_read_buffer,
    output wire        sd_dma_busy,        // 1 while DMA owns DRAM or draining STOP

    // SD bus pins (sd_clk domain)
    input  wire        sd_clk,
    input  wire        sd_cmd_in,
    output wire        sd_cmd_out,
    output wire        sd_cmd_oe,
    input  wire [3:0]  sd_dat_in,
    output wire [3:0]  sd_dat_out,
    output wire [3:0]  sd_dat_oe,

    // Activity & structured logging (sd_clk domain -> synced in top/logger)
    output reg         sd_active,
    output reg         log_cmd_toggle,
    output reg         log_is_acmd,
    output reg         log_crc_err,        // 1: frame failed CRC7/end bit (raw idx/arg)
    output reg  [5:0]  log_cmd_idx,
    output reg  [31:0] log_cmd_arg
);
    // SD never inhibits DRAM refresh: ping-pong BSRAM absorbs refresh pauses.
    assign ram_inhibit_refresh = 1'b0;

    // Effective capacity in 512-byte sectors: clamped to [1024, DEFAULT_SECTORS]
    // and aligned down to 1024-sector (512 KiB) CSD v2.0 granularity so CSD
    // and bounds checks always agree and sector[17:0] never aliases DRAM.
    wire [23:0] cfg_clamped =
        (cfg_sectors == 24'd0 || cfg_sectors > DEFAULT_SECTORS) ? DEFAULT_SECTORS :
        (cfg_sectors < 24'd1024) ? 24'd1024 :
        {cfg_sectors[23:10], 10'd0};
    wire [23:0] eff_sectors = cfg_clamped;

    // -------------------------------------------------------------------------
    // Clean Stop-Drain & Synchronized Reset Release
    // -------------------------------------------------------------------------
    // Register sd_enable in clk domain so STOP drain and async PHY reset are
    // glitch-free. When sd_enable drops:
    //   1. Target pins immediately go Hi-Z (gated by sd_enable_r).
    //   2. sys_clk waits 4 cycles for any final sd_clk toggle to cross the
    //      2-FF synchronizer, then finishes all pending DMA writes/erases.
    //   3. Only after every accepted write has retired to DRAM does
    //      sd_phy_reset_r assert to reset the sd_clk domain and DMA toggles.
    reg       sd_enable_r;
    reg [2:0] stop_drain_cnt;
    reg       sd_phy_reset_r;

    // Forward declarations of DMA busy terms (defined in section 5)
    wire dma_work_pending;
    wire dma_in_progress;

    always @(posedge clk) begin
        if (reset) begin
            sd_enable_r    <= 1'b0;
            stop_drain_cnt <= 3'd0;
            sd_phy_reset_r <= 1'b1;
        end else begin
            sd_enable_r <= sd_enable;
            if (sd_enable) begin
                stop_drain_cnt <= 3'd4;
                sd_phy_reset_r <= 1'b0;
            end else begin
                if (stop_drain_cnt != 3'd0) begin
                    stop_drain_cnt <= stop_drain_cnt - 3'd1;
                end else if (!dma_in_progress && !dma_work_pending) begin
                    sd_phy_reset_r <= 1'b1;
                end
            end
        end
    end

    // Keep sd_dma_busy high from the very first clk cycle after sd_enable drops
    // until STOP has drained every already-launched write/erase toggle across
    // the 2-FF synchronizer and sd_phy_reset_r has been asserted.
    //
    // The DMA part is registered.  sd_dma_busy feeds the host protocol's
    // command decode through the DRAM client mux, and taken straight from
    // dma_state that path was the longest in the 100 MHz domain.  The DMA
    // leaves idle one clock before it raises a DRAM command, so the
    // registered copy still claims the port in time; it lets go one clock
    // late.
    reg dma_busy_r;
    always @(posedge clk) begin
        if (reset) dma_busy_r <= 1'b0;
        else       dma_busy_r <= dma_in_progress || dma_work_pending;
    end
    assign sd_dma_busy = dma_busy_r || (!sd_enable && !sd_phy_reset_r);

    // Async-assert, sync-release reset and enable synchronizer into sd_clk domain
    reg [1:0] sd_rst_sync;
    reg [1:0] sd_en_sync;
    always @(posedge sd_clk or posedge sd_phy_reset_r) begin
        if (sd_phy_reset_r) begin
            sd_rst_sync <= 2'b11;
            sd_en_sync  <= 2'b00;
        end else begin
            sd_rst_sync <= {sd_rst_sync[0], 1'b0};
            sd_en_sync  <= {sd_en_sync[0], sd_enable_r};
        end
    end
    wire sd_rst   = sd_rst_sync[1];
    wire sd_en_sd = sd_en_sync[1];

    // -------------------------------------------------------------------------
    // Dual-clock Ping-Pong Simple Dual-Port BSRAMs (2 x 512 B each)
    //   rd_buf_mem: written by sys_clk DMA, read by sd_clk PHY (SDPX9B)
    //   wr_buf_mem: written by sd_clk PHY, read by sys_clk DMA (SDPX9B)
    // -------------------------------------------------------------------------
    reg [7:0] rd_buf_mem [0:1023];
    reg [7:0] wr_buf_mem [0:1023];

    // Port A (sd_clk domain): reads rd_buf_mem, writes wr_buf_mem
    reg        sd_mem_we;
    reg [9:0]  sd_mem_addr;
    reg [7:0]  sd_mem_wdata;
    reg [7:0]  sd_mem_rdata;

    always @(posedge sd_clk) begin
        if (sd_mem_we)
            wr_buf_mem[sd_mem_addr] <= sd_mem_wdata;
        sd_mem_rdata <= rd_buf_mem[sd_mem_addr];
    end

    // Port B (sys_clk domain): writes rd_buf_mem, reads wr_buf_mem
    reg        dma_mem_we;
    reg [9:0]  dma_mem_addr;
    reg [7:0]  dma_mem_wdata;
    reg [7:0]  dma_mem_rdata;

    always @(posedge clk) begin
        if (dma_mem_we)
            rd_buf_mem[dma_mem_addr] <= dma_mem_wdata;
        dma_mem_rdata <= wr_buf_mem[dma_mem_addr];
    end

    // -------------------------------------------------------------------------
    // CDC Handshake Signals (sd_clk <-> sys_clk)
    // -------------------------------------------------------------------------
    localparam [0:0] OP_READ  = 1'b0,
                     OP_WRITE = 1'b1;

    reg [1:0]  slot_req_tog;
    reg [1:0]  slot_op;           // 0=read, 1=write per slot
    reg [23:0] slot_sector_0;
    reg [23:0] slot_sector_1;

    reg        erase_req_tog;
    reg [23:0] erase_start_sector;
    reg [23:0] erase_end_sector;

    // sys_clk domain acks
    reg [1:0]  slot_ack_tog;
    reg        erase_ack_tog;

    // Synchronize sys_clk acks into sd_clk domain
    reg [1:0]  slot_ack_s0, slot_ack_s1;
    reg [1:0]  erase_ack_s;
    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) begin
            slot_ack_s0 <= 2'b00;
            slot_ack_s1 <= 2'b00;
            erase_ack_s <= 2'b00;
        end else begin
            slot_ack_s0 <= {slot_ack_s0[0], slot_ack_tog[0]};
            slot_ack_s1 <= {slot_ack_s1[0], slot_ack_tog[1]};
            erase_ack_s <= {erase_ack_s[0], erase_ack_tog};
        end
    end

    wire [1:0] slot_pending = {
        slot_req_tog[1] ^ slot_ack_s1[1],
        slot_req_tog[0] ^ slot_ack_s0[1]
    };
    wire erase_pending = erase_req_tog ^ erase_ack_s[1];

    // -------------------------------------------------------------------------
    // CRC Helper Functions
    // -------------------------------------------------------------------------
    function [6:0] crc7_step;
        input [6:0] crc;
        input       bit_in;
        begin
            crc7_step = {crc[5:0], 1'b0} ^ ((crc[6] ^ bit_in) ? 7'h09 : 7'h00);
        end
    endfunction

    function [15:0] crc16_step;
        input [15:0] crc;
        input        bit_in;
        begin
            crc16_step = {crc[14:0], 1'b0} ^ ((crc[15] ^ bit_in) ? 16'h1021 : 16'h0000);
        end
    endfunction

    // -------------------------------------------------------------------------
    // SD Card Registers & State (sd_clk domain)
    // -------------------------------------------------------------------------
    localparam [3:0]
        ST_IDLE  = 4'd0,
        ST_READY = 4'd1,
        ST_IDENT = 4'd2,
        ST_STBY  = 4'd3,
        ST_TRAN  = 4'd4,
        ST_DATA  = 4'd5,
        ST_RCV   = 4'd6,
        ST_PRG   = 4'd7,
        ST_DIS   = 4'd8;

    localparam [15:0] CARD_RCA = 16'h0001;

    reg [3:0]  card_state;
    reg        app_cmd;           // CMD55 prefix active
    reg        cmd8_seen;
    reg        card_ready;        // ACMD41 completed
    reg        bus_4bit;          // 0=1-bit, 1=4-bit (ACMD6)
    reg        hs_mode;           // 0=Default Speed (25 MHz), 1=High Speed (50 MHz)
    reg        hs_pending_switch; // Apply hs_next after CMD6 64B status finishes
    reg        hs_next;
    reg [1:0]  acmd41_busy_cnt;

    // CSR error flags (cleared when reported in an R1 response)
    reg        err_out_of_range;
    reg        err_illegal_cmd;
    reg        err_com_crc;
    reg        err_wp_violation;
    reg        err_erase_seq;
    reg        err_erase_reset;

    // Multi-block / CMD23 / erase bookkeeping
    reg [31:0] cur_sector;
    reg        multi_block;
    reg        cmd23_armed;       // Valid ONLY for the immediately following CMD18/CMD25
    reg [31:0] cmd23_count;
    reg        has_block_count;   // Active transfer block count (consumed from cmd23_armed)
    reg [31:0] block_count_rem;
    reg [31:0] blocks_written;
    reg [31:0] erase_start_reg;
    reg        erase_start_valid;
    reg [31:0] erase_end_reg;
    reg        erase_end_valid;
    reg        erase_deferred;    // Wait for previous erase_pending before starting new one

    // CSD v2.0 C_SIZE = (eff_sectors / 1024) - 1 (512 KiB units)
    wire [13:0] csd_units = eff_sectors[23:10];
    wire [21:0] csd_c_size = (csd_units > 14'd0) ? {8'd0, csd_units - 14'd1} : 22'd0;

    // CID[127:8] (120 bits)
    // MID=0x1B, OID="NB", PNM="NRSD0", PRV=0x10, PSN=0x4E4F5242, MDT=2026/04 (0x1A4)
    wire [119:0] cid_120 = {
        8'h1B,          // MID
        16'h4E42,       // OID "NB"
        40'h4E52534430, // PNM "NRSD0"
        8'h10,          // PRV 1.0
        32'h4E4F5242,   // PSN "NORB"
        4'h0,           // reserved
        12'h1A4         // MDT: year 2026 (26=0x1A), month 4
    };

    // CSD v2.0 [127:8] (120 bits)
    wire [7:0] csd_tran_speed = hs_mode ? 8'h5A : 8'h32;
    wire [119:0] csd_120 = {
        2'b01,          // [127:126] CSD_STRUCTURE = v2.0
        6'b000000,      // [125:120] reserved
        8'h0E,          // [119:112] TAAC = 1 ms
        8'h00,          // [111:104] NSAC
        csd_tran_speed, // [103:96]  TRAN_SPEED
        12'h535,        // [95:84]   CCC (classes 0,2,4,5,8,10 — no class 7 lock)
        4'h9,           // [83:80]   READ_BL_LEN = 512B
        4'b0000,        // [79:76]   READ_BL_PARTIAL..DSR_IMP
        6'b000000,      // [75:70]   reserved
        csd_c_size,     // [69:48]   C_SIZE (22 bits)
        1'b0,           // [47]      reserved
        1'b1,           // [46]      ERASE_BLK_EN = 1
        7'h7F,          // [45:39]   SECTOR_SIZE = 128
        7'h00,          // [38:32]   WP_GRP_SIZE
        1'b0,           // [31]      WP_GRP_ENABLE
        2'b00,          // [30:29]   reserved
        3'b010,         // [28:26]   R2W_FACTOR = 4
        4'h9,           // [25:22]   WRITE_BL_LEN = 512B
        1'b0,           // [21]      WRITE_BL_PARTIAL
        5'b00000,       // [20:16]   reserved
        1'b0,           // [15]      FILE_FORMAT_GRP
        1'b0,           // [14]      COPY
        1'b0,           // [13]      PERM_WRITE_PROTECT
        cfg_readonly,   // [12]      TMP_WRITE_PROTECT
        2'b00,          // [11:10]   FILE_FORMAT
        2'b00           // [9:8]     reserved
    };

    // DAT FSM states (declared before card_status / ready_for_data)
    localparam [3:0]
        DAT_IDLE       = 4'd0,
        DAT_RD_REQ     = 4'd1,   // Wait for free slot before issuing DRAM read
        DAT_RD_WAIT    = 4'd2,   // Wait for ping-pong slot data & CMD response
        DAT_RD_START   = 4'd3,   // Drive start bit 0, prefetch byte 0
        DAT_RD_DATA    = 4'd4,   // Shift out data bytes
        DAT_RD_CRC     = 4'd5,   // Shift out 16-bit CRC per lane
        DAT_RD_END     = 4'd6,   // Drive end bit 1
        DAT_RD_GAP     = 4'd7,   // Release DAT between blocks
        DAT_WR_WAIT    = 4'd8,   // Wait for host start bit (DAT0 == 0)
        DAT_WR_DATA    = 4'd9,   // Sample 512 bytes into wr_buf_mem
        DAT_WR_CRC     = 4'd10,  // Sample 16-bit CRC per lane
        DAT_WR_END     = 4'd11,  // Sample end bit
        DAT_WR_TOKEN   = 4'd13,  // Drive 5-bit CRC status token on DAT0
        DAT_WR_BUSY    = 4'd14,  // Hold DAT0=0 while DRAM commits
        DAT_ERASE_BUSY = 4'd15;  // Hold DAT0=0 during CMD38 erase

    // READY_FOR_DATA reflects actual buffer availability
    reg [3:0] dat_state;
    wire ready_for_data = (slot_pending != 2'b11) && !erase_pending &&
                          (dat_state != DAT_WR_BUSY) && (dat_state != DAT_ERASE_BUSY);

    // Card Status Register (CSR, 32 bits)
    wire [31:0] card_status = {
        err_out_of_range, // [31] OUT_OF_RANGE
        1'b0,             // [30] ADDRESS_ERROR
        1'b0,             // [29] BLOCK_LEN_ERROR
        err_erase_seq,    // [28] ERASE_SEQ_ERROR
        1'b0,             // [27] ERASE_PARAM
        err_wp_violation, // [26] WP_VIOLATION
        1'b0,             // [25] CARD_IS_LOCKED
        1'b0,             // [24] LOCK_UNLOCK_FAILED
        err_com_crc,      // [23] COM_CRC_ERROR
        err_illegal_cmd,  // [22] ILLEGAL_COMMAND
        1'b0,             // [21] CARD_ECC_FAILED
        1'b0,             // [20] CC_ERROR
        1'b0,             // [19] ERROR
        2'b00,            // [18:17] reserved
        1'b0,             // [16] CSD_OVERWRITE
        1'b0,             // [15] WP_ERASE_SKIP
        1'b0,             // [14] CARD_ECC_DISABLED
        err_erase_reset,  // [13] ERASE_RESET
        card_state,       // [12:9] CURRENT_STATE
        ready_for_data,   // [8]  READY_FOR_DATA
        2'b00,            // [7:6] reserved
        app_cmd,          // [5]  APP_CMD
        1'b0,             // [4]  reserved
        1'b0,             // [3]  AKE_SEQ_ERROR
        3'b000            // [2:0] reserved
    };

    // -------------------------------------------------------------------------
    // Register/Status Block Byte Generator (SCR / CMD6 / ACMD13 / ACMD22)
    // -------------------------------------------------------------------------
    localparam [2:0]
        RBLK_NONE    = 3'd0,
        RBLK_SCR     = 3'd1,  // 8 bytes  (ACMD51)
        RBLK_SWITCH  = 3'd2,  // 64 bytes (CMD6)
        RBLK_SDSTAT  = 3'd3,  // 64 bytes (ACMD13)
        RBLK_NUMWR   = 3'd4;  // 4 bytes  (ACMD22)

    reg [2:0]  reg_blk_kind;
    reg        cmd6_invalid;
    reg [3:0]  cmd6_g1_result;
    reg [3:0]  cmd6_g2_result;
    reg [3:0]  cmd6_g3_result;
    reg [3:0]  cmd6_g4_result;
    reg [3:0]  cmd6_g5_result;
    reg [3:0]  cmd6_g6_result;

    function [7:0] get_reg_blk_byte;
        input [2:0]  kind;
        input [5:0]  idx;
        input        is_4bit;
        input        hs_en;
        input        c6_inv;
        input [3:0]  g1;
        input [3:0]  g2;
        input [3:0]  g3;
        input [3:0]  g4;
        input [3:0]  g5;
        input [3:0]  g6;
        input [31:0] num_wr;
        begin
            get_reg_blk_byte = 8'h00;
            case (kind)
                RBLK_SCR: begin
                    case (idx[2:0])
                        3'd0: get_reg_blk_byte = 8'h02;
                        3'd1: get_reg_blk_byte = 8'h05; // SD_SECURITY=0 (no CPRM), BUS_WIDTHS=1+4
                        3'd2: get_reg_blk_byte = 8'h80; // SD_SPEC3=1
                        3'd3: get_reg_blk_byte = 8'h02; // CMD23 supported
                        default: get_reg_blk_byte = 8'h00;
                    endcase
                end
                RBLK_SWITCH: begin
                    // 512-bit Switch Function Status (bytes 0..63, MSB first)
                    // Spec §4.3.10.3: max_current = 0 when any selection is invalid.
                    case (idx)
                        6'd0:  get_reg_blk_byte = 8'h00;
                        6'd1:  get_reg_blk_byte = c6_inv ? 8'h00 : 8'h64;
                        6'd2:  get_reg_blk_byte = 8'h80; // Group 6 supported
                        6'd3:  get_reg_blk_byte = 8'h01;
                        6'd4:  get_reg_blk_byte = 8'h80; // Group 5 supported
                        6'd5:  get_reg_blk_byte = 8'h01;
                        6'd6:  get_reg_blk_byte = 8'h80; // Group 4 supported
                        6'd7:  get_reg_blk_byte = 8'h01;
                        6'd8:  get_reg_blk_byte = 8'h80; // Group 3 supported
                        6'd9:  get_reg_blk_byte = 8'h01;
                        6'd10: get_reg_blk_byte = 8'h80; // Group 2 supported
                        6'd11: get_reg_blk_byte = 8'h01;
                        6'd12: get_reg_blk_byte = 8'h80; // Group 1 supported
                        6'd13: get_reg_blk_byte = hs_en ? 8'h03 : 8'h01;
                        6'd14: get_reg_blk_byte = {g6, g5};
                        6'd15: get_reg_blk_byte = {g4, g3};
                        6'd16: get_reg_blk_byte = {g2, g1};
                        default: get_reg_blk_byte = 8'h00;
                    endcase
                end
                RBLK_SDSTAT: begin
                    case (idx)
                        6'd0:  get_reg_blk_byte = {is_4bit ? 2'b10 : 2'b00, 6'd0};
                        6'd8:  get_reg_blk_byte = 8'h04; // SPEED_CLASS = Class 10
                        6'd10: get_reg_blk_byte = 8'h90; // AU_SIZE = 4 MiB
                        default: get_reg_blk_byte = 8'h00;
                    endcase
                end
                RBLK_NUMWR: begin
                    case (idx[1:0])
                        2'd0: get_reg_blk_byte = num_wr[31:24];
                        2'd1: get_reg_blk_byte = num_wr[23:16];
                        2'd2: get_reg_blk_byte = num_wr[15:8];
                        2'd3: get_reg_blk_byte = num_wr[7:0];
                    endcase
                end
                default: get_reg_blk_byte = 8'h00;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // CMD Receiver & Responder + DAT Engine (sd_clk domain)
    // -------------------------------------------------------------------------
    // Every SD input is sampled exactly once, in a register that sits next
    // to its pad (see the INS_LOC lines in the board constraints).  All logic
    // below works from these copies, one clock behind the wire.
    reg        cmd_in_r;
    reg [3:0]  dat_in_r;
    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) begin
            cmd_in_r <= 1'b1;
            dat_in_r <= 4'hF;
        end else begin
            cmd_in_r <= sd_cmd_in;
            dat_in_r <= sd_dat_in;
        end
    end

    localparam [2:0]
        CTX_IDLE   = 3'd0,
        CTX_NCR    = 3'd1,
        CTX_HDR48  = 3'd2,
        CTX_R2_HDR = 3'd3,
        CTX_R2_DAT = 3'd4,
        CTX_CRC    = 3'd5,
        CTX_END    = 3'd6,
        CTX_REL    = 3'd7;

    // Clocks spent in CTX_NCR.  With the pad register, the receiver and the
    // output register this puts the response start bit six clocks after the
    // command's end bit (N_CR = N_ID = 5).
    localparam [7:0] NCR_CLOCKS = 8'd1;

    reg [2:0]   ctx_state;
    reg [7:0]   ctx_cnt;
    reg         ctx_is_r2;
    reg         ctx_is_r3;
    reg [39:0]  ctx_r48_shift;
    reg [119:0] ctx_r2_shift;
    reg [6:0]   ctx_crc;

    reg        dat_slot;           // Active ping-pong slot (0 or 1)
    reg [9:0]  dat_byte_idx;       // 0..511 (or 0..63 / 0..7 / 0..3)
    reg [9:0]  dat_blk_len;        // Bytes in current block (4, 8, 64, 512)
    reg [2:0]  dat_sub_idx;        // Bit index (0..7 in 1b) or nibble (0..1 in 4b)
    reg [7:0]  dat_cur_byte;
    reg [15:0] dat_crc0, dat_crc1, dat_crc2, dat_crc3;
    reg        dat_crc_err;
    reg [4:0]  dat_crc_cnt;
    reg [2:0]  dat_gap_cnt;
    reg [4:0]  dat_token_shift;
    reg        dat_prefetched;     // Whether next slot was already requested in CMD18
    reg        dat_stop_pending;   // CMD12 received during CMD25
    reg        dat_done_hi;        // 1-clock DAT0=1 release pulse before Hi-Z
    reg        wr_aborted;         // Open-ended CMD25 had CRC/range error; drop until CMD12

    // Output registers:
    //   tx_* are registered on posedge sd_clk and drive the pad directly when
    //   launching on the rising edge.
    //   *_neg re-registers tx_* on negedge sd_clk for a falling-edge launch;
    //   the host samples the bit on the same rising edge either way.
    reg        tx_cmd_val;
    reg        tx_cmd_oe;
    reg [3:0]  tx_dat_val;
    reg [3:0]  tx_dat_oe;

    reg        cmd_out_neg, cmd_oe_neg;
    reg [3:0]  dat_out_neg, dat_oe_neg;

    always @(negedge sd_clk or posedge sd_rst) begin
        if (sd_rst) begin
            cmd_out_neg <= 1'b1;
            cmd_oe_neg  <= 1'b0;
            dat_out_neg <= 4'hF;
            dat_oe_neg  <= 4'h0;
        end else begin
            cmd_out_neg <= tx_cmd_val;
            cmd_oe_neg  <= tx_cmd_oe;
            dat_out_neg <= tx_dat_val;
            dat_oe_neg  <= tx_dat_oe;
        end
    end

    // Native SD drives CMD push-pull in all states (open-drain is MMC-only).
    // Gate outputs with sd_enable_r so STOP immediately tristates the pins
    // while sys_clk DMA finishes draining any already-accepted writes.
    //
    // Launch edge.  High Speed drives on the rising clock edge.  The spec has
    // Default Speed drive on the falling edge, which leaves the host half a
    // period minus the card's output delay.  An emulator sits at the end of
    // a cable, and the round trip comes out of that same budget: measured
    // with a USB card reader over 20 cm leads, the reader samples about 15 ns
    // after the falling edge and data from here arrives 13 to 14 ns after
    // it.  Reads then fail on unlucky data and unlucky placements.
    //
    // So unless cfg_fall_launch asks for the letter of the spec, Default
    // Speed uses the rising edge as well.  That is correct for every host
    // that samples on the rising edge (it sees the hold time of a High Speed
    // card) and wrong only for one that samples at or near the falling edge.
    //
    // The output enable does not depend on the launch edge: it opens on the
    // rising edge that loads the first bit and closes on the falling edge
    // after the last one, which covers both.
    wire   launch_rise = hs_mode | !cfg_fall_launch;
    assign sd_cmd_out = launch_rise ? tx_cmd_val : cmd_out_neg;
    assign sd_cmd_oe  = sd_enable_r && (tx_cmd_oe | cmd_oe_neg);
    assign sd_dat_out = launch_rise ? tx_dat_val : dat_out_neg;
    assign sd_dat_oe  = sd_enable_r ? (tx_dat_oe | dat_oe_neg) : 4'h0;

    // Current register/status block byte (single combinational mux)
    wire [7:0] reg_blk_cur = get_reg_blk_byte(
        reg_blk_kind, dat_byte_idx[5:0],
        bus_4bit, cfg_hs_enable, cmd6_invalid,
        cmd6_g1_result, cmd6_g2_result,
        cmd6_g3_result, cmd6_g4_result,
        cmd6_g5_result, cmd6_g6_result,
        blocks_written
    );

    // Command receivers.
    //
    // The specified sampling point for CMD is the rising clock edge.  A
    // Default Speed host may change CMD as late as 5 ns before that edge, and
    // the card's own DAT outputs switch in the same half period, so on poor
    // wiring that sample is the one most exposed to crosstalk; a host's CMD12
    // in the middle of read data is exactly this case.  A second receiver
    // therefore works from samples taken on the falling edge, half a period
    // away from both.  It is not a valid sampling point for every host (one
    // that changes CMD right at the falling edge defeats it), which is why
    // it only runs alongside the specified one: whichever sees a frame with
    // a matching CRC7 first wins.
    //
    // Both are muted while the card answers, and for the clocks its own last
    // bits need to come back through the pad registers.
    reg         cmd_in_f, cmd_in_fr;
    always @(negedge sd_clk or posedge sd_rst) begin
        if (sd_rst) cmd_in_f <= 1'b1;
        else                cmd_in_f <= sd_cmd_in;
    end
    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) cmd_in_fr <= 1'b1;
        else                cmd_in_fr <= cmd_in_f;
    end

    wire        rxr_valid, rxf_valid, rxr_bad;
    wire [5:0]  rxr_idx, rxf_idx;
    wire [31:0] rxr_arg, rxf_arg;
    reg  [2:0]  ctx_busy_q;
    wire        ctx_busy = (ctx_state != CTX_IDLE);
    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) ctx_busy_q <= 3'b000;
        else                ctx_busy_q <= {ctx_busy_q[1:0], ctx_busy};
    end
    wire        rx_mute = !sd_en_sd || sd_rst || ctx_busy || (|ctx_busy_q);

    wire sending_data = card_state == ST_DATA;
    sd_cmd_rx #(.CARD_RCA(CARD_RCA)) cmd_rx_rise (
        .clk(sd_clk),
        .arst(sd_rst),
        .bit_in(cmd_in_r),
        .mute(rx_mute),
        .flush(rxf_valid),
        .dat_busy(dat_state != DAT_IDLE),
        .sending_data(sending_data),
        .app_cmd(app_cmd),
        .valid(rxr_valid),
        .bad(rxr_bad),
        .idx(rxr_idx),
        .arg(rxr_arg)
    );
    sd_cmd_rx #(.CARD_RCA(CARD_RCA)) cmd_rx_fall (
        .clk(sd_clk),
        .arst(sd_rst),
        .bit_in(cmd_in_fr),
        .mute(rx_mute),
        .flush(rxr_valid),
        .dat_busy(dat_state != DAT_IDLE),
        .sending_data(sending_data),
        .app_cmd(app_cmd),
        .valid(rxf_valid),
        .bad(),              // corrupted frames are reported by cmd_rx_rise only
        .idx(rxf_idx),
        .arg(rxf_arg)
    );
    wire        rx_valid = rxr_valid | rxf_valid;
    wire [5:0]  rx_idx   = rxr_valid ? rxr_idx : rxf_idx;
    wire [31:0] rx_arg   = rxr_valid ? rxr_arg : rxf_arg;

    // The falling-edge receiver can accept the frame in the same clock as
    // a rising-edge rejection or one clock later, depending on host launch.
    reg         rxr_bad_q;
    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) rxr_bad_q <= 1'b0;
        else                rxr_bad_q <= rxr_bad && !rxf_valid;
    end
    wire        rx_bad = rxr_bad_q && !rx_valid;

    // A received block is bad if any CRC16 bit or the end bit was wrong.
    wire wr_blk_bad = dat_crc_err ||
                      (bus_4bit ? (dat_in_r != 4'hF) : (dat_in_r[0] != 1'b1));

    // Helper: R6 16-bit card status subset
    wire [15:0] r6_status = {
        err_com_crc, err_illegal_cmd, 1'b0, card_status[12:0]
    };

    // The frame is dispatched in the clock after the receiver accepts it.
    wire        cmd_valid_pulse = rx_valid;
    wire [5:0]  d_cmd  = rx_idx;
    wire [31:0] d_arg  = rx_arg;
    wire        d_acmd = app_cmd;

    // Helper wires for command classification during dispatch
    wire is_known_acmd = (d_cmd == 6'd6)  || (d_cmd == 6'd13) ||
                         (d_cmd == 6'd22) || (d_cmd == 6'd23) ||
                         (d_cmd == 6'd41) || (d_cmd == 6'd42) ||
                         (d_cmd == 6'd51);
    wire run_as_acmd   = d_acmd && is_known_acmd;
    wire is_erase_cmd  = !run_as_acmd &&
                         ((d_cmd == 6'd32) || (d_cmd == 6'd33) || (d_cmd == 6'd38));
    wire is_cmd13      = !run_as_acmd && (d_cmd == 6'd13);
    wire erase_will_reset = (erase_start_valid || erase_end_valid) &&
                            !is_erase_cmd && !is_cmd13 &&
                            !(d_cmd == 6'd0 && !run_as_acmd);
    // R1 status snapshot including any ERASE_RESET triggered by this command
    wire [31:0] r1_now = card_status | (erase_will_reset ? 32'h0000_2000 : 32'd0);

    // CMD6 per-group resolution wires
    wire [3:0] c6_g1 = (d_arg[3:0]   == 4'hF) ? (hs_mode ? 4'h1 : 4'h0) :
                       (d_arg[3:0]   == 4'h0) ? 4'h0 :
                       (d_arg[3:0]   == 4'h1 && cfg_hs_enable) ? 4'h1 : 4'hF;
    wire [3:0] c6_g2 = (d_arg[7:4]   == 4'h0 || d_arg[7:4]   == 4'hF) ? 4'h0 : 4'hF;
    wire [3:0] c6_g3 = (d_arg[11:8]  == 4'h0 || d_arg[11:8]  == 4'hF) ? 4'h0 : 4'hF;
    wire [3:0] c6_g4 = (d_arg[15:12] == 4'h0 || d_arg[15:12] == 4'hF) ? 4'h0 : 4'hF;
    wire [3:0] c6_g5 = (d_arg[19:16] == 4'h0 || d_arg[19:16] == 4'hF) ? 4'h0 : 4'hF;
    wire [3:0] c6_g6 = (d_arg[23:20] == 4'h0 || d_arg[23:20] == 4'hF) ? 4'h0 : 4'hF;
    wire       c6_any_invalid = (c6_g1 == 4'hF) || (c6_g2 == 4'hF) ||
                                (c6_g3 == 4'hF) || (c6_g4 == 4'hF) ||
                                (c6_g5 == 4'hF) || (c6_g6 == 4'hF);

    // Helper: ACMD41 compatibility check (CMD8 seen, HCS=1, VDD 2.7-3.6V overlap)
    wire acmd41_compat = cmd8_seen && d_arg[30] && (d_arg[23:15] != 9'd0);

    always @(posedge sd_clk or posedge sd_rst) begin
        if (sd_rst) begin
            ctx_state          <= CTX_IDLE;
            ctx_cnt            <= 8'd0;
            ctx_is_r2          <= 1'b0;
            ctx_is_r3          <= 1'b0;
            ctx_r48_shift      <= 40'd0;
            ctx_r2_shift       <= 120'd0;
            ctx_crc            <= 7'd0;

            dat_state          <= DAT_IDLE;
            dat_slot           <= 1'b0;
            dat_byte_idx       <= 10'd0;
            dat_blk_len        <= 10'd512;
            dat_sub_idx        <= 3'd0;
            dat_cur_byte       <= 8'd0;
            dat_crc0           <= 16'd0;
            dat_crc1           <= 16'd0;
            dat_crc2           <= 16'd0;
            dat_crc3           <= 16'd0;
            dat_crc_err        <= 1'b0;
            dat_crc_cnt        <= 5'd0;
            dat_gap_cnt        <= 3'd0;
            dat_token_shift    <= 5'd0;
            dat_prefetched     <= 1'b0;
            dat_stop_pending   <= 1'b0;
            dat_done_hi        <= 1'b0;
            wr_aborted         <= 1'b0;
            sd_active          <= 1'b0;

            sd_mem_we          <= 1'b0;
            sd_mem_addr        <= 10'd0;
            sd_mem_wdata       <= 8'd0;

            tx_cmd_val         <= 1'b1;
            tx_cmd_oe          <= 1'b0;
            tx_dat_val         <= 4'hF;
            tx_dat_oe          <= 4'h0;

            card_state         <= ST_IDLE;
            app_cmd            <= 1'b0;
            cmd8_seen          <= 1'b0;
            card_ready         <= 1'b0;
            bus_4bit           <= 1'b0;
            hs_mode            <= 1'b0;
            hs_pending_switch  <= 1'b0;
            hs_next            <= 1'b0;
            acmd41_busy_cnt    <= 2'd0;

            err_out_of_range   <= 1'b0;
            err_illegal_cmd    <= 1'b0;
            err_com_crc        <= 1'b0;
            err_wp_violation   <= 1'b0;
            err_erase_seq      <= 1'b0;
            err_erase_reset    <= 1'b0;

            cur_sector         <= 32'd0;
            multi_block        <= 1'b0;
            cmd23_armed        <= 1'b0;
            cmd23_count        <= 32'd0;
            has_block_count    <= 1'b0;
            block_count_rem    <= 32'd0;
            blocks_written     <= 32'd0;
            erase_start_reg    <= 32'd0;
            erase_start_valid  <= 1'b0;
            erase_end_reg      <= 32'd0;
            erase_end_valid    <= 1'b0;
            erase_deferred     <= 1'b0;

            reg_blk_kind       <= RBLK_NONE;
            cmd6_invalid       <= 1'b0;
            cmd6_g1_result     <= 4'd0;
            cmd6_g2_result     <= 4'd0;
            cmd6_g3_result     <= 4'd0;
            cmd6_g4_result     <= 4'd0;
            cmd6_g5_result     <= 4'd0;
            cmd6_g6_result     <= 4'd0;

            slot_req_tog       <= 2'b00;
            slot_op            <= 2'b00;
            slot_sector_0      <= 24'd0;
            slot_sector_1      <= 24'd0;
            erase_req_tog      <= 1'b0;
            erase_start_sector <= 24'd0;
            erase_end_sector   <= 24'd0;

            log_cmd_toggle     <= 1'b0;
            log_is_acmd        <= 1'b0;
            log_crc_err        <= 1'b0;
            log_cmd_idx        <= 6'd0;
            log_cmd_arg        <= 32'd0;
        end else begin
            sd_mem_we       <= 1'b0;
            sd_active       <= rx_valid || (ctx_state != CTX_IDLE) ||
                               (dat_state != DAT_IDLE);

            // =================================================================
            // 1. Command bookkeeping (the receiver itself is sd_cmd_rx)
            // =================================================================
            if (rx_valid || rx_bad) begin
                log_cmd_toggle <= ~log_cmd_toggle;
                log_is_acmd    <= app_cmd;
                log_crc_err    <= rx_bad;
                log_cmd_idx    <= rx_bad ? rxr_idx : rx_idx;
                log_cmd_arg    <= rx_bad ? rxr_arg : rx_arg;
            end
            if (rx_bad)
                err_com_crc <= 1'b1;

            // =================================================================
            // 2. CMD Responder (TX)
            // =================================================================
            case (ctx_state)
                CTX_IDLE: begin
                    tx_cmd_oe  <= 1'b0;
                    tx_cmd_val <= 1'b1;
                end
                CTX_NCR: begin
                    // Drive the line high for the clock before the start bit,
                    // so the bit does not have to wait for the output enable.
                    tx_cmd_oe  <= (ctx_cnt == 8'd0);
                    tx_cmd_val <= 1'b1;
                    if (ctx_cnt == 8'd0) begin
                        ctx_crc <= 7'd0;
                        if (ctx_is_r2) begin
                            ctx_state <= CTX_R2_HDR;
                            ctx_cnt   <= 8'd7;
                        end else begin
                            ctx_state <= CTX_HDR48;
                            ctx_cnt   <= 8'd39;
                        end
                    end else begin
                        ctx_cnt <= ctx_cnt - 8'd1;
                    end
                end
                CTX_HDR48: begin
                    tx_cmd_oe     <= 1'b1;
                    tx_cmd_val    <= ctx_r48_shift[39];
                    ctx_crc       <= crc7_step(ctx_crc, ctx_r48_shift[39]);
                    ctx_r48_shift <= {ctx_r48_shift[38:0], 1'b0};
                    if (ctx_cnt == 8'd0) begin
                        ctx_state <= CTX_CRC;
                        ctx_cnt   <= 8'd6;
                    end else begin
                        ctx_cnt <= ctx_cnt - 8'd1;
                    end
                end
                CTX_R2_HDR: begin
                    tx_cmd_oe  <= 1'b1;
                    tx_cmd_val <= (ctx_cnt <= 8'd5) ? 1'b1 : 1'b0;
                    if (ctx_cnt == 8'd0) begin
                        ctx_crc   <= 7'd0;
                        ctx_state <= CTX_R2_DAT;
                        ctx_cnt   <= 8'd119;
                    end else begin
                        ctx_cnt <= ctx_cnt - 8'd1;
                    end
                end
                CTX_R2_DAT: begin
                    tx_cmd_oe    <= 1'b1;
                    tx_cmd_val   <= ctx_r2_shift[119];
                    ctx_crc      <= crc7_step(ctx_crc, ctx_r2_shift[119]);
                    ctx_r2_shift <= {ctx_r2_shift[118:0], 1'b0};
                    if (ctx_cnt == 8'd0) begin
                        ctx_state <= CTX_CRC;
                        ctx_cnt   <= 8'd6;
                    end else begin
                        ctx_cnt <= ctx_cnt - 8'd1;
                    end
                end
                CTX_CRC: begin
                    tx_cmd_oe  <= 1'b1;
                    tx_cmd_val <= ctx_is_r3 ? 1'b1 : ctx_crc[6];
                    ctx_crc    <= {ctx_crc[5:0], 1'b0};
                    if (ctx_cnt == 8'd0)
                        ctx_state <= CTX_END;
                    else
                        ctx_cnt <= ctx_cnt - 8'd1;
                end
                CTX_END: begin
                    tx_cmd_oe  <= 1'b1;
                    tx_cmd_val <= 1'b1;
                    ctx_state  <= CTX_REL;
                end
                CTX_REL: begin
                    tx_cmd_oe  <= 1'b0;
                    tx_cmd_val <= 1'b1;
                    ctx_state  <= CTX_IDLE;
                end
            endcase

            // =================================================================
            // 3. DAT Engine (1-bit & 4-bit Reads, Writes, Register Blocks, Erase)
            // =================================================================
            case (dat_state)
                DAT_IDLE: begin
                    tx_dat_oe   <= 4'h0;
                    tx_dat_val  <= 4'hF;
                    dat_done_hi <= 1'b0;
                    // Programming always has a DAT state of its own.  A CMD7
                    // dispatched on the very edge that finished it overrides
                    // the state written there and would leave the card in
                    // prg or dis with nothing left to end it.
                    if (card_state == ST_PRG)
                        card_state <= ST_TRAN;
                    else if (card_state == ST_DIS)
                        card_state <= ST_STBY;
                end

                // --- READ PATH ---
                DAT_RD_REQ: begin
                    // Wait until target slot is free before issuing DRAM read
                    tx_dat_oe  <= 4'h0;
                    tx_dat_val <= 4'hF;
                    if (!slot_pending[dat_slot]) begin
                        if (dat_slot == 1'b0)
                            slot_sector_0 <= cur_sector[23:0];
                        else
                            slot_sector_1 <= cur_sector[23:0];
                        slot_op[dat_slot]      <= OP_READ;
                        slot_req_tog[dat_slot] <= ~slot_req_tog[dat_slot];
                        dat_state              <= DAT_RD_WAIT;
                    end
                end

                DAT_RD_WAIT: begin
                    tx_dat_oe  <= 4'h0;
                    tx_dat_val <= 4'hF;
                    if (ctx_state == CTX_IDLE &&
                        (reg_blk_kind != RBLK_NONE || !slot_pending[dat_slot])) begin
                        // Drive high for the clock before the start bit.
                        tx_dat_oe   <= bus_4bit ? 4'hF : 4'h1;
                        sd_mem_addr <= {dat_slot, 9'd0};
                        dat_state   <= DAT_RD_START;
                        // Prefetch next sector into the other slot if free
                        if (reg_blk_kind == RBLK_NONE && multi_block && !dat_prefetched &&
                            (!has_block_count || block_count_rem > 32'd1) &&
                            ((cur_sector + 32'd1) < {8'd0, eff_sectors}) &&
                            !slot_pending[~dat_slot]) begin
                            if (dat_slot == 1'b0)
                                slot_sector_1 <= cur_sector[23:0] + 24'd1;
                            else
                                slot_sector_0 <= cur_sector[23:0] + 24'd1;
                            slot_op[~dat_slot]      <= OP_READ;
                            slot_req_tog[~dat_slot] <= ~slot_req_tog[~dat_slot];
                            dat_prefetched          <= 1'b1;
                        end
                    end
                end

                DAT_RD_START: begin
                    tx_dat_oe    <= bus_4bit ? 4'hF : 4'h1;
                    tx_dat_val   <= bus_4bit ? 4'h0 : 4'hE;
                    dat_byte_idx <= 10'd0;
                    dat_sub_idx  <= 3'd0;
                    dat_crc0     <= 16'd0;
                    dat_crc1     <= 16'd0;
                    dat_crc2     <= 16'd0;
                    dat_crc3     <= 16'd0;
                    sd_mem_addr  <= {dat_slot, 9'd1};
                    dat_state    <= DAT_RD_DATA;
                end

                DAT_RD_DATA: begin
                    tx_dat_oe <= bus_4bit ? 4'hF : 4'h1;
                    if (bus_4bit) begin
                        if (dat_sub_idx == 3'd0) begin
                            if (reg_blk_kind != RBLK_NONE) begin
                                dat_cur_byte <= reg_blk_cur;
                                tx_dat_val   <= reg_blk_cur[7:4];
                                dat_crc3     <= crc16_step(dat_crc3, reg_blk_cur[7]);
                                dat_crc2     <= crc16_step(dat_crc2, reg_blk_cur[6]);
                                dat_crc1     <= crc16_step(dat_crc1, reg_blk_cur[5]);
                                dat_crc0     <= crc16_step(dat_crc0, reg_blk_cur[4]);
                            end else begin
                                dat_cur_byte <= sd_mem_rdata;
                                tx_dat_val   <= sd_mem_rdata[7:4];
                                dat_crc3     <= crc16_step(dat_crc3, sd_mem_rdata[7]);
                                dat_crc2     <= crc16_step(dat_crc2, sd_mem_rdata[6]);
                                dat_crc1     <= crc16_step(dat_crc1, sd_mem_rdata[5]);
                                dat_crc0     <= crc16_step(dat_crc0, sd_mem_rdata[4]);
                            end
                            dat_sub_idx <= 3'd1;
                        end else begin
                            tx_dat_val  <= dat_cur_byte[3:0];
                            dat_crc3    <= crc16_step(dat_crc3, dat_cur_byte[3]);
                            dat_crc2    <= crc16_step(dat_crc2, dat_cur_byte[2]);
                            dat_crc1    <= crc16_step(dat_crc1, dat_cur_byte[1]);
                            dat_crc0    <= crc16_step(dat_crc0, dat_cur_byte[0]);
                            dat_sub_idx <= 3'd0;
                            if (dat_byte_idx + 10'd1 == dat_blk_len) begin
                                dat_state   <= DAT_RD_CRC;
                                dat_crc_cnt <= 5'd15;
                            end else begin
                                dat_byte_idx <= dat_byte_idx + 10'd1;
                                sd_mem_addr  <= {dat_slot, dat_byte_idx[8:0] + 9'd2};
                            end
                        end
                    end else begin
                        if (dat_sub_idx == 3'd0) begin
                            if (reg_blk_kind != RBLK_NONE) begin
                                dat_cur_byte <= reg_blk_cur;
                                tx_dat_val   <= {3'b111, reg_blk_cur[7]};
                                dat_crc0     <= crc16_step(dat_crc0, reg_blk_cur[7]);
                            end else begin
                                dat_cur_byte <= sd_mem_rdata;
                                tx_dat_val   <= {3'b111, sd_mem_rdata[7]};
                                dat_crc0     <= crc16_step(dat_crc0, sd_mem_rdata[7]);
                                sd_mem_addr  <= {dat_slot, dat_byte_idx[8:0] + 9'd1};
                            end
                            dat_sub_idx <= 3'd1;
                        end else begin
                            tx_dat_val <= {3'b111, dat_cur_byte[3'd7 - dat_sub_idx]};
                            dat_crc0   <= crc16_step(dat_crc0, dat_cur_byte[3'd7 - dat_sub_idx]);
                            if (dat_sub_idx == 3'd7) begin
                                dat_sub_idx <= 3'd0;
                                if (dat_byte_idx + 10'd1 == dat_blk_len) begin
                                    dat_state   <= DAT_RD_CRC;
                                    dat_crc_cnt <= 5'd15;
                                end else begin
                                    dat_byte_idx <= dat_byte_idx + 10'd1;
                                end
                            end else begin
                                dat_sub_idx <= dat_sub_idx + 3'd1;
                            end
                        end
                    end
                end

                DAT_RD_CRC: begin
                    tx_dat_oe  <= bus_4bit ? 4'hF : 4'h1;
                    tx_dat_val <= bus_4bit ?
                        {dat_crc3[15], dat_crc2[15], dat_crc1[15], dat_crc0[15]} :
                        {3'b111, dat_crc0[15]};
                    dat_crc3 <= {dat_crc3[14:0], 1'b0};
                    dat_crc2 <= {dat_crc2[14:0], 1'b0};
                    dat_crc1 <= {dat_crc1[14:0], 1'b0};
                    dat_crc0 <= {dat_crc0[14:0], 1'b0};
                    if (dat_crc_cnt == 5'd0)
                        dat_state <= DAT_RD_END;
                    else
                        dat_crc_cnt <= dat_crc_cnt - 5'd1;
                end

                DAT_RD_END: begin
                    tx_dat_oe   <= bus_4bit ? 4'hF : 4'h1;
                    tx_dat_val  <= 4'hF;
                    dat_gap_cnt <= 3'd1;
                    dat_state   <= DAT_RD_GAP;
                end

                DAT_RD_GAP: begin
                    tx_dat_oe  <= 4'h0;
                    tx_dat_val <= 4'hF;
                    if (dat_gap_cnt != 3'd0) begin
                        dat_gap_cnt <= dat_gap_cnt - 3'd1;
                    end else begin
                        if (reg_blk_kind != RBLK_NONE) begin
                            if (reg_blk_kind == RBLK_SWITCH && hs_pending_switch) begin
                                hs_mode           <= hs_next;
                                hs_pending_switch <= 1'b0;
                            end
                            reg_blk_kind <= RBLK_NONE;
                            dat_state    <= DAT_IDLE;
                            card_state   <= ST_TRAN;
                        end else if (multi_block) begin
                            cur_sector <= cur_sector + 32'd1;
                            if (has_block_count && block_count_rem <= 32'd1) begin
                                multi_block     <= 1'b0;
                                has_block_count <= 1'b0;
                                block_count_rem <= 32'd0;
                                dat_prefetched  <= 1'b0;
                                dat_state       <= DAT_IDLE;
                                card_state      <= ST_TRAN;
                            end else if ((cur_sector + 32'd1) >= {8'd0, eff_sectors}) begin
                                dat_prefetched <= 1'b0;
                                dat_state      <= DAT_IDLE;
                                if (has_block_count) begin
                                    err_out_of_range <= 1'b1;
                                    multi_block      <= 1'b0;
                                    has_block_count  <= 1'b0;
                                    block_count_rem  <= 32'd0;
                                    card_state       <= ST_TRAN;
                                end
                                // Open-ended CMD18: stay in ST_DATA until CMD12 arrives
                                // without flagging OUT_OF_RANGE on the last valid sector.
                            end else begin
                                if (has_block_count)
                                    block_count_rem <= block_count_rem - 32'd1;
                                dat_slot       <= ~dat_slot;
                                dat_prefetched <= 1'b0;
                                dat_state      <= dat_prefetched ? DAT_RD_WAIT : DAT_RD_REQ;
                            end
                        end else begin
                            dat_state  <= DAT_IDLE;
                            card_state <= ST_TRAN;
                        end
                    end
                end

                // --- WRITE PATH ---
                DAT_WR_WAIT: begin
                    tx_dat_oe   <= 4'h0;
                    tx_dat_val  <= 4'hF;
                    dat_done_hi <= 1'b0;
                    if (dat_stop_pending) begin
                        dat_state <= DAT_WR_BUSY;
                    end else if (ctx_state == CTX_IDLE && !slot_pending[dat_slot] &&
                                 sd_en_sd &&
                                 (bus_4bit ? (dat_in_r == 4'h0) : (dat_in_r[0] == 1'b0))) begin
                        dat_byte_idx <= 10'd0;
                        dat_sub_idx  <= 3'd0;
                        dat_crc0     <= 16'd0;
                        dat_crc1     <= 16'd0;
                        dat_crc2     <= 16'd0;
                        dat_crc3     <= 16'd0;
                        dat_crc_err  <= 1'b0;
                        dat_state    <= DAT_WR_DATA;
                    end
                end

                DAT_WR_DATA: begin
                    if (bus_4bit) begin
                        dat_crc3 <= crc16_step(dat_crc3, dat_in_r[3]);
                        dat_crc2 <= crc16_step(dat_crc2, dat_in_r[2]);
                        dat_crc1 <= crc16_step(dat_crc1, dat_in_r[1]);
                        dat_crc0 <= crc16_step(dat_crc0, dat_in_r[0]);
                        if (dat_sub_idx == 3'd0) begin
                            dat_cur_byte[7:4] <= dat_in_r;
                            dat_sub_idx       <= 3'd1;
                        end else begin
                            sd_mem_we    <= 1'b1;
                            sd_mem_addr  <= {dat_slot, dat_byte_idx[8:0]};
                            sd_mem_wdata <= {dat_cur_byte[7:4], dat_in_r};
                            dat_sub_idx  <= 3'd0;
                            if (dat_byte_idx == 10'd511) begin
                                dat_state   <= DAT_WR_CRC;
                                dat_crc_cnt <= 5'd15;
                            end else begin
                                dat_byte_idx <= dat_byte_idx + 10'd1;
                            end
                        end
                    end else begin
                        dat_crc0 <= crc16_step(dat_crc0, dat_in_r[0]);
                        if (dat_sub_idx == 3'd7) begin
                            sd_mem_we    <= 1'b1;
                            sd_mem_addr  <= {dat_slot, dat_byte_idx[8:0]};
                            sd_mem_wdata <= {dat_cur_byte[6:0], dat_in_r[0]};
                            dat_sub_idx  <= 3'd0;
                            if (dat_byte_idx == 10'd511) begin
                                dat_state   <= DAT_WR_CRC;
                                dat_crc_cnt <= 5'd15;
                            end else begin
                                dat_byte_idx <= dat_byte_idx + 10'd1;
                            end
                        end else begin
                            dat_cur_byte <= {dat_cur_byte[6:0], dat_in_r[0]};
                            dat_sub_idx  <= dat_sub_idx + 3'd1;
                        end
                    end
                end

                DAT_WR_CRC: begin
                    if (bus_4bit) begin
                        if (dat_in_r[3] != dat_crc3[15] ||
                            dat_in_r[2] != dat_crc2[15] ||
                            dat_in_r[1] != dat_crc1[15] ||
                            dat_in_r[0] != dat_crc0[15])
                            dat_crc_err <= 1'b1;
                    end else begin
                        if (dat_in_r[0] != dat_crc0[15])
                            dat_crc_err <= 1'b1;
                    end
                    dat_crc3 <= {dat_crc3[14:0], 1'b0};
                    dat_crc2 <= {dat_crc2[14:0], 1'b0};
                    dat_crc1 <= {dat_crc1[14:0], 1'b0};
                    dat_crc0 <= {dat_crc0[14:0], 1'b0};
                    if (dat_crc_cnt == 5'd0)
                        dat_state <= DAT_WR_END;
                    else
                        dat_crc_cnt <= dat_crc_cnt - 5'd1;
                end

                DAT_WR_END: begin
                    // This clock sees the host's end bit E (one clock late,
                    // through the pad register).  The CRC status token must
                    // start two clocks after E: E+1 and E+2 stay released and
                    // the host samples the start bit at E+3.  DAT_WR_TOKEN
                    // loads that start bit in the next clock.
                    tx_dat_oe   <= 4'h0;
                    tx_dat_val  <= 4'hF;
                    dat_crc_cnt <= 5'd4;
                    dat_state   <= DAT_WR_TOKEN;
                    // Commit a valid block to the DMA now; never send 010 if skipped.
                    if (!wr_blk_bad && !wr_aborted &&
                        (cur_sector < {8'd0, eff_sectors}) &&
                        !slot_pending[dat_slot]) begin
                        dat_token_shift <= 5'b0_010_1;
                        if (dat_slot == 1'b0)
                            slot_sector_0 <= cur_sector[23:0];
                        else
                            slot_sector_1 <= cur_sector[23:0];
                        slot_op[dat_slot]      <= OP_WRITE;
                        slot_req_tog[dat_slot] <= ~slot_req_tog[dat_slot];
                        cur_sector             <= cur_sector + 32'd1;
                        blocks_written         <= blocks_written + 32'd1;
                        dat_slot               <= ~dat_slot;
                        card_state             <= ST_PRG;
                    end else if (wr_blk_bad) begin
                        dat_crc_err     <= 1'b1;
                        dat_token_shift <= 5'b0_101_1;
                        wr_aborted      <= 1'b1;
                    end else begin
                        // Out-of-range block past media end or already-aborted stream
                        dat_token_shift <= 5'b0_110_1;
                        wr_aborted      <= 1'b1;
                        if (cur_sector >= {8'd0, eff_sectors})
                            err_out_of_range <= 1'b1;
                    end
                end

                DAT_WR_TOKEN: begin
                    tx_dat_oe       <= 4'h1;
                    tx_dat_val      <= {3'b111, dat_token_shift[4]};
                    dat_token_shift <= {dat_token_shift[3:0], 1'b1};
                    if (dat_crc_cnt == 5'd0) begin
                        dat_done_hi <= 1'b0;
                        dat_state   <= DAT_WR_BUSY;
                    end else begin
                        dat_crc_cnt <= dat_crc_cnt - 5'd1;
                    end
                end

                DAT_WR_BUSY: begin
                    if (dat_done_hi) begin
                        // Final 1-clock DAT0=1 release pulse complete
                        tx_dat_oe   <= 4'h0;
                        tx_dat_val  <= 4'hF;
                        dat_done_hi <= 1'b0;
                        if (multi_block && !dat_stop_pending) begin
                            card_state <= (card_state == ST_DIS) ? ST_STBY : ST_RCV;
                            dat_state  <= (card_state == ST_DIS) ? DAT_IDLE : DAT_WR_WAIT;
                        end else begin
                            multi_block      <= 1'b0;
                            has_block_count  <= 1'b0;
                            block_count_rem  <= 32'd0;
                            dat_stop_pending <= 1'b0;
                            wr_aborted       <= 1'b0;
                            card_state       <= (card_state == ST_DIS) ? ST_STBY : ST_TRAN;
                            dat_state        <= DAT_IDLE;
                        end
                    end else begin
                        // Drive DAT0 = 0 (busy) only while selected (not ST_DIS)
                        tx_dat_oe  <= (card_state == ST_DIS) ? 4'h0 : 4'h1;
                        tx_dat_val <= 4'hE;
                        if (dat_crc_err || wr_aborted) begin
                            // Wait for prior accepted writes to drain.
                            // Open-ended CMD25 stays in ST_RCV until CMD12 arrives;
                            // CMD24 / CMD23-counted / CMD12-stopped finish to ST_TRAN.
                            if (slot_pending == 2'b00) begin
                                if (!(multi_block && !has_block_count && !dat_stop_pending)) begin
                                    multi_block      <= 1'b0;
                                    has_block_count  <= 1'b0;
                                    block_count_rem  <= 32'd0;
                                    dat_stop_pending <= 1'b0;
                                end
                                tx_dat_val  <= 4'hF;
                                dat_done_hi <= 1'b1;
                            end
                        end else if (multi_block && !dat_stop_pending &&
                                     (!has_block_count || block_count_rem > 32'd1)) begin
                            if (cur_sector >= {8'd0, eff_sectors}) begin
                                if (slot_pending == 2'b00) begin
                                    if (has_block_count) begin
                                        // CMD23 requested blocks past media end
                                        err_out_of_range <= 1'b1;
                                        multi_block      <= 1'b0;
                                        has_block_count  <= 1'b0;
                                        block_count_rem  <= 32'd0;
                                    end
                                    // Open-ended CMD25: stay in ST_RCV until CMD12 arrives
                                    // without flagging OUT_OF_RANGE on the last valid sector.
                                    tx_dat_val  <= 4'hF;
                                    dat_done_hi <= 1'b1;
                                end
                            end else if (!slot_pending[dat_slot]) begin
                                if (has_block_count)
                                    block_count_rem <= block_count_rem - 32'd1;
                                tx_dat_val  <= 4'hF;
                                dat_done_hi <= 1'b1;
                            end
                        end else begin
                            // Final block (CMD24, CMD23 count reached, or CMD12):
                            // wait until ALL pending DMA writes have committed.
                            if (slot_pending == 2'b00) begin
                                multi_block      <= 1'b0;
                                has_block_count  <= 1'b0;
                                block_count_rem  <= 32'd0;
                                dat_stop_pending <= 1'b0;
                                tx_dat_val       <= 4'hF;
                                dat_done_hi      <= 1'b1;
                            end
                        end
                    end
                end

                // --- ERASE BUSY ---
                DAT_ERASE_BUSY: begin
                    if (erase_deferred) begin
                        // Wait for any stale pre-CMD0 erase to retire before issuing new one
                        tx_dat_oe  <= (ctx_state == CTX_IDLE && card_state != ST_DIS) ? 4'h1 : 4'h0;
                        tx_dat_val <= 4'hE;
                        if (!erase_pending) begin
                            erase_start_sector <= erase_start_reg[23:0];
                            erase_end_sector   <= erase_end_reg[23:0];
                            erase_req_tog      <= ~erase_req_tog;
                            erase_deferred     <= 1'b0;
                        end
                    end else if (dat_done_hi) begin
                        tx_dat_oe   <= 4'h0;
                        tx_dat_val  <= 4'hF;
                        dat_done_hi <= 1'b0;
                        card_state  <= (card_state == ST_DIS) ? ST_STBY : ST_TRAN;
                        dat_state   <= DAT_IDLE;
                    end else begin
                        // Only assert DAT0 busy after R1 response finishes
                        tx_dat_oe  <= (ctx_state == CTX_IDLE && card_state != ST_DIS) ? 4'h1 : 4'h0;
                        tx_dat_val <= 4'hE;
                        if (!erase_pending && ctx_state == CTX_IDLE) begin
                            tx_dat_val  <= 4'hF;
                            dat_done_hi <= 1'b1;
                        end
                    end
                end

                default: dat_state <= DAT_IDLE;
            endcase

            // =================================================================
            // 4. Command Dispatch (1 cycle after bit 47 verified)
            // =================================================================
            if (cmd_valid_pulse) begin
                // Clear APP_CMD by default (CMD55 sets it again)
                if (d_cmd != 6'd55 || run_as_acmd)
                    app_cmd <= 1'b0;

                // Spec §4.3.5.1: any non-erase command other than CMD13 cancels
                // a pending erase sequence and reports ERASE_RESET.
                if (erase_will_reset) begin
                    erase_start_valid <= 1'b0;
                    erase_end_valid   <= 1'b0;
                    err_erase_reset   <= 1'b1;
                end

                // Spec §4.15: CMD23 applies ONLY to the immediately following
                // CMD18 or CMD25; any other command clears cmd23_armed.
                if (run_as_acmd || (d_cmd != 6'd18 && d_cmd != 6'd25 && d_cmd != 6'd23))
                    cmd23_armed <= 1'b0;

                if (!run_as_acmd && d_cmd == 6'd0) begin
                    // CMD0: GO_IDLE_STATE (no response)
                    card_state        <= ST_IDLE;
                    app_cmd           <= 1'b0;
                    cmd8_seen         <= 1'b0;
                    card_ready        <= 1'b0;
                    bus_4bit          <= 1'b0;
                    hs_mode           <= 1'b0;
                    hs_pending_switch <= 1'b0;
                    acmd41_busy_cnt   <= 2'd0;
                    err_out_of_range  <= 1'b0;
                    err_illegal_cmd   <= 1'b0;
                    err_com_crc       <= 1'b0;
                    err_wp_violation  <= 1'b0;
                    err_erase_seq     <= 1'b0;
                    err_erase_reset   <= 1'b0;
                    multi_block       <= 1'b0;
                    cmd23_armed       <= 1'b0;
                    has_block_count   <= 1'b0;
                    block_count_rem   <= 32'd0;
                    erase_start_valid <= 1'b0;
                    erase_end_valid   <= 1'b0;
                    erase_deferred    <= 1'b0;
                    reg_blk_kind      <= RBLK_NONE;
                    dat_state         <= DAT_IDLE;
                    dat_stop_pending  <= 1'b0;
                    dat_done_hi       <= 1'b0;
                    wr_aborted        <= 1'b0;
                    ctx_state         <= CTX_IDLE;
                end else if (run_as_acmd) begin
                    // --- Application Commands (preceded by CMD55) ---
                    case (d_cmd)
                        6'd41: begin
                            // ACMD41: SD_SEND_OP_COND -> R3 (valid in IDLE)
                            if (card_state == ST_IDLE) begin
                                if (acmd41_compat) begin
                                    if (acmd41_busy_cnt >= 2'd1) begin
                                        card_ready <= 1'b1;
                                        card_state <= ST_READY;
                                    end else begin
                                        acmd41_busy_cnt <= acmd41_busy_cnt + 2'd1;
                                    end
                                end
                                ctx_is_r2     <= 1'b0;
                                ctx_is_r3     <= 1'b1;
                                ctx_r48_shift <= {2'b00, 6'b111111,
                                                  (acmd41_compat && acmd41_busy_cnt >= 2'd1) ?
                                                  32'hC0FF8000 : 32'h00FF8000};
                                ctx_cnt       <= NCR_CLOCKS;
                                ctx_state     <= CTX_NCR;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd6: begin
                            // ACMD6: SET_BUS_WIDTH (00=1-bit, 10=4-bit) -> R1
                            if (card_state == ST_TRAN) begin
                                bus_4bit         <= (d_arg[1:0] == 2'b10);
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd6, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd42: begin
                            // ACMD42: SET_CLR_CARD_DETECT -> R1
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd42, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd51: begin
                            // ACMD51: SEND_SCR -> R1 + 8-byte DAT block
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd51, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;

                                card_state       <= ST_DATA;
                                reg_blk_kind     <= RBLK_SCR;
                                dat_blk_len      <= 10'd8;
                                multi_block      <= 1'b0;
                                dat_state        <= DAT_RD_WAIT;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd13: begin
                            // ACMD13: SD_STATUS -> R1 + 64-byte DAT block
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd13, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;

                                card_state       <= ST_DATA;
                                reg_blk_kind     <= RBLK_SDSTAT;
                                dat_blk_len      <= 10'd64;
                                multi_block      <= 1'b0;
                                dat_state        <= DAT_RD_WAIT;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd22: begin
                            // ACMD22: SEND_NUM_WR_BLOCKS -> R1 + 4-byte DAT block
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd22, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;

                                card_state       <= ST_DATA;
                                reg_blk_kind     <= RBLK_NUMWR;
                                dat_blk_len      <= 10'd4;
                                multi_block      <= 1'b0;
                                dat_state        <= DAT_RD_WAIT;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd23: begin
                            // ACMD23: SET_WR_BLK_ERASE_COUNT -> R1 (no-op accept)
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd23, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        default: ;
                    endcase
                end else begin
                    // --- Standard SD Commands ---
                    case (d_cmd)
                        6'd8: begin
                            // CMD8: SEND_IF_COND -> R7 (only in IDLE, VHS=0001)
                            if (card_state == ST_IDLE && d_arg[11:8] == 4'b0001) begin
                                cmd8_seen     <= 1'b1;
                                ctx_is_r2     <= 1'b0;
                                ctx_is_r3     <= 1'b0;
                                ctx_r48_shift <= {2'b00, 6'd8, 20'd0, 4'b0001, d_arg[7:0]};
                                ctx_cnt       <= NCR_CLOCKS;
                                ctx_state     <= CTX_NCR;
                            end
                        end

                        6'd5: begin
                            // CMD5: IO_SEND_OP_COND -> SD memory card MUST NOT respond
                        end

                        6'd15: begin
                            // CMD15: GO_INACTIVE_STATE has no response.  A real
                            // card leaves the inactive state on a power cycle,
                            // which the emulated card cannot see, so the
                            // command is accepted and ignored.
                        end

                        6'd2: begin
                            if (card_state == ST_READY) begin
                                card_state   <= ST_IDENT;
                                ctx_is_r2    <= 1'b1;
                                ctx_is_r3    <= 1'b0;
                                ctx_r2_shift <= cid_120;
                                ctx_cnt      <= NCR_CLOCKS;
                                ctx_state    <= CTX_NCR;
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd3: begin
                            if (card_state == ST_IDENT || card_state == ST_STBY) begin
                                card_state       <= ST_STBY;
                                err_com_crc      <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd3, CARD_RCA, r6_status};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else if (card_state >= ST_TRAN) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd9: begin
                            if (card_state == ST_STBY && d_arg[31:16] == CARD_RCA) begin
                                ctx_is_r2    <= 1'b1;
                                ctx_is_r3    <= 1'b0;
                                ctx_r2_shift <= csd_120;
                                ctx_cnt      <= NCR_CLOCKS;
                                ctx_state    <= CTX_NCR;
                            end else if (card_state >= ST_TRAN) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd10: begin
                            if (card_state == ST_STBY && d_arg[31:16] == CARD_RCA) begin
                                ctx_is_r2    <= 1'b1;
                                ctx_is_r3    <= 1'b0;
                                ctx_r2_shift <= cid_120;
                                ctx_cnt      <= NCR_CLOCKS;
                                ctx_state    <= CTX_NCR;
                            end else if (card_state >= ST_TRAN) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd7: begin
                            if (d_arg[31:16] == CARD_RCA) begin
                                if (card_state == ST_STBY)
                                    card_state <= ST_TRAN;
                                else if (card_state == ST_DIS)
                                    card_state <= ST_PRG;
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd7, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else begin
                                // Deselect: no response per SD spec
                                if (card_state == ST_TRAN || card_state == ST_DATA ||
                                    card_state == ST_RCV) begin
                                    card_state        <= ST_STBY;
                                    dat_state         <= DAT_IDLE;
                                    reg_blk_kind      <= RBLK_NONE;
                                    multi_block       <= 1'b0;
                                    has_block_count   <= 1'b0;
                                    block_count_rem   <= 32'd0;
                                    dat_prefetched    <= 1'b0;
                                    hs_pending_switch <= 1'b0;
                                    wr_aborted        <= 1'b0;
                                    tx_dat_oe         <= 4'h0;
                                    tx_dat_val        <= 4'hF;
                                end else if (card_state == ST_PRG) begin
                                    card_state <= ST_DIS;
                                end
                            end
                        end

                        6'd13: begin
                            if (d_arg[31:16] == CARD_RCA && card_state >= ST_STBY) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd13, card_status};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end
                        end

                        6'd55: begin
                            if ((card_state == ST_IDLE && d_arg[31:16] == 16'd0) ||
                                (card_state >= ST_STBY && d_arg[31:16] == CARD_RCA)) begin
                                app_cmd          <= 1'b1;
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd55, r1_now | 32'h0000_0020};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end
                        end

                        6'd16: begin
                            if (card_state == ST_TRAN) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd16,
                                                     (d_arg == 32'd512) ? r1_now :
                                                                          (r1_now | 32'h2000_0000)};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd6: begin
                            // CMD6: SWITCH_FUNC -> R1 + 64-byte status block
                            if (card_state == ST_TRAN) begin
                                cmd6_invalid   <= c6_any_invalid;
                                cmd6_g1_result <= c6_g1;
                                cmd6_g2_result <= c6_g2;
                                cmd6_g3_result <= c6_g3;
                                cmd6_g4_result <= c6_g4;
                                cmd6_g5_result <= c6_g5;
                                cmd6_g6_result <= c6_g6;

                                // Only apply mode switch if bit 31 = 1 AND all groups valid
                                if (d_arg[31] && !c6_any_invalid &&
                                    (d_arg[3:0] == 4'h0 || (d_arg[3:0] == 4'h1 && cfg_hs_enable))) begin
                                    hs_pending_switch <= 1'b1;
                                    hs_next           <= (d_arg[3:0] == 4'h1);
                                end else begin
                                    hs_pending_switch <= 1'b0;
                                end

                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd6, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;

                                card_state       <= ST_DATA;
                                reg_blk_kind     <= RBLK_SWITCH;
                                dat_blk_len      <= 10'd64;
                                multi_block      <= 1'b0;
                                dat_state        <= DAT_RD_WAIT;
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd23: begin
                            // CMD23: SET_BLOCK_COUNT -> R1 (armed only for immediate CMD18/25)
                            if (card_state == ST_TRAN) begin
                                cmd23_armed      <= (d_arg != 32'd0);
                                cmd23_count      <= d_arg;
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd23, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd17, 6'd18: begin
                            // CMD17 (single) / CMD18 (multi) READ -> R1 + DAT block(s)
                            if (card_state == ST_TRAN) begin
                                cmd23_armed      <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                                if (d_arg >= {8'd0, eff_sectors}) begin
                                    err_out_of_range <= 1'b0;
                                    ctx_r48_shift    <= {2'b00, d_cmd, r1_now | 32'h8000_0000};
                                end else begin
                                    err_out_of_range <= 1'b0;
                                    ctx_r48_shift    <= {2'b00, d_cmd, r1_now};
                                    card_state       <= ST_DATA;
                                    reg_blk_kind     <= RBLK_NONE;
                                    dat_blk_len      <= 10'd512;
                                    cur_sector       <= d_arg;
                                    multi_block      <= (d_cmd == 6'd18);
                                    has_block_count  <= (d_cmd == 6'd18) && cmd23_armed;
                                    block_count_rem  <= cmd23_count;
                                    dat_prefetched   <= 1'b0;
                                    // Pick slot 0 if free, else slot 1; DAT_RD_REQ waits if busy
                                    dat_slot         <= !slot_pending[0] ? 1'b0 : 1'b1;
                                    dat_state        <= DAT_RD_REQ;
                                end
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd24, 6'd25: begin
                            // CMD24 (single) / CMD25 (multi) WRITE -> R1 + DAT RX
                            if (card_state == ST_TRAN) begin
                                cmd23_armed     <= 1'b0;
                                err_illegal_cmd <= 1'b0;
                                err_com_crc     <= 1'b0;
                                err_erase_seq   <= 1'b0;
                                err_erase_reset <= 1'b0;
                                ctx_is_r2       <= 1'b0;
                                ctx_is_r3       <= 1'b0;
                                ctx_cnt         <= NCR_CLOCKS;
                                ctx_state       <= CTX_NCR;
                                if (cfg_readonly) begin
                                    err_out_of_range <= 1'b0;
                                    err_wp_violation <= 1'b0;
                                    ctx_r48_shift    <= {2'b00, d_cmd, r1_now | 32'h0400_0000};
                                end else if (d_arg >= {8'd0, eff_sectors}) begin
                                    err_out_of_range <= 1'b0;
                                    err_wp_violation <= 1'b0;
                                    ctx_r48_shift    <= {2'b00, d_cmd, r1_now | 32'h8000_0000};
                                end else begin
                                    err_out_of_range <= 1'b0;
                                    err_wp_violation <= 1'b0;
                                    ctx_r48_shift    <= {2'b00, d_cmd, r1_now};
                                    card_state       <= ST_RCV;
                                    cur_sector       <= d_arg;
                                    multi_block      <= (d_cmd == 6'd25);
                                    has_block_count  <= (d_cmd == 6'd25) && cmd23_armed;
                                    block_count_rem  <= cmd23_count;
                                    blocks_written   <= 32'd0;
                                    dat_stop_pending <= 1'b0;
                                    wr_aborted       <= 1'b0;
                                    dat_slot         <= !slot_pending[0] ? 1'b0 : 1'b1;
                                    dat_state        <= DAT_WR_WAIT;
                                end
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd12: begin
                            // CMD12: STOP_TRANSMISSION -> R1b (valid in DATA/RCV/PRG)
                            if (card_state == ST_DATA || card_state == ST_RCV ||
                                card_state == ST_PRG) begin
                                err_out_of_range <= 1'b0;
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_r48_shift    <= {2'b00, 6'd12, r1_now};
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;

                                has_block_count  <= 1'b0;
                                block_count_rem  <= 32'd0;
                                if (card_state == ST_DATA) begin
                                    multi_block    <= 1'b0;
                                    dat_prefetched <= 1'b0;
                                    reg_blk_kind   <= RBLK_NONE;
                                    dat_state      <= DAT_IDLE;
                                    tx_dat_oe      <= 4'h0;
                                    tx_dat_val     <= 4'hF;
                                    card_state     <= ST_TRAN;
                                end else begin
                                    // Write stop: if a block is at DAT_WR_END/TOKEN,
                                    // let it finish committing! Only abort partial RX.
                                    dat_stop_pending <= 1'b1;
                                    if (dat_state == DAT_WR_WAIT ||
                                        dat_state == DAT_WR_DATA ||
                                        dat_state == DAT_WR_CRC) begin
                                        card_state  <= ST_PRG;
                                        dat_done_hi <= 1'b0;
                                        dat_state   <= DAT_WR_BUSY;
                                    end
                                end
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd32: begin
                            // CMD32: ERASE_WR_BLK_START -> R1
                            if (card_state == ST_TRAN) begin
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                err_out_of_range <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                                if (d_arg >= {8'd0, eff_sectors}) begin
                                    erase_start_valid <= 1'b0;
                                    erase_end_valid   <= 1'b0;
                                    ctx_r48_shift     <= {2'b00, 6'd32, card_status | 32'h8000_0000};
                                end else begin
                                    erase_start_reg   <= d_arg;
                                    erase_start_valid <= 1'b1;
                                    erase_end_valid   <= 1'b0;
                                    ctx_r48_shift     <= {2'b00, 6'd32, card_status};
                                end
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd33: begin
                            // CMD33: ERASE_WR_BLK_END -> R1
                            if (card_state == ST_TRAN) begin
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                err_out_of_range <= 1'b0;
                                ctx_is_r2        <= 1'b0;
                                ctx_is_r3        <= 1'b0;
                                ctx_cnt          <= NCR_CLOCKS;
                                ctx_state        <= CTX_NCR;
                                if (!erase_start_valid) begin
                                    erase_end_valid <= 1'b0;
                                    ctx_r48_shift   <= {2'b00, 6'd33, card_status | 32'h1000_0000};
                                end else if (d_arg >= {8'd0, eff_sectors}) begin
                                    erase_start_valid <= 1'b0;
                                    erase_end_valid   <= 1'b0;
                                    ctx_r48_shift     <= {2'b00, 6'd33, card_status | 32'h8000_0000};
                                end else begin
                                    erase_end_reg   <= d_arg;
                                    erase_end_valid <= 1'b1;
                                    ctx_r48_shift   <= {2'b00, 6'd33, card_status};
                                end
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        6'd38: begin
                            // CMD38: ERASE -> R1b
                            if (card_state == ST_TRAN) begin
                                err_illegal_cmd  <= 1'b0;
                                err_com_crc      <= 1'b0;
                                err_wp_violation <= 1'b0;
                                err_erase_seq    <= 1'b0;
                                err_erase_reset  <= 1'b0;
                                err_out_of_range <= 1'b0;
                                if (cfg_readonly) begin
                                    ctx_r48_shift <= {2'b00, 6'd38, card_status | 32'h0400_0000};
                                end else if (!erase_start_valid || !erase_end_valid ||
                                             erase_end_reg < erase_start_reg ||
                                             erase_end_reg >= {8'd0, eff_sectors}) begin
                                    ctx_r48_shift <= {2'b00, 6'd38, card_status | 32'h1000_0000};
                                end else begin
                                    card_state  <= ST_PRG;
                                    dat_done_hi <= 1'b0;
                                    dat_state   <= DAT_ERASE_BUSY;
                                    if (!erase_pending) begin
                                        erase_start_sector <= erase_start_reg[23:0];
                                        erase_end_sector   <= erase_end_reg[23:0];
                                        erase_req_tog      <= ~erase_req_tog;
                                        erase_deferred     <= 1'b0;
                                    end else begin
                                        erase_deferred     <= 1'b1;
                                    end
                                    ctx_r48_shift <= {2'b00, 6'd38, card_status};
                                end
                                erase_start_valid <= 1'b0;
                                erase_end_valid   <= 1'b0;
                                ctx_is_r2         <= 1'b0;
                                ctx_is_r3         <= 1'b0;
                                ctx_cnt           <= NCR_CLOCKS;
                                ctx_state         <= CTX_NCR;
                            end else if (card_state >= ST_STBY) begin
                                err_illegal_cmd <= 1'b1;
                            end
                        end

                        default: begin
                            // Spec: illegal commands receive NO response; latch
                            // ILLEGAL_COMMAND for reporting on the next valid R1.
                            if (card_state >= ST_STBY)
                                err_illegal_cmd <= 1'b1;
                        end
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // 5. System-Clock DRAM DMA Engine (clk domain)
    // =========================================================================
    reg [1:0] slot0_req_s, slot1_req_s, erase_req_s;
    always @(posedge clk) begin
        if (reset || sd_phy_reset_r) begin
            slot0_req_s <= 2'b00;
            slot1_req_s <= 2'b00;
            erase_req_s <= 2'b00;
        end else begin
            slot0_req_s <= {slot0_req_s[0], slot_req_tog[0]};
            slot1_req_s <= {slot1_req_s[0], slot_req_tog[1]};
            erase_req_s <= {erase_req_s[0], erase_req_tog};
        end
    end

    wire dma_slot0_req = slot0_req_s[1] ^ slot_ack_tog[0];
    wire dma_slot1_req = slot1_req_s[1] ^ slot_ack_tog[1];
    wire dma_erase_req = erase_req_s[1] ^ erase_ack_tog;

    assign dma_work_pending = dma_slot0_req || dma_slot1_req || dma_erase_req;

    localparam [3:0]
        DMA_IDLE         = 4'd0,
        DMA_RD_ISSUE     = 4'd1,
        DMA_RD_WAIT      = 4'd2,
        DMA_RD_STORE     = 4'd3,
        DMA_WR_PREFETCH  = 4'd4,
        DMA_WR_PACK      = 4'd5,
        DMA_WR_ISSUE     = 4'd6,
        DMA_WR_WAIT      = 4'd7,
        DMA_ERASE_ISSUE  = 4'd8,
        DMA_ERASE_WAIT   = 4'd9;

    reg [3:0]  dma_state;
    reg        dma_slot;
    reg [23:0] dma_sector;
    reg [23:0] dma_erase_end;
    reg [5:0]  dma_burst_idx;  // 0..63 (64 x 8B = 512B)
    reg [2:0]  dma_byte_sub;   // 0..7 within 64-bit burst
    reg [63:0] dma_burst_buf;

    assign dma_in_progress = (dma_state != DMA_IDLE);

    // 512-byte sector -> 64 x 8-byte burst address (up to 128 MiB = 262,144 sectors)
    wire [25:0] dma_cur_access_addr = {dma_sector[17:0], dma_burst_idx, 2'b00};

    always @(posedge clk) begin
        if (reset) begin
            dma_state       <= DMA_IDLE;
            dma_slot        <= 1'b0;
            dma_sector      <= 24'd0;
            dma_erase_end   <= 24'd0;
            dma_burst_idx   <= 6'd0;
            dma_byte_sub    <= 3'd0;
            dma_burst_buf   <= 64'd0;
            ram_access_cmd  <= 2'b00;
            ram_access_addr <= 26'd0;
            ram_write_data  <= 64'd0;
            dma_mem_we      <= 1'b0;
            dma_mem_addr    <= 10'd0;
            dma_mem_wdata   <= 8'd0;
            slot_ack_tog    <= 2'b00;
            erase_ack_tog   <= 1'b0;
        end else begin
            dma_mem_we <= 1'b0;
            if (ram_access_accept)
                ram_access_cmd <= 2'b00;

            case (dma_state)
                DMA_IDLE: begin
                    if (sd_phy_reset_r) begin
                        slot_ack_tog  <= 2'b00;
                        erase_ack_tog <= 1'b0;
                    end else if (dma_slot0_req) begin
                        dma_slot      <= 1'b0;
                        dma_sector    <= slot_sector_0;
                        dma_burst_idx <= 6'd0;
                        dma_byte_sub  <= 3'd0;
                        if (slot_op[0] == OP_READ) begin
                            // If stopping, drop unstarted reads immediately (never drop writes!)
                            if (!sd_enable_r) begin
                                slot_ack_tog[0] <= ~slot_ack_tog[0];
                            end else begin
                                dma_state <= DMA_RD_ISSUE;
                            end
                        end else begin
                            dma_mem_addr <= {1'b0, 9'd0};
                            dma_state    <= DMA_WR_PREFETCH;
                        end
                    end else if (dma_slot1_req) begin
                        dma_slot      <= 1'b1;
                        dma_sector    <= slot_sector_1;
                        dma_burst_idx <= 6'd0;
                        dma_byte_sub  <= 3'd0;
                        if (slot_op[1] == OP_READ) begin
                            if (!sd_enable_r) begin
                                slot_ack_tog[1] <= ~slot_ack_tog[1];
                            end else begin
                                dma_state <= DMA_RD_ISSUE;
                            end
                        end else begin
                            dma_mem_addr <= {1'b1, 9'd0};
                            dma_state    <= DMA_WR_PREFETCH;
                        end
                    end else if (dma_erase_req) begin
                        dma_sector     <= erase_start_sector;
                        dma_erase_end  <= erase_end_sector;
                        dma_burst_idx  <= 6'd0;
                        ram_write_data <= 64'd0;
                        dma_state      <= DMA_ERASE_ISSUE;
                    end
                end

                // --- DRAM READ -> rd_buf_mem ---
                DMA_RD_ISSUE: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy && !ram_read_busy) begin
                        ram_access_cmd  <= 2'b01; // READ
                        ram_access_addr <= dma_cur_access_addr;
                        dma_state       <= DMA_RD_WAIT;
                    end
                end

                DMA_RD_WAIT: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy && !ram_read_busy) begin
                        dma_burst_buf <= ram_read_buffer;
                        dma_byte_sub  <= 3'd0;
                        dma_state     <= DMA_RD_STORE;
                    end
                end

                DMA_RD_STORE: begin
                    dma_mem_we    <= 1'b1;
                    dma_mem_addr  <= {dma_slot, dma_burst_idx, dma_byte_sub};
                    dma_mem_wdata <= dma_burst_buf[7:0];
                    dma_burst_buf <= {8'd0, dma_burst_buf[63:8]};
                    if (dma_byte_sub == 3'd7) begin
                        if (dma_burst_idx == 6'd63) begin
                            slot_ack_tog[dma_slot] <= ~slot_ack_tog[dma_slot];
                            dma_state              <= DMA_IDLE;
                        end else begin
                            dma_burst_idx <= dma_burst_idx + 6'd1;
                            dma_state     <= DMA_RD_ISSUE;
                        end
                    end else begin
                        dma_byte_sub <= dma_byte_sub + 3'd1;
                    end
                end

                // --- wr_buf_mem -> DRAM WRITE ---
                DMA_WR_PREFETCH: begin
                    dma_mem_addr <= {dma_slot, dma_burst_idx, 3'd1};
                    dma_byte_sub <= 3'd0;
                    dma_state    <= DMA_WR_PACK;
                end

                DMA_WR_PACK: begin
                    dma_burst_buf <= {dma_mem_rdata, dma_burst_buf[63:8]};
                    if (dma_byte_sub == 3'd7) begin
                        ram_write_data <= {dma_mem_rdata, dma_burst_buf[63:8]};
                        dma_state      <= DMA_WR_ISSUE;
                    end else begin
                        dma_byte_sub <= dma_byte_sub + 3'd1;
                        dma_mem_addr <= {dma_slot, dma_burst_idx, dma_byte_sub + 3'd2};
                    end
                end

                DMA_WR_ISSUE: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy && !ram_read_busy) begin
                        ram_access_cmd  <= 2'b10; // WRITE
                        ram_access_addr <= dma_cur_access_addr;
                        dma_state       <= DMA_WR_WAIT;
                    end
                end

                DMA_WR_WAIT: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy) begin
                        if (dma_burst_idx == 6'd63) begin
                            slot_ack_tog[dma_slot] <= ~slot_ack_tog[dma_slot];
                            dma_state              <= DMA_IDLE;
                        end else begin
                            dma_burst_idx <= dma_burst_idx + 6'd1;
                            dma_mem_addr  <= {dma_slot, dma_burst_idx + 6'd1, 3'd0};
                            dma_state     <= DMA_WR_PREFETCH;
                        end
                    end
                end

                // --- SECTOR ERASE (WRITE ZEROS) ---
                DMA_ERASE_ISSUE: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy && !ram_read_busy) begin
                        ram_access_cmd  <= 2'b10; // WRITE 0
                        ram_access_addr <= dma_cur_access_addr;
                        ram_write_data  <= 64'd0;
                        dma_state       <= DMA_ERASE_WAIT;
                    end
                end

                DMA_ERASE_WAIT: begin
                    if (ram_access_cmd == 2'b00 && !ram_cmd_busy) begin
                        if (dma_burst_idx == 6'd63) begin
                            if (dma_sector == dma_erase_end) begin
                                erase_ack_tog <= ~erase_ack_tog;
                                dma_state     <= DMA_IDLE;
                            end else begin
                                dma_sector    <= dma_sector + 24'd1;
                                dma_burst_idx <= 6'd0;
                                dma_state     <= DMA_ERASE_ISSUE;
                            end
                        end else begin
                            dma_burst_idx <= dma_burst_idx + 6'd1;
                            dma_state     <= DMA_ERASE_ISSUE;
                        end
                    end
                end

                default: dma_state <= DMA_IDLE;
            endcase
        end
    end
endmodule
