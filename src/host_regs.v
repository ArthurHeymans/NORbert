// Host registers (host_protocol.vh): run control, target configuration, and
// status. Traps and the log keep their own state; their accesses are decoded
// here.
//
// The cfg_* outputs cross into the SPI and SD clock domains as static values:
// writes are refused unless emulation is stopped and drained.
`default_nettype none

module host_regs #(
    parameter integer DRAM_MIB     = 64,
    parameter integer SD_SUPPORTED = 0
) (
    input  wire        clk, reset,

    // One access per clock; read data follows a clock later.
    input  wire        select, write,
    input  wire [7:0]  addr,
    input  wire [63:0] wdata,
    output reg         refused,         // Valid with select
    output reg  [63:0] rdata,

    output reg         run,
    input  wire        running,         // `run` has taken effect
    input  wire        drained,         // Nothing accepted from the target is left
    input  wire        dram_idle,       // Nor posted to DRAM
    output reg         hold, log_enable, mode_sd,

    output reg  [23:0] cfg_jedec_id,
    output reg         cfg_4byte,
    output reg  [23:0] cfg_chip_erase_bursts,
    output wire [331:0] cfg_profile,
    output reg         cfg_profile_valid,
    output reg  [31:0] cfg_profile_epoch,
    output wire        cfg_erase_wren,
    output wire [4:0]  cfg_erase_waddr,
    output wire [51:0] cfg_erase_wdata,
    output reg  [23:0] cfg_sd_sectors,
    output reg         cfg_sd_readonly, cfg_sd_hs_enable, cfg_sd_fall_launch,

    input  wire        spi_clk,
    input  wire [6:0]  sfdp_raddr,
    output wire [7:0]  sfdp_rdata,

    // SPI clock domain; high until the next transaction.
    input  wire        prefetch_underrun, prefetch_thin,

    // TF card firmware: a request until it is taken, and what REG_CARD reads
    output reg         card_request, card_save,
    output reg  [23:0] card_sectors,
    input  wire        card_taken,
    input  wire [31:0] card_status,
    output reg         run_written,     // REG_RUN was, since run_seen
    input  wire        run_seen,

    output wire        trap_write, trap_ctl_write,
    input  wire [35:0] log_record,
    output wire        log_pop
);
    `include "host_protocol.vh"

    wire stopped = !run && drained;
    wire put     = select && write && !refused;
    wire get     = select && !write;

    // Everything the SPI and SD sides hold on to. The second half of the
    // map (addr[7]) is the log, which ignores writes.
    wire target_config = addr == REG_MODE || addr == REG_SD_CONFIG ||
                         (addr >= REG_NOR_CHIP && addr <= REG_NOR_COMMIT) ||
                         addr[7:5] == REG_ERASE[7:5] || addr[7:4] == REG_SFDP[7:4];
    wire nor_config    = target_config && addr != REG_MODE && addr != REG_SD_CONFIG;
    reg  configured;
    wire card_busy = card_request || card_status[7:0] == CARD_NONE || card_status[7:0] == CARD_BUSY;
    // The request must be stable the clock before select.
    always @(posedge clk) refused <= write && (
        target_config ? !stopped || (addr == REG_MODE && wdata[0] && SD_SUPPORTED == 0) :
        addr == REG_CARD ? card_busy :
        addr == REG_RUN && wdata[0] && !run && (!drained || (!mode_sd && !configured)));

    // -----------------------------------------------------------------
    // NOR profile: only the fields spi_trx reads, at their offsets in the
    // 128-byte profile that tool/src/profile.rs builds.
    // -----------------------------------------------------------------
    reg [255:0] cfg_hints;
    reg [63:0]  cfg_erase_ops;
    reg [11:0]  cfg_erase_counts;
    assign cfg_profile     = {cfg_erase_counts, cfg_erase_ops, cfg_hints};
    assign cfg_erase_wren  = put && addr[7:5] == REG_ERASE[7:5];
    assign cfg_erase_waddr = addr[4:0];
    assign cfg_erase_wdata = wdata[51:0];

    // SFDP table, read in the SPI clock domain. It reads as erased until the
    // first configuration after reset.
    reg [63:0] sfdp_mem [0:15];
    reg [63:0] sfdp_word;
    reg [2:0]  sfdp_byte;
    reg        cfg_sfdp_valid;
    always @(posedge clk)
        if (put && addr[7:4] == REG_SFDP[7:4]) sfdp_mem[addr[3:0]] <= wdata;
    always @(posedge spi_clk) begin
        sfdp_word <= sfdp_mem[sfdp_raddr[6:3]];
        sfdp_byte <= sfdp_raddr[2:0];
    end
    assign sfdp_rdata = cfg_sfdp_valid ? sfdp_word[sfdp_byte*8 +: 8] : 8'hff;

    // -----------------------------------------------------------------
    // Prefetch faults: latch rising edges, so a flag that stays high until
    // the next transaction is reported once. The history runs through reset;
    // an old level is not a new fault.
    // -----------------------------------------------------------------
    reg [1:0] faults, fault_sync1 = 0, fault_sync2 = 0, fault_prev = 0;
    wire [1:0] faults_now = faults | (fault_sync2 & ~fault_prev);
    always @(posedge clk) begin
        fault_sync1[FAULT_UNDERRUN] <= prefetch_underrun;
        fault_sync1[FAULT_THIN]     <= prefetch_thin;
        fault_sync2 <= fault_sync1;
        fault_prev  <= fault_sync2;
    end

    assign trap_write     = put && addr[7:3] == REG_TRAPS[7:3];
    assign trap_ctl_write = put && addr == REG_TRAP_CTL;
    assign log_pop        = get && addr[7];

    reg [3:0] status;
    always @* begin
        status = 0;
        status[STATUS_RUNNING]    = running;
        status[STATUS_BUSY]       = !stopped || !dram_idle;
        status[STATUS_CONFIGURED] = configured;
        status[STATUS_MODE_SD]    = mode_sd;
    end

    always @(posedge clk) begin
        faults <= get && addr == REG_FAULTS ? 2'b0 : faults_now;

        rdata <= addr[7] ? {28'b0, log_record} : 64'b0;
        case (addr)
            REG_ID:     rdata <= {ID_MAGIC, DRAM_MIB[15:0], 7'b0, SD_SUPPORTED != 0, VERSION};
            REG_STATUS: rdata <= {60'b0, status};
            REG_FAULTS: rdata <= {62'b0, faults_now};
            REG_CARD:   rdata <= {32'b0, card_request ? CARD_BUSY : card_status};
            default: ;
        endcase

        if (card_taken) card_request <= 0;
        if (run_seen)   run_written  <= 0;
        if (put) begin
            if (nor_config) configured <= 0;
            case (addr)
                REG_RUN: begin
                    run         <= wdata[0];
                    run_written <= 1;
                end
                REG_CARD: begin
                    card_request <= 1;
                    card_save    <= wdata[0];
                    card_sectors <= wdata[31:8];
                end
                REG_HOLD:       hold       <= wdata[0];
                REG_LOG_ENABLE: log_enable <= wdata[0];
                REG_MODE:       mode_sd    <= wdata[0];
                REG_SD_CONFIG: {cfg_sd_fall_launch, cfg_sd_hs_enable, cfg_sd_readonly,
                                cfg_sd_sectors} <= wdata[26:0];
                REG_NOR_CHIP: begin
                    {cfg_4byte, cfg_jedec_id} <= wdata[24:0];
                    cfg_chip_erase_bursts     <= wdata[55:32];
                end
                REG_NOR_HINTS:        cfg_hints[63:0]    <= wdata;
                REG_NOR_HINTS + 8'd1: cfg_hints[127:64]  <= wdata;
                REG_NOR_HINTS + 8'd2: cfg_hints[191:128] <= wdata;
                REG_NOR_HINTS + 8'd3: cfg_hints[255:192] <= wdata;
                REG_NOR_OPS:          cfg_erase_ops      <= wdata;
                REG_NOR_COMMIT: begin
                    cfg_erase_counts  <= wdata[11:0];
                    cfg_profile_valid <= wdata[12];
                    cfg_profile_epoch <= cfg_profile_epoch + 1'b1;
                    cfg_sfdp_valid    <= 1;
                    configured        <= 1;
                end
                default: ;
            endcase
        end

        if (reset) begin
            run                   <= 0;
            run_written           <= 0;
            card_request          <= 0;
            hold                  <= 0;
            log_enable            <= 0;
            mode_sd               <= 0;
            faults                <= 0;
            // W25Q64FV without a profile until the host configures a chip.
            configured            <= 1;
            cfg_jedec_id          <= 24'h1740EF;
            cfg_4byte             <= 0;
            cfg_chip_erase_bursts <= 24'h0FFFFF;
            cfg_hints             <= 0;
            cfg_erase_ops         <= 0;
            cfg_erase_counts      <= 0;
            cfg_profile_valid     <= 0;
            cfg_profile_epoch     <= 0;
            cfg_sfdp_valid        <= 0;
            {cfg_sd_fall_launch, cfg_sd_hs_enable, cfg_sd_readonly, cfg_sd_sectors} <= 0;
        end
    end
endmodule
