/*
 * 10/100 RMII Ethernet MAC + Clause-22 MDIO Controller
 *
 * Designed for Sipeed Tang Primer 20K Dock (Realtek RTL8201F RMII PHY).
 *
 * Architecture:
 *   - RMII TX and RX engines run in the 50 MHz eth_ref_clk domain (from PHY).
 *   - Hardware IEEE 802.3 CRC-32 (reflected poly 0xEDB88320):
 *       * TX: 7B preamble + 1B SFD + frame (auto-padded to 60B) + 4B FCS + 96b IFG
 *       * RX: preamble/SFD sync + RMII CRS_DV stretch handling + CRC-32 check
 *   - Packet Buffers (inferred as dual-port BSRAMs):
 *       * TX buffers: 2 x 2048-byte ping-pong banks (4 x 1024x8 BSRAMs)
 *       * RX buffers: 4 x 2048-byte ring banks (4 x 2048x8 BSRAMs) so
 *         pipelined host windows (up to 4 in-flight frames) run drop-free.
 *   - Clause-22 MDIO controller running in clk domain (MDC = clk / 64 ~ 1.55 MHz).
 */
`default_nettype none

module rmii_nic (
    input  wire        clk,          // System / CPU clock (~99.56 MHz)
    input  wire        reset,

    // RMII PHY interface (50 MHz eth_ref_clk from RTL8201F)
    input  wire        eth_ref_clk,
    input  wire        eth_crs_dv,
    input  wire [1:0]  eth_rxd,
    input  wire        eth_rx_er,
    output reg         eth_tx_en,
    output reg  [1:0]  eth_txd,

    // MDIO PHY management interface
    output reg         eth_mdc,
    inout  wire        eth_mdio,

    // CPU control / status register interface (word-addressed, offset 0x00..0x3F)
    input  wire        reg_valid,
    input  wire [3:0]  reg_wstrb,
    input  wire [5:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output reg  [31:0] reg_rdata,

    // CPU TX packet buffer interface (2048 bytes, word-addressed 0..511)
    input  wire        txbuf_we,
    input  wire [3:0]  txbuf_wstrb,
    input  wire [8:0]  txbuf_addr,
    input  wire [31:0] txbuf_wdata,

    // Hardware streamer TX write port (muxed onto TX BSRAM CPU side)
    input  wire        tx_dma_we,
    input  wire [3:0]  tx_dma_wstrb,
    input  wire [8:0]  tx_dma_addr,
    input  wire [31:0] tx_dma_wdata,

    // CPU / streamer RX packet buffer interface (2048 bytes, word-addressed 0..511, 1-cycle read)
    input  wire        rx_dma_active,
    input  wire [8:0]  rx_dma_addr,
    input  wire [8:0]  rxbuf_addr,
    output wire [31:0] rxbuf_rdata
);
    // -------------------------------------------------------------------------
    // Reset synchronizer into eth_ref_clk domain
    // -------------------------------------------------------------------------
    reg [1:0] rmii_rst_sync = 2'b11;
    always @(posedge eth_ref_clk or posedge reset) begin
        if (reset)
            rmii_rst_sync <= 2'b11;
        else
            rmii_rst_sync <= {rmii_rst_sync[0], 1'b0};
    end
    wire rmii_rst = rmii_rst_sync[1];

    // -------------------------------------------------------------------------
    // Helper: 2-bit reflected IEEE 802.3 CRC-32 step (poly 0xEDB88320)
    // -------------------------------------------------------------------------
    function [31:0] crc32_step2;
        input [31:0] c;
        input [1:0]  d;
        reg [31:0] c1;
        begin
            c1 = (c[0] ^ d[0]) ? ((c >> 1) ^ 32'hEDB8_8320) : (c >> 1);
            crc32_step2 = (c1[0] ^ d[1]) ? ((c1 >> 1) ^ 32'hEDB8_8320) : (c1 >> 1);
        end
    endfunction

    // -------------------------------------------------------------------------
    // Dual-port TX Packet Buffer (2 ping-pong banks x 2048 bytes = 4096 bytes)
    // Organized as 4 byte-lane RAMs of 1024 x 8 (bit [9] = bank select; 4 BSRAMs)
    // Port A (clk): CPU / streamer writes 32-bit words with byte strobes
    // Port B (eth_ref_clk): RMII TX reads 32-bit words from active TX bank
    // -------------------------------------------------------------------------
    reg [7:0] tx_mem0 [0:1023];
    reg [7:0] tx_mem1 [0:1023];
    reg [7:0] tx_mem2 [0:1023];
    reg [7:0] tx_mem3 [0:1023];

    reg         tx_cpu_bank;
    wire        tx_wr_en    = tx_dma_we ? 1'b1         : txbuf_we;
    wire [3:0]  tx_wr_strb  = tx_dma_we ? tx_dma_wstrb : txbuf_wstrb;
    wire [9:0]  tx_wr_addr  = {tx_cpu_bank, tx_dma_we ? tx_dma_addr : txbuf_addr};
    wire [31:0] tx_wr_wdata = tx_dma_we ? tx_dma_wdata : txbuf_wdata;

    always @(posedge clk) begin
        if (tx_wr_en) begin
            if (tx_wr_strb[0]) tx_mem0[tx_wr_addr] <= tx_wr_wdata[7:0];
            if (tx_wr_strb[1]) tx_mem1[tx_wr_addr] <= tx_wr_wdata[15:8];
            if (tx_wr_strb[2]) tx_mem2[tx_wr_addr] <= tx_wr_wdata[23:16];
            if (tx_wr_strb[3]) tx_mem3[tx_wr_addr] <= tx_wr_wdata[31:24];
        end
    end

    reg        tx_rmii_bank;
    reg [8:0]  tx_rd_word_addr;
    wire [9:0] tx_rd_bank_addr = {tx_rmii_bank, tx_rd_word_addr};
    reg [7:0]  tx_rd_b0, tx_rd_b1, tx_rd_b2, tx_rd_b3;
    always @(posedge eth_ref_clk) begin
        tx_rd_b0 <= tx_mem0[tx_rd_bank_addr];
        tx_rd_b1 <= tx_mem1[tx_rd_bank_addr];
        tx_rd_b2 <= tx_mem2[tx_rd_bank_addr];
        tx_rd_b3 <= tx_mem3[tx_rd_bank_addr];
    end

    // -------------------------------------------------------------------------
    // Dual-port RX Packet Buffer (4-bank ring x 2048 bytes = 8192 bytes)
    // Organized as 4 byte-lane RAMs of 2048 x 8 (bits [10:9] = bank; 4 BSRAMs)
    // Port A (eth_ref_clk): RMII RX writes bytes
    // Port B (clk): CPU / streamer reads 32-bit words from active consumer bank
    // -------------------------------------------------------------------------
    reg [7:0] rx_mem0 [0:2047];
    reg [7:0] rx_mem1 [0:2047];
    reg [7:0] rx_mem2 [0:2047];
    reg [7:0] rx_mem3 [0:2047];

    reg        rx_wr_en;
    reg [12:0] rx_wr_byte_addr; // {bank[1:0], byte_offset[10:0]}
    reg [7:0]  rx_wr_byte_data;

    always @(posedge eth_ref_clk) begin
        if (rx_wr_en) begin
            case (rx_wr_byte_addr[1:0])
                2'd0: rx_mem0[rx_wr_byte_addr[12:2]] <= rx_wr_byte_data;
                2'd1: rx_mem1[rx_wr_byte_addr[12:2]] <= rx_wr_byte_data;
                2'd2: rx_mem2[rx_wr_byte_addr[12:2]] <= rx_wr_byte_data;
                2'd3: rx_mem3[rx_wr_byte_addr[12:2]] <= rx_wr_byte_data;
            endcase
        end
    end

    reg [1:0]   rx_cpu_bank; // Which bank (0..3) CPU / streamer is currently reading
    reg [7:0]   rx_cpu_b0, rx_cpu_b1, rx_cpu_b2, rx_cpu_b3;
    wire [8:0]  rx_mux_addr      = rx_dma_active ? rx_dma_addr : rxbuf_addr;
    wire [10:0] rx_cpu_word_addr = {rx_cpu_bank, rx_mux_addr};

    always @(posedge clk) begin
        rx_cpu_b0 <= rx_mem0[rx_cpu_word_addr];
        rx_cpu_b1 <= rx_mem1[rx_cpu_word_addr];
        rx_cpu_b2 <= rx_mem2[rx_cpu_word_addr];
        rx_cpu_b3 <= rx_mem3[rx_cpu_word_addr];
    end
    assign rxbuf_rdata = {rx_cpu_b3, rx_cpu_b2, rx_cpu_b1, rx_cpu_b0};

    // -------------------------------------------------------------------------
    // TX Ping-Pong CDC Handshake (2 banks: clk -> eth_ref_clk -> clk)
    // -------------------------------------------------------------------------
    reg [1:0]  tx_prod_toggle_sys;
    reg [10:0] tx_bank_len_sys [0:1];
    reg [1:0]  tx_cons_toggle_rmii;
    reg [1:0]  tx_prod_sync0_rmii, tx_prod_sync1_rmii, tx_prod_sync2_rmii;
    reg [1:0]  tx_cons_sync0_sys,  tx_cons_sync1_sys,  tx_cons_sync2_sys;

    always @(posedge eth_ref_clk) begin
        if (rmii_rst) begin
            tx_prod_sync0_rmii <= 2'b00;
            tx_prod_sync1_rmii <= 2'b00;
            tx_prod_sync2_rmii <= 2'b00;
        end else begin
            tx_prod_sync0_rmii <= tx_prod_toggle_sys;
            tx_prod_sync1_rmii <= tx_prod_sync0_rmii;
            tx_prod_sync2_rmii <= tx_prod_sync1_rmii;
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            tx_cons_sync0_sys <= 2'b00;
            tx_cons_sync1_sys <= 2'b00;
            tx_cons_sync2_sys <= 2'b00;
        end else begin
            tx_cons_sync0_sys <= tx_cons_toggle_rmii;
            tx_cons_sync1_sys <= tx_cons_sync0_sys;
            tx_cons_sync2_sys <= tx_cons_sync1_sys;
        end
    end

    wire [1:0] tx_bank_full_sys  = tx_prod_toggle_sys ^ tx_cons_sync2_sys;
    wire [1:0] tx_bank_full_rmii = tx_prod_sync2_rmii ^ tx_cons_toggle_rmii;
    wire       tx_busy_sys       = tx_bank_full_sys[tx_cpu_bank];
    wire       tx_prev_busy_sys  = tx_bank_full_sys[~tx_cpu_bank];
    wire       tx_start_cur_rmii = tx_bank_full_rmii[tx_rmii_bank];
    wire       tx_start_alt_rmii = tx_bank_full_rmii[~tx_rmii_bank];

    // -------------------------------------------------------------------------
    // RMII TX Engine (50 MHz eth_ref_clk domain)
    // -------------------------------------------------------------------------
    localparam [2:0] TX_IDLE     = 3'd0;
    localparam [2:0] TX_PREAMBLE = 3'd1;
    localparam [2:0] TX_DATA     = 3'd2;
    localparam [2:0] TX_PAD      = 3'd3;
    localparam [2:0] TX_FCS      = 3'd4;
    localparam [2:0] TX_IFG      = 3'd5;

    reg [2:0]  tx_state;
    reg [10:0] tx_len_latched;
    reg [10:0] tx_byte_idx;
    reg [5:0]  tx_cnt;
    reg [1:0]  tx_dibit_idx;
    reg [7:0]  tx_cur_byte;
    reg [31:0] tx_crc;
    reg [31:0] tx_fcs_shift;

    wire [1:0] tx_data_dibit = tx_cur_byte[1:0];

    always @(posedge eth_ref_clk) begin
        if (rmii_rst) begin
            tx_state            <= TX_IDLE;
            eth_tx_en           <= 1'b0;
            eth_txd             <= 2'b00;
            tx_rmii_bank        <= 1'b0;
            tx_cons_toggle_rmii <= 2'b00;
            tx_rd_word_addr     <= 9'd0;
            tx_len_latched      <= 11'd0;
            tx_byte_idx         <= 11'd0;
            tx_cnt              <= 6'd0;
            tx_dibit_idx        <= 2'd0;
            tx_cur_byte         <= 8'd0;
            tx_crc              <= 32'hFFFF_FFFF;
            tx_fcs_shift        <= 32'd0;
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    eth_tx_en <= 1'b0;
                    eth_txd   <= 2'b00;
                    if (tx_start_cur_rmii) begin
                        tx_len_latched  <= (tx_bank_len_sys[tx_rmii_bank] > 11'd1518) ? 11'd1518 : tx_bank_len_sys[tx_rmii_bank];
                        tx_rd_word_addr <= 9'd0;
                        tx_byte_idx     <= 11'd0;
                        tx_cnt          <= 6'd0;
                        tx_crc          <= 32'hFFFF_FFFF;
                        tx_state        <= TX_PREAMBLE;
                    end else if (tx_start_alt_rmii) begin
                        // Replay or out-of-turn kick on the alternate bank: switch bank and start next cycle
                        tx_rmii_bank    <= ~tx_rmii_bank;
                        tx_rd_word_addr <= 9'd0;
                    end
                end

                TX_PREAMBLE: begin
                    // 31 dibits of 2'b01 (7 bytes 0x55 + 3 dibits of 0xD5) + 1 dibit of 2'b11
                    eth_tx_en <= 1'b1;
                    eth_txd   <= (tx_cnt == 6'd31) ? 2'b11 : 2'b01;
                    if (tx_cnt == 6'd31) begin
                        tx_cur_byte     <= tx_rd_b0;
                        tx_dibit_idx    <= 2'd0;
                        tx_byte_idx     <= 11'd0;
                        tx_state        <= (tx_len_latched == 11'd0) ? TX_IFG : TX_DATA;
                    end else begin
                        tx_cnt <= tx_cnt + 6'd1;
                    end
                end

                TX_DATA: begin
                    eth_tx_en <= 1'b1;
                    eth_txd   <= tx_data_dibit;
                    tx_crc    <= crc32_step2(tx_crc, tx_data_dibit);

                    if (tx_dibit_idx == 2'd3) begin
                        tx_dibit_idx <= 2'd0;
                        if (tx_byte_idx + 11'd1 >= tx_len_latched) begin
                            if (tx_len_latched < 11'd60) begin
                                tx_byte_idx <= tx_byte_idx + 11'd1;
                                tx_state    <= TX_PAD;
                            end else begin
                                tx_fcs_shift <= ~crc32_step2(tx_crc, tx_data_dibit);
                                tx_cnt       <= 6'd0;
                                tx_state     <= TX_FCS;
                            end
                        end else begin
                            tx_byte_idx <= tx_byte_idx + 11'd1;
                            // Load next byte from BSRAM output
                            case (tx_byte_idx[1:0])
                                2'd0: tx_cur_byte <= tx_rd_b1;
                                2'd1: tx_cur_byte <= tx_rd_b2;
                                2'd2: begin
                                    tx_cur_byte <= tx_rd_b3;
                                    tx_rd_word_addr <= tx_byte_idx[10:2] + 9'd1;
                                end
                                2'd3: tx_cur_byte <= tx_rd_b0;
                            endcase
                        end
                    end else begin
                        tx_dibit_idx <= tx_dibit_idx + 2'd1;
                        tx_cur_byte  <= {2'b00, tx_cur_byte[7:2]};
                    end
                end

                TX_PAD: begin
                    eth_tx_en <= 1'b1;
                    eth_txd   <= 2'b00;
                    tx_crc    <= crc32_step2(tx_crc, 2'b00);
                    if (tx_dibit_idx == 2'd3) begin
                        tx_dibit_idx <= 2'd0;
                        if (tx_byte_idx + 11'd1 >= 11'd60) begin
                            tx_fcs_shift <= ~crc32_step2(tx_crc, 2'b00);
                            tx_cnt       <= 6'd0;
                            tx_state     <= TX_FCS;
                        end else begin
                            tx_byte_idx <= tx_byte_idx + 11'd1;
                        end
                    end else begin
                        tx_dibit_idx <= tx_dibit_idx + 2'd1;
                    end
                end

                TX_FCS: begin
                    eth_tx_en    <= 1'b1;
                    eth_txd      <= tx_fcs_shift[1:0];
                    tx_fcs_shift <= {2'b00, tx_fcs_shift[31:2]};
                    if (tx_cnt == 6'd15) begin
                        tx_cnt   <= 6'd0;
                        tx_state <= TX_IFG;
                    end else begin
                        tx_cnt <= tx_cnt + 6'd1;
                    end
                end

                TX_IFG: begin
                    eth_tx_en <= 1'b0;
                    eth_txd   <= 2'b00;
                    if (tx_cnt == 6'd47) begin
                        tx_cons_toggle_rmii[tx_rmii_bank] <= tx_prod_sync2_rmii[tx_rmii_bank];
                        tx_rmii_bank                      <= ~tx_rmii_bank;
                        tx_state                          <= TX_IDLE;
                    end else begin
                        tx_cnt <= tx_cnt + 6'd1;
                    end
                end

                default: tx_state <= TX_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // RMII RX Engine (50 MHz eth_ref_clk domain) + 4-Bank Ring CDC
    // -------------------------------------------------------------------------
    // Four banks (0..3): each has a producer toggle (rmii) and consumer toggle (sys).
    // Bank b is full when prod_toggle[b] != cons_toggle_sync[b].
    reg [3:0]  rx_prod_toggle_rmii;
    reg [10:0] rx_bank_len_rmii [0:3];
    reg [3:0]  rx_cons_toggle_sys;
    reg [3:0]  rx_cons_sync0_rmii, rx_cons_sync1_rmii, rx_cons_sync2_rmii;
    reg [3:0]  rx_prod_sync0_sys,  rx_prod_sync1_sys,  rx_prod_sync2_sys;

    always @(posedge eth_ref_clk) begin
        if (rmii_rst) begin
            rx_cons_sync0_rmii <= 4'b0000;
            rx_cons_sync1_rmii <= 4'b0000;
            rx_cons_sync2_rmii <= 4'b0000;
        end else begin
            rx_cons_sync0_rmii <= rx_cons_toggle_sys;
            rx_cons_sync1_rmii <= rx_cons_sync0_rmii;
            rx_cons_sync2_rmii <= rx_cons_sync1_rmii;
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            rx_prod_sync0_sys <= 4'b0000;
            rx_prod_sync1_sys <= 4'b0000;
            rx_prod_sync2_sys <= 4'b0000;
        end else begin
            rx_prod_sync0_sys <= rx_prod_toggle_rmii;
            rx_prod_sync1_sys <= rx_prod_sync0_sys;
            rx_prod_sync2_sys <= rx_prod_sync1_sys;
        end
    end

    wire [3:0] rx_bank_full_rmii = rx_prod_toggle_rmii ^ rx_cons_sync2_rmii;
    wire [3:0] rx_bank_full_sys  = rx_prod_sync2_sys   ^ rx_cons_toggle_sys;

    // Input pipeline (1-stage buffer for RMII CRS_DV end-of-frame detection)
    reg        crs_dv_r, crs_dv_d1;
    reg [1:0]  rxd_r, rxd_d1;
    reg        rx_er_r, rx_er_d1;

    localparam [1:0] RX_IDLE     = 2'd0;
    localparam [1:0] RX_PREAMBLE = 2'd1;
    localparam [1:0] RX_DATA     = 2'd2;
    localparam [1:0] RX_WAIT_END = 2'd3;

    reg [1:0]  rx_state;
    reg [1:0]  rx_wr_bank;
    reg [10:0] rx_byte_cnt;
    reg [1:0]  rx_dibit_cnt;
    reg [7:0]  rx_shift_byte;
    reg [31:0] rx_crc;
    reg        rx_err_flag;
    reg [15:0] rx_crc_err_cnt_rmii;
    reg [15:0] rx_drop_cnt_rmii;
    reg [15:0] rx_crc_err_gray_rmii;
    reg [15:0] rx_drop_gray_rmii;

    function [15:0] gray2bin16;
        input [15:0] g;
        integer k;
        begin
            gray2bin16[15] = g[15];
            for (k = 14; k >= 0; k = k - 1)
                gray2bin16[k] = gray2bin16[k + 1] ^ g[k];
        end
    endfunction

    always @(posedge eth_ref_clk) begin
        rx_wr_en <= 1'b0;

        if (rmii_rst) begin
            crs_dv_r            <= 1'b0;
            crs_dv_d1           <= 1'b0;
            rxd_r               <= 2'b00;
            rxd_d1              <= 2'b00;
            rx_er_r             <= 1'b0;
            rx_er_d1            <= 1'b0;
            rx_state            <= RX_IDLE;
            rx_wr_bank          <= 2'd0;
            rx_prod_toggle_rmii <= 4'b0000;
            rx_bank_len_rmii[0] <= 11'd0;
            rx_bank_len_rmii[1] <= 11'd0;
            rx_bank_len_rmii[2] <= 11'd0;
            rx_bank_len_rmii[3] <= 11'd0;
            rx_byte_cnt         <= 11'd0;
            rx_dibit_cnt        <= 2'd0;
            rx_shift_byte       <= 8'd0;
            rx_crc              <= 32'hFFFF_FFFF;
            rx_err_flag         <= 1'b0;
            rx_crc_err_cnt_rmii  <= 16'd0;
            rx_drop_cnt_rmii     <= 16'd0;
            rx_crc_err_gray_rmii <= 16'd0;
            rx_drop_gray_rmii    <= 16'd0;
            rx_wr_byte_addr      <= 13'd0;
            rx_wr_byte_data      <= 8'd0;
        end else begin
            // Registered Gray-coded copies for tear-free CDC into clk domain
            rx_crc_err_gray_rmii <= rx_crc_err_cnt_rmii ^ {1'b0, rx_crc_err_cnt_rmii[15:1]};
            rx_drop_gray_rmii    <= rx_drop_cnt_rmii    ^ {1'b0, rx_drop_cnt_rmii[15:1]};
            // 2-stage input register for clean timing and CRS_DV lookahead
            crs_dv_r  <= eth_crs_dv;
            rxd_r     <= eth_rxd;
            rx_er_r   <= eth_rx_er;

            crs_dv_d1 <= crs_dv_r;
            rxd_d1    <= rxd_r;
            rx_er_d1  <= rx_er_r;

            case (rx_state)
                RX_IDLE: begin
                    if (crs_dv_d1 && (rxd_d1 == 2'b01)) begin
                        rx_state <= RX_PREAMBLE;
                    end
                end

                RX_PREAMBLE: begin
                    if (!crs_dv_d1 && !crs_dv_r) begin
                        rx_state <= RX_IDLE;
                    end else if (rxd_d1 == 2'b11) begin
                        // SFD detected! Check if current target bank is free
                        if (!rx_bank_full_rmii[rx_wr_bank]) begin
                            rx_byte_cnt  <= 11'd0;
                            rx_dibit_cnt <= 2'd0;
                            rx_crc       <= 32'hFFFF_FFFF;
                            rx_err_flag  <= 1'b0;
                            rx_state     <= RX_DATA;
                        end else begin
                            rx_drop_cnt_rmii <= rx_drop_cnt_rmii + 16'd1;
                            rx_state         <= RX_WAIT_END;
                        end
                    end else if (rxd_d1 != 2'b01) begin
                        rx_state <= RX_WAIT_END;
                    end
                end

                RX_DATA: begin
                    if (!crs_dv_d1 && !crs_dv_r) begin
                        // Two consecutive low CRS_DV cycles: frame complete!
                        // Verify IEEE 802.3 CRC-32 residue (0xDEBB20E3) and length (64..1522 including 4B FCS)
                        if (!rx_err_flag && (rx_byte_cnt >= 11'd64) && (rx_byte_cnt <= 11'd1522) && (rx_crc == 32'hDEBB_20E3)) begin
                            rx_bank_len_rmii[rx_wr_bank]    <= rx_byte_cnt - 11'd4; // Strip 4-byte FCS
                            rx_prod_toggle_rmii[rx_wr_bank] <= ~rx_prod_toggle_rmii[rx_wr_bank];
                            rx_wr_bank                      <= rx_wr_bank + 2'd1;
                        end else if (rx_byte_cnt >= 11'd4) begin
                            rx_crc_err_cnt_rmii <= rx_crc_err_cnt_rmii + 16'd1;
                        end
                        rx_state <= RX_IDLE;
                    end else begin
                        if (rx_er_d1)
                            rx_err_flag <= 1'b1;

                        rx_crc <= crc32_step2(rx_crc, rxd_d1);

                        if (rx_dibit_cnt == 2'd3) begin
                            rx_dibit_cnt <= 2'd0;
                            if (rx_byte_cnt < 11'd1536) begin
                                rx_wr_en        <= 1'b1;
                                rx_wr_byte_addr <= {rx_wr_bank, rx_byte_cnt};
                                rx_wr_byte_data <= {rxd_d1, rx_shift_byte[7:2]};
                                rx_byte_cnt     <= rx_byte_cnt + 11'd1;
                            end else begin
                                rx_err_flag <= 1'b1;
                            end
                        end else begin
                            rx_dibit_cnt  <= rx_dibit_cnt + 2'd1;
                            rx_shift_byte <= {rxd_d1, rx_shift_byte[7:2]};
                        end
                    end
                end

                RX_WAIT_END: begin
                    if (!crs_dv_d1 && !crs_dv_r)
                        rx_state <= RX_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Clause-22 MDIO Controller (clk domain, MDC = clk / 64 ~ 1.55 MHz)
    // -------------------------------------------------------------------------
    reg        mdio_busy;
    reg        mdio_is_write;
    reg [5:0]  mdio_div;
    reg [6:0]  mdio_bit_cnt;  // 0..63 (32 preamble + 32 frame)
    reg [31:0] mdio_tx_frame; // {2'b01, op[1:0], phy[4:0], reg[4:0], 2'b10, wdata[15:0]}
    reg [15:0] mdio_rdata;
    reg        mdio_oe;
    reg        mdio_out;

    assign eth_mdio = mdio_oe ? mdio_out : 1'bz;
    wire mdio_in = eth_mdio;

    always @(posedge clk) begin
        if (reset) begin
            eth_mdc       <= 1'b0;
            mdio_busy     <= 1'b0;
            mdio_is_write <= 1'b0;
            mdio_div      <= 6'd0;
            mdio_bit_cnt  <= 7'd0;
            mdio_tx_frame <= 32'd0;
            mdio_rdata    <= 16'd0;
            mdio_oe       <= 1'b0;
            mdio_out      <= 1'b1;
        end else if (mdio_busy) begin
            mdio_div <= mdio_div + 6'd1;
            if (mdio_div == 6'd0) begin
                // Falling edge of MDC: drive next bit
                eth_mdc <= 1'b0;
                if (mdio_bit_cnt < 7'd32) begin
                    // 32-bit preamble of 1s
                    mdio_oe  <= 1'b1;
                    mdio_out <= 1'b1;
                end else if (mdio_bit_cnt < 7'd46) begin
                    // ST (2) + OP (2) + PHYAD (5) + REGAD (5) = 14 bits
                    mdio_oe  <= 1'b1;
                    mdio_out <= mdio_tx_frame[31];
                end else if (mdio_bit_cnt < 7'd48) begin
                    // Turnaround (2 bits)
                    mdio_oe  <= mdio_is_write;
                    mdio_out <= mdio_tx_frame[31];
                end else if (mdio_bit_cnt < 7'd64) begin
                    // 16-bit data phase
                    mdio_oe  <= mdio_is_write;
                    mdio_out <= mdio_tx_frame[31];
                end else begin
                    mdio_oe   <= 1'b0;
                    mdio_busy <= 1'b0;
                end
            end else if (mdio_div == 6'd32) begin
                // Rising edge of MDC: PHY latches write data, FPGA samples read data
                eth_mdc <= 1'b1;
                if (!mdio_is_write && (mdio_bit_cnt >= 7'd48) && (mdio_bit_cnt < 7'd64)) begin
                    mdio_rdata <= {mdio_rdata[14:0], mdio_in};
                end
                if (mdio_bit_cnt >= 7'd32 && mdio_bit_cnt < 7'd64) begin
                    mdio_tx_frame <= {mdio_tx_frame[30:0], 1'b0};
                end
                mdio_bit_cnt <= mdio_bit_cnt + 7'd1;
            end
        end else begin
            eth_mdc <= 1'b0;
            mdio_oe <= 1'b0;
            // Start MDIO on MMIO write to 0x10 (MDIO_CMD)
            if (reg_valid && (reg_wstrb != 4'b0000) && (reg_addr[5:2] == 4'h4)) begin
                // [31]=start, [30]=write(1)/read(0), [25:21]=phy, [20:16]=reg, [15:0]=wdata
                if (reg_wdata[31]) begin
                    mdio_busy     <= 1'b1;
                    mdio_is_write <= reg_wdata[30];
                    mdio_div      <= 6'd0;
                    mdio_bit_cnt  <= 7'd0;
                    mdio_tx_frame <= {2'b01, reg_wdata[30] ? 2'b01 : 2'b10,
                                      reg_wdata[25:21], reg_wdata[20:16],
                                      2'b10, reg_wdata[15:0]};
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // CPU Register File (MMIO offset 0x00 .. 0x3F)
    //   0x00 STATUS    : [0]=tx_busy, [1]=rx_ready, [2]=mdio_busy,
    //                    [4:3]=rx_cpu_bank, [5]=tx_prev_busy
    //   0x04 TX_CTRL   : write [10:0]=frame_len (without FCS) to kick TX;
    //                    [31]=1 replays previous TX bank without flipping tx_cpu_bank
    //   0x08 RX_LEN    : read [10:0]=current RX frame len; write any value to ACK/advance bank
    //   0x0C RX_STATS  : [31:16]=rx_drop_cnt, [15:0]=rx_crc_err_cnt
    //   0x10 MDIO_CMD  : write [31]=go, [30]=wr, [25:21]=phy, [20:16]=reg, [15:0]=wdata
    //   0x14 MDIO_DATA : read [15:0]=mdio_rdata, [31]=mdio_busy
    // -------------------------------------------------------------------------
    wire rx_ready_sys = rx_bank_full_sys[rx_cpu_bank];
    wire [10:0] rx_cur_len_sys = rx_bank_len_rmii[rx_cpu_bank];

    // 2-FF Gray-code synchronizers for RX error/drop counters (eth_ref_clk -> clk)
    reg [15:0] rx_crc_err_gray_sync1, rx_crc_err_gray_sync2;
    reg [15:0] rx_drop_gray_sync1,    rx_drop_gray_sync2;

    always @(posedge clk) begin
        if (reset) begin
            rx_crc_err_gray_sync1 <= 16'd0;
            rx_crc_err_gray_sync2 <= 16'd0;
            rx_drop_gray_sync1    <= 16'd0;
            rx_drop_gray_sync2    <= 16'd0;
            tx_cpu_bank        <= 1'b0;
            tx_prod_toggle_sys <= 2'b00;
            tx_bank_len_sys[0] <= 11'd0;
            tx_bank_len_sys[1] <= 11'd0;
            rx_cpu_bank        <= 2'd0;
            rx_cons_toggle_sys <= 4'b0000;
            reg_rdata          <= 32'd0;
        end else begin
            rx_crc_err_gray_sync1 <= rx_crc_err_gray_rmii;
            rx_crc_err_gray_sync2 <= rx_crc_err_gray_sync1;
            rx_drop_gray_sync1    <= rx_drop_gray_rmii;
            rx_drop_gray_sync2    <= rx_drop_gray_sync1;

            // Register writes
            if (reg_valid && (reg_wstrb != 4'b0000)) begin
                case (reg_addr[5:2])
                    4'h1: begin // TX_CTRL: [31]=replay prev bank, [10:0]=frame_len
                        if (reg_wdata[31]) begin
                            if (!tx_bank_full_sys[~tx_cpu_bank] && (reg_wdata[10:0] >= 11'd14)) begin
                                tx_bank_len_sys[~tx_cpu_bank]    <= reg_wdata[10:0];
                                tx_prod_toggle_sys[~tx_cpu_bank] <= ~tx_prod_toggle_sys[~tx_cpu_bank];
                            end
                        end else if (!tx_busy_sys && (reg_wdata[10:0] >= 11'd14)) begin
                            tx_bank_len_sys[tx_cpu_bank]    <= reg_wdata[10:0];
                            tx_prod_toggle_sys[tx_cpu_bank] <= ~tx_prod_toggle_sys[tx_cpu_bank];
                            tx_cpu_bank                     <= ~tx_cpu_bank;
                        end
                    end
                    4'h2: begin // RX_ACK
                        if (rx_ready_sys) begin
                            rx_cons_toggle_sys[rx_cpu_bank] <= rx_prod_sync2_sys[rx_cpu_bank];
                            rx_cpu_bank <= rx_cpu_bank + 2'd1;
                        end
                    end
                    default: ;
                endcase
            end

            // Register reads (Gray-synchronized RX error/drop counters)
            case (reg_addr[5:2])
                4'h0: reg_rdata <= {26'd0, tx_prev_busy_sys, rx_cpu_bank, mdio_busy, rx_ready_sys, tx_busy_sys};
                4'h1: reg_rdata <= {21'd0, tx_bank_len_sys[tx_cpu_bank]};
                4'h2: reg_rdata <= {21'd0, rx_cur_len_sys};
                4'h3: reg_rdata <= {gray2bin16(rx_drop_gray_sync2), gray2bin16(rx_crc_err_gray_sync2)};
                4'h4: reg_rdata <= {mdio_busy, 31'd0};
                4'h5: reg_rdata <= {mdio_busy, 15'd0, mdio_rdata};
                default: reg_rdata <= 32'd0;
            endcase
        end
    end
endmodule
