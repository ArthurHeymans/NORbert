/*
 * NORbert 20K — SPI NOR Flash & 4-bit Native SD Card Emulator for Sipeed Tang Primer 20K (GW2A-18C)
 *
 * Architecture:
 *   - 128 MB DDR3-800 backing store (128 MB addressable via NORbert Protocol 10)
 *     using split ACTIVATE/READ_OPEN + 128-bit BL8 read cache for 40 MHz 0x03.
 *   - USB 2.0 High-Speed (480 Mbps) Vendor Bulk (EP1 IN/OUT, 512B) via onboard
 *     Microchip USB3317 ULPI PHY, bridged to 100 MHz system domain via async FIFOs.
 *   - Onboard Dock USB-UART (2 Mbaud @ 99.56 MHz) also wired as secondary transport.
 *   - Full NORbert Protocol 10 SPI NOR core: 1-1-1, 1-1-2, 1-2-2, 1-1-4, 1-4-4,
 *     XIP continuous read, 3B/4B addressing, runtime chip profiles + SFDP,
 *     page program/erase, SPI bus logger, TOCTOU traps, #HOLD control.
 *   - Full 4-bit native SD (SDHC/SDXC) memory card emulator on Dock PMOD J14 (3.3V Bank 3).
 *   - SPI target interface on Dock PMOD J12 (3.3V, Bank 0/1/2).
 */
`default_nettype none

module top #(
    parameter integer BYPASS_POWER_DETECT = 1,
    parameter integer USB_SIM_FAST        = 0,
    parameter integer ENABLE_SD           = 1
) (
    input  wire        sys_clk,       // 27 MHz crystal (H11)
    input  wire        sys_resetn,    // Active-low reset button (T2)

    // Status LEDs (active-low on Dock)
    output wire [5:0]  led,

    // Secondary UART via Dock BL702 debugger
    input  wire        uart_rx,
    output wire        uart_tx,

    // USB 2.0 HS ULPI PHY (Microchip USB3317)
    input  wire        ulpi_clk,      // 60 MHz clock from USB3317
    input  wire        ulpi_dir,
    input  wire        ulpi_nxt,
    output wire        ulpi_stp,
    output wire        ulpi_rst,      // Active-low RESETB
    inout  wire [7:0]  ulpi_data,

    // SPI flash emulation interface (Dock PMOD J12)
    input  wire        spi_cs_pin,    // /CS# (active-low)
    input  wire        spi_clk_pin,   // SCK
    inout  wire        spi_mosi_pin,  // IO0 / DI
    inout  wire        spi_miso_pin,  // IO1 / DO
    inout  wire        spi_io2_pin,   // IO2 / WP#
    inout  wire        spi_io3_pin,   // IO3 / HOLD#
    input  wire        spi_power_pin, // Optional target power detect
    output wire        spi_debug_pin, // Debug output

    // 4-bit Native SD card emulation interface (Dock PMOD J14, 3.3V Bank 3)
    input  wire        sd_clk_pin,    // SD CLK
    inout  wire        sd_cmd_pin,    // SD CMD (push-pull)
    inout  wire [3:0]  sd_dat_pin,    // SD DAT[3:0]

    // DDR3-800 interface (H5TQ1G63EFR, 128 MB, x16; CS# hardwired to GND on SOM)
    inout  wire [15:0] DDR3_DQ,
    inout  wire [1:0]  DDR3_DQS,
    output wire [13:0] DDR3_A,
    output wire [2:0]  DDR3_BA,
    output wire        DDR3_nWE,
    output wire        DDR3_nRAS,
    output wire        DDR3_nCAS,
    output wire        DDR3_CK,
    output wire        DDR3_nRESET,
    output wire        DDR3_CKE,
    output wire        DDR3_ODT,
    output wire [1:0]  DDR3_DM
);
    // -------------------------------------------------------------------------
    // 1. Clocks & Reset
    // -------------------------------------------------------------------------
    wire clk_x4;     // 398.25 MHz (DDR3 fclk)
    wire clk_ck;     // 398.25 MHz @ 90 deg (DDR3_CK)
    wire clk;        // 99.5625 MHz (pclk, system & DDR3 logic)
    wire pll_locked;

    pll_ddr3 pll_i (
        .clkin(sys_clk),
        .clkout(clk_x4),
        .clkoutp(clk_ck),
        .clkoutd(clk),
        .lock(pll_locked)
    );

    reg [16:0] reset_cnt = 17'd0;
    wire reset = !reset_cnt[16];

    always @(posedge clk) begin
        if (!pll_locked || !sys_resetn)
            reset_cnt <= 17'd0;
        else if (!reset_cnt[16])
            reset_cnt <= reset_cnt + 17'd1;
    end

    // -------------------------------------------------------------------------
    // 2. DDR3-800 PHY + Controller
    // -------------------------------------------------------------------------
    wire         ddr_rd, ddr_wr, ddr_refresh, ddr_act, ddr_rd_open, ddr_auto_pre, ddr_pre;
    wire [25:0]  ddr_addr;
    wire [63:0]  ddr_din64;
    wire [63:0]  ddr_dout64;
    wire         ddr_data_ready_lo, ddr_data_ready, ddr_busy, ddr_row_open, ddr_init_done;
    wire [12:0]  ddr3_a13;

    assign DDR3_A = {1'b0, ddr3_a13};

    ddr3_controller #(
        .ROW_WIDTH(13),
        .COL_WIDTH(10),
        .BANK_WIDTH(3)
    ) ddr3_i (
        .DDR3_DQ(DDR3_DQ),
        .DDR3_DQS(DDR3_DQS),
        .DDR3_A(ddr3_a13),
        .DDR3_BA(DDR3_BA),
        .DDR3_nRAS(DDR3_nRAS),
        .DDR3_nCAS(DDR3_nCAS),
        .DDR3_nWE(DDR3_nWE),
        .DDR3_nCS(),
        .DDR3_CK(DDR3_CK),
        .DDR3_CKE(DDR3_CKE),
        .DDR3_nRESET(DDR3_nRESET),
        .DDR3_DM(DDR3_DM),
        .DDR3_ODT(DDR3_ODT),

        .pclk(clk),
        .fclk(clk_x4),
        .ck(clk_ck),
        .resetn(pll_locked && sys_resetn),

        .rd(ddr_rd),
        .wr(ddr_wr),
        .refresh(ddr_refresh),
        .act(ddr_act),
        .rd_open(ddr_rd_open),
        .auto_pre(ddr_auto_pre),
        .pre(ddr_pre),
        .addr(ddr_addr),
        .din64(ddr_din64),

        .dout64(ddr_dout64),
        .data_ready_lo(ddr_data_ready_lo),
        .data_ready(ddr_data_ready),
        .busy(ddr_busy),
        .row_open(ddr_row_open),
        .init_done(ddr_init_done),

        .write_level_done(),
        .wstep(),
        .wstep1(),
        .read_calib_done(),
        .rclkpos(),
        .rclksel()
    );

    // -------------------------------------------------------------------------
    // 3. SPI Target I/O & Reset Gating
    // -------------------------------------------------------------------------
    wire spi_cs_in    = spi_cs_pin;
    wire spi_clk_in;
    BUFG spi_clk_bufg (
        .I(spi_clk_pin),
        .O(spi_clk_in)
    );
    wire spi_power_in = spi_power_pin;

    wire spi_io0_out, spi_io0_oe;
    wire spi_io1_out, spi_io1_oe;
    wire spi_io2_out, spi_io2_oe;
    wire spi_io3_out, spi_io3_oe;
    wire spi_debug_out;
    wire hold_out;

    wire emulation_mode;
    wire spi_power_present = BYPASS_POWER_DETECT ? 1'b1 : spi_power_in;
    wire spi_active_out    = !spi_cs_pin && spi_power_present && !emulation_mode;

    assign spi_mosi_pin = (spi_io0_oe && spi_active_out) ? spi_io0_out : 1'bz;
    wire   spi_io0_in   = spi_mosi_pin;

    assign spi_miso_pin = (spi_io1_oe && spi_active_out) ? spi_io1_out : 1'bz;
    wire   spi_io1_in   = spi_miso_pin;

    assign spi_io2_pin  = (spi_io2_oe && spi_active_out) ? spi_io2_out : 1'bz;
    wire   spi_io2_in   = spi_io2_pin;

    wire   spi_io3_drive = hold_out || (spi_io3_oe && spi_active_out);
    assign spi_io3_pin   = spi_io3_drive ? (spi_io3_out && !hold_out) : 1'bz;
    wire   spi_io3_in    = spi_io3_pin;

    assign spi_debug_pin = spi_debug_out;

    reg [1:0]  spi_power_reg   = 2'b00;
    reg        spi_reset       = 1'b1;
    reg [16:0] spi_reset_count = 17'd0;
    wire       power_ok        = BYPASS_POWER_DETECT ? 1'b1 : spi_power_reg[1];

    always @(posedge clk) begin
        spi_power_reg <= {spi_power_reg[0], spi_power_in};
        if (!reset && power_ok) begin
            if (spi_reset && spi_reset_count[16]) begin
                spi_reset       <= 1'b0;
                spi_reset_count <= 17'd0;
            end else begin
                spi_reset_count <= spi_reset_count + 17'd1;
            end
        end else begin
            spi_reset       <= 1'b1;
            spi_reset_count <= 17'd0;
        end
    end

    wire spi_running;
    wire spi_reset_effective = spi_reset || !spi_running || emulation_mode;
    wire sd_enable           = !reset && spi_running && emulation_mode && (ENABLE_SD != 0);

    // Shared DRAM bridge wires (declared ahead of both SD and SPI cores)
    wire [63:0] ram_read_buffer, ram_read_buffer_b, ram_write_buffer;
    wire        ram_read_valid_a, ram_read_valid_b;
    wire [3:0]  ram_read_beats_a, ram_read_beats_b;
    wire        ram_read_busy;
    wire [1:0]  ram_access_cmd;
    wire [25:0] ram_access_addr;
    wire        ram_inhibit_refresh, ram_cmd_busy, ram_access_accept;

    // -------------------------------------------------------------------------
    // 3b. 4-bit Native SD Card Target I/O & Emulator Core
    // -------------------------------------------------------------------------
    wire sd_clk_in;
    BUFG sd_clk_bufg (
        .I(sd_clk_pin),
        .O(sd_clk_in)
    );

    wire        sd_cmd_out, sd_cmd_oe;
    wire [3:0]  sd_dat_out, sd_dat_oe;
    wire        sd_active;
    wire        sd_log_cmd_toggle, sd_log_is_acmd, sd_log_crc_err;
    wire [5:0]  sd_log_cmd_idx;
    wire [31:0] sd_log_cmd_arg;

    wire [23:0] cfg_sd_sectors;
    wire        cfg_sd_readonly, cfg_sd_hs_enable, cfg_sd_fall_launch;
    wire        sd_dma_busy, sd_ram_inhibit, sd_ram_accept;
    wire [1:0]  sd_ram_cmd;
    wire [25:0] sd_ram_addr;
    wire [63:0] sd_ram_data;

    // Native SD drives CMD push-pull in all states; sd_card gates OE with sd_enable_r.
    assign sd_cmd_pin    = (sd_enable && sd_cmd_oe) ? sd_cmd_out : 1'bz;
    wire   sd_cmd_in     = sd_cmd_pin;

    assign sd_dat_pin[0] = (sd_enable && sd_dat_oe[0]) ? sd_dat_out[0] : 1'bz;
    assign sd_dat_pin[1] = (sd_enable && sd_dat_oe[1]) ? sd_dat_out[1] : 1'bz;
    assign sd_dat_pin[2] = (sd_enable && sd_dat_oe[2]) ? sd_dat_out[2] : 1'bz;
    assign sd_dat_pin[3] = (sd_enable && sd_dat_oe[3]) ? sd_dat_out[3] : 1'bz;
    wire [3:0] sd_dat_in = sd_dat_pin;

    generate
        if (ENABLE_SD != 0) begin : gen_sd_card
            sd_card #(
                .DEFAULT_SECTORS(24'd262144)  // 128 MiB DDR3
            ) sd_card_i (
                .clk(clk),
                .reset(reset),
                .sd_enable(sd_enable),
                .cfg_sectors(cfg_sd_sectors),
                .cfg_readonly(cfg_sd_readonly),
                .cfg_hs_enable(cfg_sd_hs_enable),
                .cfg_fall_launch(cfg_sd_fall_launch),
                .ram_access_cmd(sd_ram_cmd),
                .ram_access_addr(sd_ram_addr),
                .ram_write_data(sd_ram_data),
                .ram_inhibit_refresh(sd_ram_inhibit),
                .ram_cmd_busy(ram_cmd_busy),
                .ram_access_accept(sd_ram_accept),
                .ram_read_busy(ram_read_busy),
                .ram_read_buffer(ram_read_buffer),
                .sd_dma_busy(sd_dma_busy),
                .sd_clk(sd_clk_in),
                .sd_cmd_in(sd_cmd_in),
                .sd_cmd_out(sd_cmd_out),
                .sd_cmd_oe(sd_cmd_oe),
                .sd_dat_in(sd_dat_in),
                .sd_dat_out(sd_dat_out),
                .sd_dat_oe(sd_dat_oe),
                .sd_active(sd_active),
                .log_cmd_toggle(sd_log_cmd_toggle),
                .log_is_acmd(sd_log_is_acmd),
                .log_crc_err(sd_log_crc_err),
                .log_cmd_idx(sd_log_cmd_idx),
                .log_cmd_arg(sd_log_cmd_arg)
            );
        end else begin : gen_no_sd
            assign sd_cmd_out        = 1'b1;
            assign sd_cmd_oe         = 1'b0;
            assign sd_dat_out        = 4'hF;
            assign sd_dat_oe         = 4'h0;
            assign sd_active         = 1'b0;
            assign sd_log_cmd_toggle = 1'b0;
            assign sd_log_is_acmd    = 1'b0;
            assign sd_log_crc_err    = 1'b0;
            assign sd_log_cmd_idx    = 6'd0;
            assign sd_log_cmd_arg    = 32'd0;
            assign sd_dma_busy       = 1'b0;
            assign sd_ram_cmd        = 2'b00;
            assign sd_ram_addr       = 26'd0;
            assign sd_ram_data       = 64'd0;
            assign sd_ram_inhibit    = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4. NORbert SPI Transceiver
    // -------------------------------------------------------------------------

    wire        spi_active, prefetch_underrun, prefetch_thin;
    wire        spi_ram_inhibit_refresh, spi_ram_activate, spi_ram_read;
    wire        spi_ram_continuation, spi_ram_post_toggle, spi_ram_pair;
    wire [23:0] spi_ram_addr, spi_ram_addr2;
    wire [1:0]  spi_ram_word;

    wire        spi_write_cmd, spi_write_partial, spi_write_done;
    wire [1:0]  spi_write_type;
    wire [23:0] spi_write_addr, spi_write_len;
    wire        spi_write_buf_strobe;
    wire [7:0]  spi_write_buf_offset, spi_write_buf_val;

    wire        log_cmd_valid, log_addr_valid, log_addr_toggle;
    wire [7:0]  log_cmd_opcode;
    wire [31:0] log_addr_out;
    wire [23:0] log_byte_count;

    wire [23:0]  cfg_jedec_id;
    wire         cfg_4byte, cfg_erase_wren, cfg_profile_valid;
    wire [23:0]  cfg_chip_erase_bursts;
    wire [459:0] cfg_profile;
    wire [4:0]   cfg_erase_waddr;
    wire [51:0]  cfg_erase_wdata;
    wire [31:0]  cfg_profile_epoch;
    wire [6:0]   sfdp_raddr;
    wire [7:0]   sfdp_rdata;

    spi_trx spi_trx_i (
        .clk(clk),
        .spi_clk(spi_clk_in),
        .spi_reset(spi_reset_effective),
        .spi_csel(spi_cs_in),
        .spi_io0_in(spi_io0_in),   .spi_io0_out(spi_io0_out), .spi_io0_oe(spi_io0_oe),
        .spi_io1_in(spi_io1_in),   .spi_io1_out(spi_io1_out), .spi_io1_oe(spi_io1_oe),
        .spi_io2_in(spi_io2_in),   .spi_io2_out(spi_io2_out), .spi_io2_oe(spi_io2_oe),
        .spi_io3_in(spi_io3_in),   .spi_io3_out(spi_io3_out), .spi_io3_oe(spi_io3_oe),
        .spi_debug(spi_debug_out),
        .spi_active(spi_active),

        .ram_inhibit_refresh(spi_ram_inhibit_refresh),
        .ram_activate(spi_ram_activate),
        .ram_read(spi_ram_read),
        .ram_continuation(spi_ram_continuation),
        .ram_post_toggle(spi_ram_post_toggle),
        .ram_addr(spi_ram_addr),
        .ram_word(spi_ram_word),
        .ram_pair(spi_ram_pair),
        .ram_addr2(spi_ram_addr2),
        .ram_read_buffer(ram_read_buffer),
        .ram_read_buffer_b(ram_read_buffer_b),
        .ram_read_valid_a(ram_read_valid_a),
        .ram_read_valid_b(ram_read_valid_b),
        .ram_read_beats_a(ram_read_beats_a),
        .ram_read_beats_b(ram_read_beats_b),
        .ram_read_busy(ram_read_busy),
        .prefetch_underrun(prefetch_underrun),
        .prefetch_thin(prefetch_thin),

        .write_cmd(spi_write_cmd),
        .write_type(spi_write_type),
        .write_addr(spi_write_addr),
        .write_len(spi_write_len),
        .write_partial(spi_write_partial),
        .write_done(spi_write_done),
        .write_buf_strobe(spi_write_buf_strobe),
        .write_buf_offset(spi_write_buf_offset),
        .write_buf_val(spi_write_buf_val),

        .cfg_erase_wren(cfg_erase_wren),
        .cfg_erase_waddr(cfg_erase_waddr),
        .cfg_erase_wdata(cfg_erase_wdata),
        .cfg_jedec_id(cfg_jedec_id),
        .cfg_4byte(cfg_4byte),
        .cfg_chip_erase_bursts(cfg_chip_erase_bursts),
        .cfg_profile(cfg_profile),
        .cfg_profile_valid(cfg_profile_valid),
        .cfg_profile_epoch(cfg_profile_epoch),
        .sfdp_raddr(sfdp_raddr),
        .sfdp_rdata(sfdp_rdata),

        .log_cmd_valid(log_cmd_valid),
        .log_cmd_opcode(log_cmd_opcode),
        .log_addr_valid(log_addr_valid),
        .log_addr_toggle(log_addr_toggle),
        .log_addr_out(log_addr_out),
        .log_byte_count(log_byte_count)
    );

    // -------------------------------------------------------------------------
    // 5. TOCTOU Redirect Mux & Logging CDC
    // -------------------------------------------------------------------------
    reg [2:0] log_addr_toggle_sys = 3'b000;
    reg [1:0] spi_active_sys      = 2'b00;

    always @(posedge clk) begin
        log_addr_toggle_sys <= {log_addr_toggle_sys[1:0], log_addr_toggle};
        spi_active_sys      <= {spi_active_sys[0], spi_active};
    end

    wire log_addr_valid_pulse_sys = (log_addr_toggle_sys[2] != log_addr_toggle_sys[1]);
    wire trap_check_pending;
    wire redirect_pending = log_addr_valid_pulse_sys || trap_check_pending;

    wire        redirect_active;
    wire [23:0] redirect_mask, redirect_base;

    wire [23:0] spi_ram_addr_final = (redirect_active && spi_ram_continuation) ?
        ((redirect_base & redirect_mask) | (spi_ram_addr & ~redirect_mask)) :
        spi_ram_addr;

    wire [23:0] spi_ram_addr2_final = redirect_active ?
        ((redirect_base & redirect_mask) | (spi_ram_addr2 & ~redirect_mask)) :
        spi_ram_addr2;

    // -------------------------------------------------------------------------
    // 6. DDR3 <-> NORbert Bridge
    // -------------------------------------------------------------------------
    reg spi_activity_toggle = 1'b0;
    always @(posedge spi_clk_in)
        spi_activity_toggle <= ~spi_activity_toggle;

    ddr3_norbert_bridge ram_bridge_i (
        .clk(clk),
        .reset(reset),

        .ddr_rd(ddr_rd),
        .ddr_wr(ddr_wr),
        .ddr_refresh(ddr_refresh),
        .ddr_act(ddr_act),
        .ddr_rd_open(ddr_rd_open),
        .ddr_auto_pre(ddr_auto_pre),
        .ddr_pre(ddr_pre),
        .ddr_addr(ddr_addr),
        .ddr_din64(ddr_din64),
        .ddr_dout64(ddr_dout64),
        .ddr_data_ready_lo(ddr_data_ready_lo),
        .ddr_data_ready(ddr_data_ready),
        .ddr_busy(ddr_busy),
        .ddr_row_open(ddr_row_open),
        .ddr_init_done(ddr_init_done),

        .spi_active(spi_active),
        .spi_activity_toggle(spi_activity_toggle),
        .spi_inhibit_refresh(spi_ram_inhibit_refresh),
        .spi_cmd_activate(spi_ram_activate),
        .spi_cmd_read(spi_ram_read),
        .spi_addr(spi_ram_addr_final),
        .spi_word(spi_ram_word),
        .spi_cmd_post_toggle(spi_ram_post_toggle),
        .spi_cmd_continuation(spi_ram_continuation),
        .spi_cmd_pair(spi_ram_pair),
        .spi_addr2(spi_ram_addr2_final),
        .spi_redirect_pending(redirect_pending),

        .access_cmd(ram_access_cmd),
        .access_addr(ram_access_addr),
        .inhibit_refresh(ram_inhibit_refresh),
        .cmd_busy(ram_cmd_busy),
        .access_accept(ram_access_accept),

        .read_buffer(ram_read_buffer),
        .read_buffer_b(ram_read_buffer_b),
        .read_valid_a(ram_read_valid_a),
        .read_valid_b(ram_read_valid_b),
        .read_beats_a(ram_read_beats_a),
        .read_beats_b(ram_read_beats_b),
        .read_busy(ram_read_busy),
        .write_buffer(ram_write_buffer)
    );

    // -------------------------------------------------------------------------
    // 7. USB 2.0 HS Vendor Bulk Transport + Dual-Clock Async FIFOs
    // -------------------------------------------------------------------------
    wire        ulpi_clk_g;
    BUFG ulpi_clk_bufg (
        .I(ulpi_clk),
        .O(ulpi_clk_g)
    );

    wire        usb_rst, usb_hs_mode, usb_configured;
    wire        usb_rx_valid, usb_rx_full;
    wire [7:0]  usb_rx_data;
    wire [11:0] usb_rx_free;

    wire        usb_tx_empty, usb_tx_pop;
    wire [7:0]  usb_tx_data;

    ulpi_usb2_bulk #(
        .VENDOR_ID(16'h1209),
        .PRODUCT_ID(16'h5346),
        .SIM_FAST(USB_SIM_FAST)
    ) usb_i (
        .sys_clk(sys_clk),
        .sys_rst_n(!reset),
        .ulpi_clk(ulpi_clk_g),
        .ulpi_dir(ulpi_dir),
        .ulpi_nxt(ulpi_nxt),
        .ulpi_stp(ulpi_stp),
        .ulpi_rst(ulpi_rst),
        .ulpi_data(ulpi_data),
        .usb_rst_out(usb_rst),
        .usb_hs_mode(usb_hs_mode),
        .usb_configured(usb_configured),
        .rx_valid(usb_rx_valid),
        .rx_data(usb_rx_data),
        .rx_ready(!usb_rx_full),
        .rx_fifo_free(usb_rx_free),
        .tx_valid(!usb_tx_empty),
        .tx_data(usb_tx_data),
        .tx_ready(usb_tx_pop)
    );

    // Coordinate async FIFO resets across both domains (reset or USB bus reset)
    reg [1:0] usb_rst_clk_s = 2'b11;
    always @(posedge clk or posedge reset) begin
        if (reset)
            usb_rst_clk_s <= 2'b11;
        else
            usb_rst_clk_s <= {usb_rst_clk_s[0], usb_rst};
    end
    wire fifo_rst_clk = reset || usb_rst_clk_s[1];

    // Host -> FPGA Async FIFO (60 MHz ulpi_clk -> 100 MHz clk)
    wire       bulk_rx_empty, bulk_rx_pop;
    wire [7:0] bulk_rx_data;

    async_fifo #(.WIDTH(8), .ADDR_BITS(11)) usb_rx_fifo_i (
        .wr_clk(ulpi_clk_g),
        .wr_rst(usb_rst),
        .wr_en(usb_rx_valid),
        .wr_data(usb_rx_data),
        .wr_full(usb_rx_full),
        .wr_free(usb_rx_free),

        .rd_clk(clk),
        .rd_rst(fifo_rst_clk),
        .rd_en(bulk_rx_pop),
        .rd_data(bulk_rx_data),
        .rd_empty(bulk_rx_empty),
        .rd_count()
    );

    // FPGA -> Host Async FIFO (100 MHz clk -> 60 MHz ulpi_clk)
    wire        bulk_tx_full, bulk_tx_strobe;
    wire [7:0]  bulk_tx_data;
    wire [11:0] usb_tx_free;
    reg         usb_tx_ready_r = 1'b0;
    always @(posedge clk) begin
        if (fifo_rst_clk)
            usb_tx_ready_r <= 1'b0;
        else
            usb_tx_ready_r <= (usb_tx_free >= 12'd8);
    end

    async_fifo #(.WIDTH(8), .ADDR_BITS(11)) usb_tx_fifo_i (
        .wr_clk(clk),
        .wr_rst(fifo_rst_clk),
        .wr_en(bulk_tx_strobe),
        .wr_data(bulk_tx_data),
        .wr_full(bulk_tx_full),
        .wr_free(usb_tx_free),

        .rd_clk(ulpi_clk_g),
        .rd_rst(usb_rst),
        .rd_en(usb_tx_pop),
        .rd_data(usb_tx_data),
        .rd_empty(usb_tx_empty),
        .rd_count()
    );

    // -------------------------------------------------------------------------
    // 8. Secondary UART Transport (2 Mbaud @ 99.56 MHz: DIVISOR = 50)
    // -------------------------------------------------------------------------
    wire       uart_txd_ready, uart_rxd_strobe, uart_txd_strobe;
    wire [7:0] uart_rxd, uart_txd;

    uart #(
        .DIVISOR(50),
        .FIFO(256),
        .FREESPACE(16)
    ) uart_i (
        .clk(clk),
        .reset(reset),
        .serial_txd(uart_tx),
        .serial_rxd(uart_rx),
        .txd(uart_txd),
        .txd_strobe(uart_txd_strobe),
        .txd_ready(uart_txd_ready),
        .rxd(uart_rxd),
        .rxd_strobe(uart_rxd_strobe)
    );

    // -------------------------------------------------------------------------
    // 9. SPI Bus Logger
    // -------------------------------------------------------------------------
    wire        log_active, trap_notify_strobe;
    wire [1:0]  trap_notify_index;
    wire [23:0] trap_notify_addr;
    wire        log_fifo_data_available, log_fifo_read_strobe;
    wire [7:0]  log_fifo_read_data;

    logger logger_i (
        .clk(clk),
        .reset(reset),
        .enable(log_active),
        .spi_log_cmd_valid(log_cmd_valid),
        .spi_log_cmd_opcode(log_cmd_opcode),
        .spi_log_addr_valid(log_addr_valid),
        .spi_log_addr(log_addr_out),
        .spi_active(spi_active),
        .spi_log_byte_count(log_byte_count),
        .trap_notify_strobe(trap_notify_strobe),
        .trap_notify_index(trap_notify_index),
        .trap_notify_addr(trap_notify_addr),
        .sd_enable(sd_enable),
        .sd_log_cmd_toggle(sd_log_cmd_toggle),
        .sd_log_is_acmd(sd_log_is_acmd),
        .sd_log_crc_err(sd_log_crc_err),
        .sd_log_cmd_idx(sd_log_cmd_idx),
        .sd_log_cmd_arg(sd_log_cmd_arg),
        .out_data_available(log_fifo_data_available),
        .out_read_data(log_fifo_read_data),
        .out_read_strobe(log_fifo_read_strobe)
    );

    // -------------------------------------------------------------------------
    // 10. NORbert Glue (Protocol 9 + SPI Program/Erase Engine)
    // -------------------------------------------------------------------------
    wire [7:0] glue_led;

    glue #(
        .MAX_BURST_BITS(24),
        .SD_SUPPORTED(ENABLE_SD != 0),
        .SD_MAX_SECTORS(24'd262144)
    ) glue_i (
        .clk(clk),
        .reset(reset),
        .spi_clk(spi_clk_in),

        // UART transport
        .rxd_strobe(uart_rxd_strobe),
        .rxd_data(uart_rxd),
        .txd_ready(uart_txd_ready),
        .txd_strobe(uart_txd_strobe),
        .txd_data(uart_txd),

        // USB 2.0 HS Vendor Bulk transport (wired to NORbert's high-speed FIFO port)
        .ft_bus_reset(usb_rst_clk_s[1]),
        .ft_rx_data_available(!bulk_rx_empty && !usb_rst_clk_s[1]),
        .ft_rx_data(bulk_rx_data),
        .ft_rx_pop(bulk_rx_pop),
        .ft_txd_ready(usb_tx_ready_r),
        .ft_txd_strobe(bulk_tx_strobe),
        .ft_txd_data(bulk_tx_data),

        .sdram_access_cmd(ram_access_cmd),
        .sdram_access_addr(ram_access_addr),
        .sdram_inhibit_refresh(ram_inhibit_refresh),
        .sdram_cmd_busy(ram_cmd_busy),
        .sdram_access_accept(ram_access_accept),
        .sdram_read_buffer(ram_read_buffer),
        .sdram_read_busy(ram_read_busy),
        .sdram_write_buffer(ram_write_buffer),

        .spi_reset(spi_reset_effective),
        .spi_csel(spi_cs_in),
        .spi_cmd_write(spi_write_cmd),
        .spi_write_type(spi_write_type),
        .spi_write_addr(spi_write_addr),
        .spi_write_len(spi_write_len),
        .spi_write_partial(spi_write_partial),
        .spi_write_done(spi_write_done),
        .spi_write_buf_strobe(spi_write_buf_strobe),
        .spi_write_buf_offset(spi_write_buf_offset),
        .spi_write_buf_val(spi_write_buf_val),

        .cfg_jedec_id(cfg_jedec_id),
        .cfg_4byte(cfg_4byte),
        .cfg_chip_erase_bursts(cfg_chip_erase_bursts),
        .cfg_profile(cfg_profile),
        .cfg_erase_wren(cfg_erase_wren),
        .cfg_erase_waddr(cfg_erase_waddr),
        .cfg_erase_wdata(cfg_erase_wdata),
        .cfg_profile_valid(cfg_profile_valid),
        .cfg_profile_epoch(cfg_profile_epoch),
        .sfdp_raddr(sfdp_raddr),
        .sfdp_rdata(sfdp_rdata),

        .spi_running(spi_running),
        .hold_out(hold_out),
        .log_active(log_active),
        .log_fifo_data_available(log_fifo_data_available),
        .log_fifo_read_data(log_fifo_read_data),
        .log_fifo_read_strobe(log_fifo_read_strobe),
        .log_addr_valid_sync(log_addr_valid_pulse_sys),
        .log_addr_sync(log_addr_out[23:0]),
        .spi_active_sync(spi_active_sys[1]),
        .prefetch_underrun(prefetch_underrun),
        .prefetch_thin(prefetch_thin),

        .redirect_active(redirect_active),
        .trap_check_pending(trap_check_pending),
        .redirect_mask(redirect_mask),
        .redirect_base(redirect_base),
        .trap_notify_strobe(trap_notify_strobe),
        .trap_notify_index(trap_notify_index),
        .trap_notify_addr(trap_notify_addr),
        .emulation_mode(emulation_mode),
        .cfg_sd_sectors(cfg_sd_sectors),
        .cfg_sd_readonly(cfg_sd_readonly),
        .cfg_sd_hs_enable(cfg_sd_hs_enable),
        .cfg_sd_fall_launch(cfg_sd_fall_launch),
        .sd_dma_busy(sd_dma_busy),
        .sd_ram_cmd(sd_ram_cmd),
        .sd_ram_addr(sd_ram_addr),
        .sd_ram_data(sd_ram_data),
        .sd_ram_inhibit(sd_ram_inhibit),
        .sd_ram_accept(sd_ram_accept),
        .led(glue_led)
    );

    // -------------------------------------------------------------------------
    // 11. Status LEDs (active-low on Tang Primer 20K Dock)
    //     [0] DDR3 calibrated   [1] USB HS mode    [2] USB configured
    //     [3] Emulation running [4] Target active  [5] SD mode / glue activity
    // -------------------------------------------------------------------------
    reg [1:0] usb_hs_s    = 2'b00;
    reg [1:0] usb_cfg_s   = 2'b00;
    reg [1:0] sd_active_s = 2'b00;
    always @(posedge clk) begin
        usb_hs_s    <= {usb_hs_s[0],    usb_hs_mode};
        usb_cfg_s   <= {usb_cfg_s[0],   usb_configured};
        sd_active_s <= {sd_active_s[0], sd_active};
    end

    assign led = ~{
        emulation_mode ? 1'b1 : glue_led[0],
        spi_active_sys[1] || sd_active_s[1],
        spi_running,
        usb_cfg_s[1],
        usb_hs_s[1],
        ddr_init_done
    };
endmodule
