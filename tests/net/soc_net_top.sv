// The Tang Primer 20K's firmware, network port and host bus, for soc_net.cpp.
// SPI emulation has no master here, and DRAM is an array.
`timescale 1ns/1ps
`default_nettype none

module soc_net_top #(
    parameter integer CLK_HZ       = 99_562_500,
    parameter integer UART_DIVISOR = 864,
    parameter integer DRAM_MIB     = 16
) (
    input  wire       clk, reset,
    input  wire       eth_ref_clk, eth_crs_dv,
    input  wire [1:0] eth_rxd,
    output wire       eth_tx_en,
    output wire [1:0] eth_txd,
    output wire       uart_tx
);
    localparam [23:0] FIRMWARE = 24'h20_0000, WEB_UI = 24'h40_0000;

    wire flash_cs_n, flash_clk, flash_mosi, flash_miso, eth_mdc, eth_mdio;
    flash_rom #(.BASE(FIRMWARE), .BYTES(6 << 20)) flash_i (.*);
    mdio_phy phy_i (.*);

    task automatic load(input string option, input integer at);
        string name;
        integer file, count;
        if (!$value$plusargs({option, "=%s"}, name)) $fatal(1, "missing +%s=FILE", option);
        file = $fopen(name, "rb");
        if (file == 0) $fatal(1, "cannot open %s", name);
        count = $fread(flash_i.mem, file, at);
        if (count == 0) $fatal(1, "%s is empty", name);
        $fclose(file);
    endtask
    initial begin
        for (integer i = 0; i < 6 << 20; i++) flash_i.mem[i] = 8'hff;
        load("firmware", 0);
        load("webui", 32'(WEB_UI - FIRMWARE));
    end

    // What the firmware has never used of its stack
    localparam [7:0] UNUSED = 8'ha5;
    initial for (integer i = 0; i < 4096; i++) soc_i.sram0[i] = UNUSED;
    final begin
        integer unused, most;
        unused = 0;
        most   = 0;
        for (integer i = 0; i < 4096; i++) begin
            unused = soc_i.sram0[i] == UNUSED ? unused + 4 : 0;
            if (unused > most) most = unused;
        end
        $display("%0d bytes of stack were never used", most);
        if (most < 1024) $fatal(1, "FAIL: that is too little");
    end

    wire       rxd_abort, rxd_strobe, rxd_ready, txd_ready, txd_strobe;
    wire [7:0] rxd_data, txd_data;
    wire        rxd_idle;
    wire        card_request, card_save, card_taken, run_written, run_seen;
    wire [23:0] card_sectors;
    wire [31:0] card_status;
    wire        tf_clk, tf_mosi, tf_miso, tf_cs_n, tf_det_n;
    tf_card card_i (.*);
    soc_top #(.FLASH_BASE(FIRMWARE), .CLK_HZ(CLK_HZ), .UART_DIVISOR(UART_DIVISOR)) soc_i (
        .clk(clk), .reset(reset),
        .flash_cs_n(flash_cs_n), .flash_clk(flash_clk), .flash_mosi(flash_mosi), .flash_miso(flash_miso),
        .uart_rx(1'b1), .uart_tx(uart_tx),
        .eth_ref_clk(eth_ref_clk), .eth_crs_dv(eth_crs_dv), .eth_rxd(eth_rxd), .eth_rx_er(1'b0),
        .eth_tx_en(eth_tx_en), .eth_txd(eth_txd), .eth_mdc(eth_mdc), .eth_mdio(eth_mdio),
        .p9_rxd_abort(rxd_abort), .p9_rxd_strobe(rxd_strobe), .p9_rxd_data(rxd_data), .p9_rxd_ready(rxd_ready),
        .p9_txd_ready(txd_ready), .p9_txd_strobe(txd_strobe), .p9_txd_data(txd_data), .p9_rxd_idle(rxd_idle),
        .card_request(card_request), .card_save(card_save), .card_sectors(card_sectors),
        .card_taken(card_taken), .card_status(card_status), .run_written(run_written), .run_seen(run_seen),
        .tf_clk(tf_clk), .tf_mosi(tf_mosi), .tf_miso(tf_miso), .tf_cs_n(tf_cs_n), .tf_det_n(tf_det_n),
        .ddr_status(3'b111), .soc_led());

    localparam integer WORDS = DRAM_MIB << 17;
    wire [1:0]  ram_cmd;
    wire [25:0] ram_addr;
    wire [63:0] ram_wdata;
    wire        spi_running;
    reg  [63:0] dram [0:WORDS-1];
    reg  [63:0] ram_rdata;
    reg         ram_accept = 0, ram_busy = 0;
    always @(posedge clk) begin
        ram_accept <= !ram_busy && ram_cmd != 0;
        ram_busy   <= !ram_busy && ram_cmd != 0;
        if (!ram_busy && ram_cmd == 2'b01) ram_rdata <= dram[ram_addr[2 +: $clog2(WORDS)]];
        if (!ram_busy && ram_cmd == 2'b10) dram[ram_addr[2 +: $clog2(WORDS)]] <= ram_wdata;
    end

    glue #(.DRAM_MIB(DRAM_MIB), .SD_SUPPORTED(1)) glue_i (
        .clk(clk), .reset(reset),
        .rxd_abort(rxd_abort), .rxd_strobe(rxd_strobe), .rxd_data(rxd_data), .rxd_ready(rxd_ready),
        .txd_ready(txd_ready), .txd_strobe(txd_strobe), .txd_data(txd_data), .rxd_idle(rxd_idle),
        .card_request(card_request), .card_save(card_save), .card_sectors(card_sectors),
        .card_taken(card_taken), .card_status(card_status), .run_written(run_written), .run_seen(run_seen),
        .ft_bus_reset(1'b0), .ft_rx_data_available(1'b0), .ft_rx_data(8'h0), .ft_txd_ready(1'b0),
        .sdram_access_cmd(ram_cmd), .sdram_access_addr(ram_addr), .sdram_cmd_busy(ram_busy),
        .sdram_access_accept(ram_accept), .sdram_read_buffer(ram_rdata), .sdram_read_busy(1'b0),
        .sdram_write_buffer(ram_wdata),
        .spi_reset(!spi_running), .spi_running(spi_running), .spi_csel(1'b1), .spi_clk(1'b0),
        .spi_cmd_write(1'b0), .spi_write_type(2'b0), .spi_write_addr(24'h0), .spi_write_len(24'h0),
        .spi_write_partial(1'b0), .spi_write_buf_strobe(1'b0), .spi_write_buf_offset(8'h0),
        .spi_write_buf_val(8'h0), .sfdp_raddr(7'h0), .prefetch_underrun(1'b0), .prefetch_thin(1'b0),
        .log_addr_valid_sync(1'b0), .log_addr_sync(24'h0), .spi_active_sync(1'b0), .log_record(36'h0),
        .sd_dma_busy(1'b0), .sd_ram_req(1'b0), .sd_ram_write(1'b0), .sd_ram_addr(24'h0), .sd_ram_wdata(64'h0));
endmodule
