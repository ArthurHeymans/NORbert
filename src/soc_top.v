/*
 * RISC-V SoC Top-Level (RV32IM + SPI XIP I-Cache + 16 KB SRAM + RMII NIC + Debug UART)
 *
 * Memory Map:
 *   0x0000_0000 .. 0x001F_FFFF : SPI Flash XIP (2 MiB window -> flash 0x200000, 4 KiB I-Cache)
 *   0x1000_0000 .. 0x1000_3FFF : 16 KiB Internal SRAM (4 x 4096 x 8-bit BSRAM)
 *   0x2000_0000 .. 0x2000_00FF : Debug UART (115200 8N1)
 *       0x00 UART_TX   (W: send byte; R: status [0]=tx_ready, [1]=rx_valid)
 *       0x04 UART_RX   (R: [7:0]=byte, [8]=valid; reading pops RX FIFO)
 *       0x08 UART_STAT (R: [0]=tx_ready, [1]=rx_valid)
 *   0x2000_0100 .. 0x2000_01FF : System / Timers / I-Cache Performance Counters
 *       0x00 SYS_CYCLES_LO   (R: 32-bit cycle counter)
 *       0x04 SYS_CYCLES_HI   (R: upper 32-bit cycle counter)
 *       0x08 SYS_ICACHE_HITS (R: I-Cache hit count)
 *       0x0C SYS_ICACHE_MISS (R: I-Cache miss count)
 *       0x10 SYS_LED         (R/W: [3:0] debug LEDs)
 *       0x14 SYS_CLK_HZ      (R: system clock frequency in Hz)
 *       0x18 SYS_DDR_STAT    (R: [0]=init_done, [1]=wl_done, [2]=rc_done)
 *   0x2000_0200 .. 0x2000_02FF : RMII NIC Control / Status / MDIO
 *   0x2000_0300 .. 0x2000_03FF : Zero-Copy Protocol 9 Hardware Streamer
 *   0x2000_0400 .. 0x2000_04FF : TF card SPI master
 *   0x2000_0800 .. 0x2000_0FFF : Firmware mailbox (CMD_FWCALL / CMD_FWSTAT)
 *   0x2000_1000 .. 0x2000_17FF : RMII NIC TX Packet Buffer (2048 B, W)
 *   0x2000_2000 .. 0x2000_27FF : RMII NIC RX Packet Buffer (2048 B, R)
 */
`default_nettype none

module soc_top #(
    parameter [23:0]  FLASH_BASE   = 24'h20_0000,
    parameter integer CLK_HZ       = 99_562_500,
    parameter integer UART_DIVISOR = 864          // 99.5625 MHz / 864 = 115234 baud
) (
    input  wire        clk,
    input  wire        reset,

    // Onboard SPI NOR Flash (XIP)
    output wire        flash_cs_n,
    output wire        flash_clk,
    output wire        flash_mosi,
    input  wire        flash_miso,

    // Debug UART
    input  wire        uart_rx,
    output wire        uart_tx,

    // RMII Ethernet PHY (RTL8201F)
    input  wire        eth_ref_clk,
    input  wire        eth_crs_dv,
    input  wire [1:0]  eth_rxd,
    input  wire        eth_rx_er,
    output wire        eth_tx_en,
    output wire [1:0]  eth_txd,
    output wire        eth_mdc,
    inout  wire        eth_mdio,

    // NORbert glue Port 0 byte stream (zero-copy Protocol 9 bridge)
    output wire        p9_rxd_abort,
    output wire        p9_rxd_strobe,
    output wire [7:0]  p9_rxd_data,
    input  wire        p9_rxd_ready,
    output wire        p9_txd_ready,
    input  wire        p9_txd_strobe,
    input  wire [7:0]  p9_txd_data,
    input  wire        p9_port_idle,

    // DDR3 status diagnostics (optional read-only inputs)
    input  wire [2:0]  ddr_status,

    // Firmware mailbox, host_protocol side
    input  wire        fw_open,
    input  wire [7:0]  fw_op,
    input  wire        fw_wr,
    input  wire [7:0]  fw_wdata,
    input  wire        fw_commit,
    output wire        fw_accept,
    output wire [31:0] fw_status,

    // Dock TF card slot
    output wire        tf_clk,
    output wire        tf_mosi,
    input  wire        tf_miso,
    output wire        tf_cs_n,
    input  wire        tf_det_n,

    // Status output
    output reg  [3:0]  soc_led
);
    // -------------------------------------------------------------------------
    // 1. RV32IM CPU Core
    // -------------------------------------------------------------------------
    wire        ibus_valid, ibus_ready, icache_flush;
    wire [31:0] ibus_addr, ibus_rdata;

    wire        dbus_valid;
    reg         dbus_ready;
    wire [3:0]  dbus_wstrb;
    wire [31:0] dbus_addr, dbus_wdata;
    reg  [31:0] dbus_rdata;

    rv32_cpu #(
        .RESET_PC(32'h0000_0000),
        .ENABLE_TRAPS(0)
    ) cpu_i (
        .clk(clk),
        .reset(reset),
        .ibus_valid(ibus_valid),
        .ibus_ready(ibus_ready),
        .ibus_addr(ibus_addr),
        .ibus_rdata(ibus_rdata),
        .icache_flush(icache_flush),
        .dbus_valid(dbus_valid),
        .dbus_ready(dbus_ready),
        .dbus_wstrb(dbus_wstrb),
        .dbus_addr(dbus_addr),
        .dbus_wdata(dbus_wdata),
        .dbus_rdata(dbus_rdata)
    );

    // -------------------------------------------------------------------------
    // 2. Address Decode
    // -------------------------------------------------------------------------
    wire sel_xip    = (dbus_addr[31:23] == 9'h000);                 // 0x0000_0000 .. 0x007F_FFFF (8 MiB window -> flash 0x200000..0x9FFFFF)
    wire sel_sram   = (dbus_addr[31:14] == 18'h04000);              // 0x1000_0000 .. 0x1000_3FFF (exact 16 KiB SRAM, no aliasing)
    wire sel_uart   = (dbus_addr[31:8]  == 24'h2000_00);            // 0x2000_0000 .. 0x2000_00FF
    wire sel_sys    = (dbus_addr[31:8]  == 24'h2000_01);            // 0x2000_0100 .. 0x2000_01FF
    wire sel_nic    = (dbus_addr[31:8]  == 24'h2000_02);            // 0x2000_0200 .. 0x2000_02FF
    wire sel_p9     = (dbus_addr[31:8]  == 24'h2000_03);            // 0x2000_0300 .. 0x2000_03FF
    wire sel_tf     = (dbus_addr[31:8]  == 24'h2000_04);            // 0x2000_0400 .. 0x2000_04FF
    wire sel_mbox   = (dbus_addr[31:11] == 21'h04_0001);            // 0x2000_0800 .. 0x2000_0FFF
    wire sel_txbuf  = (dbus_addr[31:11] == 21'h0400_02);            // 0x2000_1000 .. 0x2000_17FF
    wire sel_rxbuf  = (dbus_addr[31:11] == 21'h0400_04);            // 0x2000_2000 .. 0x2000_27FF

    wire dbus_is_write = (dbus_wstrb != 4'b0000);

    // -------------------------------------------------------------------------
    // 3. SPI XIP Controller + 4 KiB Direct-Mapped I-Cache
    // -------------------------------------------------------------------------
    wire        xip_dbus_ready;
    wire [31:0] xip_dbus_rdata;
    wire [31:0] icache_hits, icache_misses;

    spi_xip_icache #(
        .FLASH_BASE(FLASH_BASE)
    ) xip_i (
        .clk(clk),
        .reset(reset),
        .flush(icache_flush),
        .ibus_valid(ibus_valid),
        .ibus_ready(ibus_ready),
        .ibus_addr(ibus_addr[22:0]),
        .ibus_rdata(ibus_rdata),
        .dbus_valid(dbus_valid && sel_xip && !dbus_is_write && !dbus_ready && !xip_dbus_ready),
        .dbus_ready(xip_dbus_ready),
        .dbus_addr(dbus_addr[22:0]),
        .dbus_rdata(xip_dbus_rdata),
        .stat_hits(icache_hits),
        .stat_misses(icache_misses),
        .flash_cs_n(flash_cs_n),
        .flash_clk(flash_clk),
        .flash_mosi(flash_mosi),
        .flash_miso(flash_miso)
    );

    // -------------------------------------------------------------------------
    // 4. 16 KiB Internal SRAM (4 byte-lane RAMs of 4096 x 8 = 8 BSRAMs)
    // -------------------------------------------------------------------------
    reg [7:0] sram0 [0:4095];
    reg [7:0] sram1 [0:4095];
    reg [7:0] sram2 [0:4095];
    reg [7:0] sram3 [0:4095];

    wire [11:0] sram_addr = dbus_addr[13:2];
    reg  [7:0]  sram_q0, sram_q1, sram_q2, sram_q3;

    always @(posedge clk) begin
        if (dbus_valid && sel_sram && !dbus_ready) begin
            if (dbus_wstrb[0]) sram0[sram_addr] <= dbus_wdata[7:0];
            if (dbus_wstrb[1]) sram1[sram_addr] <= dbus_wdata[15:8];
            if (dbus_wstrb[2]) sram2[sram_addr] <= dbus_wdata[23:16];
            if (dbus_wstrb[3]) sram3[sram_addr] <= dbus_wdata[31:24];
        end
        sram_q0 <= sram0[sram_addr];
        sram_q1 <= sram1[sram_addr];
        sram_q2 <= sram2[sram_addr];
        sram_q3 <= sram3[sram_addr];
    end
    wire [31:0] sram_rdata = {sram_q3, sram_q2, sram_q1, sram_q0};

    // -------------------------------------------------------------------------
    // 5. Debug UART (115200 8N1) + Small RX FIFO (64 bytes)
    // -------------------------------------------------------------------------
    wire       uart_txd_ready;
    wire [7:0] uart_rxd_byte;
    wire       uart_rxd_strobe;
    reg        uart_txd_strobe;
    reg  [7:0] uart_txd_data;

    uart #(
        .DIVISOR(UART_DIVISOR),
        .FIFO(256),
        .FREESPACE(4)
    ) dbg_uart_i (
        .clk(clk),
        .reset(reset),
        .serial_txd(uart_tx),
        .serial_rxd(uart_rx),
        .txd(uart_txd_data),
        .txd_strobe(uart_txd_strobe),
        .txd_ready(uart_txd_ready),
        .rxd(uart_rxd_byte),
        .rxd_strobe(uart_rxd_strobe)
    );

    // Simple 64-byte UART RX ring buffer
    reg [7:0] rx_fifo_mem [0:63];
    reg [5:0] rx_fifo_wr, rx_fifo_rd;
    wire      rx_fifo_empty = (rx_fifo_wr == rx_fifo_rd);
    wire      rx_fifo_full  = ((rx_fifo_wr + 6'd1) == rx_fifo_rd);
    reg       rx_fifo_pop;
    wire [7:0] rx_fifo_head = rx_fifo_mem[rx_fifo_rd];

    always @(posedge clk) begin
        if (reset) begin
            rx_fifo_wr <= 6'd0;
            rx_fifo_rd <= 6'd0;
        end else begin
            if (uart_rxd_strobe && !rx_fifo_full) begin
                rx_fifo_mem[rx_fifo_wr] <= uart_rxd_byte;
                rx_fifo_wr              <= rx_fifo_wr + 6'd1;
            end
            if (rx_fifo_pop && !rx_fifo_empty) begin
                rx_fifo_rd <= rx_fifo_rd + 6'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 6. RMII Ethernet NIC + Zero-Copy Protocol 9 Hardware Streamer
    // -------------------------------------------------------------------------
    reg         bus_wait_cycle;
    wire [31:0] nic_reg_rdata;
    wire [31:0] nic_rxbuf_rdata;
    wire [31:0] p9_reg_rdata;

    wire        rx_dma_active;
    wire [8:0]  rx_dma_addr;
    wire        tx_dma_we;
    wire [3:0]  tx_dma_wstrb;
    wire [8:0]  tx_dma_addr;
    wire [31:0] tx_dma_wdata;

    rmii_nic nic_i (
        .clk(clk),
        .reset(reset),
        .eth_ref_clk(eth_ref_clk),
        .eth_crs_dv(eth_crs_dv),
        .eth_rxd(eth_rxd),
        .eth_rx_er(eth_rx_er),
        .eth_tx_en(eth_tx_en),
        .eth_txd(eth_txd),
        .eth_mdc(eth_mdc),
        .eth_mdio(eth_mdio),
        .reg_valid(dbus_valid && sel_nic && !dbus_ready && !bus_wait_cycle),
        .reg_wstrb(dbus_wstrb),
        .reg_addr(dbus_addr[5:0]),
        .reg_wdata(dbus_wdata),
        .reg_rdata(nic_reg_rdata),
        .txbuf_we(dbus_valid && sel_txbuf && dbus_is_write && !dbus_ready),
        .txbuf_wstrb(dbus_wstrb),
        .txbuf_addr(dbus_addr[10:2]),
        .txbuf_wdata(dbus_wdata),
        .tx_dma_we(tx_dma_we),
        .tx_dma_wstrb(tx_dma_wstrb),
        .tx_dma_addr(tx_dma_addr),
        .tx_dma_wdata(tx_dma_wdata),
        .rx_dma_active(rx_dma_active),
        .rx_dma_addr(rx_dma_addr),
        .rxbuf_addr(dbus_addr[10:2]),
        .rxbuf_rdata(nic_rxbuf_rdata)
    );

    eth_p9_bridge p9_bridge_i (
        .clk(clk),
        .reset(reset),
        .reg_valid(dbus_valid && sel_p9 && !dbus_ready && !bus_wait_cycle),
        .reg_wstrb(dbus_wstrb),
        .reg_addr(dbus_addr[4:0]),
        .reg_wdata(dbus_wdata),
        .reg_rdata(p9_reg_rdata),
        .rx_dma_active(rx_dma_active),
        .rx_dma_word_addr(rx_dma_addr),
        .rx_dma_rdata(nic_rxbuf_rdata),
        .tx_dma_we(tx_dma_we),
        .tx_dma_wstrb(tx_dma_wstrb),
        .tx_dma_word_addr(tx_dma_addr),
        .tx_dma_wdata(tx_dma_wdata),
        .p9_rxd_abort(p9_rxd_abort),
        .p9_rxd_strobe(p9_rxd_strobe),
        .p9_rxd_data(p9_rxd_data),
        .p9_rxd_ready(p9_rxd_ready),
        .p9_txd_ready(p9_txd_ready),
        .p9_txd_strobe(p9_txd_strobe),
        .p9_txd_data(p9_txd_data),
        .p9_port_idle(p9_port_idle)
    );

    wire [31:0] tf_reg_rdata;

    tf_spi tf_spi_i (
        .clk(clk),
        .reset(reset),
        .reg_valid(dbus_valid && sel_tf && !dbus_ready && !bus_wait_cycle),
        .reg_wstrb(dbus_wstrb),
        .reg_addr(dbus_addr[3:0]),
        .reg_wdata(dbus_wdata),
        .reg_rdata(tf_reg_rdata),
        .tf_clk(tf_clk),
        .tf_mosi(tf_mosi),
        .tf_miso(tf_miso),
        .tf_cs_n(tf_cs_n),
        .tf_det_n(tf_det_n)
    );

    wire [31:0] mbox_reg_rdata;

    fw_mailbox mbox_i (
        .clk(clk),
        .reset(reset),
        .reg_valid(dbus_valid && sel_mbox && !dbus_ready && !bus_wait_cycle),
        .reg_wstrb(dbus_wstrb),
        .reg_addr(dbus_addr[10:0]),
        .reg_wdata(dbus_wdata),
        .reg_rdata(mbox_reg_rdata),
        .host_open(fw_open),
        .host_op(fw_op),
        .host_wr(fw_wr),
        .host_wdata(fw_wdata),
        .host_commit(fw_commit),
        .host_accept(fw_accept),
        .host_status(fw_status)
    );

    // -------------------------------------------------------------------------
    // 7. System Timer & Bus Response Mux
    // -------------------------------------------------------------------------
    reg [63:0] sys_cycles;
    always @(posedge clk) begin
        if (reset)
            sys_cycles <= 64'd0;
        else
            sys_cycles <= sys_cycles + 64'd1;
    end

    always @(posedge clk) begin
        uart_txd_strobe <= 1'b0;
        rx_fifo_pop     <= 1'b0;
        dbus_ready      <= 1'b0;

        if (reset) begin
            soc_led        <= 4'd0;
            bus_wait_cycle <= 1'b0;
            uart_txd_data  <= 8'd0;
            dbus_rdata     <= 32'd0;
        end else if (dbus_valid && !dbus_ready) begin
            if (sel_xip) begin
                if (dbus_is_write) begin
                    // Ignore writes to read-only XIP flash
                    dbus_ready <= 1'b1;
                    dbus_rdata <= 32'd0;
                end else if (xip_dbus_ready) begin
                    dbus_ready <= 1'b1;
                    dbus_rdata <= xip_dbus_rdata;
                end
            end else if (sel_sram) begin
                // 1-cycle synchronous BSRAM access
                if (!bus_wait_cycle) begin
                    bus_wait_cycle <= 1'b1;
                end else begin
                    bus_wait_cycle <= 1'b0;
                    dbus_ready     <= 1'b1;
                    dbus_rdata     <= sram_rdata;
                end
            end else if (sel_rxbuf) begin
                // 1-cycle synchronous BSRAM read from NIC RX buffer
                if (!bus_wait_cycle) begin
                    bus_wait_cycle <= 1'b1;
                end else begin
                    bus_wait_cycle <= 1'b0;
                    dbus_ready     <= 1'b1;
                    dbus_rdata     <= nic_rxbuf_rdata;
                end
            end else if (sel_txbuf) begin
                // Single-cycle write to NIC TX buffer
                dbus_ready <= 1'b1;
                dbus_rdata <= 32'd0;
            end else if (sel_nic) begin
                // 1-cycle registered read/write to NIC registers
                if (!bus_wait_cycle) begin
                    bus_wait_cycle <= 1'b1;
                end else begin
                    bus_wait_cycle <= 1'b0;
                    dbus_ready     <= 1'b1;
                    dbus_rdata     <= nic_reg_rdata;
                end
            end else if (sel_p9) begin
                // 1-cycle registered read/write to Protocol 9 bridge registers
                if (!bus_wait_cycle) begin
                    bus_wait_cycle <= 1'b1;
                end else begin
                    bus_wait_cycle <= 1'b0;
                    dbus_ready     <= 1'b1;
                    dbus_rdata     <= p9_reg_rdata;
                end
            end else if (sel_tf || sel_mbox) begin
                // 1-cycle registered read/write to TF SPI or mailbox registers
                if (!bus_wait_cycle) begin
                    bus_wait_cycle <= 1'b1;
                end else begin
                    bus_wait_cycle <= 1'b0;
                    dbus_ready     <= 1'b1;
                    dbus_rdata     <= sel_tf ? tf_reg_rdata : mbox_reg_rdata;
                end
            end else if (sel_uart) begin
                dbus_ready <= 1'b1;
                if (dbus_is_write) begin
                    if (dbus_addr[3:2] == 2'd0) begin
                        uart_txd_data   <= dbus_wdata[7:0];
                        uart_txd_strobe <= 1'b1;
                    end
                    dbus_rdata <= 32'd0;
                end else begin
                    case (dbus_addr[3:2])
                        2'd0, 2'd2: dbus_rdata <= {30'd0, !rx_fifo_empty, uart_txd_ready};
                        2'd1: begin
                            dbus_rdata <= {23'd0, !rx_fifo_empty, rx_fifo_head};
                            if (!rx_fifo_empty)
                                rx_fifo_pop <= 1'b1;
                        end
                        default: dbus_rdata <= 32'd0;
                    endcase
                end
            end else if (sel_sys) begin
                dbus_ready <= 1'b1;
                if (dbus_is_write) begin
                    if (dbus_addr[4:2] == 3'd4)
                        soc_led <= dbus_wdata[3:0];
                    dbus_rdata <= 32'd0;
                end else begin
                    case (dbus_addr[4:2])
                        3'd0: dbus_rdata <= sys_cycles[31:0];
                        3'd1: dbus_rdata <= sys_cycles[63:32];
                        3'd2: dbus_rdata <= icache_hits;
                        3'd3: dbus_rdata <= icache_misses;
                        3'd4: dbus_rdata <= {28'd0, soc_led};
                        3'd5: dbus_rdata <= CLK_HZ;
                        3'd6: dbus_rdata <= {29'd0, ddr_status};
                        default: dbus_rdata <= 32'd0;
                    endcase
                end
            end else begin
                // Unmapped address
                dbus_ready <= 1'b1;
                dbus_rdata <= 32'hDEAD_BEEF;
            end
        end else begin
            bus_wait_cycle <= 1'b0;
        end
    end
endmodule
