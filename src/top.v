/*
 * Tang Primer 25K SPI Flash Emulator
 * 
 * Ported from Tang Nano 20K version. Uses external SDRAM module on dock
 * with two W9825G6KH chips (64MB total) via 16-bit shared bus.
 *
 * Pin assignments live in tangprimer25k.cst (authoritative):
 *   PMOD 1 top:    G11 = CS     D11 = CLK    B11 = IO0    C11 = IO1
 *   PMOD 1 bottom: G10 = IO2    D10 = IO3    B10 = POWER  C10 = Debug
 *   PMOD 2 top:    A11 = RXF#   E11 = TXE#   K11 = RD#    L5  = WR#
 *   PMOD 3:        FT245 D[7:0] = H5 H8 G7 F5 H7 G8 G5 J5
 * (FT2232H Channel A in async 245 FIFO mode, EEPROM set to "245 FIFO".)
 *
 * Emulated flash chip is configured at runtime via the serial
 * CHIPCONFIG command (defaults to Winbond W25Q64FV 8MB).
 */
`default_nettype none

module top(
    input wire clk_50mhz,         // 50MHz crystal oscillator
    
    // LED
    output wire led,              // Active low LED (single LED on core board)
    
    // UART via FTDI debugger on dock
    input wire uart_rx,           // FPGA receives from FTDI
    output wire uart_tx,          // FPGA transmits to FTDI
    
    // SPI flash emulation interface (PMOD J5)
    input wire spi_cs_pin,        // Active low chip select
    input wire spi_clk_pin,       // SPI clock from master
    inout wire spi_mosi_pin,      // IO0: MOSI / bidirectional in dual/quad mode
    inout wire spi_miso_pin,      // IO1: MISO / bidirectional in dual/quad mode
    inout wire spi_io2_pin,       // IO2: /WP / bidirectional in quad mode
    inout wire spi_io3_pin,       // IO3: /HOLD / bidirectional in quad mode
    input wire spi_power_pin,     // Power detection
    output wire spi_debug_pin,    // Debug output
    
    // FT245 asynchronous FIFO interface (FT2232H Channel A)
    inout wire [7:0] ft_data,     // Bidirectional data bus D[7:0]
    input wire ft_rxf_n,          // RX FIFO not empty (active low)
    input wire ft_txe_n,          // TX FIFO not full  (active low)
    output wire ft_rd_n,          // Read strobe  (active low)
    output wire ft_wr_n,          // Write strobe (active low)
    
    // External SDRAM interface (via dock 40-pin connector)
    output wire        O_sdram_clk,
    output wire        O_sdram_cs_n,    // Single CS: LOW=chip0, HIGH=chip1
    output wire        O_sdram_cas_n,
    output wire        O_sdram_ras_n,
    output wire        O_sdram_wen_n,
    output wire [12:0] O_sdram_addr,
    output wire [1:0]  O_sdram_ba,
    output wire [1:0]  O_sdram_dqm,
    inout wire [15:0]  IO_sdram_dq
);

    // -----------------------------------------------------------
    // Clock and Reset
    // -----------------------------------------------------------
    
    wire clk_133;
    wire clk_133_sdram;  // Dedicated PLL output for SDRAM clock (phase-shifted)
    wire aux_clk;        // Phase-shifted clock for SDRAM read capture
    wire pll_locked;
    
    // Reset logic - active for ~1ms after PLL lock
    reg [16:0] reset_cnt = 0;
    wire reset = !reset_cnt[16];
    
    always @(posedge clk_133) begin
        if (!pll_locked)
            reset_cnt <= 0;
        else if (!reset_cnt[16])
            reset_cnt <= reset_cnt + 1;
    end
    
    // PLL: 50MHz -> 120MHz (main) + 120MHz (SDRAM clock) + 120MHz (aux/read capture)
    // CRITICAL: SDRAM clock uses a SEPARATE PLL output with PE_COARSE=9 phase shift.
    // IODELAY does not work for clock outputs on this device (GW5A), so all clock
    // phase adjustment is done via PLL PE_COARSE parameters instead.
    pll pll_i(
        .clkin(clk_50mhz),
        .clkout(clk_133),
        .clkout_sdram(clk_133_sdram),
        .clkoutp(aux_clk),
        .locked(pll_locked)
    );
    
    wire clk = clk_133;
    
    // SDRAM clock output: use PE_COARSE=9 on dedicated PLL output (no inversion)
    // Ideal offset: +7.5ns (324 degrees), not a board-level setup guarantee.
    assign O_sdram_clk = clk_133_sdram;
    
    // -----------------------------------------------------------
    // SDRAM Data Bus Handling
    // -----------------------------------------------------------
    
    wire [63:0] sdram_read_buffer;
    wire [63:0] sdram_read_buffer_b;
    wire sdram_read_valid_a;
    wire sdram_read_valid_b;
    wire [3:0] sdram_read_beats_a, sdram_read_beats_b;
    wire sdram_read_busy;
    wire [63:0] sdram_write_buffer;
    
    // Internal signals for SDRAM controller
    wire [12:0] sdram_addr;
    wire [1:0] sdram_dqm;
    wire [1:0] sdram_ba;
    wire sdram_cs_n;
    wire sdram_ras_n;
    wire sdram_cas_n;
    wire sdram_we_n;
    
    // Connect to SDRAM interface signals
    assign O_sdram_cs_n = sdram_cs_n;
    assign O_sdram_cas_n = sdram_cas_n;
    assign O_sdram_ras_n = sdram_ras_n;
    assign O_sdram_wen_n = sdram_we_n;
    assign O_sdram_addr = sdram_addr;
    assign O_sdram_ba = sdram_ba;
    assign O_sdram_dqm = sdram_dqm;
    
    // -----------------------------------------------------------
    // SPI Interface (dual IO capable)
    // -----------------------------------------------------------
    
    // SPI input signals
    //
    // Use raw CS for transaction framing. The previous four-sample debounce
    // was an FT4222/quad-transfer workaround, but it delayed both CS edges by
    // roughly 40 ns and could lose the beginning of tightly-timed commands.
    // Output enables are also gated with raw CS below, so bus release remains
    // immediate on deassertion.
    wire spi_cs_in = spi_cs_pin;
    wire spi_clk_in = spi_clk_pin;
    wire spi_power_in = spi_power_pin;
    
    // Bidirectional IO signals from spi_trx
    wire spi_io0_out;   // IO0 output data (active in dual/quad read)
    wire spi_io0_oe;    // IO0 output enable
    wire spi_io1_out;   // IO1 output data (MISO in single, IO1 in dual/quad)
    wire spi_io1_oe;    // IO1 output enable
    wire spi_io2_out;   // IO2 output data (active in quad read)
    wire spi_io2_oe;    // IO2 output enable
    wire spi_io3_out;   // IO3 output data (active in quad read)
    wire spi_io3_oe;    // IO3 output enable
    wire spi_debug_out;
    
    // Set to 1 to bypass power detection (for use without the power pin
    // connected). It then neither holds spi_trx in reset nor gates the
    // output drivers; the pin has a pull-down and would otherwise keep
    // every output disabled.
    localparam BYPASS_POWER_DETECT = 1;
    wire spi_power_present = BYPASS_POWER_DETECT ? 1'b1 : spi_power_in;

    // IO0 (MOSI pin): input normally, output during dual/quad read data phase
    wire spi_active_out = !spi_cs_pin && spi_power_present;
    assign spi_mosi_pin = (spi_io0_oe && spi_active_out) ? spi_io0_out : 1'bz;
    wire spi_io0_in = spi_mosi_pin;
    
    // IO1 (MISO pin): output during single-mode reads and dual/quad read data phase
    assign spi_miso_pin = (spi_io1_oe && spi_active_out) ? spi_io1_out : 1'bz;
    wire spi_io1_in = spi_miso_pin;
    
    // IO2 (/WP pin): input normally, output during quad read data phase
    assign spi_io2_pin = (spi_io2_oe && spi_active_out) ? spi_io2_out : 1'bz;
    wire spi_io2_in = spi_io2_pin;
    
    // IO3 (/HOLD pin): input normally, output during quad read data phase.
    // When hold_out is asserted, IO3 is driven LOW continuously to keep
    // the target flash in hold state (mutually exclusive with quad I/O).
    //
    // Keep the 1'bz in the outermost mux: Yosys only infers a tristate
    // buffer there, and otherwise turns the pin into a plain output.
    wire hold_out;
    wire spi_io3_drive = hold_out || (spi_io3_oe && spi_active_out);
    assign spi_io3_pin = spi_io3_drive ? (spi_io3_out && !hold_out) : 1'bz;
    wire spi_io3_in = spi_io3_pin;
    
    assign spi_debug_pin = spi_debug_out;
    
    // SPI power detection and reset logic
    reg [1:0] spi_power_reg;
    reg spi_reset = 1;
    reg [16:0] spi_reset_count = 0;
    
    wire power_ok = BYPASS_POWER_DETECT ? 1'b1 : spi_power_reg[1];
    
    always @(posedge clk) begin
        spi_power_reg <= {spi_power_reg[0], spi_power_in};
        
        if (!reset && power_ok) begin
            if (spi_reset && spi_reset_count[16]) begin
                spi_reset <= 0;
                spi_reset_count <= 0;
            end else
                spi_reset_count <= spi_reset_count + 1;
        end else begin
            spi_reset <= 1;
            spi_reset_count <= 0;
        end
    end

    // Effective SPI reset: also held high whenever the host has stopped
    // emulation via the serial STOP command (spi_running=0).  This keeps
    // spi_trx fully in reset so the SPI pins are ignored, and is also
    // fed back into glue.v so its serial_gate stops depending on SPI pin
    // state -- guaranteeing the host can always reach the FPGA over
    // UART/FT245 regardless of whether a target board is connected.
    wire spi_running;
    wire spi_reset_effective = spi_reset || !spi_running;
    
    // -----------------------------------------------------------
    // SPI Transceiver
    // -----------------------------------------------------------
    
    wire spi_active;
    // Sticky-until-read by glue, so the fast read path's health is
    // observable from the host instead of only inside simulation.
    wire prefetch_underrun;
    wire prefetch_thin;
    wire spi_ram_inhibit_refresh;
    wire spi_ram_activate;
    wire spi_ram_read;
    wire spi_ram_continuation;
    wire spi_ram_post_toggle;
    wire [23:0] spi_ram_addr;    // 24-bit burst address (25K uses [22:0])
    wire [1:0] spi_ram_word;
    wire spi_ram_pair;
    wire [23:0] spi_ram_addr2;   // Second burst, fetched by the controller
    
    wire spi_write_cmd;
    wire [1:0] spi_write_type;  // 00=page program, 01=erase, 10=AAI RMW
    wire [23:0] spi_write_addr;  // 24-bit
    wire [23:0] spi_write_len;
    wire spi_write_partial;
    wire spi_write_done;
    
    wire spi_write_buf_strobe;
    wire [7:0] spi_write_buf_offset;
    wire [7:0] spi_write_buf_val;
    
    // Structured logging signals (SPI clock domain)
    wire log_cmd_valid;
    wire [7:0] log_cmd_opcode;
    wire log_addr_valid;
    wire log_addr_toggle;
    wire [31:0] log_addr_out;
    wire [23:0] log_byte_count;
    
    // Chip configuration wires (glue -> spi_trx)
    wire [23:0] cfg_jedec_id;
    wire cfg_4byte;
    wire [23:0] cfg_chip_erase_bursts;
    wire [459:0] cfg_profile;
    wire cfg_erase_wren;
    wire [4:0] cfg_erase_waddr;
    wire [51:0] cfg_erase_wdata;
    wire cfg_profile_valid;
    wire [31:0] cfg_profile_epoch;
    
    // SFDP table read interface (spi_trx -> glue -> spi_trx)
    wire [6:0] sfdp_raddr;
    wire [7:0] sfdp_rdata;
    
    spi_trx spi_trx_i (
        .clk(clk),
        
        .spi_clk(spi_clk_in),
        .spi_reset(spi_reset_effective),
        .spi_csel(spi_cs_in),
        .spi_io0_in(spi_io0_in),
        .spi_io0_out(spi_io0_out),
        .spi_io0_oe(spi_io0_oe),
        .spi_io1_in(spi_io1_in),
        .spi_io1_out(spi_io1_out),
        .spi_io1_oe(spi_io1_oe),
        .spi_io2_in(spi_io2_in),
        .spi_io2_out(spi_io2_out),
        .spi_io2_oe(spi_io2_oe),
        .spi_io3_in(spi_io3_in),
        .spi_io3_out(spi_io3_out),
        .spi_io3_oe(spi_io3_oe),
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
        .ram_read_buffer(sdram_read_buffer),
        .ram_read_buffer_b(sdram_read_buffer_b),
        .ram_read_valid_a(sdram_read_valid_a),
        .ram_read_valid_b(sdram_read_valid_b),
        .ram_read_beats_a(sdram_read_beats_a),
        .ram_read_beats_b(sdram_read_beats_b),
        .ram_read_busy(sdram_read_busy),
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
        .cfg_erase_wren(cfg_erase_wren), .cfg_erase_waddr(cfg_erase_waddr),
        .cfg_erase_wdata(cfg_erase_wdata),
        
        .cfg_jedec_id(cfg_jedec_id),
        .cfg_4byte(cfg_4byte),
        .cfg_chip_erase_bursts(cfg_chip_erase_bursts),
        .cfg_profile(cfg_profile), .cfg_profile_valid(cfg_profile_valid),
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
    
    // -----------------------------------------------------------
    // Logging signal synchronization (SPI -> system clock domain)
    //
    // The glue module needs synchronized versions of log_addr_valid
    // and spi_active to perform TOCTOU trap checks.  spi_trx signals
    // are in the SPI clock domain; these 2-FF synchronizers bring
    // them into the system clock domain with edge detection in glue.
    // -----------------------------------------------------------
    
    // spi_trx captures the address and toggles its event on the FINAL
    // address bit, without waiting another SPI edge. That head start is
    // needed for no-dummy reads near the end of a burst: their next
    // ACTIVATE can be posted on the very first data clock.
    reg [2:0] log_addr_toggle_sys;
    reg [1:0] spi_active_sys;
    
    always @(posedge clk) begin
        log_addr_toggle_sys <= {log_addr_toggle_sys[1:0], log_addr_toggle};
        spi_active_sys      <= {spi_active_sys[0], spi_active};
    end

    // The SPI-side address is held stable before its synchronized toggle
    // arrives. Glue captures that payload on the event edge itself;
    // re-latching here on that same edge would give glue the PREVIOUS address.

    wire log_addr_valid_pulse_sys = log_addr_toggle_sys[2] != log_addr_toggle_sys[1];
    // Trap decision not final: the event cycle plus glue's comparison
    // cycle. Only system-domain flops, so it is a shallow dispatch input.
    wire trap_check_pending;
    wire redirect_pending = log_addr_valid_pulse_sys || trap_check_pending;
    
    // -----------------------------------------------------------
    // TOCTOU Address Redirect Mux
    //
    // Transparently transforms the SPI SDRAM address when a TOCTOU
    // trap is active.  The redirect uses a bitwise mux controlled
    // by the trap mask:
    //   new_addr = (redirect_base & redirect_mask) |
    //              (original_addr & ~redirect_mask)
    //
    // The first SDRAM burst always uses the original address. The SPI
    // engine marks subsequent requests explicitly, so a trap completing
    // between a delayed initial ACTIVATE and READ cannot mix an original
    // row/bank with a replacement column. Subsequent requests are held in
    // the controller while the trap decision for the transaction's address
    // is still pending (redirect_pending), so even the earliest lookahead
    // (offset-7 reads post one SPI clock after the address) is redirected
    // and its ACTIVATE and READ see the same decision.
    // -----------------------------------------------------------
    
    wire redirect_active;
    wire [23:0] redirect_mask;
    wire [23:0] redirect_base;
    
    wire [23:0] spi_ram_addr_final = (redirect_active && spi_ram_continuation) ?
        ((redirect_base & redirect_mask) | (spi_ram_addr & ~redirect_mask)) :
        spi_ram_addr;
    // The pair burst is always a subsequent burst. The controller holds it
    // while redirect_pending, like a lookahead ACTIVATE.
    wire [23:0] spi_ram_addr2_final = redirect_active ?
        ((redirect_base & redirect_mask) | (spi_ram_addr2 & ~redirect_mask)) :
        spi_ram_addr2;
    
    // -----------------------------------------------------------
    // SDRAM Controller
    // -----------------------------------------------------------
    
    wire [1:0] sdram_access_cmd;
    wire [25:0] sdram_access_addr;   // 26-bit for serial path (25K uses [24:0])
    wire sdram_inhibit_refresh;
    wire sdram_cmd_busy;
    wire sdram_access_accept;
    
    // One transition per SCK period: the 120 MHz system clock can
    // observe it even when both SCK half-periods are shorter than a cycle.
    reg spi_activity_toggle = 0;
    always @(posedge spi_clk_in)
        spi_activity_toggle <= ~spi_activity_toggle;

    sdram #(
        .CLK_FREQ_MHZ(120),
        .BURST_LEN(4)
    ) sdram_i (
        .clk(clk),
        .aux_clk(aux_clk),
        .reset(reset),
        
        // Physical interface
        .ba_o(sdram_ba),
        .a_o(sdram_addr),
        .cs_o(sdram_cs_n),
        .ras_o(sdram_ras_n),
        .cas_o(sdram_cas_n),
        .we_o(sdram_we_n),
        .dqm_o(sdram_dqm),
        .dq_io(IO_sdram_dq),
        
        // SPI fast-path control (address passes through TOCTOU redirect mux)
        .spi_active(spi_active),
        .spi_activity_toggle(spi_activity_toggle),
        .spi_inhibit_refresh(spi_ram_inhibit_refresh),
        .spi_cmd_activate(spi_ram_activate),
        .spi_cmd_read(spi_ram_read),
        .spi_addr(spi_ram_addr_final[22:0]),
        .spi_cmd_post_toggle(spi_ram_post_toggle),
        .spi_cmd_continuation(spi_ram_continuation),
        .spi_word(spi_ram_word),
        .spi_cmd_pair(spi_ram_pair),
        .spi_addr2(spi_ram_addr2_final[22:0]),
        .spi_redirect_pending(redirect_pending),
        
        // Serial path control
        .access_cmd(sdram_access_cmd),
        .access_addr(sdram_access_addr[24:0]),
        .inhibit_refresh(sdram_inhibit_refresh),
        .cmd_busy(sdram_cmd_busy),
        .access_accept(sdram_access_accept),
        
        .read_buffer(sdram_read_buffer),
        .read_buffer_b(sdram_read_buffer_b),
        .read_valid_a(sdram_read_valid_a),
        .read_valid_b(sdram_read_valid_b),
        .read_beats_a(sdram_read_beats_a),
        .read_beats_b(sdram_read_beats_b),
        .read_busy(sdram_read_busy),
        
        .write_buffer(sdram_write_buffer)
    );
    
    // -----------------------------------------------------------
    // UART Interface
    // -----------------------------------------------------------
    
    wire uart_txd_ready;
    wire uart_rxd_strobe;
    wire [7:0] uart_rxd;
    
    // UART for 2 Mbaud at 120MHz: 120MHz / 2M = 60
    // DIVISOR must be divisible by 4 (uart_rx uses DIVISOR/4 for 4x oversampling)
    // Note: 3 Mbaud (DIVISOR=40) is achievable at 120MHz but the Sipeed
    // BL702 USB debugger on the dock can't sustain it for multi-byte reads.
    wire [7:0] uart_txd;
    wire uart_txd_strobe;
    uart #(
        .DIVISOR(60),
        .FIFO(256),
        .FREESPACE(16)
    ) uart_i(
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
    
    // -----------------------------------------------------------
    // FT245 Interface (FT2232H async FIFO)
    // -----------------------------------------------------------

    wire ft_txd_ready;
    wire [7:0] ft_txd;
    wire ft_txd_strobe;
    wire ft_rxd_strobe_raw;
    wire [7:0] ft_rxd_raw;
    wire ft_rxfifo_space;

    ft245 ft245_i(
        .clk(clk),
        .reset(reset),
        .ft_data(ft_data),
        .ft_rxf_n(ft_rxf_n),
        .ft_txe_n(ft_txe_n),
        .ft_rd_n(ft_rd_n),
        .ft_wr_n(ft_wr_n),
        .rxd(ft_rxd_raw),
        .rxd_strobe(ft_rxd_strobe_raw),
        .rxd_ready(ft_rxfifo_space),
        .txd(ft_txd),
        .txd_strobe(ft_txd_strobe),
        .txd_ready(ft_txd_ready)
    );
    
    // -----------------------------------------------------------
    // Logger Module
    //
    // The logger captures SPI transaction events into its internal 512-
    // byte ring FIFO.  Glue drains the FIFO on CMD_LOGPOLL requests from
    // the host, so logging never commandeers the UART or FT245 TX path
    // and coexists cleanly with any other protocol traffic on either
    // transport (no active-port mux is needed).
    // -----------------------------------------------------------

    wire log_active;
    wire trap_notify_strobe;
    wire [1:0] trap_notify_index;
    wire [23:0] trap_notify_addr;

    wire log_fifo_data_available;
    wire [7:0] log_fifo_read_data;
    wire log_fifo_read_strobe;

    logger logger_i(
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

        .sd_enable(1'b0),
        .sd_log_cmd_toggle(1'b0),
        .sd_log_is_acmd(1'b0),
        .sd_log_crc_err(1'b0),
        .sd_log_cmd_idx(6'd0),
        .sd_log_cmd_arg(32'd0),

        .out_data_available(log_fifo_data_available),
        .out_read_data(log_fifo_read_data),
        .out_read_strobe(log_fifo_read_strobe)
    );
    
    // -----------------------------------------------------------
    // FT245 RX FIFO: decouple ft245 byte delivery from glue
    //
    // Without this FIFO, glue.v must consume each byte in the
    // exact cycle ft245 asserts rxd_strobe.  A single missed
    // cycle (due to timing, routing delay, or synthesis artefacts)
    // drops a byte and hangs the protocol.  The FIFO lets ft245
    // write at its own pace and glue read when ready.
    //
    // Pull-based design: glue sees data_available + read_data from
    // the FWFT FIFO, and asserts ft_rx_pop only after it has
    // actually consumed the byte.  This prevents byte loss when
    // the serial handler gate is momentarily closed (e.g. SPI CS
    // noise setting spi_csel_buf low, or spi_writing being set).
    // -----------------------------------------------------------
    
    wire ft_rxfifo_data_available;
    wire [7:0] ft_rxfifo_data;
    wire ft_rx_pop;
    
    fifo #(.WIDTH(8), .NUM(16), .FREESPACE(1)) ft_rx_fifo(
        .clk(clk),
        .reset(reset),
        .write_data(ft_rxd_raw),
        .write_strobe(ft_rxd_strobe_raw),
        .space_available(ft_rxfifo_space), // Stop RD# before the ring fills
        .data_available(ft_rxfifo_data_available),
        .more_available(),
        .read_data(ft_rxfifo_data),
        .read_strobe(ft_rx_pop)
    );
    
    // -----------------------------------------------------------
    // Glue Logic
    // -----------------------------------------------------------
    
    wire [7:0] led_out;
    
    glue glue_i(
        .clk(clk),
        .reset(reset),
        .spi_clk(spi_clk_in),   // SFDP BSRAM read-port clock
        
        // UART byte interface
        .rxd_strobe(uart_rxd_strobe),
        .rxd_data(uart_rxd),

        .txd_ready(uart_txd_ready),
        .txd_strobe(uart_txd_strobe),
        .txd_data(uart_txd),

        // FT245 byte interface (pull-based via RX FIFO)
        .ft_bus_reset(1'b0),
        .ft_rx_data_available(ft_rxfifo_data_available),
        .ft_rx_data(ft_rxfifo_data),
        .ft_rx_pop(ft_rx_pop),

        .ft_txd_ready(ft_txd_ready),
        .ft_txd_strobe(ft_txd_strobe),
        .ft_txd_data(ft_txd),
        
        .sdram_access_cmd(sdram_access_cmd),
        .sdram_access_addr(sdram_access_addr),
        .sdram_inhibit_refresh(sdram_inhibit_refresh),
        .sdram_cmd_busy(sdram_cmd_busy),
        .sdram_access_accept(sdram_access_accept),
        
        .sdram_read_buffer(sdram_read_buffer),
        .sdram_read_busy(sdram_read_busy),
        
        .sdram_write_buffer(sdram_write_buffer),
        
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
        .cfg_erase_wren(cfg_erase_wren), .cfg_erase_waddr(cfg_erase_waddr),
        .cfg_erase_wdata(cfg_erase_wdata),
        
        .cfg_jedec_id(cfg_jedec_id),
        .cfg_4byte(cfg_4byte),
        .cfg_chip_erase_bursts(cfg_chip_erase_bursts),
        .cfg_profile(cfg_profile), .cfg_profile_valid(cfg_profile_valid),
        .cfg_profile_epoch(cfg_profile_epoch),
        
        .sfdp_raddr(sfdp_raddr),
        .sfdp_rdata(sfdp_rdata),
        
        .spi_running(spi_running),
        .hold_out(hold_out),

        .log_active(log_active),

        // Logger FIFO read interface (drained on CMD_LOGPOLL)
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

        .emulation_mode(),
        .cfg_sd_sectors(),
        .cfg_sd_readonly(),
        .cfg_sd_hs_enable(),
        .cfg_sd_fall_launch(),
        .sd_dma_busy(1'b0),
        .sd_ram_cmd(2'b00),
        .sd_ram_addr(26'd0),
        .sd_ram_data(64'd0),
        .sd_ram_inhibit(1'b0),
        .sd_ram_accept(),

        .led(led_out)
    );
    
    // Single LED on Tang Primer 25K (active low)
    assign led = ~led_out[0];

endmodule
