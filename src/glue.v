// Everything between the host byte streams, the target emulators and DRAM on
// the system clock: the host bus and what it addresses, the SPI program
// engine, and the DRAM clients.
`default_nettype none
module glue #(
    parameter integer DRAM_MIB     = 64,
    parameter integer SD_SUPPORTED = 0
) (
    input wire clk, reset,

    // Port 0: UART, which ignores rxd_ready and can lose bytes, or the 20K's
    // network bridge. That one sends a byte on the clock after it saw
    // rxd_ready, and then waits a clock.
    input wire rxd_abort,               // The session is gone
    input wire rxd_strobe,
    input wire [7:0] rxd_data,
    output wire rxd_ready,
    output wire rxd_idle,               // No frame has begun that is not answered
    input wire txd_ready,
    output wire txd_strobe,
    output wire [7:0] txd_data,
    // Port 1: FT245 or USB bulk, first-word fall-through receive FIFO
    input wire ft_bus_reset,
    input wire ft_rx_data_available,
    input wire [7:0] ft_rx_data,
    output wire ft_rx_pop,
    input wire ft_txd_ready,
    output wire ft_txd_strobe,
    output wire [7:0] ft_txd_data,

    // TF card firmware (host_regs)
    output wire card_request, card_save,
    output wire [23:0] card_sectors,
    input wire card_taken,
    input wire [31:0] card_status,
    output wire run_written,
    input wire run_seen,

    // DRAM controller
    output wire [1:0] sdram_access_cmd,
    output wire [25:0] sdram_access_addr,
    input wire sdram_cmd_busy, sdram_access_accept,
    input wire [63:0] sdram_read_buffer,
    input wire sdram_read_busy,
    output wire [63:0] sdram_write_buffer,

    // SPI flash engine
    input wire spi_reset, spi_csel, spi_cmd_write,
    input wire [1:0] spi_write_type,
    input wire [23:0] spi_write_addr, spi_write_len,
    input wire spi_write_partial,
    output wire spi_write_done,
    input wire spi_write_buf_strobe,
    input wire [7:0] spi_write_buf_offset, spi_write_buf_val,
    output wire [23:0] cfg_jedec_id,
    output wire cfg_4byte,
    output wire [23:0] cfg_chip_erase_bursts,
    output wire [331:0] cfg_profile,
    output wire cfg_erase_wren,
    output wire [4:0] cfg_erase_waddr,
    output wire [51:0] cfg_erase_wdata,
    output wire cfg_profile_valid,
    output wire [31:0] cfg_profile_epoch,
    input wire spi_clk,
    input wire [6:0] sfdp_raddr,
    output wire [7:0] sfdp_rdata,
    output wire spi_running, hold_out,
    input wire prefetch_underrun, prefetch_thin,

    // Traps
    input wire log_addr_valid_sync,     // One clock per array read address
    input wire [23:0] log_addr_sync,
    input wire spi_active_sync,
    output wire redirect_active, trap_check_pending,
    output wire [23:0] redirect_mask, redirect_base,
    output wire trap_notify_strobe,
    output wire [1:0] trap_notify_index,
    output wire [23:0] trap_notify_addr,

    // Activity log
    output wire log_active,
    input wire [35:0] log_record,
    output wire log_pop,

    // SD card
    output wire emulation_mode,
    output wire [23:0] cfg_sd_sectors,
    output wire cfg_sd_readonly,
    output wire cfg_sd_hs_enable,
    output wire cfg_sd_fall_launch,
    input wire sd_dma_busy,
    input wire sd_ram_req, sd_ram_write,
    input wire [23:0] sd_ram_addr,
    input wire [63:0] sd_ram_wdata,
    output wire sd_ram_ready, sd_ram_rsp_valid
);
    // -----------------------------------------------------------------
    // Host bus
    // -----------------------------------------------------------------
    wire uart_rx_available, uart_rx_space;
    wire [7:0] uart_rx_data;
    wire [1:0] rx_ready, tx_valid;
    wire [7:0] tx_data;
    // The UART cannot be told to wait. Room for any register write behind a
    // frame of the other port; longer frames can lose bytes and then time out.
    fifo #(.WIDTH(8), .NUM(64), .FREESPACE(1)) uart_rx_fifo(
        .clk(clk), .reset(reset || rxd_abort),
        .write_data(rxd_data), .write_strobe(rxd_strobe && uart_rx_space),
        .space_available(uart_rx_space),
        .data_available(uart_rx_available), .more_available(),
        .read_data(uart_rx_data), .read_strobe(uart_rx_available && rx_ready[0]));
    wire port0_busy;
    assign rxd_ready     = uart_rx_space;
    assign rxd_idle      = !uart_rx_available && !port0_busy;
    assign ft_rx_pop     = ft_rx_data_available && rx_ready[1];
    assign txd_strobe    = tx_valid[0] && txd_ready;
    assign ft_txd_strobe = tx_valid[1] && ft_txd_ready;
    assign txd_data      = tx_data;
    assign ft_txd_data   = tx_data;

    wire host_valid, host_write;
    wire [31:0] host_addr;
    wire [63:0] host_wdata, reg_rdata;
    wire reg_refused;

    wire program_ready, program_rsp, host_ram_ready, host_ram_rsp;
    wire program_writing, init_done, run;

    // A request is decoded on its first clock and carried out after that, which
    // keeps the address decode out of the write enables. Refused requests
    // complete at once; refused reads answer zero.
    `include "host_protocol.vh"
    // STOP cancels a pending program, which takes the engine through its
    // initialization again. That has to be over as well.
    reg  stop_seen, cancel_pending;
    wire drained = spi_reset && stop_seen && !cancel_pending && !program_writing &&
                   init_done && !sd_dma_busy;
    reg  decoded, host_is_reg, ram_open;
    // START waits for the last posted DRAM request, so the target sees all the
    // host wrote. Everything else, STOP included, never waits for DRAM.
    wire dram_idle;
    reg  is_start;
    wire reg_select = decoded && host_is_reg && (!is_start || dram_idle);
    wire host_ready = decoded && (host_is_reg ? !is_start || dram_idle :
                                  !ram_open || host_ram_ready);
    wire host_error = host_is_reg ? reg_refused : !ram_open;
    reg  reg_rsp, reg_rsp_zero;
    always @(posedge clk) begin
        decoded      <= !reset && host_valid && !host_ready;
        host_is_reg  <= host_addr[31:8] == REG_BASE[31:8];
        is_start     <= host_write && host_addr[7:0] == REG_RUN && host_wdata[0];
        ram_open     <= host_addr < DRAM_MIB * 32'd131072 && !run && drained;
        reg_rsp      <= !reset && host_ready && !host_write && !ram_open;
        reg_rsp_zero <= !host_is_reg;
    end

    host_bus bus_i(
        .clk(clk), .reset(reset), .abort({ft_bus_reset, rxd_abort}),
        .rx_valid({ft_rx_data_available, uart_rx_available}), .rx_ready(rx_ready),
        .rx_data0(uart_rx_data), .rx_data1(ft_rx_data),
        .tx_valid(tx_valid), .tx_ready({ft_txd_ready, txd_ready}), .tx_data(tx_data),
        .port0_busy(port0_busy),
        .req_valid(host_valid), .req_ready(host_ready),
        .req_error(host_error), .req_write(host_write), .req_addr(host_addr),
        .req_wdata(host_wdata), .rsp_valid(host_ram_rsp || reg_rsp),
        .rsp_data(host_ram_rsp ? sdram_read_buffer : reg_rsp_zero ? 64'b0 : reg_rdata));

    // -----------------------------------------------------------------
    // Registers, traps
    // -----------------------------------------------------------------
    wire trap_write, trap_ctl_write;
    assign spi_running = run && init_done;
    host_regs #(.DRAM_MIB(DRAM_MIB), .SD_SUPPORTED(SD_SUPPORTED)) regs_i(
        .clk(clk), .reset(reset),
        .select(reg_select), .write(host_write), .addr(host_addr[7:0]),
        .wdata(host_wdata), .refused(reg_refused), .rdata(reg_rdata),
        .run(run), .running(spi_running), .drained(drained), .dram_idle(dram_idle),
        .hold(hold_out), .log_enable(log_active), .mode_sd(emulation_mode),
        .cfg_jedec_id(cfg_jedec_id), .cfg_4byte(cfg_4byte),
        .cfg_chip_erase_bursts(cfg_chip_erase_bursts),
        .cfg_profile(cfg_profile), .cfg_profile_valid(cfg_profile_valid),
        .cfg_profile_epoch(cfg_profile_epoch), .cfg_erase_wren(cfg_erase_wren),
        .cfg_erase_waddr(cfg_erase_waddr), .cfg_erase_wdata(cfg_erase_wdata),
        .cfg_sd_sectors(cfg_sd_sectors), .cfg_sd_readonly(cfg_sd_readonly),
        .cfg_sd_hs_enable(cfg_sd_hs_enable), .cfg_sd_fall_launch(cfg_sd_fall_launch),
        .spi_clk(spi_clk), .sfdp_raddr(sfdp_raddr), .sfdp_rdata(sfdp_rdata),
        .prefetch_underrun(prefetch_underrun), .prefetch_thin(prefetch_thin),
        .card_request(card_request), .card_save(card_save), .card_sectors(card_sectors),
        .card_taken(card_taken), .card_status(card_status),
        .run_written(run_written), .run_seen(run_seen),
        .trap_write(trap_write), .trap_ctl_write(trap_ctl_write),
        .log_record(log_record), .log_pop(log_pop));
    toctou toctou_i(
        .clk(clk), .reset(reset),
        .trap_write(trap_write), .ctl_write(trap_ctl_write), .trap_word(host_addr[2:0]),
        .wdata(host_wdata),
        .addr_event(log_addr_valid_sync), .addr(log_addr_sync), .active(spi_active_sync),
        .pending(trap_check_pending), .redirect(redirect_active),
        .redirect_mask(redirect_mask), .redirect_base(redirect_base),
        .notify(trap_notify_strobe), .notify_index(trap_notify_index),
        .notify_addr(trap_notify_addr));

    // -----------------------------------------------------------------
    // SPI program engine
    // -----------------------------------------------------------------
    // STOP cancels commands that have not crossed CS; accepted array work
    // drains first. Re-arm only after observing the producer's command and
    // byte strobe low: with SCK stopped both can still be high from before,
    // and must not be replayed when START releases reset.
    reg program_armed;
    reg [1:0] program_stale_sync, csel_sync;
    wire cancel_program = ((spi_reset && !stop_seen) || cancel_pending) && !program_writing;
    wire program_open   = program_armed && !spi_reset && !cancel_pending;
    always @(posedge clk) begin
        csel_sync <= {csel_sync[0], spi_csel};
        if (reset) begin
            stop_seen <= 1; cancel_pending <= 0; program_armed <= 0;
            program_stale_sync <= 2'b11;
        end else begin
            stop_seen <= spi_reset;
            program_stale_sync <= {program_stale_sync[0], spi_cmd_write || spi_write_buf_strobe};
            if (spi_reset && !stop_seen) cancel_pending <= 1;
            if (cancel_program) cancel_pending <= 0;
            if (spi_reset || cancel_pending || cancel_program) program_armed <= 0;
            else if (program_stale_sync == 2'b00) program_armed <= 1;
        end
    end

    wire program_req, program_req_write;
    wire [23:0] program_addr;
    wire [63:0] program_data;
    spi_program program_i(
        .clk(clk), .reset(reset || cancel_program), .deselected(csel_sync[1]),
        .command(spi_cmd_write && program_open), .command_type(spi_write_type),
        .command_addr(spi_write_addr), .command_len(spi_write_len),
        .command_partial(spi_write_partial),
        .byte_strobe(spi_write_buf_strobe && program_open),
        .byte_offset(spi_write_buf_offset), .byte_value(spi_write_buf_val),
        .req(program_req), .req_write(program_req_write), .addr(program_addr),
        .data(program_data), .ready(program_ready), .rsp_valid(program_rsp),
        .dram_idle(dram_idle), .rsp_data(sdram_read_buffer),
        .writing(program_writing), .done(spi_write_done), .init_done(init_done));

    // -----------------------------------------------------------------
    // DRAM clients
    // -----------------------------------------------------------------
    wire [23:0] ram_addr;
    assign sdram_access_addr = {ram_addr, 2'b00};
    dram_arb arb_i(
        .clk(clk), .reset(reset),
        .req({decoded && ram_open, program_req, sd_ram_req}),
        .write({host_write, program_req_write, sd_ram_write}),
        .addr({host_addr[23:0], program_addr, sd_ram_addr}),
        .wdata({host_wdata, program_data, sd_ram_wdata}),
        .ready({host_ram_ready, program_ready, sd_ram_ready}),
        .rsp_valid({host_ram_rsp, program_rsp, sd_ram_rsp_valid}),
        .idle(dram_idle),
        .mem_cmd(sdram_access_cmd), .mem_addr(ram_addr), .mem_wdata(sdram_write_buffer),
        .mem_accept(sdram_access_accept), .mem_busy(sdram_cmd_busy),
        .mem_read_busy(sdram_read_busy));
endmodule
