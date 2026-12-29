`timescale 1ns/1ps

// Exercise real glue/SDRAM command timing, refresh and write completion.
// Data semantics are covered by spi_flash_tb's memory model.
module sdram_controller_tb;
    reg clk = 0;
    always #4.167 clk = ~clk;
    reg reset = 1, cs = 1, command = 0, strobe = 0;
    reg [1:0] kind = 0;
    reg [23:0] address = 0, length = 0;
    reg [7:0] offset = 0, value = 0;
    wire done, busy, read_busy, accept;
    wire [1:0] access;
    wire [25:0] access_addr;
    wire [63:0] write_buffer, read_buffer;
    wire ras, cas, we;
    wire [15:0] dq;
    integer cycles = 0, requests = 0, accepted = 0, writes = 0;
    integer refreshes = 0, last_refresh = 0, max_refresh_gap = 0;
    reg spi_reset = 0, host_strobe = 0;
    reg [7:0] host_data = 0;
    wire host_tx_strobe;
    wire [7:0] host_tx_data;
    reg [1:0] previous_access = 0;

    // A host on the fast port: one byte every clock, so the next word waits
    // while the controller is still sending the previous one.
    localparam integer WORDS = 200;
    reg [63:0] frame [0:WORDS];
    integer sent = 0, stream_end = 0;
    wire ft_pop;
    always @(posedge clk) if (ft_pop) sent <= sent + 1;
    reg checking = 0;

    glue dut (
        .clk(clk), .reset(reset), .rxd_strobe(host_strobe), .rxd_data(host_data), .txd_ready(1'b1),
        .txd_strobe(host_tx_strobe), .txd_data(host_tx_data),
        .ft_rx_data_available(sent < stream_end), .ft_rx_data(frame[sent / 8][(sent % 8)*8 +: 8]),
        .ft_rx_pop(ft_pop), .ft_txd_ready(1'b1),
        .sdram_access_cmd(access), .sdram_access_addr(access_addr), .sdram_cmd_busy(busy),
        .sdram_access_accept(accept), .sdram_read_busy(read_busy),
        .sdram_read_buffer(read_buffer), .sdram_write_buffer(write_buffer),
        .spi_reset(spi_reset), .spi_csel(cs), .spi_cmd_write(command), .spi_write_type(kind),
        .spi_write_addr(address), .spi_write_len(length), .spi_write_partial(1'b0), .spi_write_done(done),
        .spi_write_buf_strobe(strobe), .spi_write_buf_offset(offset), .spi_write_buf_val(value),
        .spi_clk(clk), .sfdp_raddr(7'b0),
        .log_record(36'b0), .sd_ram_req(1'b0), .sd_dma_busy(1'b0), .ft_bus_reset(1'b0),
        .log_addr_valid_sync(1'b0), .log_addr_sync(24'b0), .spi_active_sync(1'b0)
    );
    sdram ram (
        .clk(clk), .aux_clk(clk), .reset(reset), .dq_io(dq),
        .spi_active(1'b0), .spi_activity_toggle(1'b0), .spi_inhibit_refresh(1'b0), .spi_cmd_activate(1'b0),
        .spi_cmd_read(1'b0), .spi_addr(23'b0), .access_cmd(access), .access_addr(access_addr[24:0]),
        .inhibit_refresh(1'b0), .cmd_busy(busy), .access_accept(accept), .read_buffer(read_buffer),
        .read_busy(read_busy), .write_buffer(write_buffer), .ras_o(ras), .cas_o(cas), .we_o(we)
    );

    always @(posedge clk) begin
        cycles <= cycles + 1;
        previous_access <= access;
        if (checking && access != 0 && previous_access == 0) requests <= requests + 1;
    end
    always @(negedge clk) begin
        if (checking) begin
            if (!ras && !cas && we) begin
                refreshes++;
                if (last_refresh != 0 && cycles-last_refresh > max_refresh_gap)
                    max_refresh_gap = cycles-last_refresh;
                last_refresh = cycles;
            end
            if (accept) case (previous_access)
                3: begin
                    if (!(!ras && cas && we)) $fatal(1, "ACTIVATE was not accepted");
                    accepted++;
                end
                1: begin
                    if (!(ras && !cas && we)) $fatal(1, "READ was not accepted");
                    accepted++;
                end
                2: begin
                    if (!(ras && !cas && !we)) $fatal(1, "WRITE was not accepted");
                    accepted++; writes++;
                end
                default: $fatal(1, "accept without a request");
            endcase
        end
    end

    // Collect what the SDRAM would store: four beats from each WRITE.
    integer beat = 4, stored = 0;
    reg [63:0] burst;
    always @(negedge clk) if (stream_end != 0) begin
        if (ras && !cas && !we) begin
            if (beat != 4) $fatal(1, "WRITE inside a burst");
            beat = 0;
        end
        if (beat < 4) begin
            burst[beat*16 +: 16] = dq;
            beat++;
            if (beat == 4) begin
                if (burst !== frame[stored + 1])
                    $fatal(1, "write %0d put %h on DQ, expected %h", stored, burst, frame[stored + 1]);
                stored++;
            end
        end
    end

    task host_byte(input [7:0] b);
        @(negedge clk); host_data = b; host_strobe = 1;
        @(negedge clk); host_strobe = 0; tick(4);
    endtask
    `include "host_bus.svh"

    task tick(input integer count);
        repeat (count) @(negedge clk);
    endtask

    task program_burst(input bit aai, input integer a);
        reg old_done;
        integer start_cycle, elapsed;
        cs = 0; command = 0; tick(5);
        kind = aai ? 2 : 0; address = 24'(a); length = aai ? 0 : 31;
        command = 1; tick(5);
        for (integer i = 0; i < 2; i++) begin
            offset = 8'((a%32)*8+i); value = 8'h39; strobe = 1;
            tick(2); strobe = 0; tick(6);
        end
        old_done = done; cs = 1; start_cycle = cycles;
        while (done == old_done) begin
            tick(1);
            if (cycles-start_cycle > 2000) $fatal(1, "Program completion timeout");
        end
        elapsed = cycles-start_cycle;
        // Include refresh variation, but not serialized BSRAM merge latency.
        if (elapsed > (aai ? 60 : 1225)) $fatal(1, "Program latency regressed: %0d clocks", elapsed);
        command = 0; tick(6);
    endtask

    initial begin
        tick(4); reset = 0; tick(14000); checking = 1;
        for (integer i = 0; i < 5; i++) program_burst(0, i*32);
        for (integer i = 0; i < 130; i++) program_burst(1, 192+i);
        tick(600);
        if (requests != accepted || writes != 290 || refreshes == 0 || max_refresh_gap > 600)
            $fatal(1, "Controller: requests=%0d accepted=%0d writes=%0d refreshes=%0d gap=%0d",
                   requests, accepted, writes, refreshes, max_refresh_gap);
        // Host writes, back to back across refreshes.
        spi_reset = 1; checking = 0; tick(600);
        frame[0] = {32'h40, 16'(WORDS), 8'h55, BUS_WRITE};
        for (integer i = 1; i <= WORDS; i++) frame[i] = {$urandom, $urandom};
        stream_end = (WORDS + 1) * 8;
        tick(WORDS * 30);
        if (stored != WORDS) $fatal(1, "%0d of %0d host writes reached the SDRAM", stored, WORDS);
        $display("PASS SDRAM: %0d commands, %0d writes, bounded program latency and refresh, intact back-to-back host data", accepted, writes);
        $finish;
    end

    initial begin
        #2000000;
        $fatal(1, "Controller test timeout");
    end
endmodule
