`timescale 1ns/1ps

// Top-level SPI address CDC, trap priority and accepted SDRAM addresses.
module toctou_tb;
    reg clk = 0;
    always #4.167 clk = ~clk;
    reg sck = 0, cs = 1, mosi = 0;
    reg host_strobe = 0, injected_addr_event = 0;
    reg [7:0] host_data = 0;
    reg quad_address = 0;
    real half = 16.667;  // SCK half period (ns)
    reg [3:0] quad_input = 0;
    wire io0, io1, io2, io3;
    assign io0 = quad_address ? quad_input[0] : mosi;
    assign io1 = quad_address ? quad_input[1] : 1'bz;
    assign io2 = quad_address ? quad_input[2] : 1'bz;
    assign io3 = quad_address ? quad_input[3] : 1'bz;
    top dut (
        .clk_50mhz(clk), .uart_rx(1'b1), .spi_cs_pin(cs), .spi_clk_pin(sck),
        .spi_mosi_pin(io0), .spi_miso_pin(io1), .spi_io2_pin(io2), .spi_io3_pin(io3),
        .spi_power_pin(1'b1), .ft_rxf_n(1'b1), .ft_txe_n(1'b1)
    );

    integer notifications = 0, accepted_reads = 0, delayed_initial_reads = 0;
    reg watch_transaction = 0, want_redirect = 0;
    reg [23:0] current_address = 0, expected_mask = 0, expected_base = 0;
    reg [1:0] expected_index = 0;
    reg [22:0] wanted_burst, actual_burst;
    reg [12:0] active_row [0:1][0:3];
    always @(negedge clk) begin
        if (watch_transaction && dut.trap_notify_strobe) begin
            notifications++;
            if (!want_redirect || dut.trap_notify_addr !== current_address ||
                dut.trap_notify_index !== expected_index)
                $fatal(1, "Trap notification has wrong address, priority or access count");
        end
        // Check the SPI READ commands the SDRAM controller actually issued
        // (no auto-precharge; serial reads carry it), not merely the live
        // address mux. A late redirect could mix an OLD latched row/bank
        // with a NEW column, even though the mux now looks right. The row
        // is the one last activated in the addressed bank (tracked from
        // the command bus, so this also works on the gate netlist). This
        // also covers the second burst, which the controller fetches
        // itself without a SPI-side post.
        if (!dut.O_sdram_ras_n && dut.O_sdram_cas_n && dut.O_sdram_wen_n)
            active_row[dut.O_sdram_cs_n][dut.O_sdram_ba] = dut.O_sdram_addr;
        if (watch_transaction && dut.O_sdram_ras_n && !dut.O_sdram_cas_n &&
            dut.O_sdram_wen_n && !dut.O_sdram_addr[10]) begin
            if (accepted_reads == 0 && want_redirect && dut.redirect_active)
                delayed_initial_reads++;
            wanted_burst = {2'b0, current_address[23:3]} + 23'(accepted_reads);
            if (want_redirect && accepted_reads != 0)
                wanted_burst = (wanted_burst & ~{2'b0, expected_mask[23:3]}) |
                    {2'b0, (expected_base[23:3] & expected_mask[23:3])};
            actual_burst = {dut.O_sdram_cs_n, active_row[dut.O_sdram_cs_n][dut.O_sdram_ba],
                            dut.O_sdram_ba, dut.O_sdram_addr[8:2]};
            if (actual_burst !== wanted_burst)
                $fatal(1, "Read %h burst %0d: SDRAM accepted %h, expected %h",
                       current_address, accepted_reads, actual_burst, wanted_burst);
            accepted_reads++;
        end
    end

    task host_byte(input [7:0] b);
        @(negedge clk); host_data = b; host_strobe = 1;
        @(negedge clk); host_strobe = 0;
        repeat (10) @(negedge clk);
    endtask

    wire host_tx_strobe = dut.uart_txd_strobe;
    wire [7:0] host_tx_data = dut.uart_txd;
    `include "host_bus.svh"

    // Clear every triggered flag with one address event injected `lead`
    // clocks after the last byte. Whatever stage its comparison is in, an
    // event at or before the write is undone and a later one counts.
    task automatic clear_collision(input [63:0] ctl, input integer lead);
        bit event_first, refused;
        host_header(BUS_WRITE, REG_BASE + 32'(REG_TRAP_CTL), 1);
        for (integer i = 0; i < 7; i++) host_byte(ctl[i*8 +: 8]);
        fork
            host_byte(ctl[63:56]);
            begin
                repeat (lead) @(negedge clk);
                injected_addr_event = 1;
                @(negedge clk); injected_addr_event = 0;
            end
            begin
                event_first = 0;
                @(posedge clk);
                while (!dut.glue_i.trap_ctl_write) begin
                    event_first |= injected_addr_event;
                    @(posedge clk);
                end
                event_first |= injected_addr_event;
            end
        join
        host_status(refused);
        if ((dut.glue_i.toctou_i.triggered == 0) !== event_first)
            $fatal(1, "lead %0d: triggered %b, event first %b", lead,
                   dut.glue_i.toctou_i.triggered, event_first);
        if (event_first) collisions++;
    endtask
    integer collisions = 0;

    task automatic delay_initial_read(input integer cycles);
        @(posedge dut.sdram_i.spi_activate_done);
        force dut.sdram_i.spi_cmd_read_buf = 2'b00;
        repeat (cycles) @(negedge clk);
        release dut.sdram_i.spi_cmd_read_buf;
    endtask

    task set_trap(input [1:0] index, input [23:0] start,
                  input [23:0] mask, input [23:0] replacement);
        reg_write(REG_TRAPS + 8'(index * 2), {16'b0, mask, start});
        reg_write(REG_TRAPS + 8'(index * 2) + 8'd1, 64'(replacement));
        reg_write(REG_TRAP_CTL, 64'b1 << index);
    endtask

    task reset_traps; reg_write(REG_TRAP_CTL, 64'hff0); endtask

    /* verilator lint_off ZERODLY */
    task spi_byte(input [7:0] b);
        for (integer i = 7; i >= 0; i--) begin
            mosi = b[i]; #(half); sck = 1; #(half); sck = 0;
        end
    endtask

    task spi_xfer(input [7:0] b, output [7:0] r);
        for (integer i = 7; i >= 0; i--) begin
            mosi = b[i]; #(half); sck = 1; r[i] = io1; #(half); sck = 0;
        end
    endtask

    task spi_command(input [7:0] opcode);
        cs = 0; #35; spi_byte(opcode); #35; cs = 1; #70;
    endtask

    task automatic wait_not_busy;
        reg [7:0] status;
        status = 8'h01;
        while (status[0]) begin
            cs = 0; #35; spi_byte(8'h05); spi_xfer(0, status); #35; cs = 1; #70;
        end
    endtask

    // Address phases that are not array reads must not count as accesses:
    // an SFDP read (separate address space), a page program and an erase,
    // all at addresses an armed trap matches.
    task automatic non_read_accesses(input [23:0] a);
        cs = 0; #35; spi_byte(8'h5a); spi_byte(a[23:16]); spi_byte(a[15:8]); spi_byte(a[7:0]);
        repeat (3) spi_byte(0); #35; cs = 1; #70;
        spi_command(8'h06);
        cs = 0; #35; spi_byte(8'h02); spi_byte(a[23:16]); spi_byte(a[15:8]); spi_byte(a[7:0]);
        spi_byte(8'h5a); #35; cs = 1; #70;
        wait_not_busy;
        spi_command(8'h06);
        cs = 0; #35; spi_byte(8'h20); spi_byte(a[23:16]); spi_byte(a[15:8]); spi_byte(a[7:0]);
        #35; cs = 1; #70;
        wait_not_busy;
        repeat (20) @(negedge clk);
        if (dut.glue_i.toctou_i.triggered !== 0)
            $fatal(1, "SFDP/program/erase address counted as a trap access");
    endtask

    task read_header(input [23:0] a, input [7:0] opcode = 8'h6b);
        cs = 0; #35;
        spi_byte(opcode);
        if (opcode == 8'heb) begin
            quad_address = 1;
            for (integer bit_index = 20; bit_index >= 0; bit_index -= 4) begin
                quad_input = a[bit_index +: 4];
                #(half); sck = 1; #(half); sck = 0;
            end
            quad_address = 0;
        end else begin
            if (opcode == 8'h13) spi_byte(0);
            spi_byte(a[23:16]); spi_byte(a[15:8]); spi_byte(a[7:0]);
        end
    endtask

    task read_flash(input [23:0] a, input [3:0] triggered, input bit redirect,
                    input [1:0] index, input [23:0] mask, input [23:0] replacement,
                    input [7:0] opcode = 8'h6b);
        current_address = a; want_redirect = redirect;
        expected_index = index; expected_mask = mask; expected_base = replacement;
        notifications = 0; accepted_reads = 0; watch_transaction = 1;
        read_header(a, opcode);
        if (opcode == 8'h6b) spi_byte(0); // Eight dummy clocks
        if (opcode == 8'heb)
            repeat (6) begin #(half); sck = 1; #(half); sck = 0; end
        repeat (10) spi_byte(0); // Forty quad or ten single data bytes
        if (dut.glue_i.toctou_i.triggered !== triggered || dut.redirect_active !== redirect ||
            notifications != (redirect ? 1 : 0) || accepted_reads < 2)
            $fatal(1, "Wrong trap/redirect state for address %h", a);
        #35; cs = 1;
        repeat (20) @(negedge clk);
        if (dut.redirect_active) $fatal(1, "Redirect survived CS deassertion");
        watch_transaction = 0;
    endtask

    initial begin
        // Bypass only the UART transport. Host parser, SPI, address toggle
        // synchronizer, trap pipeline, logger and SDRAM wiring stay real.
        force dut.uart_rxd_strobe = host_strobe;
        force dut.uart_rxd = host_data;
        wait (!dut.reset);
        repeat (300) @(negedge clk);
        reg_write(REG_NOR_CHIP, {8'b0, 24'h7fffff, 7'b0, 1'b1, 24'h1740ef}); // Enable 0x13
        reg_write(REG_NOR_COMMIT, 0);
        // Non-contiguous mask, ignored start bits, and overlapping entries.
        set_trap(0, 24'h0010ff, 24'h00f0f0, 24'h003080);
        set_trap(1, 24'h0010a5, 24'h00f000, 24'h002000);
        reg_write(REG_RUN, 1);
        wait (!dut.spi_reset_effective);
        non_read_accesses(24'h0015f0);
        read_flash(24'h002000, 4'b0000, 0, 0, 0, 0); // Non-match first
        read_flash(24'h0015f2, 4'b0011, 0, 0, 0, 0); // Must use THIS address
        read_flash(24'h0015f2, 4'b0011, 1, 1, 24'h00f000, 24'h002000);
        read_flash(24'h0015f2, 4'b0011, 1, 1, 24'h00f000, 24'h002000);
        // No-dummy reads at offsets 6/7 prefetch immediately. Sweep the
        // SPI/system phase, checking the accepted row/bank AND column.
        // Fixed nonzero steps avoid variable-delay #0 scheduling warnings.
        for (integer phase = 0; phase < 9; phase++) begin
            repeat (phase + 1) #1;
            read_flash(24'h0015f6, 4'b0011, 1, 1, 24'h00f000, 24'h002000, 8'h03);
            repeat (phase + 1) #1;
            read_flash(24'h0015f7, 4'b0011, 1, 1, 24'h00f000, 24'h002000, 8'h13);
        end
        // An offset-7 read posts its lookahead one SPI clock after the
        // address. From about 60 MHz that is before the trap comparison
        // has finished; the burst must still be redirected (held until the
        // decision). Only the accepted SDRAM addresses are checked here, so
        // the sweep may exceed the data-path limit of these opcodes.
        for (integer speed = 0; speed < 3; speed++) begin
            half = speed == 0 ? 12.5 : speed == 1 ? 10.0 : 7.143;
            for (integer phase = 0; phase < 9; phase++) begin
                repeat (phase + 1) #1;
                read_flash(24'h0015f7, 4'b0011, 1, 1, 24'h00f000, 24'h002000, 8'h03);
                repeat (phase + 1) #1;
                read_flash(24'h0015f7, 4'b0011, 1, 1, 24'h00f000, 24'h002000, 8'h13);
            end
        end
        half = 16.667;

        // End CS immediately after the last address bit, while the system
        // comparison is still pending. No extra SPI clock is needed for
        // the address event, and a late redirect must not survive CS.
        read_header(24'h0015f2);
        cs = 1;
        repeat (20) @(negedge clk);
        if (dut.redirect_active) $fatal(1, "Late pending trap leaked past CS");
        read_flash(24'h002000, 4'b0011, 0, 0, 0, 0);

        reset_traps;
        set_trap(2, 24'hffffff, 24'h000000, 24'h005000);
        read_flash(24'h123456, 4'b0100, 0, 0, 0, 0);
        read_flash(24'h654320, 4'b0100, 1, 2, 0, 24'h005000);
        reset_traps;
        set_trap(3, 24'h001234, 24'hffffff, 24'h006000);
        read_flash(24'h001235, 4'b0000, 0, 0, 0, 0);
        read_flash(24'h001234, 4'b1000, 0, 0, 0, 0);
        read_flash(24'h001234, 4'b1000, 1, 3, 24'hffffff, 24'h006000);
        // 0xEB posts its initial READ and address event together. Delay
        // the initial READ's synchronized request by a sweep of clocks so
        // the trap can finish between ACTIVATE and READ (refresh can no
        // longer open that gap: it is inhibited from the opcode on).
        // The first burst must stay original (both row AND column).
        reset_traps;
        set_trap(0, 24'h001238, 24'hfffff8, 24'h007458);
        read_flash(24'h001238, 4'b0001, 0, 0, 0, 0, 8'heb);
        delayed_initial_reads = 0;
        for (integer phase = 0; phase < 10; phase++) begin
            fork delay_initial_read(phase); join_none
            read_flash(24'h001238, 4'b0001, 1, 0, 24'hfffff8, 24'h007458, 8'heb);
        end
        if (delayed_initial_reads == 0) $fatal(1, "Missing initial-READ/redirect overlap coverage");

        /* verilator lint_on ZERODLY */
        // Unit-check the trap pipeline's command priority at its input
        // interface: a pending comparison cannot undo a concurrent reset.
        force dut.glue_i.log_addr_sync = 24'h001238;
        force dut.glue_i.log_addr_valid_sync = injected_addr_event;
        for (integer lead = 0; lead < 12; lead++) begin
            reg_write(REG_TRAP_CTL, 64'hf01); // Armed, not triggered
            clear_collision(64'hf00, lead);
        end
        if (collisions < 2 || collisions > 10) $fatal(1, "collision sweep missed the write");
        release dut.glue_i.log_addr_sync;
        release dut.glue_i.log_addr_valid_sync;
        $display("PASS TOCTOU: address CDC, masks, priority, single/quad requests, refresh overlap and CS cleanup");
        $finish;
    end

    initial begin
        #5000000;
        $fatal(1, "TOCTOU test timeout");
    end
endmodule
