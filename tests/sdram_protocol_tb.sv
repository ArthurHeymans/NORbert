`timescale 1ns/1ps

// SDRAM bank protocol at the controller's client boundary.
//
// The SPI fast path and the serial (host/program) path share the banks.
// Either may hold a row between its ACTIVATE and its access dispatch;
// the other must not open a bank, refresh or access under it. An SPI post
// can also be withdrawn after its ACTIVATE but before its READ (a refresh
// delayed the pair), and the row must still be closed afterwards.
module sdram_protocol_tb;
    reg clk = 0;
    always #4.167 clk = ~clk;
    reg reset = 1;
    reg spi_active = 0, spi_inhibit = 0, spi_activate = 0, spi_read = 0;
    reg spi_pair = 0;
    reg [22:0] spi_addr = 0, spi_addr2 = 0;
    reg [1:0] access_cmd = 0;
    reg [24:0] access_addr = 0;
    wire ras, cas, we, chip, busy, accept, read_busy;
    wire [1:0] bank;
    wire [12:0] a;
    wire [15:0] dq = 16'h1234;
    wire [63:0] read_buffer;

    sdram #(.CLK_FREQ_MHZ(120)) ram(.clk(clk), .aux_clk(clk), .reset(reset), .dq_io(dq),
        .spi_active(spi_active), .spi_activity_toggle(1'b0), .spi_inhibit_refresh(spi_inhibit),
        .spi_cmd_activate(spi_activate), .spi_cmd_read(spi_read),
        .spi_cmd_post_toggle(1'b0), .spi_addr(spi_addr),
        .spi_cmd_pair(spi_pair), .spi_addr2(spi_addr2),
        .access_cmd(access_cmd), .access_addr(access_addr), .inhibit_refresh(1'b0),
        .cmd_busy(busy), .access_accept(accept), .read_buffer(read_buffer),
        .read_busy(read_busy), .write_buffer(64'h0),
        .ras_o(ras), .cas_o(cas), .we_o(we), .cs_o(chip), .ba_o(bank), .a_o(a));

    reg checking = 0;
    sdram_bank_checker banks(.clk(clk), .enable(checking), .cs(chip), .ras(ras),
        .cas(cas), .we(we), .ba(bank), .a(a));

    // Command trace, so ordering between the two clients can be asserted.
    integer cycle = 0, last_spi_activate = -1, last_spi_read = -1;
    integer last_serial_access = -1, last_precharge = -1;
    integer last_pair_read = -1, last_pair_activate = -1, last_pair_precharge = -1;
    wire pair_bank = {chip, bank} == {spi_addr2[22], spi_addr2[8:7]};
    always @(negedge clk) begin
        cycle++;
        case ({ras, cas, we})
            3'b011: begin
                if (a == spi_addr[21:9] && bank == spi_addr[8:7]) last_spi_activate = cycle;
                if (pair_bank && a == spi_addr2[21:9] && last_pair_activate < 0)
                    last_pair_activate = cycle;
            end
            3'b101: if (ram.serial_read_active) last_serial_access = cycle;
                    else if (pair_bank && a[8:2] == spi_addr2[6:0]) last_pair_read = cycle;
                    else last_spi_read = cycle;
            3'b100: last_serial_access = cycle;
            3'b010: begin
                last_precharge = cycle;
                if (chip == spi_addr2[22] && (pair_bank || a[10])) last_pair_precharge = cycle;
            end
            default: ;
        endcase
    end

    task tick(input integer n); repeat (n) @(negedge clk); endtask

    task serial_post(input [1:0] cmd, input [24:0] addr);
        @(negedge clk); access_cmd = cmd; access_addr = addr;
        while (!accept) @(negedge clk);
        access_cmd = 0;
    endtask

    // A transaction starts with the request levels low; the controller
    // arms SPI dispatch only after observing that while selected.
    task spi_select;
        spi_active = 1; tick(5);
    endtask

    task spi_idle;
        spi_activate = 0; spi_read = 0; spi_pair = 0; spi_inhibit = 0; spi_active = 0;
        tick(40);
    endtask

    // Wait for the controller to settle and for the refresh counter to be
    // far from due, so the scenarios below are not interleaved with one.
    task quiet;
        while (ram.refreshcount > 100 || busy) @(negedge clk);
    endtask

    initial begin
        tick(4); reset = 0;
        tick(14000);
        checking = 1;

        // 1. SPI post withdrawn between ACTIVATE and READ. The READ level
        //    never arrives; the controller must precharge the bank itself.
        quiet;
        spi_addr = {1'b0, 13'h0123, 2'd2, 7'h11};
        spi_select; spi_inhibit = 1; spi_activate = 1;
        while (last_spi_activate < 0) @(negedge clk);
        spi_activate = 0; spi_inhibit = 0;  // re-arm drop before READ
        tick(30);
        if (last_precharge < last_spi_activate)
            $fatal(1, "withdrawn SPI ACTIVATE left its row open");
        if (ram.spi_activate_done) $fatal(1, "open-row tracking not cleared after close");
        // The next post to the same bank must be legal and complete.
        spi_addr[6:0] = 7'h12;
        spi_inhibit = 1; spi_activate = 1; spi_read = 1;
        tick(30);
        if (last_spi_read < last_spi_activate) $fatal(1, "SPI READ after close missing");
        spi_activate = 0; spi_read = 0; spi_inhibit = 0;
        // Let refresh run with the bank state known to be clean.
        tick(1200);
        spi_idle;

        // 2. The same withdrawal, but by CS release.
        quiet;
        spi_addr = {1'b1, 13'h0456, 2'd1, 7'h20};
        last_spi_activate = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1;
        while (last_spi_activate < 0) @(negedge clk);
        spi_active = 0;
        tick(30);
        if (last_precharge < last_spi_activate)
            $fatal(1, "deselected SPI ACTIVATE left its row open");
        spi_idle;

        // 3. A serial pair holds a row while an SPI post arrives for the
        //    same bank. The SPI ACTIVATE must wait for the serial access.
        quiet;
        spi_addr = {1'b0, 13'h0777, 2'd3, 7'h05};
        last_spi_activate = -1; last_spi_read = -1;
        serial_post(2'b11, {1'b0, 13'h0100, 2'd3, 9'h040});
        spi_select; spi_inhibit = 1; spi_activate = 1; spi_read = 1;
        tick(25);  // a slow serial client still owns the row
        if (last_spi_activate >= 0) $fatal(1, "SPI ACTIVATE opened a bank under a serial pair");
        serial_post(2'b01, {1'b0, 13'h0100, 2'd3, 9'h040});
        tick(30);
        if (last_spi_activate < last_serial_access || last_spi_read < last_spi_activate)
            $fatal(1, "SPI post not serviced after the serial access");
        spi_idle;

        // 4. An SPI row waits for its READ (SCK slow) while a serial
        //    request arrives. The serial ACTIVATE must wait for the READ.
        quiet;
        spi_addr = {1'b0, 13'h0888, 2'd0, 7'h33};
        last_spi_activate = -1; last_spi_read = -1; last_serial_access = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1;
        while (last_spi_activate < 0) @(negedge clk);
        fork
            serial_post(2'b11, {1'b0, 13'h0200, 2'd0, 9'h000});
            begin
                tick(20);
                if (ram.serial_row_open) $fatal(1, "serial ACTIVATE under an open SPI row");
                spi_read = 1;
            end
        join
        serial_post(2'b10, {1'b0, 13'h0200, 2'd0, 9'h000});
        tick(20);
        if (last_spi_read < 0 || last_serial_access < last_spi_read)
            $fatal(1, "serial access was not ordered after the SPI READ");
        spi_idle;

        // 5. The pair is already ready when the first READ dispatches,
        //    as can happen after a delayed READ. At a chip boundary its
        //    ACTIVATE used to be followed by a premature PRECHARGE when
        //    the pair READ had to wait for the first chip's data.
        quiet;
        spi_addr = 23'h3fffff;
        spi_addr2 = 23'h400000;
        last_spi_read = -1; last_pair_read = -1; last_pair_activate = -1; last_pair_precharge = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1; spi_pair = 1;
        tick(16); spi_read = 1;
        tick(30);
        if (last_spi_read < 0 || last_pair_activate <= last_spi_read ||
            last_pair_read <= last_pair_activate || last_pair_read - last_spi_read < 7)
            $fatal(1, "cross-chip pair READ must wait for the first BL4/CAS2 READ to drain");
        if (last_pair_precharge > last_pair_activate)
            $fatal(1, "cross-chip pair precharged its own row while waiting for DQ");
        spi_idle;

        // 6. A serial ACTIVATE wins before the pair is ready. The pair
        //    targets the same bank but must not close the serial row.
        quiet;
        spi_addr = {1'b0, 13'h0710, 2'd0, 7'h7f};
        spi_addr2 = 23'(spi_addr + 1);
        last_spi_read = -1; last_pair_read = -1; last_pair_activate = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1; spi_read = 1;
        while (last_spi_read < 0) @(negedge clk);
        serial_post(2'b11, {1'b0, 13'h0711, 2'd1, 9'h100});
        spi_pair = 1;
        tick(20);
        if (last_pair_read >= 0 || last_pair_activate >= 0)
            $fatal(1, "SPI pair dispatched under an open serial row");
        serial_post(2'b01, {1'b0, 13'h0711, 2'd1, 9'h100});
        tick(30);
        if (last_pair_activate <= last_serial_access || last_pair_read <= last_pair_activate)
            $fatal(1, "SPI burst pair did not resume after serial access");
        spi_idle;

        // 7. A transaction can end with its request levels high. They are
        //    gated with CS but have synchronizers of their own, so at the
        //    next select they can appear a clock after it. That gap is not a
        //    low level: only a request posted after a real one counts.
        for (integer level = 0; level < 2; level++) begin
            quiet;
            spi_addr = {1'b0, 13'h0999, 2'd1, 7'h21};
            spi_addr2 = 23'(spi_addr + 1);
            last_spi_activate = -1; last_spi_read = -1; last_pair_read = -1;
            @(posedge clk); spi_active <= 1;
            @(posedge clk);
            if (level == 0) begin spi_activate <= 1; spi_read <= 1; end
            else spi_pair <= 1;
            tick(30);
            if (last_spi_activate >= 0) $fatal(1, "stale SPI post dispatched at select");
            // The first SCK edge clears them, then the real read arrives.
            spi_activate = 0; spi_read = 0; spi_pair = 0; tick(10);
            spi_activate = 1; spi_read = 1; tick(30);
            if (last_spi_read < 0) $fatal(1, "SPI read after stale levels missing");
            if (last_pair_read >= 0) $fatal(1, "stale SPI pair dispatched");
            spi_idle;
        end

`ifndef GOWIN_GW5A
        // 8. The same skew at the end of a transaction: a level can be seen
        //    to drop a clock after CS. The row must still count as free, or
        //    the host never gets at the SDRAM again. (Not on the netlist,
        //    whose synchronizers cannot be written.)
        for (integer late = 0; late < 4; late++) begin
            quiet;
            spi_addr = {1'b0, 13'h0aaa, 2'd2, 7'h21};
            last_spi_read = -1;
            spi_select; spi_inhibit = 1; spi_activate = 1; spi_read = 1;
            tick(30);
            if (last_spi_read < 0) $fatal(1, "SPI read before a late drop missing");
            spi_active = 0;
            tick(1);
            if (late[0]) ram.spi_cmd_activate_buf[0] = 1;
            if (late[1]) ram.spi_cmd_read_buf[0] = 1;
            tick(30);
            fork begin
                fork
                    serial_post(2'b10, {1'b0, 13'h0200, 2'd0, 9'h000});
                    begin tick(2000); $fatal(1, "host locked out after a late drop (%0d)", late); end
                join_any
                disable fork;
            end join
            spi_idle;
        end

        // 9. READ is only seen after CS has risen, and only for a clock. It
        //    must not count as the first READ of the next transaction, whose
        //    pair would then go first and swap the two buffers.
        quiet;
        spi_addr = {1'b0, 13'h0bbb, 2'd2, 7'h21};
        spi_addr2 = 23'(spi_addr + 1);
        last_spi_activate = -1; last_spi_read = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1;
        while (last_spi_activate < 0) @(negedge clk);
        tick(8); spi_active = 0; tick(1);
        ram.spi_cmd_read_buf[0] = 1; tick(30);
        if (last_spi_read >= 0) $fatal(1, "SPI READ started after CS rose");
        spi_idle;
        last_pair_read = -1;
        spi_select; spi_inhibit = 1; spi_activate = 1; spi_pair = 1; tick(16);
        if (last_pair_read >= 0) $fatal(1, "pair READ went before the first READ");
        spi_read = 1; tick(30);
        if (last_spi_read < 0 || last_pair_read <= last_spi_read)
            $fatal(1, "first READ and pair READ out of order");
        spi_idle;
`endif

        $display("PASS SDRAM PROTOCOL: withdrawn rows closed, SPI/serial interlock, burst pairs (%0d ACT, %0d PRE, %0d REF)",
                 banks.activates, banks.precharges, banks.refreshes);
        $finish;
    end

    initial begin #2000000; $fatal(1, "sdram protocol test timeout"); end
endmodule
