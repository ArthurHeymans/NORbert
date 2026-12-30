`timescale 1ns/1ps
`default_nettype none

// Behavioral DDR3-800 controller stub + testbench for ddr3_norbert_bridge.
// Verifies:
//   1. Host 64-bit writes (4 x 16-bit BC4) & single-command 64-bit BL8 reads
//   2. Split ACTIVATE + READ_OPEN latency, first beat and whole burst (146 ns for 24 MHz 0x03)
//      with spi_word = 2'b11 (matching spi_trx 0x03)
//   3. Latched pair prefetch into Buffer B + stale spi_cmd_read rejection across CS
//   4. Refresh scheduling & debt handling
module ddr3_bridge_tb;
    reg clk = 0;
    always #5 clk = ~clk; // 100 MHz pclk

    reg reset = 1;

    wire        ddr_rd, ddr_wr, ddr_refresh, ddr_act, ddr_rd_open, ddr_auto_pre, ddr_pre;
    wire [25:0] ddr_addr;
    wire [63:0] ddr_din64;
    reg  [63:0] ddr_dout64 = 64'd0;
    reg         ddr_data_ready_lo = 0;
    reg         ddr_data_ready = 0;
    reg         ddr_busy = 0;
    reg         ddr_row_open = 0;
    reg         ddr_init_done = 0;

    reg        spi_active = 0;
    reg        spi_inhibit_refresh = 0;
    reg        spi_cmd_activate = 0;
    reg        spi_cmd_read = 0;
    reg [23:0] spi_addr = 0;
    reg        spi_cmd_post_toggle = 0;
    reg        spi_cmd_continuation = 0;
    reg        spi_cmd_pair = 0;
    reg [23:0] spi_addr2 = 0;
    reg        spi_redirect_pending = 0;

    reg  [1:0]  access_cmd = 0;
    reg  [25:0] access_addr = 0;
    reg         inhibit_refresh = 0;
    wire        cmd_busy, access_accept, read_busy;
    wire [63:0] read_buffer, read_buffer_b;
    wire        read_valid_a, read_valid_b;
    wire [3:0]  read_beats_a, read_beats_b;
    reg  [63:0] write_buffer = 0;

    ddr3_norbert_bridge #(.REFI_CYCLES(200)) dut (
        .clk(clk),
        .reset(reset),
        .ddr_rd(ddr_rd), .ddr_wr(ddr_wr), .ddr_refresh(ddr_refresh),
        .ddr_act(ddr_act), .ddr_rd_open(ddr_rd_open), .ddr_auto_pre(ddr_auto_pre),
        .ddr_pre(ddr_pre), .ddr_addr(ddr_addr), .ddr_din64(ddr_din64),
        .ddr_dout64(ddr_dout64), .ddr_data_ready_lo(ddr_data_ready_lo), .ddr_data_ready(ddr_data_ready),
        .ddr_busy(ddr_busy), .ddr_row_open(ddr_row_open), .ddr_init_done(ddr_init_done),
        .spi_active(spi_active), .spi_activity_toggle(1'b0),
        .spi_inhibit_refresh(spi_inhibit_refresh),
        .spi_cmd_activate(spi_cmd_activate), .spi_cmd_read(spi_cmd_read),
        .spi_addr(spi_addr), .spi_word(2'b11),
        .spi_cmd_post_toggle(spi_cmd_post_toggle),
        .spi_cmd_continuation(spi_cmd_continuation),
        .spi_cmd_pair(spi_cmd_pair), .spi_addr2(spi_addr2),
        .spi_redirect_pending(spi_redirect_pending),
        .access_cmd(access_cmd), .access_addr(access_addr),
        .inhibit_refresh(inhibit_refresh),
        .cmd_busy(cmd_busy), .access_accept(access_accept),
        .read_buffer(read_buffer), .read_buffer_b(read_buffer_b),
        .read_valid_a(read_valid_a), .read_valid_b(read_valid_b),
        .read_beats_a(read_beats_a), .read_beats_b(read_beats_b),
        .read_busy(read_busy), .write_buffer(write_buffer)
    );

    // Watchdog so an unbounded wait never hangs silently
    initial begin
        #500_000;
        $fatal(1, "FAIL ddr3_bridge_tb timeout");
    end

    // 16-bit word DDR3 behavioral model (2 halves via ddr_addr[25] x 1024 words)
    reg [15:0] mem [0:2047];
    integer i, ref_count = 0, rd_open_count = 0;
    reg [4:0]  ddr_cnt = 0;
    reg [2:0]  ddr_op  = 0;
    reg [10:0] ddr_waddr = 0;
    reg        ddr_ap = 0;
    wire [10:0] ddr_idx = {ddr_addr[25], ddr_addr[9:0]};

    always @(posedge clk) begin
        ddr_data_ready_lo <= 0;
        ddr_data_ready    <= 0;
        if (!ddr_busy) begin
            if (ddr_rd) begin
                ddr_busy <= 1; ddr_op <= 1; ddr_cnt <= 11; ddr_waddr <= ddr_idx;
            end else if (ddr_wr) begin
                ddr_busy <= 1; ddr_op <= 2; ddr_cnt <= 7;
                mem[ddr_idx + 11'd0] <= ddr_din64[15:0];
                mem[ddr_idx + 11'd1] <= ddr_din64[31:16];
                mem[ddr_idx + 11'd2] <= ddr_din64[47:32];
                mem[ddr_idx + 11'd3] <= ddr_din64[63:48];
            end else if (ddr_refresh) begin
                ddr_busy <= 1; ddr_op <= 3; ddr_cnt <= 12;
                ref_count <= ref_count + 1;
            end else if (ddr_act) begin
                ddr_busy <= 1; ddr_op <= 4; ddr_cnt <= 2;
            end else if (ddr_rd_open) begin
                ddr_busy <= 1; ddr_op <= 5; ddr_cnt <= 9; ddr_waddr <= ddr_idx; ddr_ap <= ddr_auto_pre;
                rd_open_count <= rd_open_count + 1;
            end else if (ddr_pre) begin
                ddr_busy <= 1; ddr_op <= 6; ddr_cnt <= 2;
            end
        end else begin
            // Model early lower-32b strobe at cycle 7 (READ_OPEN) / cycle 9 (READ)
            if ((ddr_op == 5 || ddr_op == 1) && ddr_cnt == 3) begin
                ddr_dout64[31:0]  <= {mem[ddr_waddr + 11'd1], mem[ddr_waddr]};
                ddr_data_ready_lo <= 1;
            end
            if (ddr_cnt == 1) begin
                ddr_busy <= 0;
                if (ddr_op == 1 || ddr_op == 5) begin
                    ddr_dout64     <= {mem[ddr_waddr + 11'd3], mem[ddr_waddr + 11'd2], mem[ddr_waddr + 11'd1], mem[ddr_waddr]};
                    ddr_data_ready <= 1;
                    if (ddr_op == 1 || ddr_ap) ddr_row_open <= 0;
                end else if (ddr_op == 4) begin
                    ddr_row_open <= 1;
                end else if (ddr_op == 6) begin
                    ddr_row_open <= 0;
                end
                ddr_op <= 0;
            end else begin
                ddr_cnt <= ddr_cnt - 1;
            end
        end
    end

    task host_write64(input [23:0] baddr, input [63:0] data);
        begin
            @(posedge clk);
            access_cmd   <= 2'b10;
            access_addr  <= {baddr, 2'b00};
            write_buffer <= data;
            while (!access_accept) @(posedge clk);
            access_cmd   <= 2'b00;
            @(posedge clk);
            while (cmd_busy) @(posedge clk);
        end
    endtask

    task host_read64(input [23:0] baddr, output [63:0] data);
        begin
            @(posedge clk);
            access_cmd  <= 2'b01;
            access_addr <= {baddr, 2'b00};
            while (!access_accept) @(posedge clk);
            access_cmd  <= 2'b00;
            @(posedge clk);
            while (read_busy) @(posedge clk);
            data = read_buffer;
        end
    endtask

    reg [63:0] got;
    integer t0, t1;

    initial begin
        for (i = 0; i < 2048; i = i + 1) mem[i] = 16'h0;
        repeat (5) @(posedge clk);
        reset <= 0;
        ddr_init_done <= 1;
        repeat (5) @(posedge clk);

        host_write64(24'd0, 64'h0123_4567_89ab_cdef);
        host_write64(24'd1, 64'hdead_beef_cafe_babe);
        host_write64(24'd2, 64'h1122_3344_5566_7788);
        host_write64(24'd3, 64'h99aa_bbcc_ddee_ff00);
        // Upper 64 MiB (bit 23 set -> ddr_addr[25] = 1) must not alias lower 64 MiB
        host_write64(24'h80_0000, 64'ha5a5_5a5a_f0f0_0f0f);

        host_read64(24'd0, got);
        if (got !== 64'h0123_4567_89ab_cdef) $fatal(1, "FAIL host_read 0: %h", got);
        host_read64(24'd1, got);
        if (got !== 64'hdead_beef_cafe_babe) $fatal(1, "FAIL host_read 1: %h", got);
        host_read64(24'h80_0000, got);
        if (got !== 64'ha5a5_5a5a_f0f0_0f0f) $fatal(1, "FAIL host_read upper 64MiB: %h", got);

        // SPI split ACT + READ_OPEN full 64-bit capture check (with spi_word=2'b11)
        @(posedge clk);
        spi_active <= 1; spi_inhibit_refresh <= 1;
        repeat (4) @(posedge clk); // arm levels while LOW and selected
        spi_addr <= 24'd2; spi_addr2 <= 24'd3;
        spi_cmd_activate <= 1;
        repeat (12) @(posedge clk);

        @(negedge clk);
        t0 = $time;
        spi_cmd_read = 1;
        while (read_beats_a[0] == 1'b0) @(posedge clk);
        t1 = $time;
        $display("SPI first-beat latency: %0d ns", t1 - t0);
        if ((t1 - t0) > 115) $fatal(1, "FAIL SPI latency %0d ns > 115 ns", t1 - t0);
        if (read_buffer[31:0] !== 32'h5566_7788) $fatal(1, "FAIL spi low32: %h", read_buffer[31:0]);
        while (!read_valid_a) @(posedge clk);
        t1 = $time;
        $display("SPI whole-burst latency: %0d ns (24 MHz 0x03 budget: 146 ns)", t1 - t0);
        if ((t1 - t0) > 135) $fatal(1, "FAIL SPI whole-burst latency %0d ns > 135 ns", t1 - t0);
        if (read_buffer !== 64'h1122_3344_5566_7788) $fatal(1, "FAIL spi full64: %h", read_buffer);

        // Pair fetch (drop spi_cmd_read on same edge as spi_cmd_pair rises, matching spi_prefetch)
        spi_cmd_read <= 0;
        spi_cmd_pair <= 1;
        while (!read_valid_b) @(posedge clk);
        if (read_buffer_b !== 64'h99aa_bbcc_ddee_ff00) $fatal(1, "FAIL spi pair B: %h", read_buffer_b);

        // Stale spi_cmd_read left high across CS deselect -> must NOT dispatch on re-select
        spi_cmd_read <= 1;
        spi_addr     <= 24'd0;
        @(posedge clk);
        spi_active <= 0;
        repeat (10) @(posedge clk);
        spi_active <= 1; // re-select while stale spi_cmd_read is still 1
        repeat (20) @(posedge clk);
        if (read_valid_a) $fatal(1, "FAIL stale spi_cmd_read dispatched on re-select!");

        // The levels are gated with CS but have synchronizers of their own, so
        // they can appear a clock after it. That gap is not a low level.
        for (i = 0; i < 3; i = i + 1) begin
            @(posedge clk);
            spi_active <= 0; spi_cmd_activate <= 0; spi_cmd_read <= 0; spi_cmd_pair <= 0;
            repeat (30) @(posedge clk);
            spi_active <= 1;
            @(posedge clk);
            if (i == 0) spi_cmd_read <= 1;
            if (i == 1) spi_cmd_activate <= 1;
            if (i == 2) spi_cmd_pair <= 1;
            repeat (30) @(posedge clk);
            if (read_valid_a || ddr_row_open || dut.pair_pending)
                $fatal(1, "FAIL late stale level %0d taken as a request", i);
        end

        // The same for a lookahead toggle, which is not gated: after a single
        // clock of CS high, the last edge can arrive with the new transaction.
        @(posedge clk);
        spi_cmd_activate <= 0; spi_cmd_read <= 0; spi_cmd_pair <= 0;
        repeat (30) @(posedge clk);
        spi_active <= 0;
        @(posedge clk);
        spi_active <= 1; spi_cmd_post_toggle <= !spi_cmd_post_toggle;
        repeat (10) @(posedge clk);
        if (dut.post_fill_sel) $fatal(1, "FAIL late lookahead toggle counted for the next transaction");

        spi_active <= 0; spi_inhibit_refresh <= 0;
        spi_cmd_activate <= 0; spi_cmd_read <= 0; spi_cmd_pair <= 0;
        repeat (250) @(posedge clk);

        if (rd_open_count < 2) $fatal(1, "FAIL expected split rd_open");
        if (ref_count == 0) $fatal(1, "FAIL expected auto-refresh");

        $display("PASS ddr3_bridge_tb (rd_open=%0d, refreshes=%0d)", rd_open_count, ref_count);
        $finish(0);
    end
endmodule
