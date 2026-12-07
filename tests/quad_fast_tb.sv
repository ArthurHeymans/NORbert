`timescale 1ns/1ps

// Fast-SCLK data-path test: real spi_trx against the real sdram controller
// with a functional (CAS=2, BL=4) DQ model behind it.
//
// Covers single/dual/quad reads at 30-70MHz SCLK, all start offsets 0-7,
// continuous read mode for 1-2-2/1-4-4 (entry, opcode-less reads, exit and
// the mode reset), multi-burst runs across row/bank/chip boundaries,
// refresh coexistence,
// and the prefetch_underrun diagnostic (must stay clear: the check is
// conservative, so a set flag means "no margin left").
//
// Every documented limit is also swept against the refresh scheduler: the
// refresh becomes due at each system-clock offset into the transaction,
// so a refresh landing in front of a critical burst is exercised
// rather than left to the phase a fixed sequence happens to hit. A bank
// checker on the command bus fails any SDRAM protocol violation, including
// in the exploratory (beyond-limit) cells, where underruns are allowed but
// memory corruption is not.
//
// Data pattern is a pure function of the 23-bit burst address, so the model
// needs no backing store; the tb recomputes the same function per byte.
module quad_fast_tb;
    reg clk = 0;
    always #4.167 clk = ~clk; // 120 MHz system clock
    reg reset = 1;
    reg sck = 0, cs = 1;
    reg spi_activity_toggle = 0;
    always @(posedge sck) spi_activity_toggle <= ~spi_activity_toggle;
    // Whether the emulated chip supports 4-byte addressing at all.
    reg cfg_4byte = 1'b0;
    reg [23:0] cfg_jedec_id = 24'h4125bf;
    reg [459:0] cfg_profile = 0;
    reg cfg_profile_valid = 0;
    reg [31:0] cfg_profile_epoch = 0;
    integer dual_wait = 4, quad_wait = 6, fast_wait = 8;
    reg io0_in = 1, io1_in = 1, io2_in = 1, io3_in = 1;

    wire io0_out, io1_out, io2_out, io3_out;
    wire io0_oe, io1_oe, io2_oe, io3_oe;
    real sclk_half = 16.667;

    wire [23:0] ram_addr, ram_addr2;
    wire ram_pair;
    wire [1:0] ram_word;
    wire ram_act, ram_read, ram_cont, ram_inh;
    wire [63:0] read_buffer_a, read_buffer_b;
    wire read_valid_a, read_valid_b, read_busy;
    wire [3:0] read_beats_a, read_beats_b;
    wire post_toggle;
    wire thin;
    integer thin_hits = 0;
    wire underrun;

    spi_trx spi (
        .clk(clk), .spi_clk(sck), .spi_reset(reset), .spi_csel(cs),
        .spi_io0_in(io0_in), .spi_io0_out(io0_out), .spi_io0_oe(io0_oe),
        .spi_io1_in(io1_in), .spi_io1_out(io1_out), .spi_io1_oe(io1_oe),
        .spi_io2_in(io2_in), .spi_io2_out(io2_out), .spi_io2_oe(io2_oe),
        .spi_io3_in(io3_in), .spi_io3_out(io3_out), .spi_io3_oe(io3_oe),
        .ram_inhibit_refresh(ram_inh), .ram_activate(ram_act), .ram_read(ram_read),
        .ram_continuation(ram_cont), .ram_addr(ram_addr),
        .ram_word(ram_word), .ram_pair(ram_pair), .ram_addr2(ram_addr2),
        .ram_read_buffer(read_buffer_a), .ram_read_buffer_b(read_buffer_b),
        .ram_read_valid_a(read_valid_a), .ram_read_valid_b(read_valid_b),
        .ram_read_beats_a(read_beats_a), .ram_read_beats_b(read_beats_b),
        .ram_read_busy(read_busy), .ram_post_toggle(post_toggle), .prefetch_thin(thin),
        .write_done(1'b0), .cfg_jedec_id(cfg_jedec_id), .cfg_4byte(cfg_4byte),
        .cfg_profile(cfg_profile), .cfg_profile_valid(cfg_profile_valid), .cfg_profile_epoch(cfg_profile_epoch),
        .cfg_erase_wren(1'b0), .cfg_erase_waddr(5'b0), .cfg_erase_wdata(52'b0),
        .cfg_chip_erase_bursts(24'h7fffff),
        .sfdp_rdata(8'h0), .prefetch_underrun(underrun)
    );

    wire [1:0] ba;
    wire [12:0] a;
    wire cs_n, ras, cas, we;
    wire [1:0] dqm;
    wire [15:0] dq;

    sdram #(.CLK_FREQ_MHZ(120), .BURST_LEN(4)) ram (
        .clk(clk), .aux_clk(clk), .reset(reset),
        .ba_o(ba), .a_o(a), .cs_o(cs_n), .ras_o(ras), .cas_o(cas), .we_o(we),
        .dqm_o(dqm), .dq_io(dq),
        .spi_active(!cs), .spi_activity_toggle(spi_activity_toggle), .spi_inhibit_refresh(ram_inh),
        .spi_cmd_activate(ram_act), .spi_cmd_read(ram_read), .spi_addr(ram_addr[22:0]),
        .spi_cmd_post_toggle(post_toggle), .spi_cmd_continuation(ram_cont),
        .spi_word(ram_word), .spi_cmd_pair(ram_pair), .spi_addr2(ram_addr2[22:0]),
        .access_cmd(2'b00), .access_addr(25'b0), .inhibit_refresh(1'b0),
        .read_buffer(read_buffer_a), .read_buffer_b(read_buffer_b),
        .read_valid_a(read_valid_a), .read_valid_b(read_valid_b),
        .read_beats_a(read_beats_a), .read_beats_b(read_beats_b),
        .read_busy(read_busy), .write_buffer(64'b0)
    );

    // ---------------------------------------------------------------
    // Functional SDRAM model: CAS=2, BL=4, byte-serial words.
    // Samples the command bus on negedge clk (controller drives on
    // posedge), drives read beats on negedge so they are stable for the
    // controller's aux_clk (== clk) posedge capture.
    // ---------------------------------------------------------------
    sdram_bank_checker banks(.clk(clk), .enable(!reset), .cs(cs_n), .ras(ras),
        .cas(cas), .we(we), .ba(ba), .a(a));

    reg [12:0] active_row [0:1][0:3];
    reg [15:0] beat_pipe [0:7];
    reg beat_valid [0:7];
    integer refreshes = 0;

    function [7:0] exp_byte(input [22:0] burst, input [2:0] idx);
        // Mix low address bits into high data bits. A linear counter can
        // hide stale MSBs when the first beat arrives after an output edge.
        exp_byte = (burst[7:0] * 8'h9d) ^ (burst[15:8] * 8'hcb)
                 ^ (burst[22:16] * 8'h7f) ^ (idx * 8'h57) ^ 8'h51;
    endfunction

    // Expected byte i of a read from byte address a. The DUT addresses
    // SDRAM in 8-byte bursts, so a byte is located by its 23-bit burst
    // address and its 3-bit offset inside it. Doing the arithmetic in an
    // integer and slicing at the end keeps every operand's width exact.
    function automatic [7:0] expected_byte(input [31:0] a, input integer i);
        // 26 bits so the 23-bit burst address is byteaddr[25:3], with both
        // addends widened explicitly rather than by truncation.
        logic [25:0] byteaddr;
        byteaddr = 26'(a[25:0]) + 26'(i);
        expected_byte = exp_byte(byteaddr[25:3], byteaddr[2:0]);
    endfunction

    // Byte-serial layout must match sdram.v: beat w carries bytes
    // 2w (dq[7:0]) and 2w+1 (dq[15:8]) whole.
    function [15:0] enc_word(input [22:0] burst, input [1:0] w);
        reg [2:0] lo;
        lo = {w, 1'b0};
        enc_word = {exp_byte(burst, lo + 3'd1), exp_byte(burst, lo)};
    endfunction

    reg [15:0] dq_drv = 0;
    reg dq_en = 0;
    // Register each outgoing beat before driving the physical bus. A force
    // of beat_pipe[0] follows its NBA shift on some simulators, skipping
    // the first beat instead of holding the sampled value for this cycle.
    assign dq = dq_en ? dq_drv : 16'hzzzz;

    always @(negedge clk) begin
        if (reset) begin
            for (integer i = 0; i < 8; i++) beat_valid[i] <= 0;
            dq_en <= 0;
        end
        else begin
            // Shift the beat pipeline every cycle.
            for (integer i = 0; i < 7; i++) begin
                beat_pipe[i] <= beat_pipe[i+1];
                beat_valid[i] <= beat_valid[i+1];
            end
            beat_valid[7] <= 0;
            case ({ras, cas, we})
                3'b011: active_row[cs_n][ba] <= a; // ACTIVATE
                3'b101: begin // READ
                    automatic logic [22:0] burst =
                        {cs_n, active_row[cs_n][ba], ba, a[8:2]};
                    // Queue the first beat two negedges after READ (CAS=2).
                    // dq_drv holds each beat for aux_clk's posedge capture;
                    // the main-clock logic consumes it one cycle later.
                    // Sequential BL4 wraps from the start column a[1:0].
                    for (integer w = 0; w < 4; w++) begin
                        beat_pipe[1+w] <= enc_word(burst, w[1:0] + a[1:0]);
                        beat_valid[1+w] <= 1;
                    end
                end
                3'b001: refreshes <= refreshes + 1; // REFRESH
                default: ;
            endcase
            dq_en <= beat_valid[0];
            dq_drv <= beat_pipe[0];
        end
    end






    // Read with a plain three-byte-read opcode whose address phase is four
    // bytes wide because 0xB7 put the engine in four-byte mode. This is
    // the mode-dependent half of four-byte addressing: the opcode is the
    // same one the 3-byte bench uses, only the phase length changes. A
    // three-byte phase here would latch a different address *and* take the
    // fourth byte as the first data clock, so the pattern function would
    // not match.
    task read_after_mode(input [7:0] mode_cmd, input bit four_byte, input [31:0] a);
        reg [7:0] got, want;
        select_spi;
        send_byte(mode_cmd);
        deselect_spi;
        select_spi;
        send_byte(8'h03);
        if (four_byte) address4(a); else begin
            send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
        end
        recv_single(got);
        deselect_spi;
        // With a three-byte phase those three bytes address a[23:0]: the
        // fourth byte of the same stream is not part of the address at all.
        want = expected_byte(four_byte ? a : {8'h00, a[23:0]}, 0);
        if (got !== want)
            $fatal(1, "0x03 in %0d-byte mode sent %h read %h, expected %h",
                   four_byte ? 4 : 3, a, got, want);
    endtask

    // ---------------------------------------------------------------
    // SPI master tasks (mode 0). Data changes on negedge (FPGA side),
    // sampled mid-high here.
    // ---------------------------------------------------------------
    // The sweep uses sclk_half >= 7.143 ns, so even half-step samples
    // exceed the 1 ps precision. Variable delays here never schedule #0.
    /* verilator lint_off ZERODLY */
    task sclk_tick;
        #(sclk_half); sck = 1;
        #(sclk_half); sck = 0;
    endtask

    task send_bit(input b);
        io0_in = b;
        #(sclk_half); sck = 1;
        #(sclk_half); sck = 0;
    endtask

    task send_byte(input [7:0] b);
        for (integer i = 7; i >= 0; i--) send_bit(b[i]);
    endtask

    task recv_single(output [7:0] r);
        for (integer i = 7; i >= 0; i--) begin
            io0_in = 0;
            #(sclk_half); sck = 1;
            #(sclk_half/2); r[i] = io1_out; #(sclk_half/2); sck = 0;
        end
    endtask

    task recv_dual(output [7:0] r);
        for (integer i = 3; i >= 0; i--) begin
            io0_in = 1; io1_in = 1;
            #(sclk_half); sck = 1;
            #(sclk_half/2); r[2*i+1] = io1_out; r[2*i] = io0_out;
            #(sclk_half/2); sck = 0;
        end
    endtask

    task recv_quad(output [7:0] r);
        for (integer i = 1; i >= 0; i--) begin
            io0_in = 1; io1_in = 1; io2_in = 1; io3_in = 1;
            #(sclk_half); sck = 1;
            #(sclk_half/2);
            r[4*i+3] = io3_out; r[4*i+2] = io2_out;
            r[4*i+1] = io1_out; r[4*i] = io0_out;
            #(sclk_half/2); sck = 0;
        end
    endtask

    task send_dual_bits(input [1:0] b);
        io1_in = b[1]; io0_in = b[0];
        #(sclk_half); sck = 1;
        #(sclk_half); sck = 0;
    endtask

    task address4(input [31:0] a);
        send_byte(a[31:24]); send_byte(a[23:16]);
        send_byte(a[15:8]); send_byte(a[7:0]);
    endtask

    task send_quad_nibble(input [3:0] n);
        io3_in = n[3]; io2_in = n[2]; io1_in = n[1]; io0_in = n[0];
        #(sclk_half); sck = 1;
        #(sclk_half); sck = 0;
    endtask

    task select_spi;
        cs = 0; #(sclk_half*2 + 35);
    endtask

    task deselect_spi;
        #(sclk_half*2 + 35); cs = 1; #(sclk_half*2 + 70);
    endtask

    // Firmware executing in place issues long runs of short reads with
    // little deselect time between them (an Intel ICH fetching code at
    // 20 MHz, for example). Such reads post no lookahead burst, so refresh
    // has to fit into the window the burst pair opens. Without it the
    // backlog ended in a hard refresh between a first burst's ACTIVATE and
    // READ, and the burst was lost.
    task short_read_run(input real half, input integer reads);
        reg [7:0] got, want;
        reg [31:0] a;
        integer n;
        sclk_half = half;
        for (integer r = 0; r < reads; r++) begin
            a = {8'h00, 24'((r * 32'h9e3779b1) >> 7)};
            n = 1 + (r % 4);
            cs = 0; #(sclk_half);
            send_byte(8'h0b);
            send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
            repeat (fast_wait) sclk_tick;
            for (integer i = 0; i < n; i++) begin
                recv_single(got);
                want = expected_byte(a, i);
                if (got !== want) cell_mismatch(9'h0b, a, i, got, want);
            end
            #(sclk_half); cs = 1;
            check_underrun(a, 9'h0b);
            #15;
        end
    endtask

    /* verilator lint_on ZERODLY */

    // must_pass=1 cells $fatal on any mismatch/underrun. must_pass=0
    // (explore) cells log the failure, skip the rest of the read, and let
    // the matrix run to completion for honest characterization.
    reg explore_mode = 0;
    integer explore_fails = 0;
    integer explore_thin = 0;

    task cell_fail(input string what);
        if (explore_mode) begin
            explore_fails++;
            $display("quad_fast EXPLORE-FAIL: %s", what);
        end
        else $fatal(1, "quad_fast FAIL: %s", what);
    endtask

    task check_underrun(input [31:0] a, input [8:0] opcode);
        if (underrun)
            cell_fail($sformatf("prefetch underrun: opcode %h addr %h @ %0.1fMHz",
                                opcode, a, 1000.0/(2*sclk_half)));
        if (thin) begin
            thin_hits++;
            if (explore_mode) explore_thin++;
            $display("quad_fast: thin margin: opcode %h addr %h @ %0.1fMHz%s",
                     opcode, a, 1000.0/(2*sclk_half),
                     explore_mode ? " (explore)" : "");
        end
    endtask

    // Read `count` bytes with the given opcode from flash address `a`,
    // checking every byte against the pattern function.
    task cell_mismatch(input [8:0] opcode, input [31:0] a, input integer i,
                        input [7:0] got, input [7:0] want);
        if (!underrun)
            $fatal(1, "corrupt read was not flagged: opcode %h addr %h+%0d", opcode, a, i);
        cell_fail($sformatf("opcode %h addr %h+%0d: got %h want %h @ %0.1fMHz",
                            opcode, a, i, got, want, 1000.0/(2*sclk_half)));
    endtask

    // Mode byte sent by the 1-2-2/1-4-4 reads, and whether the opcode is
    // omitted (the device is in continuous read mode).
    reg [7:0] io_mode = 8'hff;
    reg skip_opcode = 0;

    task send_dual_mode;
        for (integer i = 6; i >= 0; i -= 2) send_dual_bits(io_mode[i+1 -: 2]);
        repeat (dual_wait - 4) send_dual_bits(2'b11);
    endtask

    task send_quad_mode;
        send_quad_nibble(io_mode[7:4]); send_quad_nibble(io_mode[3:0]);
        repeat (quad_wait - 2) send_quad_nibble(4'hf);
    endtask

    // opcode is 9 bits so the sweep can pass a four-byte form marker
    // without widening; only the low byte reaches the decoder.
    task read_check(input [8:0] opcode, input [31:0] a, input integer count);
        // explore_mode aborts the read at the first mismatch (failed_cell)
        // so one bad cell cannot cascade into the next
        reg [7:0] got, want;
        select_spi;
        if (!skip_opcode) send_byte(opcode[7:0]);
        begin : read_check_body
        case (opcode[7:0])
            8'h03: begin // slow read: single addr, no dummy
                send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
                for (integer i = 0; i < count; i++) begin
                    recv_single(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h0b: begin // fast read: single addr + configured dummy
                send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
                repeat (fast_wait) sclk_tick;
                for (integer i = 0; i < count; i++) begin
                    recv_single(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h3b: begin // dual-out: single addr + 8 dummy, dual data
                send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
                send_byte(0);
                for (integer i = 0; i < count; i++) begin
                    recv_dual(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'hbb: begin // dual-io: dual addr + 4 mode clocks, dual data
                for (integer i = 22; i >= 0; i -= 2)
                    send_dual_bits(a[i+1 -: 2]);
                send_dual_mode;
                for (integer i = 0; i < count; i++) begin
                    recv_dual(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h6b: begin // quad-out: single addr + 8 dummy, quad data
                send_byte(a[23:16]); send_byte(a[15:8]); send_byte(a[7:0]);
                send_byte(0);
                for (integer i = 0; i < count; i++) begin
                    recv_quad(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin
                        $display("0x6B addr %h len %0d fail at+%0d: got %h want %h",
                                 a, count, i, got, want);
                        $display("  liveA=%h liveB=%h cons=%b underrun=%b",
                                 spi.ram_read_buffer, spi.ram_read_buffer_b,
                                 spi.prefetch.consume_sel, underrun);
                        for (integer j = 0; j < count; j++) begin
                            automatic logic [25:0] bj = 26'(a[25:0]) + 26'(j);
                            $display("  byte+%0d burst=%h idx=%0d want=%h",
                                     j, bj[25:3], bj[2:0],
                                     exp_byte(bj[25:3], bj[2:0]));
                        end
                        cell_mismatch(opcode, a, i, got, want);
                        disable read_check_body;
                    end
                end
            end
            8'heb: begin // quad-io: quad addr + 6 mode clocks, quad data
                for (integer i = 20; i >= 0; i -= 4)
                    send_quad_nibble(a[i+3 -: 4]);
                send_quad_mode;
                for (integer i = 0; i < count; i++) begin
                    recv_quad(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            // ---- four-byte-address forms ---------------------------------
            // The address is sent as four bytes. If the engine consumed
            // only three, the low three would be taken as the address and
            // the fourth as a dummy clock, landing in a different burst --
            // which the pattern function catches, because the pattern is a
            // function of the burst address.
            8'h13: begin // read 4B: single addr, no dummy
                send_byte(a[31:24]); send_byte(a[23:16]);
                send_byte(a[15:8]); send_byte(a[7:0]);
                for (integer i = 0; i < count; i++) begin
                    recv_single(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h0c: begin // fast read 4B: single addr + configured dummy
                send_byte(a[31:24]); send_byte(a[23:16]);
                send_byte(a[15:8]); send_byte(a[7:0]);
                repeat (fast_wait) sclk_tick;
                for (integer i = 0; i < count; i++) begin
                    recv_single(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h3c: begin // dual-out 4B: single addr + 8 dummy, dual data
                send_byte(a[31:24]); send_byte(a[23:16]);
                send_byte(a[15:8]); send_byte(a[7:0]);
                send_byte(0);
                for (integer i = 0; i < count; i++) begin
                    recv_dual(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'h6c: begin // quad-out 4B: single addr + 8 dummy, quad data
                send_byte(a[31:24]); send_byte(a[23:16]);
                send_byte(a[15:8]); send_byte(a[7:0]);
                send_byte(0);
                for (integer i = 0; i < count; i++) begin
                    recv_quad(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'hbc: begin // dual-io 4B: 16 dual addr bits, 4 mode clocks
                for (integer i = 30; i >= 0; i -= 2)
                    send_dual_bits(a[i+1 -: 2]);
                send_dual_mode;
                for (integer i = 0; i < count; i++) begin
                    recv_dual(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            8'hec: begin // quad-io 4B: 8 quad addr nibbles, 6 mode clocks
                for (integer i = 28; i >= 0; i -= 4)
                    send_quad_nibble(a[i+3 -: 4]);
                send_quad_mode;
                for (integer i = 0; i < count; i++) begin
                    recv_quad(got);
                    want = expected_byte(a, i);
                    if (got !== want) begin cell_mismatch(opcode, a, i, got, want); disable read_check_body; end
                end
            end
            default: $fatal(1, "bad opcode %h", opcode[7:0]);
        endcase
        end : read_check_body
        deselect_spi;
        repeat (10) @(negedge clk);
        check_underrun(a, opcode);
    endtask

    // must_pass=1 (default): any failure is fatal. must_pass=0 explores:
    // failures are logged with EXPLORE-FAIL and the sweep continues, so
    // one thin corner cannot hide the rest of the matrix.
    task sweep_offsets(input [8:0] opcode, input integer count, input [31:0] base,
                         input bit must_pass = 1);
        explore_mode = !must_pass;
        for (integer off = 0; off < 8; off++)
            read_check(opcode, base + 32'(off), count);
        explore_mode = 0;
    endtask

    // Make the next refresh due k system clocks after CS falls, for every k
    // in one refresh event period (events alternate between chips at half
    // the per-chip period), with a sub-cycle SPI/system phase that also
    // walks. Each transaction starts at a different offset in the burst.
    localparam integer REFRESH_PERIOD = ((120 * 32000) / 8192) / 2;
    reg refresh_seen = 0;
    always @(negedge clk) if (!reset && {ras, cas, we} == 3'b001) refresh_seen = 1;
    task refresh_sweep(input [8:0] opcode, input real half, input [31:0] base,
                       input bit must_pass = 1);
        integer fails_before, thin_before;
        sclk_half = half;
        explore_mode = !must_pass;
        fails_before = explore_fails; thin_before = thin_hits;
        for (integer k = 0; k < REFRESH_PERIOD; k += 1) begin
            // Start k clocks short of the next refresh: wait for a REFRESH
            // (idle, so no debt is pending), then one event period less k.
            refresh_seen = 0;
            while (!refresh_seen) @(negedge clk);
            repeat (REFRESH_PERIOD - 1 - k) @(negedge clk);
            // Never zero: 0.25..8.5 ns, stepping 0.37 ns per transaction.
            /* verilator lint_off ZERODLY */
            #(0.25 + (k * 0.37) - $floor(k * 0.37 / 8.333) * 8.333);
            /* verilator lint_on ZERODLY */
            read_check(opcode, base + 32'(k % 8) + 32'((k / 8) * 64), 16);
        end
        explore_mode = 0;
        $display("quad_fast: refresh sweep %h @%0.1fMHz: %0d reads, %0d explore fails, %0d thin",
                 opcode[7:0], 1000.0/(2*half), REFRESH_PERIOD,
                 explore_fails - fails_before, thin_hits - thin_before);
    endtask

    // Continuous read mode: mode bits Axh after a 1-2-2/1-4-4 address make
    // the next transaction start with the address. Several such reads at
    // different offsets, then mode FFh leaves the mode, after which a
    // plain opcode must decode again.
    task cont_read_sequence(input [8:0] opcode, input real half, input [31:0] base);
        sclk_half = half;
        io_mode = 8'ha0;
        read_check(opcode, base, 24);              // enter
        skip_opcode = 1;
        for (integer off = 0; off < 8; off++)
            read_check(opcode, base + 32'h100 + 32'(off * 9), 24);
        io_mode = 8'hef;                           // M5-4 = 10 still: stay
        read_check(opcode, base + 32'h207, 16);
        io_mode = 8'hff;                           // leave
        read_check(opcode, base + 32'h300, 16);
        skip_opcode = 0;
        read_check(opcode[7:0] == 8'hec || opcode[7:0] == 8'hbc ? 9'h0c : 9'h0b,
                   base + 32'h400, 16);
        $display("quad_fast: continuous read %h @%0.1fMHz OK", opcode[7:0], 1000.0/(2*half));
    endtask

    // The mode-reset sequence a driver sends without knowing the mode:
    // FFh on IO0 for 8 clocks (quad) or FFFFh for 16 clocks (dual), with
    // the other IOs high.
    task cont_read_reset(input bit quad, input [31:0] base);
        io_mode = 8'ha0;
        read_check(quad ? 9'heb : 9'hbb, base, 8);
        select_spi;
        repeat (quad ? 8 : 16) begin
            if (quad) send_quad_nibble(4'hf); else send_dual_bits(2'b11);
        end
        deselect_spi;
        io_mode = 8'hff;
        read_check(9'h0b, base + 32'h80, 16);
        $display("quad_fast: continuous read reset (%s) OK", quad ? "quad FFh" : "dual FFFFh");
    endtask

    initial begin
        integer ref_before;
        repeat (4) @(negedge clk); reset = 0;
        repeat (13000) @(negedge clk); // SDRAM init (both chips)

        // Abort quad I/O after the last address nibble, before SCK resumes.
        // Starting at a bank's last byte forces the pair to open a different
        // bank. Sweep CS phase across its ACTIVATE-to-READ interval.
        cfg_4byte = 1;
        sclk_half = 7.143;
        for (integer delay_ns = 1; delay_ns <= 40; delay_ns++) begin
            automatic logic [31:0] crossing = 32'h3ff + 32'(delay_ns) * 32'h1000;
            select_spi;
            send_byte(8'hec);
            for (integer i = 28; i >= 0; i -= 4) send_quad_nibble(crossing[i +: 4]);
            /* verilator lint_off ZERODLY */
            #(delay_ns); cs = 1;
            /* verilator lint_on ZERODLY */
            #1000;
        end
        cfg_4byte = 0;
        ref_before = refreshes;
        #8000;
        if (refreshes == ref_before) $fatal(1, "no refresh after CS aborted a burst pair");

        // The next SPI read must work without a controller reset.
        sclk_half = 16.667;
        read_check(9'h03, 32'h001000, 16);

        // Calibration gate: quad-out at 30MHz, all offsets. This passed on
        // the old pipeline too; failure here means the DQ model timing is
        // off, not the RTL.
        sweep_offsets(9'h6b, 32, 32'h002000);
        $display("quad_fast: 30MHz calibration OK");

        // Slow read at 40MHz, all offsets (no dummy: hardest first burst).
        sclk_half = 12.5;
        sweep_offsets(9'h03, 32, 32'h003000);
        $display("quad_fast: 0x03 @40MHz OK");

        // Fast single at 70MHz.
        sclk_half = 7.143;
        sweep_offsets(9'h0b, 32, 32'h004000);
        $display("quad_fast: 0x0B @70MHz OK");

        // Dual-out at 50MHz, spot offsets.
        sclk_half = 10.0;
        read_check(9'h3b, 32'h005000, 32);
        read_check(9'h3b, 32'h005007, 32);
        $display("quad_fast: 0x3B @50MHz OK");

        // Dual-IO at 50 and 60MHz, all offsets.
        sweep_offsets(9'hbb, 32, 32'h006000);
        $display("quad_fast: 0xBB @50MHz OK");
        sclk_half = 8.333;
        sweep_offsets(9'hbb, 32, 32'h007000);
        $display("quad_fast: 0xBB @60MHz OK");

        // Quad-out at 50/60/70MHz, all offsets.
        sclk_half = 10.0;
        sweep_offsets(9'h6b, 32, 32'h008000);
        $display("quad_fast: 0x6B @50MHz OK");
        sclk_half = 8.333;
        sweep_offsets(9'h6b, 32, 32'h009000);
        $display("quad_fast: 0x6B @60MHz OK");
        sclk_half = 7.143;
        sweep_offsets(9'h6b, 32, 32'h00a000);
        $display("quad_fast: 0x6B @70MHz OK");

        // Quad-IO, every offset up to 70MHz: the controller fetches the
        // second burst itself right behind the first, so a read starting
        // at byte 7 no longer waits for a mode-phase post.
        sclk_half = 12.5;
        sweep_offsets(9'heb, 32, 32'h00b000);
        $display("quad_fast: 0xEB @40MHz OK");
        sclk_half = 10.0;
        sweep_offsets(9'heb, 32, 32'h00b800);
        $display("quad_fast: 0xEB @50MHz OK");
        sclk_half = 8.333;
        sweep_offsets(9'heb, 32, 32'h00c000);
        $display("quad_fast: 0xEB @60MHz OK");
        sclk_half = 7.143;
        sweep_offsets(9'heb, 32, 32'h00d000);
        $display("quad_fast: 0xEB @70MHz OK");
        // Beyond the SPI-domain Fmax of the routed design (explore).
        sclk_half = 6.25;
        sweep_offsets(9'heb, 32, 32'h00d800, 0);
        sweep_offsets(9'h6b, 32, 32'h00d800, 0);
        sclk_half = 7.143;
        // Dual-IO at 70MHz: the first burst starts at the byte-7 word's
        // half (critical word first), so offsets 6-7 meet the short mode
        // phase.
        sweep_offsets(9'hbb, 32, 32'h00e000);
        $display("quad_fast: 0xBB @70MHz OK");
        // Slow read above 40MHz (explore: only 3.5 clocks for all beats).
        sclk_half = 10.0;
        sweep_offsets(9'h03, 32, 32'h00f800, 0);
        sclk_half = 8.333;
        sweep_offsets(9'h03, 32, 32'h00f000, 0);

        // ---- four-byte addressing, every read command -----------------
        // Addresses with a non-zero third and fourth byte, so a three-byte
        // address phase would land in a different burst. All eight start
        // offsets each, at the frequency each command is documented for.
        // cfg_4byte is set so the engine accepts the mode commands too.
        cfg_4byte = 1'b1;
        sclk_half = 12.5;   // 40 MHz: no-dummy read, same limit as 0x03
        sweep_offsets(9'h13, 32, 32'h0023_4500);
        $display("quad_fast: 0x13 4-byte read @40MHz OK");
        sclk_half = 7.143;  // 70 MHz: 8 dummy clocks, same as 0x0B
        sweep_offsets(9'h0c, 32, 32'h0123_4500);
        $display("quad_fast: 0x0C 4-byte fast read @70MHz OK");
        sclk_half = 10.0;   // 50 MHz, same as 0x3B
        sweep_offsets(9'h3c, 32, 32'h0123_4500);
        $display("quad_fast: 0x3C 4-byte dual-out @50MHz OK");
        sclk_half = 7.143;  // 70 MHz, same as 0x6B
        sweep_offsets(9'h6c, 32, 32'h0123_4500);
        $display("quad_fast: 0x6C 4-byte quad-out @70MHz OK");
        sclk_half = 7.143;  // 70 MHz, same as 0xBB
        sweep_offsets(9'hbc, 32, 32'h0123_4500);
        $display("quad_fast: 0xBC 4-byte dual-io @70MHz OK");
        sclk_half = 7.143;  // 70 MHz, same as 0xEB
        sweep_offsets(9'hec, 32, 32'h0023_4500);
        $display("quad_fast: 0xEC 4-byte quad-io @70MHz OK");
        // Long sequential runs across row/bank boundaries with refresh
        // coexistence: 2KB from 0x3FF800 crosses the 4KB row at 0x400000
        // plus bank boundaries on the way. (Chip select is byte 25,
        // unreachable in 3-byte addressing; it rides the same latched path
        // as the row bits.)
        sclk_half = 8.333;
        ref_before = refreshes;
        read_check(9'h6b, 32'h3ff800, 2048);
        if (refreshes == ref_before)
            $fatal(1, "no SDRAM refresh during 2KB streaming read");
        $display("quad_fast: 2KB 0x6B @60MHz row/bank crossing OK (%0d refreshes)",
                 refreshes - ref_before);
        ref_before = refreshes;
        read_check(9'heb, 32'h3ff000, 2048);
        if (refreshes == ref_before)
            $fatal(1, "no SDRAM refresh during 2KB streaming read");
        $display("quad_fast: 2KB 0xEB @60MHz row/bank crossing OK (%0d refreshes)",
                 refreshes - ref_before);

        cont_read_sequence(9'heb, 12.5,  32'h060000);
        cont_read_sequence(9'hbb, 8.333, 32'h061000);
        cont_read_reset(1, 32'h062000);
        cont_read_reset(0, 32'h063000);
        // cfg_4byte is still set from the four-byte section above.
        cont_read_sequence(9'hec, 12.5,  32'h0123_6400);
        cont_read_sequence(9'hbc, 8.333, 32'h0123_7400);

        // Refresh-phase sweeps at each documented limit (must pass), then
        // beyond them (underruns allowed, protocol violations are not).
        refresh_sweep(9'h03, 12.5,  32'h010000);
        refresh_sweep(9'h0b, 7.143, 32'h018000);
        refresh_sweep(9'h3b, 10.0,  32'h020000);
        refresh_sweep(9'hbb, 8.333, 32'h028000);
        refresh_sweep(9'h6b, 7.143, 32'h030000);
        refresh_sweep(9'heb, 7.143, 32'h038000);
        refresh_sweep(9'hbb, 7.143, 32'h048000);
        refresh_sweep(9'h03, 10.0,  32'h050000, 0);

        short_read_run(25.0, 2000);
        $display("quad_fast: 2000 short 0x0B reads @20MHz, 15ns deselect OK");

        // The mode pair: 0xB7 widens the address phase of the plain 0x03
        // and 0xE9 narrows it again. Placed after the streaming runs
        // because it changes pipeline state that the 60 MHz corners above
        // depend on; it is a decode check, so the frequency is irrelevant.
        sclk_half = 10.0;
        read_after_mode(8'hb7, 1'b1, 32'h0123_4500);
        $display("quad_fast: 0xB7 widens the 0x03 address phase to four bytes OK");
        read_after_mode(8'he9, 1'b0, 32'h0123_4500);
        $display("quad_fast: 0xE9 narrows it back to three bytes OK");
        // A chip that does not advertise four-byte addressing ignores 0xB7
        // outright, so 0x03 stays three bytes.
        cfg_4byte = 1'b0;
        read_after_mode(8'hb7, 1'b0, 32'h0123_4500);
        $display("quad_fast: 0xB7 ignored when the chip has no 4-byte support OK");
        cfg_4byte = 1'b0;

        // Profile reads admit native addressing and quad data even with
        // cfg_4byte/QE off. Configured waits must not shift mode parsing or
        // disappear on the next opcode-less transaction.
        cfg_profile_valid = 1;
        cfg_profile[227:224] = 8;
        cfg_jedec_id = 24'h1920c2;
        cfg_profile[111:104] = 8'h40; // Macronix: dual 6, quad 4 clocks.
        cfg_profile_epoch++;
        dual_wait = 6; quad_wait = 4; fast_wait = 6;
        cont_read_sequence(9'heb, 16.667, 32'h064000);
        cont_read_sequence(9'hbc, 16.667, 32'h0123_7400);
        cont_read_sequence(9'hec, 16.667, 32'h0123_8400);

        // Reseed while the prior profile is in continuous mode. Micron's
        // BB/EB are dummy-only: deliberately put the entry pattern 10 in
        // those dummy clocks, then require a new opcode on every read.
        io_mode = 8'ha0;
        read_check(9'heb, 32'h065000, 16);
        cfg_jedec_id = 24'h18ba20;
        cfg_profile[111:104] = 0;
        cfg_profile_epoch++;
        dual_wait = 8; quad_wait = 10; fast_wait = 8;
        sclk_half = 12.5;
        read_check(9'hbb, 32'h066000, 16);
        read_check(9'hbb, 32'h066007, 16);
        read_check(9'heb, 32'h067000, 16);
        read_check(9'heb, 32'h067007, 16);
        read_check(9'h0b, 32'h067100, 16);

        $display("PASS QUAD_FAST: single/dual/quad 30-70MHz, 3- and 4-byte addressing incl. the 0xB7/0xE9 mode pair, continuous read mode, offsets 0-7, crossings, refresh sweeps (thin flags: %0d, explore fails: %0d, explore thin: %0d)", thin_hits, explore_fails, explore_thin);
        $finish;
    end

    initial begin
        #100000000;
        $fatal(1, "QUAD_FAST test timeout");
    end
endmodule
