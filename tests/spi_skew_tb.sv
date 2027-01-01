`timescale 1ns/1ps

// SPI reads through spi_trx and each board's memory controller, with the
// synchronizers of the request levels skewed against each other.
//
// ACTIVATE, READ and the pair level are gated with chip select and then
// synchronized one by one, so each can see either edge of chip select a clock
// before or after the controller does. Every combination must return the right
// data without a fault report, also after a read that was cut short, and must
// leave the memory to the host afterwards. The lookahead toggle is not gated,
// but late in the same way.
// Delays are variable but never zero.
/* verilator lint_off ZERODLY */
module spi_skew_tb;
    localparam integer ROUNDS = 30;  // Per skew. +verilator+seed+N for others
    reg reset = 1, sck = 0, cs = 1, mosi = 0, host_req = 0;
    reg [4:0] skew = 0;     // Seen late: {toggle, chip select by the controller, by pair, READ, ACTIVATE}
    wire [1:0] miso, host_done, underrun;
    real half;

    skew_sdram sdram_25k(.*, .miso(miso[0]), .host_done(host_done[0]), .underrun(underrun[0]));
    skew_ddr3  ddr3_20k (.*, .miso(miso[1]), .host_done(host_done[1]), .underrun(underrun[1]));

    function automatic [7:0] data(input [23:0] addr);
        data = 8'(addr[10:3] * 8'h9d) ^ 8'(addr[18:11] * 8'hcb) ^
               8'(addr[23:19] * 8'h7f) ^ 8'(addr[2:0] * 8'h57) ^ 8'h51;
    endfunction

    task automatic send(input [7:0] value);
        for (integer i = 7; i >= 0; i--) begin
            mosi = value[i]; #(half); sck = 1; #(half); sck = 0;
        end
    endtask

    task automatic read(input [23:0] addr, input integer count, input bit fast);
        reg [7:0] got [0:1];
        cs = 0; #(half);
        send(fast ? 8'h0b : 8'h03);
        send(addr[23:16]); send(addr[15:8]); send(addr[7:0]);
        if (fast) send(0);
        for (integer n = 0; n < count; n++) begin
            for (integer i = 7; i >= 0; i--) begin
                #(half); got[0][i] = miso[0]; got[1][i] = miso[1]; sck = 1;
                #(half); sck = 0;
            end
            foreach (got[board]) if (got[board] !== data(addr + 24'(n)))
                $fatal(1, "%s, skew %b: read %h byte %0d: got %h, expected %h",
                       board == 0 ? "25K" : "20K", skew, addr, n, got[board], data(addr + 24'(n)));
        end
        #(half); cs = 1;
        if (underrun != 0) $fatal(1, "skew %b: underrun %b reported for a good read of %h", skew, underrun, addr);
        deselected;
    endtask

    // A host may give up at any clock, with any request outstanding.
    task automatic cut_short;
        integer clocks;
        reg [39:0] header;
        clocks = $urandom_range(24, 100); header = {8'h0b, 24'($urandom), 8'h00};
        cs = 0; #(half);
        for (integer n = 0; n < clocks; n++) begin
            mosi = n < 40 && header[39 - n]; #(half); sck = 1; #(half); sck = 0;
        end
        #($urandom_range(1, 10)); cs = 1;
        deselected;
    endtask

    task automatic deselected;
        // The controllers must sample chip select high at least once, so it
        // has to stay high for longer than a system clock (10.04 ns on the 20K).
        #(11 + $urandom_range(0, 2) * $urandom_range(0, 40));
    endtask

    task automatic host_access;
        host_req = 1;
        fork begin
            fork
                wait (host_done == 2'b11);
                begin #20000; $fatal(1, "skew %b: host locked out (done %b)", skew, host_done); end
            join_any
            disable fork;
        end join
        host_req = 0; #400;
    endtask

    // The 20K is too slow for 0x03 at 24 MHz.
    task automatic checked_read(input bit aligned, input integer count);
        integer speed;
        speed = $urandom_range(0, 2);
        half = speed == 0 ? 20.833 : speed == 1 ? 41.667 : 150;
        read(24'($urandom) & (aligned ? 24'hfffff8 : 24'hffffff), count,
             speed == 0 || $urandom_range(0, 1) == 1);
    endtask

    initial begin
        #100 reset = 0; #150000;
        for (integer round = 0; round < 32 * ROUNDS; round++) begin
            // Changing it while a level moves would invent an edge.
            #100 skew = 5'(round / ROUNDS); #100;
            // The first read may end anywhere, with requests outstanding.
            checked_read(0, $urandom_range(1, 24));
            checked_read($urandom_range(0, 1) == 1, 16);
            repeat (3) begin
                half = $urandom_range(0, 1) == 1 ? 7.5 : 20.833;
                cut_short;
                checked_read($urandom_range(0, 1) == 1, 12);
            end
            if (round % 5 == 0) host_access;
        end
        $display("PASS SPI SKEW: %0d reads on both controllers, all skews, after full and cut-short reads, host access",
                 32 * ROUNDS * 5);
        $finish;
    end
endmodule

// The SPI side, common to both boards.
module skew_spi(
    input wire clk, reset, sck, cs, mosi,
    output wire miso, underrun, active, inhibit, activate, read, continuation, pair, toggle,
    output wire [23:0] addr, addr2,
    output wire [1:0] word,
    input wire [63:0] buffer_a, buffer_b,
    input wire valid_a, valid_b,
    input wire [3:0] beats_a, beats_b
);
    spi_trx spi(.clk(clk), .spi_clk(sck), .spi_reset(reset), .spi_csel(cs), .spi_active(active),
        .spi_io0_in(mosi), .spi_io1_in(1'b0), .spi_io2_in(1'b1), .spi_io3_in(1'b1), .spi_io1_out(miso), .prefetch_underrun(underrun),
        .ram_inhibit_refresh(inhibit), .ram_activate(activate), .ram_read(read),
        .ram_continuation(continuation), .ram_pair(pair), .ram_post_toggle(toggle),
        .ram_addr(addr), .ram_addr2(addr2), .ram_word(word),
        .ram_read_buffer(buffer_a), .ram_read_buffer_b(buffer_b),
        .ram_read_valid_a(valid_a), .ram_read_valid_b(valid_b),
        .ram_read_beats_a(beats_a), .ram_read_beats_b(beats_b),
        .write_done(1'b0), .cfg_jedec_id(24'h1840ef), .cfg_4byte(1'b0),
        .cfg_profile('0), .cfg_profile_valid(1'b0), .cfg_profile_epoch('0),
        .cfg_erase_wren(1'b0), .cfg_erase_waddr('0), .cfg_erase_wdata('0),
        .cfg_chip_erase_bursts(24'h1fffff), .sfdp_rdata(8'hff));
endmodule

// What each synchronizer's first stage holds after a clock, given the skew.
module skew_levels(
    input wire clk, active, activate, read, pair, toggle,
    input wire [4:0] skew,
    output wire s_active, s_activate, s_read, s_pair, s_toggle
);
    reg [3:0] now = 0;
    reg       active_was = 0;
    reg [1:0] toggles = 0;
    always @(posedge clk) begin
        now    <= {active, pair, read, activate};
        active_was <= now[3];
        toggles <= {toggles[0], toggle};
    end
    assign s_toggle   = toggles[skew[4]];
    assign s_active   = skew[3] ? active_was : now[3];
    assign s_pair     = now[2] && (skew[2] ? active_was : now[3]);
    assign s_read     = now[1] && (skew[1] ? active_was : now[3]);
    assign s_activate = now[0] && (skew[0] ? active_was : now[3]);
endmodule

module skew_sdram(
    input wire reset, sck, cs, mosi, host_req,
    input wire [4:0] skew,
    output wire miso, underrun,
    output reg host_done
);
    reg clk = 0;
    always #4.167 clk = ~clk;

    wire active, inhibit, activate, read, continuation, pair, toggle;
    wire [23:0] addr, addr2;
    wire [1:0] word;
    wire [63:0] buffer_a, buffer_b;
    wire valid_a, valid_b, accept;
    wire [3:0] beats_a, beats_b;
    skew_spi spi(.*);

    wire ras, cas, we, chip;
    wire [1:0] bank;
    wire [12:0] a;
    wire [15:0] dq;
    sdram #(.CLK_FREQ_MHZ(120)) ram(.clk(clk), .aux_clk(clk), .reset(reset), .dq_io(dq),
        .spi_active(active), .spi_activity_toggle(1'b0), .spi_inhibit_refresh(inhibit),
        .spi_cmd_activate(activate), .spi_cmd_read(read), .spi_cmd_post_toggle(toggle),
        .spi_cmd_continuation(continuation), .spi_cmd_pair(pair),
        .spi_addr(addr[22:0]), .spi_addr2(addr2[22:0]), .spi_word(word),
        .access_cmd({1'b0, host_req && !host_done}), .access_addr(25'h40), .access_accept(accept),
        .inhibit_refresh(1'b0), .write_buffer(64'b0),
        .read_buffer(buffer_a), .read_buffer_b(buffer_b),
        .read_valid_a(valid_a), .read_valid_b(valid_b), .read_beats_a(beats_a), .read_beats_b(beats_b),
        .ras_o(ras), .cas_o(cas), .we_o(we), .cs_o(chip), .ba_o(bank), .a_o(a));
    sdram_bank_checker banks(.clk(clk), .enable(!reset), .cs(chip), .ras(ras),
        .cas(cas), .we(we), .ba(bank), .a(a));

    wire s_active, s_activate, s_read, s_pair, s_toggle;
    skew_levels levels(.*);
    always @(negedge clk) if (!reset) begin
        ram.spi_active_buf[0]       = s_active;
        ram.spi_cmd_activate_buf[0] = s_activate;
        ram.spi_cmd_read_buf[0]     = s_read;
        ram.spi_pair_buf[0]         = s_pair;
        ram.spi_post_sync[0]        = s_toggle;
    end

    initial host_done = 0;
    always @(posedge clk) host_done <= host_req && (host_done || accept);

    // CAS latency 2, burst length 4, wrapping from the start column.
    reg [12:0] row [0:1][0:3];
    reg [15:0] beat [0:4];
    reg [4:0]  beat_valid = 0;
    reg [15:0] dq_out;
    reg        dq_valid = 0;
    assign dq = dq_valid ? dq_out : 16'hz;
    always @(negedge clk) begin
        dq_out <= beat[0]; dq_valid <= beat_valid[0];
        for (integer i = 0; i < 4; i++) beat[i] <= beat[i+1];
        beat_valid <= beat_valid >> 1;
        if ({ras, cas, we} == 3'b011) row[chip][bank] <= a;
        if ({ras, cas, we} == 3'b101) begin
            beat_valid <= 5'b11110;
            for (integer i = 0; i < 4; i++) begin
                automatic logic [1:0]  w = 2'(i) + a[1:0];
                automatic logic [25:0] byte_addr = {chip, row[chip][bank], bank, a[8:2], w, 1'b0};
                beat[i+1] <= {spi_skew_tb.data(byte_addr[23:0] | 24'd1), spi_skew_tb.data(byte_addr[23:0])};
            end
        end
    end
endmodule

module skew_ddr3(
    input wire reset, sck, cs, mosi, host_req,
    input wire [4:0] skew,
    output wire miso, underrun,
    output reg host_done
);
    reg clk = 0;
    always #5.022 clk = ~clk;

    wire active, inhibit, activate, read, continuation, pair, toggle;
    wire [23:0] addr, addr2;
    wire [1:0] word;
    wire [63:0] buffer_a, buffer_b;
    wire valid_a, valid_b, accept;
    wire [3:0] beats_a, beats_b;
    skew_spi spi(.*);

    wire rd, wr, refresh, act, rd_open, auto_pre, pre;
    wire [25:0] ddr_addr;
    reg  [63:0] dout = 0;
    reg ready_lo = 0, ready = 0, busy = 0, row_open = 0;
    ddr3_norbert_bridge bridge(.clk(clk), .reset(reset),
        .ddr_rd(rd), .ddr_wr(wr), .ddr_refresh(refresh), .ddr_act(act), .ddr_rd_open(rd_open),
        .ddr_auto_pre(auto_pre), .ddr_pre(pre), .ddr_addr(ddr_addr), .ddr_dout64(dout),
        .ddr_data_ready_lo(ready_lo), .ddr_data_ready(ready), .ddr_busy(busy),
        .ddr_row_open(row_open), .ddr_init_done(!reset),
        .spi_active(active), .spi_activity_toggle(1'b0), .spi_inhibit_refresh(inhibit),
        .spi_cmd_activate(activate), .spi_cmd_read(read), .spi_cmd_post_toggle(toggle),
        .spi_cmd_continuation(continuation), .spi_cmd_pair(pair),
        .spi_addr(addr), .spi_addr2(addr2), .spi_word(word), .spi_redirect_pending(1'b0),
        .access_cmd({1'b0, host_req && !host_done}), .access_addr(26'h40), .access_accept(accept),
        .inhibit_refresh(1'b0), .write_buffer(64'b0),
        .read_buffer(buffer_a), .read_buffer_b(buffer_b),
        .read_valid_a(valid_a), .read_valid_b(valid_b), .read_beats_a(beats_a), .read_beats_b(beats_b));

    wire s_active, s_activate, s_read, s_pair, s_toggle;
    skew_levels levels(.*);
    always @(negedge clk) if (!reset) begin
        bridge.spi_active_s[0] = s_active;
        bridge.spi_act_s[0]    = s_activate;
        bridge.spi_rd_s[0]     = s_read;
        bridge.spi_pair_s[0]   = s_pair;
        bridge.spi_post_tog_s[0] = s_toggle;
    end

    initial host_done = 0;
    always @(posedge clk) host_done <= host_req && (host_done || accept);

    // Command durations as in ddr3_bridge_tb.
    reg [4:0]  left = 0;
    reg        reading = 0, row_after = 0;
    reg [63:0] burst;
    always @(posedge clk) begin
        ready_lo <= 0; ready <= 0;
        if (!busy) begin
            if (rd || rd_open || act || pre || refresh || wr) begin
                busy      <= 1;
                reading   <= rd || rd_open;
                row_after <= act || (rd_open && !auto_pre);
                left      <= rd ? 17 : rd_open ? 15 : refresh ? 12 : wr ? 7 : 2;
                for (integer i = 0; i < 8; i++)
                    burst[i*8 +: 8] <= spi_skew_tb.data({ddr_addr[22:2], 3'(i)});
            end
        end else begin
            left <= left - 1'b1;
            if (reading && left == 9) begin dout[31:0] <= burst[31:0]; ready_lo <= 1; end
            if (left == 1) begin
                busy <= 0; row_open <= row_after;
                if (reading) begin dout <= burst; ready <= 1; end
            end
        end
    end
endmodule
