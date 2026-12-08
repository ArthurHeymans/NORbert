// Testbench for src/sd_card.v (Verilator / Icarus Verilog)
// Exercises full 1-bit & 4-bit SDHC protocol and review-hardened edge cases:
//   - Bus contention monitor on CMD and DAT[3:0]
//   - Exact N_CRC == 2 Z-clock write CRC status timing in both DS (25 MHz) & HS (50 MHz)
//   - CMD0 -> CMD8 -> CMD5 (silent) -> ACMD41 (HCS=0 stays busy, HCS=1 ready)
//   - CMD2 -> CMD3 -> CMD9 (CSD v2) -> CMD10 (CID) -> CMD7 -> CMD13
//   - ACMD51 (SCR 1-bit) -> 1-bit CMD17 & CMD24 write -> ACMD6 (4-bit) -> ACMD13
//   - CMD6 check mode, invalid group-2 rejection (max_current=0, no speed switch), HS switch
//   - CMD23 cancelled by intervening CMD13, CMD23+CMD18 auto-stop, CMD18+CMD12
//   - 4-bit DS & HS writes, bad write CRC (101 token), CMD23+CMD25, CMD25+CMD12+ACMD22
//   - Erase sequence reset on intervening CMD17 (ERASE_RESET, data preserved) & real CMD38 erase
//   - Read-only CMD24 and CMD38 WP_VIOLATION
//   - STOP during stalled RAM draining 2 queued CMD25 writes without data loss
//   - Oversized cfg_sectors clamping (no LBA aliasing)
`timescale 1ns / 1ps
`default_nettype none

module sd_card_tb;
    // System clock: 100 MHz (10 ns period)
    reg clk = 1'b0;
    always #5 clk = ~clk;

    // SD clock: starts at 25 MHz (40 ns), switches to 50 MHz (20 ns) in HS mode
    reg sd_clk_en = 1'b1;
    reg sd_hs_clk = 1'b0;
    reg sd_clk    = 1'b0;
    always begin
        if (sd_hs_clk)
            #10 sd_clk = sd_clk_en ? ~sd_clk : 1'b0;
        else
            #20 sd_clk = sd_clk_en ? ~sd_clk : 1'b0;
    end

    reg        reset         = 1'b1;
    reg        sd_enable     = 1'b0;
    reg [23:0] cfg_sectors   = 24'd2048; // 1 MiB (C_SIZE = 1)
    reg        cfg_readonly  = 1'b0;
    reg        cfg_hs_enable = 1'b1;
    reg        cfg_fall_launch = 1'b1; // Default Speed tests start with spec timing

    // DRAM client model (64-bit bursts; models first 16 sectors = 1024 bursts)
    wire [1:0]  ram_access_cmd;
    wire [25:0] ram_access_addr;
    wire [63:0] ram_write_data;
    wire        ram_inhibit_refresh;
    reg         ram_cmd_busy      = 1'b0;
    reg         ram_access_accept = 1'b0;
    reg         ram_read_busy     = 1'b0;
    reg [63:0]  ram_read_buffer   = 64'd0;
    wire        sd_dma_busy;

    reg         ram_stall         = 1'b0;
    reg [63:0]  dram [0:1023]; // 16 sectors x 64 bursts
    reg [3:0]   dram_lat;
    reg         dram_op_rd;
    reg [9:0]   dram_idx;
    reg [63:0]  dram_wdata;

    always @(posedge clk) begin
        ram_access_accept <= 1'b0;
        if (reset) begin
            ram_cmd_busy  <= 1'b0;
            ram_read_busy <= 1'b0;
            dram_lat      <= 4'd0;
        end else if (dram_lat != 4'd0) begin
            if (!ram_stall) begin
                dram_lat <= dram_lat - 4'd1;
                if (dram_lat == 4'd1) begin
                    if (dram_op_rd)
                        ram_read_buffer <= dram[dram_idx];
                    else
                        dram[dram_idx] <= dram_wdata;
                    ram_cmd_busy  <= 1'b0;
                    ram_read_busy <= 1'b0;
                end
            end
        end else if (ram_access_cmd != 2'b00 && !ram_cmd_busy && !ram_stall) begin
            ram_access_accept <= 1'b1;
            ram_cmd_busy      <= 1'b1;
            dram_op_rd        <= (ram_access_cmd == 2'b01);
            ram_read_busy     <= (ram_access_cmd == 2'b01);
            dram_idx          <= ram_access_addr[11:2];
            dram_wdata        <= ram_write_data;
            dram_lat          <= 4'd6;
        end
    end

    // SD Bus (host + card with pull-ups and contention checking)
    reg        host_cmd_oe  = 1'b0;
    reg        host_cmd_out = 1'b1;
    reg [3:0]  host_dat_oe  = 4'h0;
    reg [3:0]  host_dat_out = 4'hF;

    wire       card_cmd_out, card_cmd_oe;
    wire [3:0] card_dat_out, card_dat_oe;

    always @(posedge sd_clk) begin
        if (!reset && sd_enable) begin
            if (host_cmd_oe && card_cmd_oe)
                $fatal(1, "CMD bus contention detected!");
            if ((host_dat_oe & card_dat_oe) != 4'h0)
                $fatal(1, "DAT bus contention detected: host=%b card=%b", host_dat_oe, card_dat_oe);
        end
    end

    wire sd_cmd_bus = host_cmd_oe ? host_cmd_out : (card_cmd_oe ? card_cmd_out : 1'b1);
    wire [3:0] sd_dat_bus = {
        host_dat_oe[3] ? host_dat_out[3] : (card_dat_oe[3] ? card_dat_out[3] : 1'b1),
        host_dat_oe[2] ? host_dat_out[2] : (card_dat_oe[2] ? card_dat_out[2] : 1'b1),
        host_dat_oe[1] ? host_dat_out[1] : (card_dat_oe[1] ? card_dat_out[1] : 1'b1),
        host_dat_oe[0] ? host_dat_out[0] : (card_dat_oe[0] ? card_dat_out[0] : 1'b1)
    };

    wire        sd_active;
    wire        log_cmd_toggle;
    wire        log_is_acmd;
    wire        log_crc_err;
    wire [5:0]  log_cmd_idx;
    wire [31:0] log_cmd_arg;

    sd_card #(
        .DEFAULT_SECTORS(24'd2048)
    ) dut (
        .clk(clk),
        .reset(reset),
        .sd_enable(sd_enable),
        .cfg_sectors(cfg_sectors),
        .cfg_readonly(cfg_readonly),
        .cfg_hs_enable(cfg_hs_enable),
        .cfg_fall_launch(cfg_fall_launch),
        .ram_access_cmd(ram_access_cmd),
        .ram_access_addr(ram_access_addr),
        .ram_write_data(ram_write_data),
        .ram_inhibit_refresh(ram_inhibit_refresh),
        .ram_cmd_busy(ram_cmd_busy),
        .ram_access_accept(ram_access_accept),
        .ram_read_busy(ram_read_busy),
        .ram_read_buffer(ram_read_buffer),
        .sd_dma_busy(sd_dma_busy),
        .sd_clk(sd_clk),
        .sd_cmd_in(sd_cmd_bus),
        .sd_cmd_out(card_cmd_out),
        .sd_cmd_oe(card_cmd_oe),
        .sd_dat_in(sd_dat_bus),
        .sd_dat_out(card_dat_out),
        .sd_dat_oe(card_dat_oe),
        .sd_active(sd_active),
        .log_cmd_toggle(log_cmd_toggle),
        .log_is_acmd(log_is_acmd),
        .log_crc_err(log_crc_err),
        .log_cmd_idx(log_cmd_idx),
        .log_cmd_arg(log_cmd_arg)
    );

    // CRC helpers
    function [6:0] calc_crc7;
        input [6:0] crc;
        input       b;
        begin
            calc_crc7 = {crc[5:0], 1'b0} ^ ((crc[6] ^ b) ? 7'h09 : 7'h00);
        end
    endfunction

    function [15:0] calc_crc16;
        input [15:0] crc;
        input        b;
        begin
            calc_crc16 = {crc[14:0], 1'b0} ^ ((crc[15] ^ b) ? 16'h1021 : 16'h0000);
        end
    endfunction

    // Host BFM tasks
    task automatic send_cmd(input [5:0] idx, input [31:0] arg);
        reg [39:0] hdr;
        reg [6:0]  crc;
        reg [47:0] frame;
        integer i;
        begin
            hdr = {2'b01, idx, arg};
            crc = 7'd0;
            for (i = 39; i >= 0; i = i - 1)
                crc = calc_crc7(crc, hdr[i]);
            frame = {hdr, crc, 1'b1};
            for (i = 47; i >= 0; i = i - 1) begin
                @(negedge sd_clk);
                host_cmd_oe  = 1'b1;
                host_cmd_out = frame[i];
            end
            @(negedge sd_clk);
            host_cmd_oe  = 1'b0;
            host_cmd_out = 1'b1;
        end
    endtask

    // Send a command with one flipped bit, numbered from the end bit.
    task automatic send_cmd_corrupt(input [5:0] idx, input [31:0] arg, input integer bit_idx);
        reg [39:0] hdr;
        reg [6:0]  crc;
        reg [47:0] frame;
        integer i;
        begin
            hdr = {2'b01, idx, arg};
            crc = 7'd0;
            for (i = 39; i >= 0; i = i - 1)
                crc = calc_crc7(crc, hdr[i]);
            frame = {hdr, crc, 1'b1};
            frame[bit_idx] = ~frame[bit_idx];
            for (i = 47; i >= 0; i = i - 1) begin
                @(negedge sd_clk);
                host_cmd_oe  = 1'b1;
                host_cmd_out = frame[i];
            end
            @(negedge sd_clk);
            host_cmd_oe  = 1'b0;
            host_cmd_out = 1'b1;
        end
    endtask

    // Crosstalk model: pull the released CMD line low for single clocks.
    // `period` clocks apart for n clocks, ending right before the caller's
    // next command.
    task automatic cmd_glitches(input integer n, input integer period);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                @(negedge sd_clk);
                host_cmd_oe  = 1'b1;
                host_cmd_out = (i % period) != 0;
            end
            @(negedge sd_clk);
            host_cmd_oe  = 1'b0;
            host_cmd_out = 1'b1;
        end
    endtask

    // Clocks between a command's end bit and the response start bit.
    integer ncr_expect = 5;

    // Send a command that is disturbed around the rising clock edge on every
    // third bit (as crosstalk from the card's own DAT outputs would do) and
    // clean around every falling edge. A host that launches just after a
    // rising edge lets both receivers complete on the same clock instead.
    task automatic send_cmd_disturbed(input [5:0] idx, input [31:0] arg,
                                      input bit launch_rising = 1'b0);
        reg [39:0] hdr;
        reg [6:0]  crc;
        reg [47:0] frame;
        integer i, half;
        begin
            half = sd_hs_clk ? 10 : 20;
            hdr = {2'b01, idx, arg};
            crc = 7'd0;
            for (i = 39; i >= 0; i = i - 1)
                crc = calc_crc7(crc, hdr[i]);
            frame = {hdr, crc, 1'b1};
            for (i = 47; i >= 0; i = i - 1) begin
                if (launch_rising) begin
                    @(posedge sd_clk); #3;
                end else begin
                    @(negedge sd_clk);
                end
                host_cmd_oe  = 1'b1;
                host_cmd_out = frame[i];
                if (launch_rising && i == 20) begin
                    // The falling sample is already latched. Leave CMD
                    // inverted across the rising sample until the next bit.
                    #(2 * half - 6) host_cmd_out = ~frame[i];
                end else if (!launch_rising && i % 3 == 0) begin
                    #(half - 3) host_cmd_out = ~frame[i];
                    #6          host_cmd_out = frame[i];
                end
            end
            if (launch_rising) begin
                @(posedge sd_clk); #3;
            end else begin
                @(negedge sd_clk);
            end
            host_cmd_oe  = 1'b0;
            host_cmd_out = 1'b1;
        end
    endtask

    task automatic recv_resp48(
        input  bit        check_crc,
        output reg [47:0] resp,
        output bit        ok
    );
        integer i, timeout;
        reg [6:0] crc;
        begin
            ok   = 1'b0;
            resp = 48'd0;
            timeout = 0;
            while (timeout < 64) begin
                @(posedge sd_clk);
                if (sd_cmd_bus == 1'b0) begin
                    // The start bit must be sampled six clocks after the
                    // command's end bit (N_CR = N_ID = 5 released clocks).
                    if (timeout != ncr_expect)
                        $fatal(1, "N_CR violation: response after %0d clocks, expected %0d",
                               timeout, ncr_expect);
                    resp[47] = 1'b0;
                    for (i = 46; i >= 0; i = i - 1) begin
                        @(posedge sd_clk);
                        resp[i] = sd_cmd_bus;
                    end
                    ok = 1'b1;
                    timeout = 64;
                end else begin
                    timeout = timeout + 1;
                end
            end
            if (ok && check_crc) begin
                crc = 7'd0;
                for (i = 47; i >= 8; i = i - 1)
                    crc = calc_crc7(crc, resp[i]);
                if (crc !== resp[7:1] || resp[0] !== 1'b1) begin
                    $fatal(1, "RESP48 CRC/end mismatch: resp=%012x expected_crc=%02x got=%02x",
                           resp, crc, resp[7:1]);
                end
            end
        end
    endtask

    task automatic recv_resp136(output reg [135:0] resp);
        integer i, timeout;
        reg [6:0] crc;
        begin
            resp = 136'd0;
            timeout = 0;
            while (timeout < 64) begin
                @(posedge sd_clk);
                if (sd_cmd_bus == 1'b0) begin
                    if (timeout != 5)
                        $fatal(1, "N_CR violation: R2 after %0d clocks, expected 5", timeout);
                    resp[135] = 1'b0;
                    for (i = 134; i >= 0; i = i - 1) begin
                        @(posedge sd_clk);
                        resp[i] = sd_cmd_bus;
                    end
                    timeout = 64;
                end else begin
                    timeout = timeout + 1;
                end
            end
            if (resp[135:128] !== 8'h3F)
                $fatal(1, "RESP136 bad header: %02x", resp[135:128]);
            crc = 7'd0;
            for (i = 127; i >= 8; i = i - 1)
                crc = calc_crc7(crc, resp[i]);
            if (crc !== resp[7:1] || resp[0] !== 1'b1)
                $fatal(1, "RESP136 CRC/end mismatch: expected=%02x got=%02x end=%b",
                       crc, resp[7:1], resp[0]);
        end
    endtask

    reg [7:0] rx_buf [0:511];
    reg [7:0] tx_buf [0:511];

    task automatic recv_dat_block(input bit mode4, input integer nbytes);
        integer i, b, timeout;
        reg [15:0] c0, c1, c2, c3;
        reg [15:0] g0, g1, g2, g3;
        reg [7:0]  val;
        begin
            timeout = 0;
            while (timeout < 2000) begin
                @(posedge sd_clk);
                if (mode4 ? (sd_dat_bus == 4'h0) : (sd_dat_bus[0] == 1'b0))
                    timeout = 2000;
                else
                    timeout = timeout + 1;
            end
            if (mode4 ? (sd_dat_bus != 4'h0) : (sd_dat_bus[0] != 1'b0))
                $fatal(1, "Timeout waiting for DAT start bit (mode4=%0d nbytes=%0d)", mode4, nbytes);

            c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
            for (i = 0; i < nbytes; i = i + 1) begin
                if (mode4) begin
                    @(posedge sd_clk);
                    val[7:4] = sd_dat_bus;
                    c3 = calc_crc16(c3, sd_dat_bus[3]);
                    c2 = calc_crc16(c2, sd_dat_bus[2]);
                    c1 = calc_crc16(c1, sd_dat_bus[1]);
                    c0 = calc_crc16(c0, sd_dat_bus[0]);
                    @(posedge sd_clk);
                    val[3:0] = sd_dat_bus;
                    c3 = calc_crc16(c3, sd_dat_bus[3]);
                    c2 = calc_crc16(c2, sd_dat_bus[2]);
                    c1 = calc_crc16(c1, sd_dat_bus[1]);
                    c0 = calc_crc16(c0, sd_dat_bus[0]);
                    rx_buf[i] = val;
                end else begin
                    val = 8'd0;
                    for (b = 7; b >= 0; b = b - 1) begin
                        @(posedge sd_clk);
                        val[b] = sd_dat_bus[0];
                        c0 = calc_crc16(c0, sd_dat_bus[0]);
                    end
                    rx_buf[i] = val;
                end
            end

            g0 = 16'd0; g1 = 16'd0; g2 = 16'd0; g3 = 16'd0;
            for (b = 15; b >= 0; b = b - 1) begin
                @(posedge sd_clk);
                g3[b] = sd_dat_bus[3];
                g2[b] = sd_dat_bus[2];
                g1[b] = sd_dat_bus[1];
                g0[b] = sd_dat_bus[0];
            end
            @(posedge sd_clk); // end bit
            if (mode4 ? (sd_dat_bus !== 4'hF) : (sd_dat_bus[0] !== 1'b1))
                $fatal(1, "DAT RX bad end bit: %h", sd_dat_bus);
            if (g0 !== c0 || (mode4 && (g1 !== c1 || g2 !== c2 || g3 !== c3)))
                $fatal(1, "DAT RX CRC16 mismatch: got %04x/%04x/%04x/%04x exp %04x/%04x/%04x/%04x",
                       g3, g2, g1, g0, c3, c2, c1, c0);
        end
    endtask

    // Send a 512-byte write block and assert EXACT N_CRC == 2 Z clocks before token!
    task automatic send_dat_block_ex(
        input  bit       mode4,
        input  bit       corrupt_crc,
        input  bit       wait_busy,
        output reg [2:0] crc_status
    );
        integer i, b, timeout;
        reg [15:0] c0, c1, c2, c3;
        reg [4:0]  tok;
        begin
            repeat (2) @(negedge sd_clk);
            host_dat_oe  = mode4 ? 4'hF : 4'h1;
            host_dat_out = mode4 ? 4'h0 : 4'hE;

            c0 = 16'd0; c1 = 16'd0; c2 = 16'd0; c3 = 16'd0;
            for (i = 0; i < 512; i = i + 1) begin
                if (mode4) begin
                    @(negedge sd_clk);
                    host_dat_out = tx_buf[i][7:4];
                    c3 = calc_crc16(c3, tx_buf[i][7]);
                    c2 = calc_crc16(c2, tx_buf[i][6]);
                    c1 = calc_crc16(c1, tx_buf[i][5]);
                    c0 = calc_crc16(c0, tx_buf[i][4]);
                    @(negedge sd_clk);
                    host_dat_out = tx_buf[i][3:0];
                    c3 = calc_crc16(c3, tx_buf[i][3]);
                    c2 = calc_crc16(c2, tx_buf[i][2]);
                    c1 = calc_crc16(c1, tx_buf[i][1]);
                    c0 = calc_crc16(c0, tx_buf[i][0]);
                end else begin
                    for (b = 7; b >= 0; b = b - 1) begin
                        @(negedge sd_clk);
                        host_dat_out = {3'b111, tx_buf[i][b]};
                        c0 = calc_crc16(c0, tx_buf[i][b]);
                    end
                end
            end

            if (corrupt_crc) c0 = c0 ^ 16'h0001;

            for (b = 15; b >= 0; b = b - 1) begin
                @(negedge sd_clk);
                host_dat_out = mode4 ? {c3[b], c2[b], c1[b], c0[b]} : {3'b111, c0[b]};
            end
            // End bit driven before posedge E
            @(negedge sd_clk);
            host_dat_out = 4'hF;
            @(posedge sd_clk); // posedge E: card samples end bit
            @(negedge sd_clk);
            host_dat_oe = 4'h0;

            // Exact N_CRC == 2 Z clocks: posedge E+1 and E+2 must be Z (high),
            // and posedge E+3 must be the CRC status start bit (0)!
            @(posedge sd_clk); // E+1 (Z #1)
            if (sd_dat_bus[0] !== 1'b1 || card_dat_oe[0] !== 1'b0)
                $fatal(1, "N_CRC violation: DAT0 driven early at E+1 (hs=%0d)", sd_hs_clk);
            @(posedge sd_clk); // E+2 (Z #2)
            if (sd_dat_bus[0] !== 1'b1 || card_dat_oe[0] !== 1'b0)
                $fatal(1, "N_CRC violation: DAT0 driven early at E+2 (hs=%0d)", sd_hs_clk);
            @(posedge sd_clk); // E+3 (start bit == 0)
            if (sd_dat_bus[0] !== 1'b0)
                $fatal(1, "N_CRC violation: expected token start bit at E+3, got 1 (hs=%0d)", sd_hs_clk);

            tok[4] = 1'b0;
            for (b = 3; b >= 0; b = b - 1) begin
                @(posedge sd_clk);
                tok[b] = sd_dat_bus[0];
            end
            if (tok[4] !== 1'b0 || tok[0] !== 1'b1)
                $fatal(1, "Bad write CRC status framing: %05b", tok);
            crc_status = tok[3:1];

            if (wait_busy) begin
                timeout = 0;
                @(posedge sd_clk);
                while (sd_dat_bus[0] == 1'b0 && timeout < 5000) begin
                    @(posedge sd_clk);
                    timeout = timeout + 1;
                end
                if (sd_dat_bus[0] == 1'b0)
                    $fatal(1, "Timeout waiting for write busy to clear");
            end
        end
    endtask

    task automatic idle_clks(input integer n);
        begin
            repeat (n) @(posedge sd_clk);
        end
    endtask

    task automatic wait_dat0_ready();
        integer t;
        begin
            idle_clks(4);
            t = 0;
            while (sd_dat_bus[0] == 1'b0 && t < 10000) begin
                @(posedge sd_clk);
                t = t + 1;
            end
            if (sd_dat_bus[0] == 1'b0)
                $fatal(1, "Timeout waiting for DAT0 busy to release");
        end
    endtask

    function [7:0] pattern_byte(input integer s, input integer idx, input [7:0] salt);
        integer v;
        begin
            v = (s * 37) + idx;
            pattern_byte = v[7:0] ^ salt;
        end
    endfunction

    task automatic seed_sector(input integer s, input [7:0] salt);
        integer w, k;
        reg [63:0] word;
        begin
            for (w = 0; w < 64; w = w + 1) begin
                for (k = 0; k < 8; k = k + 1)
                    word[k*8 +: 8] = pattern_byte(s, w * 8 + k, salt);
                dram[s * 64 + w] = word;
            end
        end
    endtask

    task automatic check_rx_sector(input integer s, input [7:0] salt);
        integer i;
        reg [7:0] exp;
        begin
            for (i = 0; i < 512; i = i + 1) begin
                exp = pattern_byte(s, i, salt);
                if (rx_buf[i] !== exp)
                    $fatal(1, "Sector %0d byte %0d mismatch: got %02x exp %02x",
                           s, i, rx_buf[i], exp);
            end
        end
    endtask

    task automatic check_dram_sector(input integer s, input [7:0] salt);
        integer w, k;
        reg [7:0] got, exp;
        begin
            for (w = 0; w < 64; w = w + 1) begin
                for (k = 0; k < 8; k = k + 1) begin
                    got = dram[s * 64 + w][k*8 +: 8];
                    exp = pattern_byte(s, w * 8 + k, salt);
                    if (got !== exp)
                        $fatal(1, "DRAM sector %0d byte %0d mismatch: got %02x exp %02x",
                               s, w * 8 + k, got, exp);
                end
            end
        end
    endtask

    // Main test sequence
    reg [47:0]  r48;
    reg [135:0] r136;
    bit         ok;
    reg [15:0]  rca;
    reg [2:0]   crc_st;
    integer     i, s;

    initial begin
        for (s = 0; s < 10; s = s + 1)
            seed_sector(s, 8'hA5);

        repeat (20) @(posedge clk);
        reset     = 1'b0;
        sd_enable = 1'b1;
        idle_clks(20);

        // 1. CMD0 + CMD8 + CMD5 (silent)
        send_cmd(6'd0, 32'd0);
        idle_clks(10);
        send_cmd(6'd8, 32'h0000_01AA);
        recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39:8] !== 32'h0000_01AA)
            $fatal(1, "CMD8 failed: ok=%0d r48=%012x", ok, r48);
        idle_clks(8);
        send_cmd(6'd5, 32'd0);
        recv_resp48(1'b0, r48, ok);
        if (ok) $fatal(1, "CMD5 should not respond");

        // 2. ACMD41 with HCS=0 must stay busy (not ready)
        send_cmd(6'd55, 32'd0);
        recv_resp48(1'b1, r48, ok);
        idle_clks(4);
        send_cmd(6'd41, 32'h00FF_8000); // HCS=0!
        recv_resp48(1'b0, r48, ok);
        if (!ok || r48[39] !== 1'b0)
            $fatal(1, "ACMD41 with HCS=0 must stay busy, got %08x", r48[39:8]);
        idle_clks(4);

        // 3. ACMD41 with HCS=1 completes init with CCS=1, S18A=0
        begin : acmd41_loop
            integer tries;
            for (tries = 0; tries < 5; tries = tries + 1) begin
                send_cmd(6'd55, 32'd0);
                recv_resp48(1'b1, r48, ok);
                idle_clks(4);
                send_cmd(6'd41, 32'h40FF_8000);
                recv_resp48(1'b0, r48, ok);
                idle_clks(4);
                if (r48[39] == 1'b1) begin
                    if (r48[38] !== 1'b1 || r48[32] !== 1'b0)
                        $fatal(1, "ACMD41 bad OCR: %08x", r48[39:8]);
                    disable acmd41_loop;
                end
            end
            $fatal(1, "ACMD41 never became ready");
        end

        // 4. CMD2 -> CMD3 -> CMD9 -> CMD10 -> CMD7
        send_cmd(6'd2, 32'd0);
        recv_resp136(r136);
        idle_clks(6);
        send_cmd(6'd3, 32'd0);
        recv_resp48(1'b1, r48, ok);
        rca = r48[39:24];
        if (!ok || rca !== 16'h0001) $fatal(1, "CMD3 failed");
        idle_clks(6);
        send_cmd(6'd9, {rca, 16'd0});
        recv_resp136(r136);
        if (r136[127:126] !== 2'b01 || r136[69:48] !== 22'd1)
            $fatal(1, "CSD v2 mismatch");
        idle_clks(6);
        send_cmd(6'd10, {rca, 16'd0});
        recv_resp136(r136);
        idle_clks(6);
        send_cmd(6'd7, {rca, 16'd0});
        recv_resp48(1'b1, r48, ok);
        if (!ok) $fatal(1, "CMD7 failed");
        idle_clks(6);

        // 5. ACMD51 (SCR), 1-bit CMD17 read, and 1-bit DS CMD24 write (exact N_CRC==2!)
        send_cmd(6'd55, {rca, 16'd0}); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd51, 32'd0);        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b0, 8);
        if (rx_buf[0] !== 8'h02 || rx_buf[1] !== 8'h05) $fatal(1, "SCR mismatch");
        idle_clks(6);

        send_cmd(6'd17, 32'd0); recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b0, 512);
        check_rx_sector(0, 8'hA5);
        idle_clks(6);

        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(0, i, 8'h11);
        send_cmd(6'd24, 32'd0); recv_resp48(1'b1, r48, ok);
        send_dat_block_ex(1'b0, 1'b0, 1'b1, crc_st);
        if (crc_st !== 3'b010) $fatal(1, "1-bit DS CMD24 bad token: %03b", crc_st);
        check_dram_sector(0, 8'h11);
        idle_clks(6);

        // 6. Switch to 4-bit (ACMD6) + ACMD13 + 4-bit DS CMD24 write (exact N_CRC==2!)
        send_cmd(6'd55, {rca, 16'd0}); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd6, 32'd2);         recv_resp48(1'b1, r48, ok); idle_clks(6);

        send_cmd(6'd55, {rca, 16'd0}); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd13, 32'd0);        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 64);
        if (rx_buf[0] !== 8'h80) $fatal(1, "SD_STATUS bus width mismatch");
        idle_clks(6);

        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(1, i, 8'h22);
        send_cmd(6'd24, 32'd1); recv_resp48(1'b1, r48, ok);
        send_dat_block_ex(1'b1, 1'b0, 1'b1, crc_st);
        if (crc_st !== 3'b010) $fatal(1, "4-bit DS CMD24 bad token: %03b", crc_st);
        check_dram_sector(1, 8'h22);
        idle_clks(6);

        // 7. CMD6 check mode + invalid group-2 must NOT switch HS & must report max_current=0
        send_cmd(6'd6, 32'h00FF_FFF1); // Check mode
        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 64);
        if (rx_buf[1] !== 8'h64 || rx_buf[16][3:0] !== 4'h1)
            $fatal(1, "CMD6 check mode mismatch");
        idle_clks(6);

        send_cmd(6'd6, 32'h80FF_FF21); // Switch HS + invalid group 2 (=2)
        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 64);
        if (rx_buf[1] !== 8'h00 || rx_buf[16][7:4] !== 4'hF)
            $fatal(1, "CMD6 invalid group-2 must report max_current=0 and g2=F");
        idle_clks(6);

        // Valid CMD6 switch to High Speed (50 MHz)
        send_cmd(6'd6, 32'h80FF_FFF1);
        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 64);
        if (rx_buf[1] !== 8'h64 || rx_buf[16][3:0] !== 4'h1)
            $fatal(1, "CMD6 HS switch mismatch");
        idle_clks(6);
        sd_hs_clk = 1'b1;
        idle_clks(6);

        // 8. CMD23 cancelled by intervening CMD13 -> CMD18 must NOT stop at 1 block
        send_cmd(6'd23, 32'd1); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd18, 32'd2); recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 512); check_rx_sector(2, 8'hA5);
        recv_dat_block(1'b1, 512); check_rx_sector(3, 8'hA5);
        send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
        idle_clks(6);

        // 9. CMD23 + CMD18 auto-stop (3 blocks)
        send_cmd(6'd23, 32'd3); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd18, 32'd2); recv_resp48(1'b1, r48, ok);
        for (s = 2; s <= 4; s = s + 1) begin
            recv_dat_block(1'b1, 512);
            check_rx_sector(s, 8'hA5);
        end
        idle_clks(6);

        // 10. 4-bit HS CMD24 bad CRC -> 101 token, DRAM untouched
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = 8'hEE;
        send_cmd(6'd24, 32'd1); recv_resp48(1'b1, r48, ok);
        send_dat_block_ex(1'b1, 1'b1, 1'b1, crc_st);
        if (crc_st !== 3'b101) $fatal(1, "Expected 101 CRC-error token, got %03b", crc_st);
        check_dram_sector(1, 8'h22);
        idle_clks(6);

        // 11. CMD23 + CMD25 auto-stop (2 blocks, HS exact N_CRC==2!) + ACMD22
        send_cmd(6'd23, 32'd2); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd25, 32'd4); recv_resp48(1'b1, r48, ok);
        for (s = 4; s <= 5; s = s + 1) begin
            for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(s, i, 8'h33);
            send_dat_block_ex(1'b1, 1'b0, 1'b1, crc_st);
            if (crc_st !== 3'b010) $fatal(1, "CMD23+CMD25 bad token");
        end
        idle_clks(6);
        send_cmd(6'd55, {rca, 16'd0}); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd22, 32'd0);        recv_resp48(1'b1, r48, ok);
        recv_dat_block(1'b1, 4);
        if ({rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]} !== 32'd2)
            $fatal(1, "ACMD22 mismatch");
        check_dram_sector(4, 8'h33);
        check_dram_sector(5, 8'h33);
        idle_clks(6);

        // 12. Erase sequence reset on intervening CMD17 (ERASE_RESET, LBA 4 NOT erased!)
        send_cmd(6'd32, 32'd4); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd33, 32'd4); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd17, 32'd4); recv_resp48(1'b1, r48, ok);
        if (r48[21] !== 1'b1) // CSR bit 13 (ERASE_RESET) = R1 bit 21
            $fatal(1, "Expected ERASE_RESET on intervening CMD17, got %012x", r48);
        recv_dat_block(1'b1, 512);
        idle_clks(4);
        send_cmd(6'd38, 32'd0); recv_resp48(1'b1, r48, ok);
        if (r48[36] !== 1'b1) // CSR bit 28 (ERASE_SEQ_ERROR) = R1 bit 36
            $fatal(1, "Expected ERASE_SEQ_ERROR on stale CMD38, got %012x", r48);
        check_dram_sector(4, 8'h33); // Must NOT be erased!
        idle_clks(6);

        // 13. Valid CMD32 -> CMD33 -> CMD38 erase of sectors 4..5
        send_cmd(6'd32, 32'd4); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd33, 32'd5); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd38, 32'd0); recv_resp48(1'b1, r48, ok);
        wait_dat0_ready();
        idle_clks(6);
        for (s = 4; s <= 5; s = s + 1) begin
            send_cmd(6'd17, s); recv_resp48(1'b1, r48, ok);
            recv_dat_block(1'b1, 512);
            for (i = 0; i < 512; i = i + 1)
                if (rx_buf[i] !== 8'h00)
                    $fatal(1, "Erased sector %0d byte %0d != 0", s, i);
            idle_clks(4);
        end

        // 14. Read-only write & erase protection
        cfg_readonly = 1'b1;
        idle_clks(4);
        send_cmd(6'd24, 32'd1); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[34] !== 1'b1) $fatal(1, "Expected WP_VIOLATION on CMD24");
        idle_clks(4);
        send_cmd(6'd32, 32'd1); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd33, 32'd1); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd38, 32'd0); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[34] !== 1'b1) $fatal(1, "Expected WP_VIOLATION on CMD38");
        cfg_readonly = 1'b0;
        idle_clks(6);

        // 15. Oversized cfg_sectors clamping: LBA 2048 must return OUT_OF_RANGE, not alias LBA 0
        cfg_sectors = 24'd300000;
        idle_clks(4);
        send_cmd(6'd17, 32'd2048); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39] !== 1'b1) // CSR bit 31 (OUT_OF_RANGE) = R1 bit 39
            $fatal(1, "Expected OUT_OF_RANGE on LBA 2048 with clamped cfg_sectors, got %012x", r48);
        cfg_sectors = 24'd2048;
        idle_clks(6);

        // 15b. Open-ended CMD18 reading through the last valid sector (2046..2047)
        //      followed by CMD12 must NOT set OUT_OF_RANGE or reject CMD12!
        //      The DRAM model keeps 16 sectors, so LBA 2046/2047 land on its
        //      sectors 14/15; give them contents of their own and check them.
        seed_sector(14, 8'h5C);
        seed_sector(15, 8'hC5);
        send_cmd(6'd18, 32'd2046); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39] !== 1'b0) $fatal(1, "CMD18 at LBA 2046 failed: %012x", r48);
        recv_dat_block(1'b1, 512); check_rx_sector(14, 8'h5C);
        recv_dat_block(1'b1, 512); check_rx_sector(15, 8'hC5);
        idle_clks(4);
        // DAT is idle, but CMD18 still owns the data state. An addressed
        // status query to another card must not flag bad CRC or alias to
        // CMD0 in the following idle clocks (RCA 0x0155 exposes both).
        send_cmd(6'd13, 32'h0155_0000); recv_resp48(1'b0, r48, ok);
        if (ok) $fatal(1, "Answered CMD13 addressed to another card");
        send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39] !== 1'b0 || r48[31:30] !== 2'b00)
            $fatal(1, "CMD12 after last-sector CMD18 failed or set error: %012x", r48);
        idle_clks(6);

        // 15c. Open-ended CMD25 writing through the last valid sector (2046..2047)
        //      followed by CMD12 must NOT set OUT_OF_RANGE or reject CMD12!
        send_cmd(6'd25, 32'd2046); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39] !== 1'b0) $fatal(1, "CMD25 at LBA 2046 failed: %012x", r48);
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(14, i, 8'hA1);
        send_dat_block_ex(1'b1, 1'b0, 1'b1, crc_st);
        if (crc_st !== 3'b010) $fatal(1, "CMD25 LBA 2046 bad token %b", crc_st);
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(15, i, 8'hA2);
        send_dat_block_ex(1'b1, 1'b0, 1'b1, crc_st);
        if (crc_st !== 3'b010) $fatal(1, "CMD25 LBA 2047 bad token %b", crc_st);
        idle_clks(4);
        send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[39] !== 1'b0 || r48[30] !== 1'b0)
            $fatal(1, "CMD12 after last-sector CMD25 failed or set error: %012x", r48);
        wait_dat0_ready();
        idle_clks(6);

        // 15d. Bad-CRC block in open-ended CMD25 must stay in ST_RCV until CMD12
        send_cmd(6'd25, 32'd4); recv_resp48(1'b1, r48, ok);
        if (!ok) $fatal(1, "CMD25 for bad-CRC test failed");
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(4, i, 8'hBB);
        send_dat_block_ex(1'b1, 1'b1, 1'b1, crc_st); // inject CRC error
        if (crc_st !== 3'b101) $fatal(1, "Expected 101 CRC error token, got %b", crc_st);
        idle_clks(4);
        send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[30] !== 1'b0)
            $fatal(1, "CMD12 after bad-CRC CMD25 was rejected: %012x", r48);
        wait_dat0_ready();
        idle_clks(6);

        // 15e. CMD7 deselect from ST_RCV transitions cleanly to ST_STBY
        send_cmd(6'd25, 32'd4); recv_resp48(1'b1, r48, ok);
        if (!ok) $fatal(1, "CMD25 before CMD7 deselect failed");
        idle_clks(4);
        send_cmd(6'd7, 32'h0000_0000); // deselect (RCA=0, no response)
        idle_clks(8);
        send_cmd(6'd7, 32'h0001_0000); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[20:17] !== 4'd3) // R1 reports previous state ST_STBY (3)
            $fatal(1, "CMD7 re-select after ST_RCV deselect failed: %012x", r48);
        idle_clks(6);

        // 15g. A 0 on the released CMD line followed by a 1 looks like the
        //      start of a frame.  The real command may begin anywhere inside
        //      the 48 clocks such a false start claims and must be answered.
        begin : false_start
            integer gap;
            for (gap = 0; gap < 48; gap = gap + 1) begin
                cmd_glitches(1, 1);
                if (gap > 0) idle_clks(gap);
                send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
                if (!ok || r48[20:17] !== 4'd4)
                    $fatal(1, "CMD13 %0d clocks after a false start bit was lost: ok=%0d r48=%012x",
                           gap, ok, r48);
                idle_clks(8);
            end
        end

        // 15h. Glitches on CMD while the card streams read data, running
        //      straight into the host's CMD12: the stop must be honoured
        //      and the noise must not be reported as a command error.
        begin : noisy_read
            integer period;
            for (period = 3; period <= 11; period = period + 2) begin
                send_cmd(6'd18, 32'd2); recv_resp48(1'b1, r48, ok);
                recv_dat_block(1'b1, 512);
                cmd_glitches(200 + period, period);
                send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
                if (!ok || r48[20:17] !== 4'd5 || r48[31] !== 1'b0 || r48[30] !== 1'b0)
                    $fatal(1, "CMD12 after CMD glitches (every %0d clocks) during CMD18 failed: ok=%0d r48=%012x",
                           period, ok, r48);
                idle_clks(8);
                if (card_dat_oe !== 4'h0) $fatal(1, "Card still drives DAT after CMD12");
                send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
                if (!ok || r48[20:17] !== 4'd4)
                    $fatal(1, "Card not back in tran state after noisy CMD18/CMD12: %012x", r48);
                idle_clks(8);
            end
        end

        // On the 50 MHz bench, noise during CMD18 decoded as a CRC-clean
        // CMD25 and CMD15 for a different RCA. Neither applies to this read.
        begin : crc_clean_noise
            reg tog;
            send_cmd(6'd18, 32'd2); recv_resp48(1'b1, r48, ok);
            if (!ok) $fatal(1, "CMD18 for CRC-clean noise test was not answered");
            recv_dat_block(1'b1, 512);
            tog = log_cmd_toggle;
            send_cmd(6'd25, 32'h923f_f63f); idle_clks(8);
            if (log_cmd_toggle !== tog) $fatal(1, "Accepted a new write during a read");
            send_cmd(6'd15, 32'hffff_ffff); idle_clks(8);
            if (log_cmd_toggle !== tog) $fatal(1, "Accepted CMD15 for another RCA");
            send_cmd(6'd12, 32'd0); recv_resp48(1'b1, r48, ok);
            if (!ok || r48[20:17] !== 4'd5 || r48[31:30] !== 2'b00)
                $fatal(1, "CMD12 after CRC-clean noise failed: ok=%0d r48=%012x", ok, r48);
            idle_clks(8);
        end

        // 15j. A command that is only clean around the falling clock edge is
        //      accepted by the falling-edge receiver, one clock later, and is
        //      not reported as corrupted.
        ncr_expect = 6;
        send_cmd_disturbed(6'd13, {rca, 16'd0});
        recv_resp48(1'b1, r48, ok);
        if (!ok || r48[20:17] !== 4'd4 || r48[31] !== 1'b0)
            $fatal(1, "Disturbed CMD13 was not answered cleanly: ok=%0d r48=%012x", ok, r48);
        ncr_expect = 5;
        idle_clks(8);

        send_cmd_disturbed(6'd13, {rca, 16'd0}, 1'b1);
        recv_resp48(1'b1, r48, ok);
        if (!ok || r48[20:17] !== 4'd4)
            $fatal(1, "CMD13 clean only on the aligned falling sample was lost");
        idle_clks(8);
        send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
        if (!ok || r48[31] !== 1'b0)
            $fatal(1, "Recovered CMD13 left a false CRC error: %012x", r48);
        idle_clks(8);

        // The CRC of this genuine CMD17 ends in ones. A preceding one-clock
        // glitch must not hide it just because the tail looks like idle.
        begin : false_start_high_tail
            integer gap;
            for (gap = 0; gap < 4; gap = gap + 1) begin
                cmd_glitches(1, 1);
                if (gap != 0) idle_clks(gap);
                send_cmd(6'd17, 32'h3c3c_4e70); recv_resp48(1'b1, r48, ok);
                if (!ok || r48[45:40] !== 6'd17 || r48[39] !== 1'b1)
                    $fatal(1, "Glitch hid CMD17 with high CRC tail: gap=%0d r48=%012x", gap, r48);
                idle_clks(8);
            end
        end

        // A flipped bit in CMD17 (LBA 0x1234, bit 9) shifts a CRC-valid
        // CMD0 into the trailing windows. Exercise each bit after the
        // start and transmission bits, then retry with CMD13.
        begin : bad_frame_tail
            integer test_cmd, bit_idx;
            reg [31:0] lba;
            for (test_cmd = 0; test_cmd < 5; test_cmd = test_cmd + 1) begin
                case (test_cmd)
                    0: lba = 32'h1234;
                    1: lba = 32'd4;
                    2: lba = 32'd1044; // bad end bit otherwise aliases to CMD7
                    3: lba = 32'd266;  // bad end bit otherwise aliases to CMD30
                    default: lba = 0;
                endcase
                for (bit_idx = 0; bit_idx <= (test_cmd < 2 ? 45 : 0); bit_idx = bit_idx + 1) begin
                    send_cmd_corrupt(test_cmd == 1 ? 6'd24 : 6'd17, lba, bit_idx);
                    recv_resp48(1'b0, r48, ok);
                    if (ok) $fatal(1, "Answered corrupted command %0d bit %0d", test_cmd, bit_idx);
                    send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
                    if (!ok || r48[20:17] !== 4'd4 || r48[31] !== 1'b1)
                        $fatal(1, "Corrupted command %0d bit %0d changed state: ok=%0d r48=%012x",
                               test_cmd, bit_idx, ok, r48);
                    idle_clks(8);
                end
            end
        end

        // 15i. A corrupted command on a quiet bus gets no response, shows up
        //      in the activity log as a CRC error, and sets COM_CRC_ERROR in
        //      the next R1 only.
        begin : bad_crc
            reg tog;
            tog = log_cmd_toggle;
            send_cmd_corrupt(6'd13, {rca, 16'd0}, 1);
            recv_resp48(1'b0, r48, ok);
            if (ok) $fatal(1, "Command with a bad CRC7 must not be answered");
            if (log_cmd_toggle === tog || log_crc_err !== 1'b1 || log_cmd_idx !== 6'd13)
                $fatal(1, "Bad-CRC command was not logged as a CRC error");
            send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
            if (!ok || r48[31] !== 1'b1)
                $fatal(1, "Expected COM_CRC_ERROR after a corrupted command: %012x", r48);
            if (log_crc_err !== 1'b0) $fatal(1, "Good command logged as CRC error");
            idle_clks(8);
            send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
            if (!ok || r48[31] !== 1'b0)
                $fatal(1, "COM_CRC_ERROR must clear once reported: %012x", r48);
            idle_clks(8);
        end

        // 15k. CMD7 arriving on any clock around the end of an erase,
        //      including the one that finishes it, must leave the card
        //      selectable again: deselect, reselect, wait, expect tran.
        //      (With this DRAM model a one-sector erase ends about 136
        //      clocks after the response; the sweep brackets that.)
        begin : cmd7_vs_busy
            integer gap;
            for (gap = 100; gap < 170; gap = gap + 1) begin
                send_cmd(6'd32, 32'd8); recv_resp48(1'b1, r48, ok); idle_clks(4);
                send_cmd(6'd33, 32'd8); recv_resp48(1'b1, r48, ok); idle_clks(4);
                send_cmd(6'd38, 32'd0); recv_resp48(1'b1, r48, ok);
                idle_clks(gap);
                send_cmd(6'd7, 32'h0000_0000);          // deselect, no response
                idle_clks(8);
                send_cmd(6'd7, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
                if (!ok) $fatal(1, "CMD7 reselect %0d clocks into an erase got no response", gap);
                wait_dat0_ready();
                idle_clks(8);
                send_cmd(6'd13, {rca, 16'd0}); recv_resp48(1'b1, r48, ok);
                if (!ok || r48[20:17] !== 4'd4)
                    $fatal(1, "Card stuck after CMD7 %0d clocks into an erase: %012x", gap, r48);
                idle_clks(4);
            end
        end

        // 15f. First-cycle sd_dma_busy interlock when STOP drops sd_enable while idle
        @(negedge clk);
        sd_enable = 1'b0;
        #1;
        if (!sd_dma_busy)
            $fatal(1, "sd_dma_busy was 0 on the first cycle after sd_enable dropped!");
        begin : idle_stop_wait
            integer t;
            t = 0;
            while (sd_dma_busy && t < 100) begin
                @(posedge clk);
                t = t + 1;
            end
            if (sd_dma_busy)
                $fatal(1, "sd_dma_busy did not release after idle STOP drain");
        end
        // Re-enable and re-init card for test 16.  From here on Default Speed
        // drives on the rising edge (the default), so test 16 covers that.
        cfg_fall_launch = 1'b0;
        sd_enable = 1'b1;
        repeat (4) @(posedge clk);
        idle_clks(80);
        send_cmd(6'd0, 32'd0); idle_clks(8);
        send_cmd(6'd8, 32'h0000_01AA); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd55, 32'd0); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd41, 32'h40FF_8000); recv_resp48(1'b0, r48, ok); idle_clks(4);
        send_cmd(6'd55, 32'd0); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd41, 32'h40FF_8000); recv_resp48(1'b0, r48, ok); idle_clks(4);
        send_cmd(6'd2, 32'd0); recv_resp136(r136); idle_clks(4);
        send_cmd(6'd3, 32'd0); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd7, 32'h0001_0000); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd55, 32'h0001_0000); recv_resp48(1'b1, r48, ok); idle_clks(4);
        send_cmd(6'd6, 32'd2); recv_resp48(1'b1, r48, ok); idle_clks(6);

        // 16. STOP drain test: stall RAM, accept 2 CMD25 blocks, drop sd_enable,
        //     release RAM stall -> BOTH blocks must commit to DRAM!
        send_cmd(6'd25, 32'd6); recv_resp48(1'b1, r48, ok);
        ram_stall = 1'b1;
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(6, i, 8'h77);
        send_dat_block_ex(1'b1, 1'b0, 1'b1, crc_st); // Slot 0 queued, slot 1 free -> returns!
        if (crc_st !== 3'b010) $fatal(1, "STOP-drain block 0 bad token");
        for (i = 0; i < 512; i = i + 1) tx_buf[i] = pattern_byte(7, i, 8'h88);
        send_dat_block_ex(1'b1, 1'b0, 1'b0, crc_st); // Slot 1 queued (both slots pending!)
        if (crc_st !== 3'b010) $fatal(1, "STOP-drain block 1 bad token");
        idle_clks(2);
        // Host issues STOP while RAM is stalled and both blocks are pending!
        sd_enable = 1'b0;
        repeat (10) @(posedge clk);
        if (!sd_dma_busy)
            $fatal(1, "sd_dma_busy dropped before queued writes drained on STOP!");
        // Release RAM stall and wait for sd_dma_busy to drain cleanly
        ram_stall = 1'b0;
        begin : stop_drain_wait
            integer t;
            t = 0;
            while (sd_dma_busy && t < 50000) begin
                @(posedge clk);
                t = t + 1;
            end
            if (sd_dma_busy)
                $fatal(1, "Timeout waiting for sd_dma_busy to drain on STOP");
        end
        check_dram_sector(6, 8'h77);
        check_dram_sector(7, 8'h88);

        $display("PASS: sd_card_tb");
        $finish;
    end

    initial begin
        #50_000_000;
        $fatal(1, "WATCHDOG TIMEOUT in sd_card_tb");
    end
endmodule
