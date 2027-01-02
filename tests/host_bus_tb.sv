`timescale 1ns/1ps

// Host bus, registers and DRAM ownership at the glue boundary.
//
// - Registers answer on either port whatever the SPI bus and DRAM are doing.
// - DRAM and target configuration are refused unless emulation is stopped and
//   everything accepted from the target has drained.
// - Frames belong to one port; the other port's bytes wait.
// - A lost session never changes a posted request, and never leaks a reply.
module host_bus_tb;
    `include "host_protocol.vh"
    reg clk = 0;
    always #4.167 clk = ~clk;
    reg reset = 1, uart_strobe = 0, cs = 1, program_command = 0, usb_reset = 0;
    reg [7:0] uart_data = 0;
    reg [6:0] sfdp_raddr = 0;
    reg underrun = 0, thin = 0, sd_dma_busy = 0, sd_req = 0;
    reg [1:0] tx_ready = 2'b11;
    wire [1:0] tx_strobe;
    wire [7:0] uart_tx_data, usb_tx_data, sfdp_rdata;
    wire usb_pop, hold, log_active, running, mode_sd, log_pop, sd_ready;
    wire [23:0] jedec, bursts;
    wire fourbyte, profile_valid, erase_wren;
    wire [331:0] profile;
    wire [31:0] epoch;
    wire [4:0] erase_row;
    wire [51:0] erase_data;
    wire [26:0] sd_config;
    reg [35:0] log_record = 0;

    // DRAM model: random grant and latency, write data taken late like the
    // SDRAM controller does.
    wire [1:0] cmd;
    wire [25:0] addr;
    wire [63:0] wdata;
    reg accept = 0, busy = 0, read_busy = 0, stall = 0;
    reg [63:0] rdata = 0, memory [0:255];
    integer latency = 0, writes = 0;
    reg [1:0] op;
    reg [7:0] burst;
    always @(posedge clk) begin
        accept <= 0;
        if (cmd != 0 && !busy && !stall && ($urandom & 3) == 0) begin
            if (addr[25:10] != 0) $fatal(1, "DRAM address %h outside the test range", addr);
            accept <= 1; busy <= 1; read_busy <= cmd == 1; latency <= 4 + ($urandom & 7);
            op <= cmd; burst <= addr[9:2];
        end
        if (busy) begin
            latency <= latency - 1;
            if (latency == 1) begin
                busy <= 0; read_busy <= 0;
                if (op == 1) rdata <= memory[burst];
                else begin memory[burst] <= wdata; writes <= writes + 1; end
            end
        end
    end
    // A posted command and its payload hold until accepted.
    reg [89:0] posted = 0;
    reg was_posted = 0;
    always @(posedge clk) begin
        if (was_posted && {cmd, addr[25:2], wdata} !== posted)
            $fatal(1, "posted request changed before acceptance");
        was_posted <= !reset && cmd != 0 && !accept;
        posted     <= {cmd, addr[25:2], wdata};
    end

    // Byte queues in and out of both ports. USB delivers a byte per clock.
    reg [7:0] usb_in [$], replies0 [$], replies1 [$];
    reg usb_valid = 0;
    reg [7:0] usb_head = 0;
    always @(negedge clk) begin
        usb_valid = usb_in.size() != 0 && !usb_reset;
        if (usb_valid) usb_head = usb_in[0];
    end
    always @(posedge clk) begin
        if (usb_pop) void'(usb_in.pop_front());
        if (tx_strobe[0]) replies0.push_back(uart_tx_data);
        if (tx_strobe[1]) replies1.push_back(usb_tx_data);
        if (usb_reset && (usb_pop || tx_strobe[1])) $fatal(1, "USB traffic during its reset");
        if (log_pop) log_record <= log_record[31:0] == 0 ? 36'b0 : log_record - 1'b1;
    end

    glue #(.SD_SUPPORTED(1), .DRAM_MIB(64)) dut(.clk(clk), .reset(reset),
        .rxd_strobe(uart_strobe), .rxd_data(uart_data),
        .txd_ready(tx_ready[0]), .txd_strobe(tx_strobe[0]), .txd_data(uart_tx_data),
        .ft_bus_reset(usb_reset), .ft_rx_data_available(usb_valid), .ft_rx_data(usb_head),
        .ft_rx_pop(usb_pop), .ft_txd_ready(tx_ready[1]), .ft_txd_strobe(tx_strobe[1]),
        .ft_txd_data(usb_tx_data),
        .sdram_access_cmd(cmd), .sdram_access_addr(addr), .sdram_cmd_busy(busy),
        .sdram_access_accept(accept), .sdram_read_busy(read_busy),
        .sdram_read_buffer(rdata), .sdram_write_buffer(wdata),
        .spi_reset(!running || mode_sd), .spi_csel(cs), .spi_cmd_write(program_command),
        .spi_write_type(2'd1), .spi_write_addr(24'h0), .spi_write_len(24'd255),
        .spi_write_partial(1'b0), .spi_write_buf_strobe(1'b0),
        .spi_write_buf_offset(8'b0), .spi_write_buf_val(8'b0),
        .cfg_jedec_id(jedec), .cfg_4byte(fourbyte), .cfg_chip_erase_bursts(bursts),
        .cfg_profile(profile), .cfg_profile_valid(profile_valid), .cfg_profile_epoch(epoch),
        .cfg_erase_wren(erase_wren), .cfg_erase_waddr(erase_row), .cfg_erase_wdata(erase_data),
        .spi_clk(clk), .sfdp_raddr(sfdp_raddr), .sfdp_rdata(sfdp_rdata),
        .spi_running(running), .hold_out(hold), .log_active(log_active),
        .log_record(log_record), .log_pop(log_pop),
        .log_addr_valid_sync(1'b0), .log_addr_sync(24'b0), .spi_active_sync(1'b0),
        .prefetch_underrun(underrun), .prefetch_thin(thin),
        .emulation_mode(mode_sd), .cfg_sd_sectors(sd_config[23:0]),
        .cfg_sd_readonly(sd_config[24]), .cfg_sd_hs_enable(sd_config[25]),
        .cfg_sd_fall_launch(sd_config[26]), .sd_dma_busy(sd_dma_busy),
        .sd_ram_req(sd_req), .sd_ram_write(1'b1), .sd_ram_addr(24'h8),
        .sd_ram_wdata(64'h0123456789abcdef), .sd_ram_ready(sd_ready),
        .card_request(card_request), .card_save(card_save), .card_sectors(card_sectors),
        .card_taken(card_taken), .card_status(card_status),
        .run_written(run_written), .run_seen(run_seen));

    wire        card_request, card_save, run_written;
    wire [23:0] card_sectors;
    reg         card_taken = 0, run_seen = 0;
    reg  [31:0] card_status = 0;

    // Once a stop has drained it stays so, or a host that saw it would have
    // its next access refused.
    reg was_drained = 0;
    always @(posedge clk) begin
        if (was_drained && !dut.run && !dut.drained) $fatal(1, "drained was taken back");
        was_drained <= !reset && !dut.run && dut.drained;
    end

    task automatic tick(input integer n); repeat (n) @(negedge clk); endtask

    task automatic send(input bit usb, input [63:0] w);
        for (integer i = 0; i < 8; i++)
            if (usb) usb_in.push_back(w[i*8 +: 8]);
            else begin
                @(negedge clk); uart_data = w[i*8 +: 8]; uart_strobe = 1;
                @(negedge clk); uart_strobe = 0; tick(6);
            end
    endtask
    task automatic request(input bit usb, input bit write, input [7:0] tag, input [31:0] a, input [15:0] n);
        send(usb, {a, n, tag, write ? BUS_WRITE : BUS_READ});
    endtask
    task automatic receive(input bit usb, output [63:0] w);
        integer waited;
        waited = 0;
        while ((usb ? replies1.size() : replies0.size()) < 8 && waited < 60000) begin tick(1); waited++; end
        if (waited == 60000) $fatal(1, "port %0d: no reply", usb);
        for (integer i = 0; i < 8; i++)
            if (usb) begin w[i*8 +: 8] = replies1.pop_front(); end
            else begin w[i*8 +: 8] = replies0.pop_front(); end
    endtask
    task automatic expect_word(input bit usb, input [63:0] want, input string what);
        reg [63:0] got;
        receive(usb, got);
        if (got !== want) $fatal(1, "%s: got %h, expected %h", what, got, want);
    endtask
    task automatic expect_status(input bit usb, input [7:0] tag, input bit failed, input string what);
        expect_word(usb, {47'b0, failed, tag, BUS_STATUS}, what);
    endtask
    task automatic quiet(input string what);
        if (replies0.size() != 0 || replies1.size() != 0) $fatal(1, "%s: unexpected reply", what);
    endtask
    task automatic put(input bit usb, input [7:0] r, input [63:0] v, input bit refused, input string what);
        request(usb, 1, r, REG_BASE + 32'(r), 1); send(usb, v);
        expect_status(usb, r, refused, what);
    endtask
    task automatic get(input bit usb, input [7:0] r, output [63:0] v);
        request(usb, 0, r, REG_BASE + 32'(r), 1); receive(usb, v);
        expect_status(usb, r, 0, "register read");
    endtask
    task automatic check(input bit usb, input [7:0] r, input [63:0] want, input string what);
        reg [63:0] v;
        get(usb, r, v);
        if (v !== want) $fatal(1, "%s: register %h is %h, expected %h", what, r, v, want);
    endtask
    task automatic reset_usb; @(negedge clk); usb_reset = 1; usb_in.delete(); tick(2); usb_reset = 0; endtask

    localparam [63:0] STOPPED = 64'h4, RUNNING = 64'h7, DRAINING = 64'h6;
    reg [63:0] w;
    integer writes_before;
    initial begin
        tick(4); reset = 0; tick(300);

        // Identity and defaults on both ports.
        for (integer p = 0; p < 2; p++) begin
            check(p[0], REG_ID, {ID_MAGIC, 16'd64, 8'h01, VERSION}, "ID");
            check(p[0], REG_STATUS, STOPPED, "reset status");
        end

        // DRAM blocks, with TX stalls on the read back.
        request(1, 1, 8'h11, 32'h10, 100);
        for (integer i = 0; i < 100; i++) send(1, {32'(i), ~32'(i)});
        expect_status(1, 8'h11, 0, "block write");
        fork
            begin : reader
                request(1, 0, 8'h12, 32'h10, 100);
                for (integer i = 0; i < 100; i++) expect_word(1, {32'(i), ~32'(i)}, "block read");
                expect_status(1, 8'h12, 0, "block read");
            end
            begin : staller
                forever begin tx_ready[1] = ($urandom & 3) != 0; tick(1); end
            end
        join_any
        disable staller;
        tx_ready = 2'b11;

        // Refused frames consume their payload and touch nothing.
        writes_before = writes;
        request(1, 0, 8'h20, 32'h10, 0);
        expect_status(1, 8'h20, 1, "zero length");
        request(1, 1, 8'h21, 32'h00800000, 2); send(1, 1); send(1, 2);
        expect_status(1, 8'h21, 1, "write past the end of DRAM");
        request(1, 0, 8'h22, 32'h007fffff + 1, 1);
        expect_word(1, 0, "read past the end of DRAM"); expect_status(1, 8'h22, 1, "read past the end");
        request(1, 0, 8'h23, 32'h20000000, 1);
        expect_word(1, 0, "unmapped"); expect_status(1, 8'h23, 1, "unmapped");
        if (writes != writes_before) $fatal(1, "a refused write reached DRAM");

        // Line noise before a header is skipped.
        for (integer i = 0; i < 20; i++) usb_in.push_back(i[0] ? 8'hff : 8'h31);
        check(1, REG_ID, {ID_MAGIC, 16'd64, 8'h01, VERSION}, "ID after noise");

        // A frame stalled for a millisecond resumes; an abandoned one ends.
        request(1, 1, 8'h30, 32'h5, 2); send(1, 64'h1111); tick(120000); send(1, 64'h2222);
        expect_status(1, 8'h30, 0, "write across a stall"); tick(60);
        if (memory[5] !== 64'h1111 || memory[6] !== 64'h2222) $fatal(1, "stalled write corrupted");
        request(0, 1, 8'h31, 32'h7, 2); send(0, 64'h3333);
        tick(4200000);
        quiet("abandoned write");
        check(0, REG_STATUS, STOPPED, "after an abandoned write");
        for (integer i = 0; i < 5; i++) usb_in.push_back(BUS_WRITE);  // Cut inside the header
        tick(4200000);
        check(1, REG_STATUS, STOPPED, "after an abandoned header");

        // Ports: a frame in progress keeps the other port waiting.
        request(1, 1, 8'h40, 32'h8, 2); send(1, 64'h44);
        tick(40);
        request(0, 0, 8'h41, REG_BASE, 1);
        tick(400); quiet("UART during a USB frame");
        send(1, 64'h55);
        expect_status(1, 8'h40, 0, "USB frame"); expect_word(0, {ID_MAGIC, 16'd64, 8'h01, VERSION}, "queued UART");
        expect_status(0, 8'h41, 0, "queued UART");
        // ...and requests queued without a gap do not starve it.
        for (integer i = 0; i < 200; i++) request(1, 0, 8'h43, REG_BASE, 1);
        request(0, 0, 8'h42, REG_BASE, 1); receive(0, w);
        expect_status(0, 8'h42, 0, "UART under USB traffic");
        if (usb_in.size() == 0) $fatal(1, "UART was only served after all USB traffic");
        for (integer i = 0; i < 200; i++) begin receive(1, w); expect_status(1, 8'h43, 0, "USB traffic"); end
        // A whole register write waits in the UART FIFO.
        request(1, 1, 8'h44, 32'h8, 1); tick(40);
        request(0, 1, 8'h45, REG_BASE + 32'(REG_HOLD), 1); send(0, 1);
        send(1, 64'h66); expect_status(1, 8'h44, 0, "USB frame");
        expect_status(0, 8'h45, 0, "queued UART write");
        if (!hold) $fatal(1, "queued UART write lost its data");
        put(0, REG_HOLD, 0, 0, "HOLD release");

        // USB reset with a write posted: it lands once, unchanged, and its
        // status reaches nobody. The next session's write is separate.
        writes_before = writes; stall = 1;
        request(1, 1, 8'h50, 32'h20, 1); send(1, 64'h0ddba11);
        while (cmd != 2) tick(1);
        reset_usb;
        request(1, 1, 8'h51, 32'h21, 1); send(1, 64'hcafe);
        tick(60); stall = 0;
        expect_status(1, 8'h51, 0, "write after USB reset");
        tick(60);
        if (writes != writes_before + 2 || memory[32] !== 64'h0ddba11 || memory[33] !== 64'hcafe)
            $fatal(1, "USB reset lost, repeated or changed a write");
        quiet("write of the lost session");
        // With a read outstanding, at every phase: old data must not surface.
        memory[48] = 64'hbad; memory[49] = 64'h600d;
        for (integer phase = 0; phase < 60; phase++) begin
            request(1, 0, 8'h52, 32'h30, 1);
            tick(phase);
            reset_usb; tick(1); replies1.delete();
            request(1, 0, 8'h53, 32'h31, 1);
            expect_word(1, 64'h600d, "read after USB reset");
            expect_status(1, 8'h53, 0, "read after USB reset");
            quiet("read of the lost session");
        end
        // A UART reply survives a USB reset at any point.
        for (integer phase = 0; phase < 80; phase += 3) begin
            request(0, 0, 8'h54, REG_BASE, 1);
            tick(phase); reset_usb;
            expect_word(0, {ID_MAGIC, 16'd64, 8'h01, VERSION}, "UART across USB reset");
            expect_status(0, 8'h54, 0, "UART across USB reset");
        end
        quiet("after USB resets");

        // Configuration: a half-written one blocks START; commit publishes it.
        put(1, REG_NOR_CHIP, {8'b0, 24'h1fffff, 7'b0, 1'b1, 24'h1840ef}, 0, "chip");
        check(1, REG_STATUS, 0, "half-written configuration");
        put(1, REG_RUN, 1, 1, "START on half a configuration");
        request(1, 1, 8'h60, REG_BASE + 32'(REG_NOR_HINTS), 6);
        for (integer i = 0; i < 4; i++) send(1, {8{8'(8'h10 + i)}});
        send(1, 64'h2120); send(1, 64'h1001);
        expect_status(1, 8'h60, 0, "profile");
        if (jedec !== 24'h1840ef || !fourbyte || bursts !== 24'h1fffff || !profile_valid || epoch !== 1 ||
            profile !== {12'h001, 64'h2120, {8{8'h13}}, {8{8'h12}}, {8{8'h11}}, {8{8'h10}}})
            $fatal(1, "configuration did not reach the target side");
        request(1, 1, 8'h61, REG_BASE + 32'(REG_ERASE), 32);
        fork
            begin for (integer i = 0; i < 32; i++) send(1, 64'(i * 3)); expect_status(1, 8'h61, 0, "erase rows"); end
            for (integer i = 0; i < 32; i++) begin
                @(posedge clk); while (!erase_wren) @(posedge clk);
                if (erase_row !== 5'(i) || erase_data !== 52'(i * 3)) $fatal(1, "erase row %0d", i);
            end
        join
        sfdp_raddr = 9; tick(3);
        request(1, 1, 8'h62, REG_BASE + 32'(REG_SFDP), 16);
        for (integer i = 0; i < 16; i++)
            send(1, {8'(i*8+7), 8'(i*8+6), 8'(i*8+5), 8'(i*8+4), 8'(i*8+3), 8'(i*8+2), 8'(i*8+1), 8'(i*8)});
        expect_status(1, 8'h62, 0, "SFDP");
        put(1, REG_NOR_COMMIT, 64'h1001, 0, "commit");
        for (integer i = 0; i < 128; i++) begin
            sfdp_raddr = 7'(i); tick(3);
            if (sfdp_rdata !== 8'(i)) $fatal(1, "SFDP byte %0d is %h", i, sfdp_rdata);
        end

        // TF card: the firmware takes one request at a time.
        put(1, REG_CARD, 0, 1, "TF card without a firmware");
        card_status = CARD_IDLE;
        check(1, REG_CARD, CARD_IDLE, "TF card");
        put(1, REG_CARD, 64'h123456_01, 0, "TF card save");
        if (!card_request || !card_save || card_sectors !== 24'h123456) $fatal(1, "TF card request");
        check(0, REG_CARD, CARD_BUSY, "TF card, not taken yet");
        put(0, REG_CARD, 0, 1, "TF card, not taken yet");
        @(negedge clk); card_status = CARD_BUSY | 32'h2a0000; card_taken = 1; @(negedge clk); card_taken = 0;
        if (card_request) $fatal(1, "TF card request stays");
        check(0, REG_CARD, CARD_BUSY | 64'h2a0000, "TF card progress");
        put(0, REG_CARD, 0, 1, "TF card while busy");
        card_status = CARD_DONE;
        put(0, REG_CARD, 0, 0, "TF card play");
        if (!card_request || card_save) $fatal(1, "TF card play request");
        @(negedge clk); run_seen = 1; @(negedge clk); run_seen = 0;
        put(0, REG_HOLD, 0, 0, "HOLD");
        if (run_written) $fatal(1, "HOLD taken for RUN");
        put(0, REG_RUN, 0, 0, "STOP");
        if (!run_written) $fatal(1, "RUN not noticed");

        // Running with CS low: registers work, DRAM and configuration do not.
        put(0, REG_RUN, 1, 0, "START"); cs = 0;
        check(0, REG_STATUS, RUNNING, "running");
        put(0, REG_HOLD, 1, 0, "HOLD"); put(1, REG_LOG_ENABLE, 1, 0, "log enable");
        if (!hold || !log_active) $fatal(1, "HOLD or logging not set while CS is low");
        put(0, REG_HOLD, 0, 0, "HOLD release");
        if (hold || !log_active) $fatal(1, "releasing HOLD changed something else");
        put(1, REG_RUN, 1, 0, "START while running");
        writes_before = writes;
        put(1, REG_NOR_CHIP, 0, 1, "configuration while running");
        put(1, REG_MODE, 1, 1, "mode while running");
        put(1, REG_SD_CONFIG, 1, 1, "SD configuration while running");
        request(1, 1, 8'h70, 32'h5, 1); send(1, 0);
        expect_status(1, 8'h70, 1, "DRAM write while running");
        request(1, 0, 8'h71, 32'h5, 1); expect_word(1, 0, "DRAM read while running");
        expect_status(1, 8'h71, 1, "DRAM read while running");
        if (writes != writes_before || jedec !== 24'h1840ef) $fatal(1, "a refused write took effect");

        // Faults: each rising edge once, coincident ones together, none lost.
        underrun = 1; tick(6);
        check(0, REG_FAULTS, 1, "underrun"); check(1, REG_FAULTS, 0, "underrun reported twice");
        underrun = 0; tick(6); underrun = 1; thin = 1; tick(6);
        check(1, REG_FAULTS, 3, "both faults");
        reset = 1; tick(4); reset = 0; tick(300);
        check(1, REG_FAULTS, 0, "old level after reset");
        underrun = 0; thin = 0;
        if (profile !== 0 || profile_valid) $fatal(1, "profile survived reset");

        // A register write takes effect after earlier DRAM writes.
        stall = 1;
        request(1, 1, 8'h78, 32'h50, 1); send(1, 64'h77);
        expect_status(1, 8'h78, 0, "posted write");
        request(1, 1, 8'h79, REG_BASE + 32'(REG_RUN), 1); send(1, 1);
        tick(60);
        if (running) $fatal(1, "START overtook a host write");
        stall = 0;
        expect_status(1, 8'h79, 0, "START behind a write");
        if (memory[80] !== 64'h77) $fatal(1, "START before the write reached DRAM");
        put(1, REG_RUN, 0, 0, "STOP"); tick(300);

        // A refusal that comes after the session is gone is not the next one's.
        put(1, REG_NOR_CHIP, 0, 0, "half a configuration");
        stall = 1;
        request(1, 1, 8'h7a, 32'h51, 1); send(1, 64'h78);
        expect_status(1, 8'h7a, 0, "posted write");
        request(1, 1, 8'h7b, REG_BASE + 32'(REG_RUN), 1); send(1, 1);
        tick(60); reset_usb;
        request(0, 0, 8'h7c, REG_BASE, 1); tick(4000);
        stall = 0;
        receive(0, w); expect_status(0, 8'h7c, 0, "read after another session's refusal");
        put(1, REG_NOR_COMMIT, 0, 0, "commit");

        // Log window: one record per word, zero when empty.
        log_record = {LOG_ADDR, 32'd2};
        request(1, 0, 8'h80, REG_BASE + 32'(REG_LOG), 5);
        expect_word(1, 64'h2_00000002, "log"); expect_word(1, 64'h2_00000001, "log");
        expect_word(1, 64'h2_00000000, "log"); expect_word(1, 0, "log end"); expect_word(1, 0, "log end");
        expect_status(1, 8'h80, 0, "log");

        // STOP during an erase: busy until it has drained, DRAM refused.
        put(1, REG_RUN, 1, 0, "START"); tick(20); writes_before = writes;
        cs = 1; program_command = 1; while (cmd == 0) tick(1);
        put(1, REG_RUN, 0, 0, "STOP");
        check(0, REG_STATUS, DRAINING, "draining");
        put(1, REG_RUN, 1, 1, "START while draining");
        request(1, 0, 8'h90, 32'h40, 1); expect_word(1, 0, "read while draining");
        expect_status(1, 8'h90, 1, "read while draining");
        w = DRAINING; while (w == DRAINING) get(0, REG_STATUS, w);
        program_command = 0;
        if (w !== STOPPED || writes != writes_before + 256) $fatal(1, "STOP finished with %0d of 256 writes", writes - writes_before);

        // SD: the same drain rule, and its request wins over the host.
        put(1, REG_SD_CONFIG, 64'h7000400, 0, "SD configuration");
        if (sd_config !== 27'h7000400) $fatal(1, "SD configuration lost");
        put(1, REG_MODE, 1, 0, "SD mode"); put(1, REG_RUN, 1, 0, "SD START");
        check(1, REG_STATUS, 64'hf, "SD running");
        sd_dma_busy = 1;
        put(1, REG_RUN, 0, 0, "SD STOP");
        check(1, REG_STATUS, 64'he, "SD draining");
        put(1, REG_MODE, 0, 1, "mode while draining");
        stall = 1; sd_req = 1; tick(1);
        while (!sd_ready && cmd == 0) tick(1);
        sd_req = 0;
        // The engine lets go once its last write is posted, not written.
        sd_dma_busy = 0;
        check(1, REG_STATUS, 64'he, "SD write still posted");
        stall = 0; tick(60);
        check(1, REG_STATUS, 64'hc, "SD stopped");
        if (memory[8] !== 64'h0123456789abcdef) $fatal(1, "SD write did not drain");
        put(1, REG_MODE, 0, 0, "NOR mode");

        $display("PASS HOST_BUS: framing, refusal, stalls, port ownership, USB reset at every phase, configuration, drain");
        $finish;
    end
    initial begin #150000000; $fatal(1, "host bus test timeout"); end
endmodule
