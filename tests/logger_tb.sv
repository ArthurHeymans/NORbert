`timescale 1ns/1ps

// Activity log records: contents, capture order, loss accounting, ring wrap.
module logger_tb;
    `include "host_protocol.vh"
    reg clk = 0;
    always #4.167 clk = ~clk;
    reg reset = 1, enable = 1;
    reg cmd_valid = 0, addr_valid = 0, active = 0, trap_strobe = 0;
    reg [7:0] opcode = 0;
    reg [31:0] address = 0, sd_arg = 0;
    reg [23:0] count = 0, trap_addr = 0;
    reg [1:0] trap_index = 0;
    reg sd_enable = 0, sd_toggle = 0, sd_acmd = 0, sd_crc = 0;
    reg [5:0] sd_idx = 0;
    wire [35:0] record;
    reg pop = 0;
    logger dut(.clk(clk), .reset(reset), .enable(enable),
        .spi_log_cmd_valid(cmd_valid), .spi_log_cmd_opcode(opcode),
        .spi_log_addr_valid(addr_valid), .spi_log_addr(address),
        .spi_active(active), .spi_log_byte_count(count),
        .trap_notify_strobe(trap_strobe), .trap_notify_index(trap_index), .trap_notify_addr(trap_addr),
        .sd_enable(sd_enable), .sd_log_cmd_toggle(sd_toggle), .sd_log_is_acmd(sd_acmd),
        .sd_log_crc_err(sd_crc), .sd_log_cmd_idx(sd_idx), .sd_log_cmd_arg(sd_arg),
        .out_record(record), .out_pop(pop));

    task tick(input integer n); repeat (n) @(negedge clk); endtask
    task command(input [7:0] o); opcode = o; cmd_valid = 1; tick(3); cmd_valid = 0; tick(3); endtask
    task addressed(input [31:0] a); address = a; addr_valid = 1; tick(3); addr_valid = 0; tick(3); endtask
    task finish_txn(input [23:0] n); count = n; active = 1; tick(3); active = 0; tick(3); endtask
    task trap(input [1:0] i, input [23:0] a);
        trap_index = i; trap_addr = a; trap_strobe = 1; tick(1); trap_strobe = 0; tick(2);
    endtask
    task automatic next(output [35:0] r);
        integer waited;
        waited = 0;
        while (record == 0 && waited < 20) begin tick(1); waited++; end
        r = record; pop = record != 0; tick(1); pop = 0;
    endtask
    task automatic want(input [3:0] kind, input [31:0] payload, input string what);
        reg [35:0] r;
        next(r);
        if (r !== {kind, payload}) $fatal(1, "%s: got %h, expected %h", what, r, {kind, payload});
    endtask

    integer kept, lost, last;
    reg [35:0] r;
    initial begin
        tick(4); reset = 0; tick(4);
        command(8'hbb); addressed(32'h00100000); trap(2, 24'h123456); finish_txn(4);
        want(LOG_CMD, 32'hbb, "command"); want(LOG_ADDR, 32'h00100000, "address");
        want(LOG_TRAP, 32'h02123456, "trap"); want(LOG_END, 4, "end");
        enable = 0; command(3); addressed(4); trap(1, 5); finish_txn(6); enable = 1; tick(6);
        want(0, 0, "disabled");

        // Everything on one clock: bus order, each payload its own.
        active = 1; tick(4);
        opcode = 8'heb; cmd_valid = 1; address = 32'habcd; addr_valid = 1; count = 24'h1000; active = 0;
        tick(1); trap_index = 3; trap_addr = 24'hff; tick(1); trap_strobe = 1; tick(1); trap_strobe = 0;
        // Payloads may change as soon as their events are captured.
        cmd_valid = 0; addr_valid = 0; tick(1); opcode = 0; address = 0; count = 0; trap_addr = 0;
        tick(8);
        want(LOG_CMD, 32'heb, "batch"); want(LOG_ADDR, 32'habcd, "batch");
        want(LOG_TRAP, 32'h030000ff, "batch"); want(LOG_END, 32'h1000, "batch");

        // SD commands are two records; the toggle reset on STOP is not one.
        sd_enable = 1; tick(8);
        sd_idx = 41; sd_arg = 32'h12345678; sd_acmd = 1; sd_crc = 1; sd_toggle = 1; tick(8);
        want(LOG_SD_CMD, 32'he9, "SD command"); want(LOG_SD_ARG, 32'h12345678, "SD argument");
        sd_enable = 0; tick(4); sd_toggle = 0; tick(8);
        want(0, 0, "SD toggle reset");

        // Overflow: survivors in order, every event kept or counted, and the
        // gap is marked before what follows it.
        for (integer i = 0; i < 300; i++) begin
            command(8'h03); addressed(32'(i) << 12); finish_txn(24'(i));
        end
        kept = 0; lost = 0; last = 0;
        next(r);
        while (r != 0) begin
            case (r[35:32])
                LOG_CMD: kept++;
                LOG_ADDR: begin
                    if (int'(r[31:12]) < last) $fatal(1, "records reordered");
                    last = int'(r[31:12]); kept++;
                end
                LOG_END: begin
                    if (int'(r[23:0]) < last) $fatal(1, "records reordered");
                    last = int'(r[23:0]); kept++;
                end
                // The ring had room for nothing after the gap.
                LOG_LOST: begin lost += int'(r[15:0]); last = 300; end
                default: $fatal(1, "bad record %h", r);
            endcase
            next(r);
        end
        trap(1, 24'hbeef);
        if (kept + lost != 900 || kept < 512 || lost == 0) $fatal(1, "kept %0d, lost %0d of 900", kept, lost);
        want(LOG_TRAP, 32'h0100beef, "first event after the gap");

        // The ring wraps with nothing lost while the host keeps up.
        for (integer i = 0; i < 700; i++) begin
            addressed(32'(i)); finish_txn(24'(i));
            want(LOG_ADDR, 32'(i), "wrap"); want(LOG_END, 32'(i), "wrap");
        end
        $display("PASS LOGGER: records, batches, SD, order and loss accounting across overflow, wrap");
        $finish;
    end
    initial begin #4000000; $fatal(1, "logger test timeout"); end
endmodule
