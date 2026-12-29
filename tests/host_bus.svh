// Host bus client for test benches, included in the bench module. The bench
// provides `clk`, task host_byte(b) that delivers one byte to a transport,
// and host_tx_strobe/host_tx_data carrying that transport's replies.
`include "host_protocol.vh"

reg [7:0] host_replies [$];
reg [7:0] host_tag = 0;
always @(posedge clk) if (host_tx_strobe) host_replies.push_back(host_tx_data);

task host_word(input [63:0] w);
    for (integer i = 0; i < 8; i++) host_byte(w[i*8 +: 8]);
endtask

task automatic host_reply(output [63:0] w);
    integer waited;
    waited = 0;
    while (host_replies.size() < 8 && waited < 100000) begin @(negedge clk); waited++; end
    if (host_replies.size() < 8) $fatal(1, "host bus: no reply");
    for (integer i = 0; i < 8; i++) begin w[i*8 +: 8] = host_replies.pop_front(); end
endtask

task host_header(input [7:0] op, input [31:0] address, input [15:0] words);
    host_tag++;
    host_word({address, words, host_tag, op});
endtask

// Checks marker and tag; returns the error flag.
task automatic host_status(output bit refused);
    reg [63:0] w;
    host_reply(w);
    if (w[15:0] !== {host_tag, BUS_STATUS} || w[63:17] !== 0)
        $fatal(1, "host bus: bad status word %h for tag %h", w, host_tag);
    refused = w[16];
endtask

task automatic reg_write(input [7:0] register, input [63:0] value, input bit want_refused = 0);
    bit refused;
    host_header(BUS_WRITE, REG_BASE + 32'(register), 1);
    host_word(value);
    host_status(refused);
    if (refused !== want_refused)
        $fatal(1, "register %h write %h: refused=%b, expected %b", register, value, refused, want_refused);
endtask

task automatic reg_read(input [7:0] register, output [63:0] value);
    bit refused;
    host_header(BUS_READ, REG_BASE + 32'(register), 1);
    host_reply(value);
    host_status(refused);
    if (refused) $fatal(1, "register %h read refused", register);
endtask

task automatic reg_expect(input [7:0] register, input [63:0] want);
    reg [63:0] value;
    reg_read(register, value);
    if (value !== want) $fatal(1, "register %h reads %h, expected %h", register, value, want);
endtask

// Stop, then wait until accepted target work has drained.
task automatic host_stop;
    reg [63:0] status;
    reg_write(REG_RUN, 0);
    status = '1;
    while (status[STATUS_BUSY]) reg_read(REG_STATUS, status);
endtask
