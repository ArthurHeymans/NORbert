`default_nettype none
// Host bus and DRAM arbiter over arbitrary bytes, resets and controller
// timing: a posted request holds its command and payload until the controller
// is done with it, and nothing of a lost USB session reaches the next one.
// host_bus_tb replays complete frames and checks where the writes land.
module host_session(input wire clk);
    reg reset = 1;
    always @(posedge clk) reset <= 0;

    (* anyseq *) reg usb_reset, rx_available, tx_ready, accept, busy, read_busy, req_error;
    (* anyseq *) reg [7:0] rx_data;
    wire [1:0] rx_ready, tx_valid, cmd;
    wire req_valid, req_ready, req_write, rsp_valid;
    wire [31:0] req_addr;
    wire [63:0] req_wdata, wdata;
    wire [23:0] addr;
    wire [7:0] tx_data;
    wire usb_take = rx_ready[1] && rx_available;

    host_bus #(.TIMEOUT_BITS(3), .REPLY_TIMEOUT_BITS(4)) bus(
        .clk(clk), .reset(reset), .abort({usb_reset, 1'b0}),
        .rx_valid({rx_available, 1'b0}), .rx_ready(rx_ready), .rx_data0(8'b0), .rx_data1(rx_data),
        .tx_valid(tx_valid), .tx_ready({tx_ready, 1'b1}), .tx_data(tx_data),
        .req_valid(req_valid), .req_ready(req_ready), .req_error(req_error), .req_write(req_write),
        .req_addr(req_addr), .req_wdata(req_wdata), .rsp_valid(rsp_valid), .rsp_data(read_data));
    dram_arb #(.CLIENTS(1)) arb(
        .clk(clk), .reset(reset), .req(req_valid), .write(req_write), .addr(req_addr[23:0]),
        .wdata(req_wdata), .ready(req_ready), .rsp_valid(rsp_valid), .idle(),
        .mem_cmd(cmd), .mem_addr(addr), .mem_wdata(wdata),
        .mem_accept(accept), .mem_busy(busy), .mem_read_busy(read_busy));

    // Reads of a lost session return a marker byte that no other source of
    // reply data can produce, so it must never be sent.
    localparam [7:0] STALE = 8'hEE;
    reg stale = 0, reading = 0, writing = 0, session = 0;
    reg [5:0] unread = 0;  // Clocks a reply byte has waited
    wire read_pending = reading || (req_valid && !req_write);
    wire [63:0] read_data = stale ? {8{STALE}} : 64'b0;

    always @(posedge clk) begin
        assume(rx_data != STALE);
        if (reset) begin
            assume(!accept);
        end else begin
            // The controller answers a command posted on an earlier clock and
            // raises its busy flags with the acceptance.
            assume(!accept || ($past(!reset && cmd != 0 && !accept) && busy && (cmd != 1 || read_busy)));

            assert(cmd != 3);
            if ($past(!reset && cmd != 0 && !accept))
                assert({cmd, addr, wdata} == $past({cmd, addr, wdata}));
            // The controller streams the payload after accepting it.
            if (cmd == 2 && accept) writing <= 1;
            else if (!busy) writing <= 0;
            if (writing) assert(wdata == $past(wdata));

            // Each accepted read is answered once.
            if (req_valid && req_ready && !req_write) reading <= 1;
            else if (rsp_valid) reading <= 0;
            assert(!rsp_valid || reading);

            if (rsp_valid) stale <= 0;
            else if (usb_reset && read_pending) stale <= 1;
            if ($past(!reset && usb_reset))
                assert(!req_valid || $past(req_valid));

            // No byte leaves until the new session has sent one.
            if (usb_reset) session <= 0;
            else if (usb_take) session <= 1;
            assert(!usb_reset || (!tx_valid[1] && !rx_ready[1]));
            if (!session) assert(!tx_valid[1]);
            if (tx_valid[1]) assert(tx_data != STALE);
            // A host that stops reading cannot keep the bus.
            unread <= tx_valid[1] && !tx_ready ? unread + 1'b1 : 6'd0;
            assert(unread <= 17);

            cover(rsp_valid && stale && session);
            cover(tx_valid[1] && tx_data == 8'hB2);
        end
    end
endmodule
`default_nettype wire
