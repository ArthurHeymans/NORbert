// One DRAM request at a time from the system-clock clients: the host bus, the
// SPI program engine and the SD card DMA. (SPI reads have their own path.)
//
// A client holds its request until `ready`. The winner is copied into the
// registers the controller sees, so nothing a client does afterwards can
// change an accepted request, and requests complete in the order they were
// accepted. Each read is answered by one pulse on the client's rsp_valid.
`default_nettype none

module dram_arb #(
    parameter integer CLIENTS = 3
) (
    input  wire                  clk, reset,
    input  wire [CLIENTS-1:0]    req, write,
    input  wire [CLIENTS*24-1:0] addr,
    input  wire [CLIENTS*64-1:0] wdata,
    output wire [CLIENTS-1:0]    ready,
    output wire [CLIENTS-1:0]    rsp_valid,
    output wire                  idle,

    // Memory controller. The command holds until `accept`, which arrives with
    // busy, and with read_busy for a read. The controller takes write data
    // beat by beat after that, so the payload holds until busy drops. Read
    // data is there once read_busy drops.
    output reg  [1:0]            mem_cmd,   // 00 = none, 01 = read, 10 = write
    output reg  [23:0]           mem_addr,
    output reg  [63:0]           mem_wdata,
    input  wire                  mem_accept, mem_busy, mem_read_busy
);
    reg active;       // Until the request has left the controller
    reg mem_write;
    reg [CLIENTS-1:0] owner;

    wire accepted    = active && mem_cmd == 2'b00;
    wire read_done   = accepted && !mem_write && !mem_read_busy;
    wire write_done  = accepted && mem_write && !mem_busy;
    assign idle      = !active;
    assign ready     = idle ? req & (~req + 1'b1) : {CLIENTS{1'b0}};  // Lowest wins
    assign rsp_valid = read_done ? owner : {CLIENTS{1'b0}};

    integer i;
    always @(posedge clk) begin
        for (i = 0; i < CLIENTS; i = i + 1)
            if (ready[i]) begin
                active    <= 1;
                owner     <= ready;
                mem_cmd   <= write[i] ? 2'b10 : 2'b01;
                mem_write <= write[i];
                mem_addr  <= addr[i*24 +: 24];
                mem_wdata <= wdata[i*64 +: 64];
            end
        if (mem_accept) mem_cmd <= 2'b00;
        if (read_done || write_done) active <= 0;
        if (reset) begin
            active  <= 0;
            mem_cmd <= 2'b00;
        end
    end
endmodule
