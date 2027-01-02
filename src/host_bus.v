// Framed 64-bit read/write bus for the host transports (host_protocol.vh).
//
// One frame is handled at a time, on the port that sent its header; the other
// port's bytes wait. All words pass through the same two shift registers, so
// nothing here depends on what is being addressed.
//
// A posted request lives in its own registers and only the bus target clears
// it. Losing the session (abort, or a frame that stalls) resets the parser
// around it: the request still completes, unchanged, and a read it was
// waiting for is dropped instead of reaching the next session. A host that
// stops reading its reply loses its session too, after about a second, or it
// would keep the other port out.
`default_nettype none

module host_bus #(
    parameter integer TIMEOUT_BITS = 22,        // Clocks between two bytes of a frame
    parameter integer REPLY_TIMEOUT_BITS = 27   // Clocks a reply byte may wait
) (
    input  wire        clk, reset,

    // Byte transports: 0 = UART, 1 = FT245 or USB bulk. Data moves when
    // valid and ready are both high.
    input  wire [1:0]  abort,           // The port's session is gone
    input  wire [1:0]  rx_valid,
    output wire [1:0]  rx_ready,
    input  wire [7:0]  rx_data0, rx_data1,
    output wire [1:0]  tx_valid,
    input  wire [1:0]  tx_ready,
    output wire [7:0]  tx_data,
    output wire        port0_busy,      // Received a frame that is not answered yet

    // Requests hold until req_ready. req_error is sampled with it; a target
    // that refuses does so at once. Each
    // accepted read is answered by exactly one rsp_valid.
    output reg         req_valid,
    input  wire        req_ready, req_error,
    output reg         req_write,
    output reg  [31:0] req_addr,
    output reg  [63:0] req_wdata,
    input  wire        rsp_valid,
    input  wire [63:0] rsp_data
);
    `include "host_protocol.vh"

    localparam [1:0] HEADER = 0, WRITE = 1, READ = 2, STATUS = 3;
    reg [1:0]  state;
    reg        open, port;      // A frame or its reply is in progress on `port`
    reg [7:0]  tag;
    reg [15:0] left;            // Words not yet requested
    reg [31:0] addr;
    reg        failed;
    // What was received is looked at the clock after it was taken.
    reg        first;           // A byte that may start a header
    reg        word_full;       // A whole word

    reg [63:0] rx_shift;        // The newest byte is on top
    reg [2:0]  rx_count;
    reg [63:0] tx_shift, tx_next;
    reg [3:0]  tx_count;
    reg        tx_next_full;
    reg        reading;         // A read is outstanding
    reg        discard, orphan; // The read's, and the request's, session is gone
    reg [REPLY_TIMEOUT_BITS:0] stalled;

    // A frame is over once its reply has left. The bus is then closed, and
    // the ports take turns until a byte that starts a header opens it.
    // Anything else is noise.
    wire       tx_busy   = tx_count != 0 || tx_next_full;
    wire       receiving = state == WRITE || (state == HEADER && rx_count != 0);
    wire       rx_want   = state == WRITE ? !word_full && !(rx_count == 7 && req_valid) :
                           state == HEADER && (rx_count != 0 || (!open && !first));
    assign     rx_ready  = {rx_want && port, rx_want && !port} & ~abort;
    wire       rx_take   = |(rx_ready & rx_valid);
    wire [7:0] rx_byte   = port ? rx_data1 : rx_data0;
    wire       starts    = rx_shift[63:56] == BUS_READ || rx_shift[63:56] == BUS_WRITE;

    assign port0_busy = (open || first) && !port;

    assign tx_valid = {tx_count != 0 && port, tx_count != 0 && !port} & ~abort;
    assign tx_data  = tx_shift[7:0];
    wire   tx_take  = |(tx_valid & tx_ready);

    wire lost = (open || first) && (abort[port] || stalled[REPLY_TIMEOUT_BITS] ||
                         (receiving && stalled[TIMEOUT_BITS]));

    always @(posedge clk) begin
        if (rx_take) rx_shift <= {rx_byte, rx_shift[63:8]};
        first     <= rx_take && !open;
        word_full <= rx_take && rx_count == 7;
        if (first && starts) begin
            open     <= 1;
            rx_count <= 1;
        end else if (rx_take) begin
            if (open) rx_count <= rx_count + 1'b1;
        end else if (!open || (state == HEADER && rx_count == 0 && !word_full && !tx_busy)) begin
            open <= 0;
            port <= ~port;
        end
        // Only the host's own delays count, not the target's.
        stalled <= (receiving && !rx_take && !req_valid) || (|tx_valid && !tx_take) ?
                   stalled + 1'b1 : {(REPLY_TIMEOUT_BITS+1){1'b0}};

        if (tx_take) begin
            tx_shift <= {8'b0, tx_shift[63:8]};
            tx_count <= tx_count - 1'b1;
        end
        if (tx_next_full && (tx_count == 0 || (tx_count == 1 && tx_take))) begin
            tx_shift     <= tx_next;
            tx_count     <= 8;
            tx_next_full <= 0;
        end

        if (req_valid && req_ready) begin
            req_valid <= 0;
            orphan    <= 0;
            if (req_error && !orphan) failed <= 1;
        end
        if (rsp_valid) begin
            reading <= 0;
            discard <= 0;
            if (!discard) begin
                tx_next      <= rsp_data;
                tx_next_full <= 1;
            end
        end

        // Nothing new is posted on the clock the session is lost.
        if (!lost) case (state)
            HEADER: if (word_full) begin
                tag    <= rx_shift[15:8];
                left   <= rx_shift[31:16];
                addr   <= rx_shift[63:32];
                failed <= rx_shift[31:16] == 0;
                state  <= rx_shift[31:16] == 0 ? STATUS : rx_shift[7:0] == BUS_WRITE ? WRITE : READ;
            end
            WRITE: if (word_full) begin
                req_valid <= 1;
                req_write <= 1;
                req_addr  <= addr;
                req_wdata <= rx_shift;
                addr      <= addr + 1'b1;
                left      <= left - 1'b1;
                if (left == 1) state <= STATUS;
            end
            // Fetch the next word while the previous one is shifted out.
            READ: if (!req_valid && !reading && !tx_next_full) begin
                if (left == 0) state <= STATUS;
                else begin
                    req_valid <= 1;
                    req_write <= 0;
                    req_addr  <= addr;
                    reading   <= 1;
                    addr      <= addr + 1'b1;
                    left      <= left - 1'b1;
                end
            end
            STATUS: if (!req_valid && !reading && !tx_next_full) begin
                tx_next      <= {47'b0, failed, tag, BUS_STATUS};
                tx_next_full <= 1;
                state        <= HEADER;
            end
        endcase

        if (lost || reset) begin
            state        <= HEADER;
            open         <= 0;
            first        <= 0;
            word_full    <= 0;
            rx_count     <= 0;
            tx_count     <= 0;
            tx_next_full <= 0;
            stalled      <= 0;
            discard      <= reading && !rsp_valid;
            orphan       <= req_valid && !req_ready;
        end
        if (reset) begin
            port      <= 0;
            req_valid <= 0;
            reading   <= 0;
            discard   <= 0;
            orphan    <= 0;
        end
    end
endmodule
