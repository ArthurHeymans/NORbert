// System-clock SPI program/erase engine. Owns the page buffer, its written
// flags, the NOR read-modify-write and the write-completion toggle.
//
// SPI crossings: the command (with its held type/address/length/partial
// payload) and byte strobes are sampled through two flops before any logic
// uses them. A byte strobe's offset/value were set on the same SPI edge and
// stay stable until the next byte, so they are committed straight from the
// SPI-side registers once the second stage shows the strobe.
`default_nettype none
module spi_program(
    input wire clk, reset, deselected,
    input wire command,
    input wire [1:0] command_type,
    input wire [23:0] command_addr, command_len,
    input wire command_partial,     // CS rose mid-byte: do not execute
    input wire byte_strobe,
    input wire [7:0] byte_offset, byte_value,

    // DRAM client (dram_arb)
    output reg req, req_write,
    output reg [23:0] addr,
    output reg [63:0] data,
    input wire ready, rsp_valid, dram_idle,
    input wire [63:0] rsp_data,

    output reg writing, done, init_done
);
    localparam [2:0] READ=0, MERGE=1, WRITE=2, NEXT=3, DONE=4, DISCARD=5;
    localparam [1:0] ERASE=2'd1;
    reg [2:0] state;
    reg [1:0] kind;
    reg [23:0] remaining;
    reg [1:0] command_sync;
    reg [2:0] byte_sync;
    reg command_ack;
    reg [8:0] mem [0:255];
    reg [7:0] waddr, raddr;
    reg [8:0] wdata, rdata;
    reg wren;
    reg prefetch, capture_valid, burst_ready, data_ready;
    reg [2:0] capture_idx;
    reg [71:0] burst;
    // Clears every page-buffer entry: at power-up (init_count) and when a
    // partial program is discarded (DISCARD reuses the same counter).
    reg [8:0] init_count;
    // A byte strobe has been seen by the first stage but not committed.
    wire byte_in_flight = byte_sync[0] && !byte_sync[2];
    always @(posedge clk) rdata <= mem[raddr];
    integer i;
    always @(posedge clk) begin
        if (reset) begin
            writing <= 0; done <= 0; init_done <= 0;
            req <= 0; req_write <= 0; addr <= 0; data <= 0;
            state <= READ; kind <= 0; remaining <= 0;
            command_sync <= 0; byte_sync <= 0; command_ack <= 0;
            waddr <= 0; raddr <= 0; wdata <= 0; wren <= 0;
            prefetch <= 0; capture_valid <= 0; capture_idx <= 0;
            burst <= 0; burst_ready <= 0; data_ready <= 0; init_count <= 0;
        end else begin
            wren <= 0;
            if (wren) mem[waddr] <= wdata;
            if (!init_done) begin
                if (init_count == 9'd256) init_done <= 1;
                else begin
                    waddr <= init_count[7:0]; wdata <= 0; wren <= 1;
                    init_count <= init_count + 1'b1;
                end
            end
            byte_sync <= {byte_sync[1:0], byte_strobe};
            if (byte_sync[1] && !byte_sync[2] && init_done) begin
                waddr <= byte_offset; wdata <= {1'b1, byte_value}; wren <= 1;
            end
            command_sync <= {command_sync[0], command};
            if (!command_sync[1]) command_ack <= 0;
            // Registered read latency is hidden by the DRAM read. Clear
            // consumed flags behind the advancing read address.
            if (prefetch) begin
                capture_valid <= 1;
                if (raddr[2:0] != 7) raddr <= raddr + 1'b1;
                if (capture_valid) begin
                    burst[capture_idx*9 +: 9] <= rdata;
                    waddr <= {addr[4:0],capture_idx}; wdata <= 0; wren <= 1;
                    if (capture_idx == 7) begin prefetch <= 0; burst_ready <= 1; end
                    else capture_idx <= capture_idx + 1'b1;
                end
            end

            if (req && ready) req <= 0;
            // Wait for the last byte of the command's transaction to land
            // in the page buffer before reading it back.
            if (!writing) begin
                if (command_sync[1] && !command_ack && deselected && init_done &&
                    !byte_in_flight) begin
                    writing <= 1; command_ack <= 1;
                    kind <= command_type; addr <= command_addr; remaining <= command_len;
                    if (command_partial) begin
                        // Not executed. Programs still drop their buffered
                        // bytes so they cannot leak into the next program.
                        state <= command_type == ERASE ? DONE : DISCARD;
                        init_count <= 0;
                    end else
                        state <= command_type == ERASE ? WRITE : READ;
                    if (command_type == ERASE) data <= 64'hffffffffffffffff;
                end
            end else case (state)
                READ: begin
                    raddr <= {addr[4:0],3'b000}; prefetch <= 1;
                    capture_valid <= 0; capture_idx <= 0; burst_ready <= 0;
                    data_ready <= 0;
                    req <= 1; req_write <= 0; state <= MERGE;
                end
                MERGE: begin
                    if (rsp_valid) begin data <= rsp_data; data_ready <= 1; end
                    if (data_ready && burst_ready) begin
                        for (i=0;i<8;i=i+1)
                            if (burst[i*9+8]) data[i*8 +: 8] <= data[i*8 +: 8] & burst[i*9 +: 8];
                        state <= WRITE;
                    end
                end
                WRITE: begin req <= 1; req_write <= 1; state <= NEXT; end
                NEXT: if (ready) begin
                    if (remaining == 0) state <= DONE;
                    else begin
                        state <= kind == ERASE ? WRITE : READ;
                        addr <= addr + 1'b1; remaining <= remaining - 1'b1;
                    end
                end
                // The target may read back as soon as it sees WIP clear.
                DONE: if (dram_idle) begin writing <= 0; done <= ~done; end
                DISCARD: begin
                    waddr <= init_count[7:0]; wdata <= 0; wren <= 1;
                    init_count <= init_count + 1'b1;
                    if (init_count[7:0] == 8'hff) state <= DONE;
                end
                default: state <= DONE;
            endcase
        end
    end
endmodule
