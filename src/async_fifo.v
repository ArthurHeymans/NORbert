// Standard Gray-coded dual-clock asynchronous FIFO (FWFT-compatible read port).
// Depth is 2**ADDR_BITS (default 1024 bytes -> 1 BSRAM on GW2A-18C).
// Exposes wr_free (approximate free space in write domain) for USB Bulk
// flow control (NAK when < 512 bytes free) and rd_count (approximate unread
// bytes in read domain) for USB Bulk IN packet sizing.
`default_nettype none

module async_fifo #(
    parameter WIDTH     = 8,
    parameter ADDR_BITS = 10
) (
    // Write clock domain
    input  wire                 wr_clk,
    input  wire                 wr_rst,
    input  wire                 wr_en,
    input  wire [WIDTH-1:0]     wr_data,
    output wire                 wr_full,
    output wire [ADDR_BITS:0]   wr_free,

    // Read clock domain (FWFT: rd_data is valid whenever !rd_empty)
    input  wire                 rd_clk,
    input  wire                 rd_rst,
    input  wire                 rd_en,
    output wire [WIDTH-1:0]     rd_data,
    output wire                 rd_empty,
    output wire [ADDR_BITS:0]   rd_count
);
    localparam DEPTH = (1 << ADDR_BITS);

    reg [WIDTH-1:0] mem [0:DEPTH-1];

    // Write pointers
    reg [ADDR_BITS:0] wr_bin = 0;
    reg [ADDR_BITS:0] wr_gray = 0;
    reg [ADDR_BITS:0] rd_gray_sync1 = 0;
    reg [ADDR_BITS:0] rd_gray_sync2 = 0;

    // Read pointers
    reg [ADDR_BITS:0] rd_bin = 0;
    reg [ADDR_BITS:0] rd_gray = 0;
    reg [ADDR_BITS:0] wr_gray_sync1 = 0;
    reg [ADDR_BITS:0] wr_gray_sync2 = 0;

    function [ADDR_BITS:0] bin2gray(input [ADDR_BITS:0] b);
        bin2gray = b ^ (b >> 1);
    endfunction

    function [ADDR_BITS:0] gray2bin(input [ADDR_BITS:0] g);
        integer k;
        begin
            gray2bin[ADDR_BITS] = g[ADDR_BITS];
            for (k = ADDR_BITS - 1; k >= 0; k = k - 1)
                gray2bin[k] = gray2bin[k + 1] ^ g[k];
        end
    endfunction

    localparam [ADDR_BITS:0] USABLE_DEPTH = DEPTH[ADDR_BITS:0] - {{ADDR_BITS{1'b0}}, 1'b1};

    // Write domain (registered wr_full for clean 100+ MHz timing closure)
    wire [ADDR_BITS:0] rd_bin_in_wr = gray2bin(rd_gray_sync2);
    wire [ADDR_BITS:0] wr_used      = wr_bin - rd_bin_in_wr;
    assign wr_free = (wr_used >= USABLE_DEPTH) ? {(ADDR_BITS+1){1'b0}} : (USABLE_DEPTH - wr_used);

    reg wr_full_q = 1'b0;
    assign wr_full = wr_full_q;

    wire wr_fire = wr_en && !wr_full_q;
    wire [ADDR_BITS:0] wr_bin_next = wr_bin + {{ADDR_BITS{1'b0}}, wr_fire};
    wire [ADDR_BITS:0] wr_used_next = wr_bin_next - rd_bin_in_wr;

    always @(posedge wr_clk) begin
        if (wr_fire)
            mem[wr_bin[ADDR_BITS-1:0]] <= wr_data;
    end

    always @(posedge wr_clk) begin
        if (wr_rst) begin
            wr_bin        <= 0;
            wr_gray       <= 0;
            wr_full_q     <= 1'b0;
            rd_gray_sync1 <= 0;
            rd_gray_sync2 <= 0;
        end else begin
            rd_gray_sync1 <= rd_gray;
            rd_gray_sync2 <= rd_gray_sync1;
            wr_bin        <= wr_bin_next;
            wr_gray       <= bin2gray(wr_bin_next);
            wr_full_q     <= (wr_used_next >= (DEPTH[ADDR_BITS:0] - {{ADDR_BITS{1'b0}}, 1'b1}));
        end
    end

    // Read domain (registered output with FWFT prefetch)
    wire [ADDR_BITS:0] wr_bin_in_rd = gray2bin(wr_gray_sync2);
    assign rd_count = wr_bin_in_rd - rd_bin;
    assign rd_empty = (wr_bin_in_rd == rd_bin);

    wire rd_fire = rd_en && !rd_empty;
    wire [ADDR_BITS:0] rd_bin_next = rd_bin + {{ADDR_BITS{1'b0}}, rd_fire};

    // Simple dual-port BRAM read using rd_bin_next (no reset on RAM read for SDPB inference)
    reg [WIDTH-1:0] rd_data_q = 0;
    always @(posedge rd_clk) begin
        rd_data_q <= mem[rd_bin_next[ADDR_BITS-1:0]];
    end

    always @(posedge rd_clk) begin
        if (rd_rst) begin
            rd_bin        <= 0;
            rd_gray       <= 0;
            wr_gray_sync1 <= 0;
            wr_gray_sync2 <= 0;
        end else begin
            wr_gray_sync1 <= wr_gray;
            wr_gray_sync2 <= wr_gray_sync1;
            rd_bin        <= rd_bin_next;
            rd_gray       <= bin2gray(rd_bin_next);
        end
    end

    // Note: when transitioning from empty -> non-empty, rd_bin_next == rd_bin
    // was already sampling mem[rd_bin] on the previous clock; because wr_gray
    // takes 2 rd_clk cycles to cross, the RAM write completed at least 1 rd_clk
    // cycle before rd_empty drops, so rd_data_q already holds valid mem[rd_bin]!
    assign rd_data = rd_data_q;
endmodule
