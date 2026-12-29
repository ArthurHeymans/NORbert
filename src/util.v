// Utility Modules

`default_nettype none

`ifndef CLOG2
`define CLOG2(x) \
   x <= 2     ? 1 : \
   x <= 4     ? 2 : \
   x <= 8     ? 3 : \
   x <= 16    ? 4 : \
   x <= 32    ? 5 : \
   x <= 64    ? 6 : \
   x <= 128   ? 7 : \
   x <= 256   ? 8 : \
   x <= 512   ? 9 : \
   x <= 1024  ? 10 : \
   x <= 2048  ? 11 : \
   x <= 4096  ? 12 : \
   x <= 8192  ? 13 : \
   x <= 16384 ? 14 : \
   x <= 32768 ? 15 : \
   x <= 65536 ? 16 : \
   x <= 131072 ? 17 : \
   x <= 262144 ? 18 : \
   -1
`endif

// Clock divider
module divide_by_n(
    input wire clk,
    input wire reset,
    output reg out
);
    parameter N = 2;

    reg [`CLOG2(N)-1:0] counter;

    always @(posedge clk) begin
        out <= 0;

        if (reset)
            counter <= 0;
        else if (counter == 0) begin
            out <= 1;
            // N-1 always fits in CLOG2(N) bits. Verilog-2001 has no cast
            // to narrow a parameter expression, so the 32-bit subtraction
            // is assigned to the sized counter deliberately.
            /* verilator lint_off WIDTHTRUNC */
            counter <= N - 1;
            /* verilator lint_on WIDTHTRUNC */
        end else
            counter <= counter - 1;
    end
endmodule
