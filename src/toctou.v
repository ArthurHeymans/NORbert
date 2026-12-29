// TOCTOU traps: serve different data from the second matching array read on.
//
// The first read whose address matches an armed trap marks it triggered and
// gets the original data; later ones redirect all but the first burst of the
// transaction. The comparison takes the cycle after the address event, which
// is well inside that first burst. `pending` covers it, so lookahead requests
// can wait for the decision.
`default_nettype none

module toctou(
    input  wire        clk, reset,

    // Register writes (REG_TRAPS and REG_TRAP_CTL)
    input  wire        trap_write, ctl_write,
    input  wire [2:0]  trap_word,
    input  wire [63:0] wdata,

    input  wire        addr_event,          // One clock per array read address
    input  wire [23:0] addr,
    input  wire        active,              // SPI chip select

    output reg         pending,
    output reg         redirect,
    output reg  [23:0] redirect_mask,       // Burst address bits to replace
    output reg  [23:0] redirect_base,
    output reg         notify,              // A trap redirected this read
    output reg  [1:0]  notify_index,
    output reg  [23:0] notify_addr
);
    // Keep these in flip-flops: all four entries are compared at once.
    (* syn_ramstyle = "registers" *) reg [23:0] start   [0:3];  // Already masked
    (* syn_ramstyle = "registers" *) reg [23:0] mask    [0:3];
    (* syn_ramstyle = "registers" *) reg [20:0] replace [0:3];  // Bursts
    reg [3:0]  armed, triggered, match;
    reg [47:0] staged;

    wire [1:0] entry  = trap_word[2:1];
    wire       commit = trap_write && trap_word[0];

    integer i;
    always @(posedge clk) begin
        pending <= addr_event;
        notify  <= 0;
        if (addr_event) begin
            notify_addr <= addr;
            for (i = 0; i < 4; i = i + 1)
                match[i] <= armed[i] && (addr & mask[i]) == start[i];
        end
        // The highest matching trap that has triggered before wins.
        if (pending)
            for (i = 0; i < 4; i = i + 1)
                if (match[i]) begin
                    triggered[i] <= 1;
                    if (triggered[i]) begin
                        redirect      <= 1;
                        redirect_mask <= {3'b0, mask[i][23:3]};
                        redirect_base <= {3'b0, replace[i]};
                        notify        <= 1;
                        notify_index  <= i[1:0];
                    end
                end
        // Also drops a decision that completes after CS rose.
        if (!active) redirect <= 0;

        // Register writes win over a comparison in flight.
        if (trap_write && !trap_word[0]) staged <= wdata[47:0];
        if (commit) begin
            start[entry]     <= staged[23:0] & staged[47:24];
            mask[entry]      <= staged[47:24];
            replace[entry]   <= wdata[23:3];
            match[entry]     <= 0;
            triggered[entry] <= 0;
        end
        if (ctl_write) begin
            armed <= (armed | wdata[3:0]) & ~wdata[7:4];
            for (i = 0; i < 4; i = i + 1) begin
                if (wdata[8+i]) triggered[i] <= 0;
                if (wdata[4+i] || wdata[8+i]) match[i] <= 0;
            end
            if (&wdata[11:4]) redirect <= 0;
        end
        if (reset) begin
            armed     <= 0;
            triggered <= 0;
            match     <= 0;
            pending   <= 0;
            redirect  <= 0;
        end
    end
endmodule
