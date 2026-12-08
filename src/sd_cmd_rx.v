// SD command frame receiver.
//
// CMD is only driven while a command or a response is on the wire.  In
// between it floats on a pull-up, and four DAT lines switching next to it can
// couple enough to look like a start bit.  A receiver that commits to the
// first 0 it sees then swallows the next 48 clocks, including the real
// command if one starts inside them.  That is fatal during a read: the lost
// command is the host's CMD12.
//
// This receiver scans for valid framing and CRC7. After a quiet frame
// fails, reject shifted windows into its idle tail. Preserve an overlapping
// real start after an idle glitch, even if its last few bits are all ones.
// While DAT is active, keep scanning for CMD12.
`default_nettype none

module sd_cmd_rx #(
    parameter [15:0] CARD_RCA = 16'd1
) (
    input  wire        clk,
    input  wire        arst,
    input  wire        bit_in,     // CMD as sampled at the pad on the rising edge
    input  wire        mute,       // 1: treat the line as idle (card drives it)
    input  wire        flush,      // 1: forget everything received so far
    input  wire        dat_busy,   // 1: DAT is switching, so CMD may be noisy
    input  wire        sending_data, // card is in the Sending-data state
    input  wire        app_cmd,   // CMD55 armed application-specific opcodes
    output reg         valid,      // 1-clock pulse: idx/arg are a CRC-clean frame
    output reg         bad,        // 1-clock pulse: idx/arg are a frame that failed CRC
    output reg  [5:0]  idx,
    output reg  [31:0] arg
);
    function [6:0] crc7_40;
        input [39:0] d;
        integer i;
        reg [6:0] c;
        begin
            c = 7'd0;
            for (i = 39; i >= 0; i = i - 1)
                c = {c[5:0], 1'b0} ^ ((c[6] ^ d[i]) ? 7'h09 : 7'h00);
            crc7_40 = c;
        end
    endfunction

    // win[47] is the oldest sample (start bit), win[0] the newest (end bit).
    reg  [46:0] sr;
    wire        rx       = bit_in | mute;
    wire [47:0] win      = {sr, rx};
    wire [5:0]  cmd      = win[45:40];
    // Noise during a read can match CRC7 by chance. Only commands applicable
    // in the Sending-data state can close the window and flush the other
    // sampler. Keep accepting a real STOP even if it overlaps that noise.
    wire        read_cmd = cmd == 6'd0 || cmd == 6'd7 || cmd == 6'd12 ||
                           ((cmd == 6'd13 || cmd == 6'd15 || cmd == 6'd55) &&
                            win[39:24] == CARD_RCA);
    // A plausible command with a bad CRC is discarded. Only reframe a
    // quiet overlap when the first header could not be one we implement.
    localparam [63:0] KNOWN_CMD = (64'h1 << 0)  | (64'h1 << 2)  | (64'h1 << 3)  |
                                  (64'h1 << 5)  | (64'h1 << 6)  | (64'h1 << 7)  |
                                  (64'h1 << 8)  | (64'h1 << 9)  | (64'h1 << 10) |
                                  (64'h1 << 12) | (64'h1 << 13) | (64'h1 << 15) |
                                  (64'h1 << 16) | (64'h1 << 17) | (64'h1 << 18) |
                                  (64'h1 << 23) | (64'h1 << 24) | (64'h1 << 25) |
                                  (64'h1 << 32) | (64'h1 << 33) | (64'h1 << 38) |
                                  (64'h1 << 55);
    localparam [63:0] APP_ONLY = (64'h1 << 22) | (64'h1 << 41) |
                                  (64'h1 << 42) | (64'h1 << 51);
    wire        known = KNOWN_CMD[cmd] || (app_cmd && APP_ONLY[cmd]);
    reg  [5:0]  bad_tail_left, retry_at;
    wire        start_ok = bad_tail_left == 0 || bad_tail_left == retry_at;
    wire        frame_intact = !win[47] && win[46] && win[0] &&
                               (crc7_40(win[47:8]) == win[7:1]);
    wire        frame_ok = start_ok && (!sending_data || read_cmd) && frame_intact;

    // A frame that starts on a clean line and still fails its CRC is worth
    // reporting (COM_CRC_ERROR, activity log).  Follow the first start bit
    // the classic way for that; frames that overlap DAT activity are not
    // reported because the card cannot tell them from its own crosstalk.
    reg        trk_active;
    reg [5:0]  trk_cnt;
    reg [5:0]  trk_next_start;
    reg        trk_noisy;

    always @(posedge clk or posedge arst) begin
        if (arst) begin
            sr         <= {47{1'b1}};
            valid      <= 1'b0;
            bad        <= 1'b0;
            idx        <= 6'd0;
            arg        <= 32'd0;
            trk_active <= 1'b0;
            trk_cnt    <= 6'd0;
            trk_next_start <= 6'd0;
            trk_noisy  <= 1'b0;
            bad_tail_left <= 6'd0;
            retry_at   <= 6'd0;
        end else begin
            valid <= 1'b0;
            bad   <= 1'b0;
            sr    <= win[46:0];

            // A legal new command needs eight idle clocks. If CMD goes low
            // sooner than that, the tracked start could have been a glitch
            // ahead of a real frame whose samples are still arriving.
            if (bad_tail_left != 0) begin
                if (!rx && bad_tail_left >= 6'd40) bad_tail_left <= 6'd0;
                else bad_tail_left <= bad_tail_left - 1'b1;
            end

            if (flush) begin
                sr         <= {47{1'b1}};
                trk_active <= 1'b0;
                bad_tail_left <= 6'd0;
            end else if (frame_ok) begin
                valid      <= 1'b1;
                idx        <= win[45:40];
                arg        <= win[39:8];
                sr         <= {47{1'b1}};
                trk_active <= 1'b0;
                bad_tail_left <= 6'd0;
            end else if (!trk_active) begin
                if (!rx) begin
                    trk_active <= 1'b1;
                    trk_cnt    <= 6'd1;
                    trk_next_start <= 6'd0;
                    trk_noisy  <= dat_busy;
                end
            end else begin
                trk_noisy <= trk_noisy | dat_busy;
                if (trk_cnt == 6'd1 && !rx) begin
                    // No transmission bit: this 0 is the next start candidate.
                    trk_noisy <= dat_busy;
                end else if (trk_cnt == 6'd47) begin
                    trk_active <= 1'b0;
                    if (!trk_noisy && !dat_busy) begin
                        // Ignored intact frames are silent, but their tails
                        // must not be reinterpreted as new commands either.
                        if (!frame_intact) begin
                            bad <= 1'b1;
                            idx <= win[45:40];
                            arg <= win[39:8];
                        end
                        bad_tail_left <= 6'd47;
                        // If the rejected start was a one-clock glitch,
                        // the first following zero is the real start. Its
                        // frame ends k clocks later, at countdown 48-k.
                        retry_at <= frame_intact || known ? 6'd0 :
                                    trk_next_start != 0 ? 6'd48 - trk_next_start :
                                    !rx ? 6'd1 : 6'd0;
                    end
                end else begin
                    trk_cnt <= trk_cnt + 6'd1;
                    if (!rx && trk_next_start == 0) trk_next_start <= trk_cnt;
                end
            end
        end
    end
endmodule

`default_nettype wire
