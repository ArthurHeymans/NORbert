// Bridge between NORbert's 64-bit ping-pong SPI / host / program interface
// and Tang Primer 20K's silicon-proven DDR3-800 controller.
//
// - Each 64-bit NORbert burst = 2 x 32-bit DDR3 reads (progressive beat publish:
//   first 4 bytes publish immediately with read_beats[1:0]=2'b11 so 40 MHz 0x03
//   starts shifting while bytes 4..7 fetch in parallel!).
// - Split ACTIVATE / READ_OPEN hides tRCD during SPI address reception.
// - Each 64-bit NORbert write = 4 x 16-bit BC4 DDR3 writes (~33 MB/s, faster
//   than USB 2.0 HS).
// - JEDEC 7.8 us refresh scheduler with postponed-refresh debt counter.
`default_nettype none

module ddr3_norbert_bridge #(
    parameter integer REFI_CYCLES = 776  // 7.8 us @ 99.56 MHz
) (
    input  wire        clk,              // pclk (~100 MHz)
    input  wire        reset,            // active-high system reset

    // DDR3 controller interface (pclk domain)
    output reg         ddr_rd       = 1'b0,
    output reg         ddr_wr       = 1'b0,
    output reg         ddr_refresh  = 1'b0,
    output reg         ddr_act      = 1'b0,
    output wire        ddr_rd_open,
    output wire        ddr_auto_pre,
    output reg         ddr_pre      = 1'b0,
    output wire [25:0] ddr_addr,
    output reg  [15:0] ddr_din16    = 16'd0,
    input  wire [31:0] ddr_dout32,
    input  wire        ddr_data_ready,
    input  wire        ddr_busy,
    input  wire        ddr_row_open,
    input  wire        ddr_init_done,

    // SPI fast-path control (directly from spi_clk domain)
    input  wire        spi_active,
    input  wire        spi_activity_toggle,
    input  wire        spi_inhibit_refresh,
    input  wire        spi_cmd_activate,
    input  wire        spi_cmd_read,
    input  wire [22:0] spi_addr,
    input  wire  [1:0] spi_word,
    input  wire        spi_cmd_post_toggle,
    input  wire        spi_cmd_continuation,
    input  wire        spi_cmd_pair,
    input  wire [22:0] spi_addr2,
    input  wire        spi_redirect_pending,

    // Serial / host / spi_program path control (pclk domain)
    input  wire  [1:0] access_cmd,       // 00=nop, 01=read, 10=write, 11=activate
    input  wire [24:0] access_addr,      // [24:2] = 23-bit 8-byte burst address
    input  wire        inhibit_refresh,
    output wire        cmd_busy,
    output reg         access_accept = 1'b0,

    // Ping-pong 64-bit read buffers
    output reg  [63:0] read_buffer   = 64'd0,
    output reg  [63:0] read_buffer_b = 64'd0,
    output reg         read_valid_a  = 1'b0,
    output reg         read_valid_b  = 1'b0,
    output reg   [3:0] read_beats_a  = 4'd0,
    output reg   [3:0] read_beats_b  = 4'd0,
    output reg         read_busy     = 1'b0,

    input  wire [63:0] write_buffer
);
    // -------------------------------------------------------------------------
    // 2-FF CDC synchronizers for SPI fast-path signals
    // -------------------------------------------------------------------------
    reg [1:0] spi_active_s   = 2'b00;
    reg [1:0] spi_inhibit_s  = 2'b00;
    reg [1:0] spi_act_s      = 2'b00;
    reg [1:0] spi_rd_s       = 2'b00;
    reg [1:0] spi_pair_s     = 2'b00;
    reg [2:0] spi_post_tog_s = 3'b000;

    always @(posedge clk) begin
        if (reset) begin
            spi_active_s   <= 2'b00;
            spi_inhibit_s  <= 2'b00;
            spi_act_s      <= 2'b00;
            spi_rd_s       <= 2'b00;
            spi_pair_s     <= 2'b00;
            spi_post_tog_s <= 3'b000;
        end else begin
            spi_active_s   <= {spi_active_s[0],     spi_active};
            spi_inhibit_s  <= {spi_inhibit_s[0],    spi_inhibit_refresh};
            spi_act_s      <= {spi_act_s[0],        spi_cmd_activate};
            spi_rd_s       <= {spi_rd_s[0],         spi_cmd_read};
            spi_pair_s     <= {spi_pair_s[0],       spi_cmd_pair};
            spi_post_tog_s <= {spi_post_tog_s[1:0], spi_cmd_post_toggle};
        end
    end

    wire spi_act_on    = spi_active_s[1];
    wire spi_inh_on    = spi_inhibit_s[1];
    wire spi_cmd_act   = spi_act_s[1];
    wire spi_cmd_rd    = spi_rd_s[1];
    wire spi_cmd_pr    = spi_pair_s[1];
    wire spi_post_edge = (spi_post_tog_s[2] != spi_post_tog_s[1]);

    // Currently open DDR3 bank+row tag = burst_addr[22:8] (15 bits)
    // ddr_addr = {1'b0, burst_addr[22:0], sub_word[1:0]} -> bank[25:23]={1'b0,burst[22:21]},
    // row[22:10]=burst[20:8], col[9:0]={burst[7:0], sub_word[1:0]}
    reg [14:0] open_row_tag = 15'd0;

    // -------------------------------------------------------------------------
    // Refresh timer & debt counter (tREFI = 7.8 us)
    // -------------------------------------------------------------------------
    reg [10:0] ref_cnt  = 11'd0;
    reg  [3:0] ref_debt = 4'd0;
    wire       ref_tick = (ref_cnt == REFI_CYCLES[10:0] - 11'd1);

    // -------------------------------------------------------------------------
    // Multi-word read / write sequencer state
    // -------------------------------------------------------------------------
    localparam [1:0]
        RD_NONE = 2'd0,
        RD_SPI  = 2'd1,
        RD_HOST = 2'd2;

    reg  [1:0] rd_owner      = RD_NONE;
    reg        rd_target_sel = 1'b0;   // 0=Buffer A, 1=Buffer B
    reg [22:0] rd_burst_addr = 23'd0;
    reg        rd_half       = 1'b0;   // 0=lower 32b (words 0..1), 1=upper 32b (words 2..3)
    reg        rd_need_second= 1'b0;   // 1 when second 32-bit half still needs issuing
    reg        rd_in_flight  = 1'b0;   // 1 while waiting for ddr_data_ready

    // 4-word BC4 write sequencer
    reg        wr_active     = 1'b0;
    reg  [1:0] wr_step       = 2'd0;
    reg [22:0] wr_burst_addr = 23'd0;
    reg [63:0] wr_data       = 64'd0;

    // SPI burst handshake state
    reg        fill_sel      = 1'b0;
    reg        post_fill_sel = 1'b0;
    reg        spi_act_done  = 1'b0;
    reg        spi_rd_done   = 1'b0;
    reg        spi_pair_done = 1'b0;
    reg        first_rd_seen = 1'b0;
    reg        cmd_issued    = 1'b0;

    wire ddr_ready = ddr_init_done && !ddr_busy && !cmd_issued;
    assign cmd_busy = !ddr_init_done || ddr_busy || cmd_issued || wr_active ||
                      (rd_owner != RD_NONE) || (access_cmd != 2'b00);

    // Refresh eligibility
    wire spi_in_lookahead_gap = spi_act_on && first_rd_seen && spi_rd_done &&
                                (!spi_cmd_pr || spi_pair_done);
    wire ref_urgent  = (ref_debt >= 4'd6);
    wire ref_allowed = (ref_debt != 4'd0) &&
                       (ref_urgent || (!inhibit_refresh && (!spi_inh_on || spi_in_lookahead_gap)));

    // SPI request gating
    // Note: spi_prefetch drops ram_read at addr_end (the same clock it raises
    // ram_pair), so spi_want_pair must NOT require spi_rd_done.
    wire spi_cont_ok   = !spi_cmd_continuation || !spi_redirect_pending;
    wire spi_want_rd   = spi_act_on && spi_cmd_rd && !spi_rd_done && spi_cont_ok;
    wire spi_want_pair = spi_act_on && first_rd_seen &&
                         spi_cmd_pr && !spi_pair_done && !spi_redirect_pending;
    wire spi_want_act  = spi_act_on && spi_cmd_act && !spi_act_done && !spi_want_rd && spi_cont_ok;

    // Fast combinational rd_open dispatch (saves 1 full pclk = 10 ns on 0x03)
    wire spi_first_half   = spi_word[1];
    wire fast_spi_rd_open = !reset && !wr_active && (rd_owner == RD_NONE) &&
                            spi_want_rd && ddr_ready && ddr_row_open &&
                            (open_row_tag == spi_addr[22:8]);

    reg        ddr_rd_open_r  = 1'b0;
    reg        ddr_auto_pre_r = 1'b0;
    reg [25:0] ddr_addr_r     = 26'd0;

    assign ddr_rd_open  = fast_spi_rd_open || ddr_rd_open_r;
    assign ddr_auto_pre = fast_spi_rd_open ? 1'b0 : ddr_auto_pre_r;
    assign ddr_addr     = fast_spi_rd_open ? {1'b0, spi_addr, spi_first_half, 1'b0} : ddr_addr_r;

    // -------------------------------------------------------------------------
    // Main controller & arbiter (pclk domain)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (reset) begin
            ddr_rd         <= 1'b0;
            ddr_wr         <= 1'b0;
            ddr_refresh    <= 1'b0;
            ddr_act        <= 1'b0;
            ddr_rd_open_r  <= 1'b0;
            ddr_auto_pre_r <= 1'b0;
            ddr_pre        <= 1'b0;
            ddr_addr_r     <= 26'd0;
            ddr_din16      <= 16'd0;
            access_accept  <= 1'b0;
            read_buffer    <= 64'd0;
            read_buffer_b  <= 64'd0;
            read_valid_a   <= 1'b0;
            read_valid_b   <= 1'b0;
            read_beats_a   <= 4'd0;
            read_beats_b   <= 4'd0;
            read_busy      <= 1'b0;
            open_row_tag   <= 15'd0;
            ref_cnt        <= 11'd0;
            ref_debt       <= 4'd0;
            rd_owner       <= RD_NONE;
            rd_target_sel  <= 1'b0;
            rd_burst_addr  <= 23'd0;
            rd_half        <= 1'b0;
            rd_need_second <= 1'b0;
            rd_in_flight   <= 1'b0;
            wr_active      <= 1'b0;
            wr_step        <= 2'd0;
            wr_burst_addr  <= 23'd0;
            wr_data        <= 64'd0;
            fill_sel       <= 1'b0;
            post_fill_sel  <= 1'b0;
            spi_act_done   <= 1'b0;
            spi_rd_done    <= 1'b0;
            spi_pair_done  <= 1'b0;
            first_rd_seen  <= 1'b0;
            cmd_issued     <= 1'b0;
        end else begin
            // Default single-cycle pulses
            ddr_rd         <= 1'b0;
            ddr_wr         <= 1'b0;
            ddr_refresh    <= 1'b0;
            ddr_act        <= 1'b0;
            ddr_rd_open_r  <= 1'b0;
            ddr_auto_pre_r <= 1'b0;
            ddr_pre        <= 1'b0;
            access_accept  <= 1'b0;
            cmd_issued     <= 1'b0;

            // Refresh interval timer
            if (ddr_init_done) begin
                if (ref_tick) begin
                    ref_cnt <= 11'd0;
                    if (ref_debt != 4'd8)
                        ref_debt <= ref_debt + 4'd1;
                end else begin
                    ref_cnt <= ref_cnt + 11'd1;
                end
            end

            // Re-arm SPI request flags when SPI drops its levels
            if (!spi_cmd_act)
                spi_act_done <= 1'b0;
            if (!spi_cmd_rd)
                spi_rd_done <= 1'b0;

            // Invalidate upcoming fill target on lookahead post toggle
            // (first post targets Buffer A since Buffer B goes to the pair fetch)
            if (spi_act_on && spi_post_edge) begin
                if (post_fill_sel == 1'b0) begin
                    read_valid_a <= 1'b0;
                    read_beats_a <= 4'd0;
                end else begin
                    read_valid_b <= 1'b0;
                    read_beats_b <= 4'd0;
                end
                post_fill_sel <= ~post_fill_sel;
            end

            // Reset SPI ping-pong state when deselected
            if (!spi_act_on) begin
                fill_sel      <= 1'b0;
                post_fill_sel <= 1'b0;
                spi_act_done  <= 1'b0;
                spi_rd_done   <= 1'b0;
                spi_pair_done <= 1'b0;
                first_rd_seen <= 1'b0;
                read_valid_a  <= 1'b0;
                read_valid_b  <= 1'b0;
                read_beats_a  <= 4'd0;
                read_beats_b  <= 4'd0;
                if (rd_owner == RD_SPI && !rd_in_flight) begin
                    rd_owner       <= RD_NONE;
                    rd_need_second <= 1'b0;
                end
            end

            // Capture returning 32-bit DDR3 read data (2 words = 4 bytes)
            if (ddr_data_ready && rd_in_flight) begin
                rd_in_flight <= 1'b0;
                if (rd_owner == RD_HOST) begin
                    if (rd_half == 1'b0)
                        read_buffer[31:0]  <= ddr_dout32;
                    else
                        read_buffer[63:32] <= ddr_dout32;
                    if (!rd_need_second) begin
                        rd_owner  <= RD_NONE;
                        read_busy <= 1'b0;
                    end
                end else if (rd_owner == RD_SPI) begin
                    if (spi_act_on) begin
                        if (rd_target_sel == 1'b0) begin
                            if (rd_half == 1'b0) begin
                                read_buffer[31:0]  <= ddr_dout32;
                                read_beats_a[1:0]  <= 2'b11;
                            end else begin
                                read_buffer[63:32] <= ddr_dout32;
                                read_beats_a[3:2]  <= 2'b11;
                            end
                            if (!rd_need_second)
                                read_valid_a <= 1'b1;
                        end else begin
                            if (rd_half == 1'b0) begin
                                read_buffer_b[31:0]  <= ddr_dout32;
                                read_beats_b[1:0]    <= 2'b11;
                            end else begin
                                read_buffer_b[63:32] <= ddr_dout32;
                                read_beats_b[3:2]    <= 2'b11;
                            end
                            if (!rd_need_second)
                                read_valid_b <= 1'b1;
                        end
                    end
                    if (!rd_need_second || !spi_act_on) begin
                        rd_owner       <= RD_NONE;
                        rd_need_second <= 1'b0;
                    end
                end
            end

            // -----------------------------------------------------------------
            // Priority Arbiter
            //   1. Second 32-bit half of an in-progress 64-bit read
            //   2. 4-word BC4 write sequencer
            //   3. SPI READ (fast combinational rd_open or full rd)
            //   4. SPI PAIR fetch
            //   5. SPI early ACTIVATE
            //   6. Refresh
            //   7. Close open row when SPI deselected
            //   8. Host / spi_program serial-path commands
            // -----------------------------------------------------------------
            if (rd_owner != RD_NONE && rd_need_second && !rd_in_flight && ddr_ready) begin
                rd_half        <= ~rd_half;
                rd_need_second <= 1'b0;
                rd_in_flight   <= 1'b1;
                cmd_issued     <= 1'b1;
                if (ddr_row_open && open_row_tag == rd_burst_addr[22:8]) begin
                    ddr_rd_open_r  <= 1'b1;
                    ddr_auto_pre_r <= (rd_owner == RD_HOST);
                    ddr_addr_r     <= {1'b0, rd_burst_addr, ~rd_half, 1'b0};
                end else if (ddr_row_open) begin
                    ddr_pre        <= 1'b1;
                    // undo so we retry after precharge
                    rd_half        <= rd_half;
                    rd_need_second <= 1'b1;
                    rd_in_flight   <= 1'b0;
                end else begin
                    ddr_rd     <= 1'b1;
                    ddr_addr_r <= {1'b0, rd_burst_addr, ~rd_half, 1'b0};
                end
            end else if (wr_active && ddr_ready) begin
                if (ddr_row_open) begin
                    ddr_pre    <= 1'b1;
                    cmd_issued <= 1'b1;
                end else begin
                    ddr_wr     <= 1'b1;
                    ddr_addr_r <= {1'b0, wr_burst_addr, wr_step};
                    ddr_din16  <= wr_data[wr_step * 16 +: 16];
                    cmd_issued <= 1'b1;
                    if (wr_step == 2'd3) begin
                        wr_active <= 1'b0;
                        wr_step   <= 2'd0;
                    end else begin
                        wr_step <= wr_step + 2'd1;
                    end
                end
            end else if (rd_owner == RD_NONE && !wr_active && spi_want_rd && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr[22:8]) begin
                        // Dispatched combinationally on this clock via fast_spi_rd_open
                        cmd_issued     <= 1'b1;
                        rd_owner       <= RD_SPI;
                        rd_target_sel  <= fill_sel;
                        rd_burst_addr  <= spi_addr;
                        rd_half        <= spi_first_half;
                        rd_need_second <= 1'b1;
                        rd_in_flight   <= 1'b1;
                        fill_sel       <= ~fill_sel;
                        spi_rd_done    <= 1'b1;
                        first_rd_seen  <= 1'b1;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_rd         <= 1'b1;
                    ddr_addr_r     <= {1'b0, spi_addr, spi_first_half, 1'b0};
                    cmd_issued     <= 1'b1;
                    rd_owner       <= RD_SPI;
                    rd_target_sel  <= fill_sel;
                    rd_burst_addr  <= spi_addr;
                    rd_half        <= spi_first_half;
                    rd_need_second <= 1'b1;
                    rd_in_flight   <= 1'b1;
                    fill_sel       <= ~fill_sel;
                    spi_rd_done    <= 1'b1;
                    first_rd_seen  <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && !wr_active && spi_want_pair && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr2[22:8]) begin
                        ddr_rd_open_r  <= 1'b1;
                        ddr_auto_pre_r <= 1'b0;
                        ddr_addr_r     <= {1'b0, spi_addr2, 2'b00};
                        cmd_issued     <= 1'b1;
                        rd_owner       <= RD_SPI;
                        rd_target_sel  <= fill_sel;
                        rd_burst_addr  <= spi_addr2;
                        rd_half        <= 1'b0;
                        rd_need_second <= 1'b1;
                        rd_in_flight   <= 1'b1;
                        fill_sel       <= ~fill_sel;
                        spi_pair_done  <= 1'b1;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_rd         <= 1'b1;
                    ddr_addr_r     <= {1'b0, spi_addr2, 2'b00};
                    cmd_issued     <= 1'b1;
                    rd_owner       <= RD_SPI;
                    rd_target_sel  <= fill_sel;
                    rd_burst_addr  <= spi_addr2;
                    rd_half        <= 1'b0;
                    rd_need_second <= 1'b1;
                    rd_in_flight   <= 1'b1;
                    fill_sel       <= ~fill_sel;
                    spi_pair_done  <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && !wr_active && spi_want_act && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr[22:8]) begin
                        spi_act_done <= 1'b1;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_act      <= 1'b1;
                    ddr_addr_r   <= {1'b0, spi_addr, 2'b00};
                    open_row_tag <= spi_addr[22:8];
                    cmd_issued   <= 1'b1;
                    spi_act_done <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && !wr_active && ref_allowed && ddr_ready) begin
                if (ddr_row_open) begin
                    ddr_pre    <= 1'b1;
                    cmd_issued <= 1'b1;
                end else begin
                    ddr_refresh <= 1'b1;
                    cmd_issued  <= 1'b1;
                    if (!ref_tick)
                        ref_debt <= ref_debt - 4'd1;
                end
            end else if (rd_owner == RD_NONE && !wr_active && !spi_act_on && ddr_row_open && ddr_ready) begin
                ddr_pre    <= 1'b1;
                cmd_issued <= 1'b1;
            end else if (rd_owner == RD_NONE && !wr_active && !spi_act_on && access_cmd != 2'b00 && ddr_ready && !ddr_row_open) begin
                case (access_cmd)
                    2'b11: begin
                        cmd_issued    <= 1'b1;
                        access_accept <= 1'b1;
                    end
                    2'b01: begin
                        ddr_rd         <= 1'b1;
                        ddr_addr_r     <= {1'b0, access_addr[24:2], 2'b00};
                        cmd_issued     <= 1'b1;
                        rd_owner       <= RD_HOST;
                        rd_burst_addr  <= access_addr[24:2];
                        rd_half        <= 1'b0;
                        rd_need_second <= 1'b1;
                        rd_in_flight   <= 1'b1;
                        read_busy      <= 1'b1;
                        access_accept  <= 1'b1;
                    end
                    2'b10: begin
                        wr_active     <= 1'b1;
                        wr_step       <= 2'd0;
                        wr_burst_addr <= access_addr[24:2];
                        wr_data       <= write_buffer;
                        cmd_issued    <= 1'b1;
                        access_accept <= 1'b1;
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
