// Bridge between NORbert's 64-bit ping-pong SPI / host / program interface
// and Tang Primer 20K's DDR3-800 controller.
//
// - Each 64-bit NORbert read uses a single 15-pclk dual-32b DDR3 command with
//   progressive beat publish via ddr_data_ready_lo (lower 32 bits [bytes 0..3]
//   publish read_beats[1:0]=2'b11 at ~85 ns so 40 MHz 0x03 starts shifting
//   immediately while bytes 4..7 fetch in parallel).
// - Split ACTIVATE / READ_OPEN hides tRCD during SPI address reception.
// - Each 64-bit NORbert write = 1 x 64-bit (4 x 16-bit) BC4 DDR3 write (~100 MB/s).
// - Ported 25K sdram.v SPI arming, stale-in-flight discard, latched pair
//   prefetch with 3-stage sync + TOCTOU redirect settle, and JEDEC 7.8 us
//   refresh scheduler.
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
    output reg  [63:0] ddr_din64    = 64'd0,
    input  wire [63:0] ddr_dout64,
    input  wire        ddr_data_ready_lo,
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
    input  wire [23:0] spi_addr,
    input  wire  [1:0] spi_word,
    input  wire        spi_cmd_post_toggle,
    input  wire        spi_cmd_continuation,
    input  wire        spi_cmd_pair,
    input  wire [23:0] spi_addr2,
    input  wire        spi_redirect_pending,

    // Serial / host / spi_program path control (pclk domain)
    input  wire  [1:0] access_cmd,       // 00=nop, 01=read, 10=write, 11=activate
    input  wire [25:0] access_addr,      // [25:2] = 24-bit 8-byte burst address (128 MiB)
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
    // Keep unused diagnostic / wrap-word ports referenced cleanly for lint
    wire _unused_ok = &{1'b0, spi_activity_toggle, spi_word};

    // -------------------------------------------------------------------------
    // CDC synchronizers for SPI fast-path signals (gated by spi_active)
    // -------------------------------------------------------------------------
    reg [2:0] spi_active_s   = 3'b000;
    reg [1:0] spi_inhibit_s  = 2'b00;
    reg [1:0] spi_act_s      = 2'b00;
    reg [1:0] spi_rd_s       = 2'b00;
    reg [2:0] spi_pair_s     = 3'b000;   // 3-stage to align with TOCTOU log_addr_toggle
    reg [2:0] spi_post_tog_s = 3'b000;

    always @(posedge clk) begin
        if (reset) begin
            spi_active_s   <= 3'b000;
            spi_inhibit_s  <= 2'b00;
            spi_act_s      <= 2'b00;
            spi_rd_s       <= 2'b00;
            spi_pair_s     <= 3'b000;
            spi_post_tog_s <= 3'b000;
        end else begin
            spi_active_s   <= {spi_active_s[1:0],   spi_active};
            spi_inhibit_s  <= {spi_inhibit_s[0],    spi_inhibit_refresh && spi_active};
            spi_act_s      <= {spi_act_s[0],        spi_cmd_activate && spi_active};
            spi_rd_s       <= {spi_rd_s[0],         spi_cmd_read && spi_active};
            spi_pair_s     <= {spi_pair_s[1:0],     spi_cmd_pair && spi_active};
            spi_post_tog_s <= {spi_post_tog_s[1:0], spi_cmd_post_toggle};
        end
    end

    wire spi_act_on    = spi_active_s[1];
    wire spi_inh_on    = spi_inhibit_s[1];
    wire spi_cmd_act   = spi_act_s[1];
    wire spi_cmd_rd    = spi_rd_s[1];
    wire spi_cmd_pr    = spi_pair_s[2];
    wire spi_post_edge = (spi_post_tog_s[2] != spi_post_tog_s[1]);

    // Currently open DDR3 bank+row tag = burst_addr[23:8] (16 bits: 3-bit bank + 13-bit row)
    reg [15:0] open_row_tag      = 16'd0;
    reg        row_opened_by_spi = 1'b0;
    reg  [4:0] host_row_idle_cnt = 5'd0;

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
    reg        rd_in_flight  = 1'b0;   // 1 while waiting for ddr_data_ready
    reg        rd_stale      = 1'b0;   // 1 if CS dropped while SPI read was in flight

    // SPI burst handshake state (with arming + latched pair + TOCTOU settle)
    reg        fill_sel      = 1'b0;
    reg        post_fill_sel = 1'b0;
    reg        spi_act_armed = 1'b0;
    reg        spi_rd_armed  = 1'b0;
    reg        spi_pr_armed  = 1'b0;
    reg        spi_act_done  = 1'b0;
    reg        spi_rd_done   = 1'b0;
    reg        spi_pair_done = 1'b0;
    reg        pair_pending  = 1'b0;
    reg  [1:0] pair_settle   = 2'd0;
    reg        first_rd_seen = 1'b0;
    reg        cmd_issued    = 1'b0;

    wire ddr_ready = ddr_init_done && !ddr_busy && !cmd_issued;
    assign cmd_busy = !ddr_init_done || ddr_busy || cmd_issued ||
                      (rd_owner != RD_NONE) || (access_cmd != 2'b00);

    // Refresh eligibility: urgent refresh waits past first_rd_seen when SPI is active
    wire spi_in_lookahead_gap = spi_act_on && first_rd_seen && spi_rd_done &&
                                (!pair_pending);
    wire ref_urgent  = (ref_debt >= 4'd6) && (!spi_act_on || first_rd_seen);
    wire ref_allowed = (ref_debt != 4'd0) &&
                       (ref_urgent || (!inhibit_refresh && (!spi_inh_on || spi_in_lookahead_gap)));

    // SPI request gating (armed levels only -> immune to stale levels across CS)
    wire spi_cont_ok   = !spi_cmd_continuation || !spi_redirect_pending;
    wire spi_want_rd   = spi_act_on && spi_rd_armed && spi_cmd_rd && !spi_rd_done && spi_cont_ok;
    wire spi_want_pair = spi_act_on && first_rd_seen && pair_pending &&
                         (pair_settle == 2'd0) && !spi_redirect_pending;
    wire spi_want_act  = spi_act_on && spi_act_armed && spi_cmd_act && !spi_act_done &&
                         !spi_want_rd && spi_cont_ok;

    // Fast combinational rd_open dispatch (saves 1 full pclk = 10 ns on 0x03)
    // Always fetch lower 32 bits (col[1:0]=2'b00) first regardless of spi_word.
    wire fast_spi_rd_open = !reset && (rd_owner == RD_NONE) &&
                            spi_want_rd && ddr_ready && ddr_row_open &&
                            (open_row_tag == spi_addr[23:8]);

    reg        ddr_rd_open_r  = 1'b0;
    reg        ddr_auto_pre_r = 1'b0;
    reg [25:0] ddr_addr_r     = 26'd0;

    assign ddr_rd_open  = fast_spi_rd_open || ddr_rd_open_r;
    assign ddr_auto_pre = fast_spi_rd_open ? 1'b0 : ddr_auto_pre_r;
    assign ddr_addr     = fast_spi_rd_open ? {spi_addr, 2'b00} : ddr_addr_r;

    // Combinational refresh-issued flag for exact debt accounting
    wire will_issue_refresh = (rd_owner == RD_NONE) &&
                              !spi_want_rd && !spi_want_pair && !spi_want_act &&
                              ref_allowed && ddr_ready && !ddr_row_open;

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
            ddr_din64      <= 64'd0;
            access_accept  <= 1'b0;
            read_buffer    <= 64'd0;
            read_buffer_b  <= 64'd0;
            read_valid_a   <= 1'b0;
            read_valid_b   <= 1'b0;
            read_beats_a   <= 4'd0;
            read_beats_b   <= 4'd0;
            read_busy      <= 1'b0;
            open_row_tag      <= 16'd0;
            row_opened_by_spi <= 1'b0;
            host_row_idle_cnt <= 5'd0;
            ref_cnt        <= 11'd0;
            ref_debt       <= 4'd0;
            rd_owner       <= RD_NONE;
            rd_target_sel  <= 1'b0;
            rd_in_flight   <= 1'b0;
            rd_stale       <= 1'b0;
            fill_sel       <= 1'b0;
            post_fill_sel  <= 1'b0;
            spi_act_armed  <= 1'b0;
            spi_rd_armed   <= 1'b0;
            spi_pr_armed   <= 1'b0;
            spi_act_done   <= 1'b0;
            spi_rd_done    <= 1'b0;
            spi_pair_done  <= 1'b0;
            pair_pending   <= 1'b0;
            pair_settle    <= 2'd0;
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

            // Refresh interval timer & exact debt accounting
            if (ddr_init_done) begin
                if (ref_tick)
                    ref_cnt <= 11'd0;
                else
                    ref_cnt <= ref_cnt + 11'd1;

                case ({ref_tick, will_issue_refresh})
                    2'b10: if (ref_debt != 4'd8) ref_debt <= ref_debt + 4'd1;
                    2'b01: if (ref_debt != 4'd0) ref_debt <= ref_debt - 4'd1;
                    default: ; // 2'b00 or 2'b11 -> net 0 change
                endcase
            end

            // Arm SPI request levels only after seeing them LOW while selected.
            // A transaction can end with a level still high. It is gated with
            // CS but synchronized on its own, so at the next select it may
            // arrive a clock after spi_act_on: the first clock proves nothing.
            if (spi_act_on && spi_active_s[2]) begin
                if (!spi_cmd_act) begin
                    spi_act_armed <= 1'b1;
                    spi_act_done  <= 1'b0;
                end
                if (!spi_cmd_rd) begin
                    spi_rd_armed <= 1'b1;
                    spi_rd_done  <= 1'b0;
                end
                if (spi_pair_s[2:1] == 2'b00) begin
                    spi_pr_armed <= 1'b1;
                end else if (spi_cmd_pr && spi_pr_armed && !spi_pair_done) begin
                    pair_pending  <= 1'b1;
                    spi_pair_done <= 1'b1;
                    pair_settle   <= 2'd2;
                end
                if (pair_pending && pair_settle != 2'd0 && !spi_redirect_pending)
                    pair_settle <= pair_settle - 2'd1;
            end

            // Invalidate upcoming fill target on lookahead post toggle. An
            // edge on the first selected clock is a late one of the previous
            // transaction.
            if (spi_act_on && spi_active_s[2] && spi_post_edge) begin
                if (post_fill_sel == 1'b0) begin
                    read_valid_a <= 1'b0;
                    read_beats_a <= 4'd0;
                end else begin
                    read_valid_b <= 1'b0;
                    read_beats_b <= 4'd0;
                end
                post_fill_sel <= ~post_fill_sel;
            end

            // Reset SPI ping-pong state when deselected; mark any in-flight SPI read stale
            if (!spi_act_on) begin
                fill_sel      <= 1'b0;
                post_fill_sel <= 1'b0;
                spi_act_armed <= 1'b0;
                spi_rd_armed  <= 1'b0;
                spi_pr_armed  <= 1'b0;
                spi_act_done  <= 1'b0;
                spi_rd_done   <= 1'b0;
                spi_pair_done <= 1'b0;
                pair_pending  <= 1'b0;
                pair_settle   <= 2'd0;
                first_rd_seen <= 1'b0;
                read_valid_a  <= 1'b0;
                read_valid_b  <= 1'b0;
                read_beats_a  <= 4'd0;
                read_beats_b  <= 4'd0;
                if (rd_owner == RD_SPI) begin
                    rd_stale <= 1'b1;
                    if (!rd_in_flight)
                        rd_owner <= RD_NONE;
                end
            end

            // Track idle cycles while a host-opened row stays open so it closes
            // promptly after a sequential burst finishes (keeping SPI path clear).
            if (ddr_row_open && !row_opened_by_spi && !spi_act_on && (access_cmd == 2'b00) && (rd_owner == RD_NONE)) begin
                if (host_row_idle_cnt != 5'd31)
                    host_row_idle_cnt <= host_row_idle_cnt + 5'd1;
            end else begin
                host_row_idle_cnt <= 5'd0;
            end

            // Early progressive SPI publish for lower 32 bits (bytes 0..3) at ~85 ns
            if (ddr_data_ready_lo && rd_in_flight && (rd_owner == RD_SPI) && spi_act_on && !rd_stale) begin
                if (rd_target_sel == 1'b0) begin
                    read_buffer[31:0] <= ddr_dout64[31:0];
                    read_beats_a[1:0] <= 2'b11;
                end else begin
                    read_buffer_b[31:0] <= ddr_dout64[31:0];
                    read_beats_b[1:0]   <= 2'b11;
                end
            end

            // Capture returning 64-bit DDR3 BL8 read data (4 x 16-bit words in one burst)
            if (ddr_data_ready && rd_in_flight) begin
                rd_in_flight <= 1'b0;
                rd_owner     <= RD_NONE;
                rd_stale     <= 1'b0;
                if (rd_owner == RD_HOST) begin
                    read_buffer <= ddr_dout64;
                    read_busy   <= 1'b0;
                end else if (rd_owner == RD_SPI) begin
                    if (spi_act_on && !rd_stale) begin
                        if (rd_target_sel == 1'b0) begin
                            read_buffer  <= ddr_dout64;
                            read_beats_a <= 4'b1111;
                            read_valid_a <= 1'b1;
                        end else begin
                            read_buffer_b <= ddr_dout64;
                            read_beats_b  <= 4'b1111;
                            read_valid_b  <= 1'b1;
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // Priority Arbiter
            //   1. SPI READ (fast combinational rd_open or full rd)
            //   2. SPI latched PAIR fetch
            //   3. SPI early ACTIVATE
            //   4. Refresh
            //   5. Host / spi_program serial-path commands (open-row 64b read, 1-shot 64b write)
            // -----------------------------------------------------------------
            if (rd_owner == RD_NONE && spi_want_rd && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr[23:8]) begin
                        // Dispatched combinationally on this clock via fast_spi_rd_open
                        cmd_issued     <= 1'b1;
                        rd_owner       <= RD_SPI;
                        rd_target_sel  <= fill_sel;
                        rd_in_flight   <= 1'b1;
                        rd_stale       <= 1'b0;
                        if (fill_sel == 1'b0) begin
                            read_valid_a <= 1'b0;
                            read_beats_a <= 4'd0;
                        end else begin
                            read_valid_b <= 1'b0;
                            read_beats_b <= 4'd0;
                        end
                        fill_sel       <= ~fill_sel;
                        spi_rd_done    <= 1'b1;
                        first_rd_seen  <= 1'b1;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_rd         <= 1'b1;
                    ddr_addr_r     <= {spi_addr, 2'b00};
                    cmd_issued     <= 1'b1;
                    rd_owner       <= RD_SPI;
                    rd_target_sel  <= fill_sel;
                    rd_in_flight   <= 1'b1;
                    rd_stale       <= 1'b0;
                    if (fill_sel == 1'b0) begin
                        read_valid_a <= 1'b0;
                        read_beats_a <= 4'd0;
                    end else begin
                        read_valid_b <= 1'b0;
                        read_beats_b <= 4'd0;
                    end
                    fill_sel       <= ~fill_sel;
                    spi_rd_done    <= 1'b1;
                    first_rd_seen  <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && spi_want_pair && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr2[23:8]) begin
                        ddr_rd_open_r  <= 1'b1;
                        ddr_auto_pre_r <= 1'b0;
                        ddr_addr_r     <= {spi_addr2, 2'b00};
                        cmd_issued     <= 1'b1;
                        rd_owner       <= RD_SPI;
                        rd_target_sel  <= fill_sel;
                        rd_in_flight   <= 1'b1;
                        rd_stale       <= 1'b0;
                        if (fill_sel == 1'b0) begin
                            read_valid_a <= 1'b0;
                            read_beats_a <= 4'd0;
                        end else begin
                            read_valid_b <= 1'b0;
                            read_beats_b <= 4'd0;
                        end
                        fill_sel       <= ~fill_sel;
                        pair_pending   <= 1'b0;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_rd         <= 1'b1;
                    ddr_addr_r     <= {spi_addr2, 2'b00};
                    cmd_issued     <= 1'b1;
                    rd_owner       <= RD_SPI;
                    rd_target_sel  <= fill_sel;
                    rd_in_flight   <= 1'b1;
                    rd_stale       <= 1'b0;
                    if (fill_sel == 1'b0) begin
                        read_valid_a <= 1'b0;
                        read_beats_a <= 4'd0;
                    end else begin
                        read_valid_b <= 1'b0;
                        read_beats_b <= 4'd0;
                    end
                    fill_sel       <= ~fill_sel;
                    pair_pending   <= 1'b0;
                end
            end else if (rd_owner == RD_NONE && spi_want_act && ddr_ready) begin
                if (ddr_row_open) begin
                    if (open_row_tag == spi_addr[23:8]) begin
                        spi_act_done <= 1'b1;
                    end else begin
                        ddr_pre    <= 1'b1;
                        cmd_issued <= 1'b1;
                    end
                end else begin
                    ddr_act           <= 1'b1;
                    ddr_addr_r        <= {spi_addr, 2'b00};
                    open_row_tag      <= spi_addr[23:8];
                    row_opened_by_spi <= 1'b1;
                    cmd_issued        <= 1'b1;
                    spi_act_done      <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && ref_allowed && ddr_ready) begin
                if (ddr_row_open) begin
                    ddr_pre    <= 1'b1;
                    cmd_issued <= 1'b1;
                end else begin
                    ddr_refresh <= 1'b1;
                    cmd_issued  <= 1'b1;
                end
            end else if (rd_owner == RD_NONE && !spi_act_on && ddr_row_open && ddr_ready &&
                         (row_opened_by_spi || (host_row_idle_cnt == 5'd31))) begin
                ddr_pre    <= 1'b1;
                cmd_issued <= 1'b1;
            end else if (rd_owner == RD_NONE && !spi_act_on && access_cmd != 2'b00 && ddr_ready) begin
                case (access_cmd)
                    2'b11: begin
                        cmd_issued    <= 1'b1;
                        access_accept <= 1'b1;
                    end
                    2'b01: begin
                        if (!ddr_row_open) begin
                            ddr_act           <= 1'b1;
                            ddr_addr_r        <= {access_addr[25:2], 2'b00};
                            open_row_tag      <= access_addr[25:10];
                            row_opened_by_spi <= 1'b0;
                            cmd_issued        <= 1'b1;
                        end else if (open_row_tag != access_addr[25:10]) begin
                            ddr_pre    <= 1'b1;
                            cmd_issued <= 1'b1;
                        end else begin
                            ddr_rd_open_r  <= 1'b1;
                            ddr_auto_pre_r <= 1'b0;
                            ddr_addr_r     <= {access_addr[25:2], 2'b00};
                            cmd_issued     <= 1'b1;
                            rd_owner       <= RD_HOST;
                            rd_in_flight   <= 1'b1;
                            read_busy      <= 1'b1;
                            access_accept  <= 1'b1;
                        end
                    end
                    2'b10: begin
                        if (ddr_row_open) begin
                            ddr_pre    <= 1'b1;
                            cmd_issued <= 1'b1;
                        end else begin
                            ddr_wr        <= 1'b1;
                            ddr_addr_r    <= {access_addr[25:2], 2'b00};
                            ddr_din64     <= write_buffer;
                            cmd_issued    <= 1'b1;
                            access_accept <= 1'b1;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
