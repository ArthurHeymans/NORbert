`default_nettype none
module ddr3_stale_read(input wire clk);
    reg reset = 1;
    always @(posedge clk) reset <= 0;

    (* anyseq *) reg spi_active, spi_activate, spi_read, spi_pair, spi_post;
    (* anyseq *) reg inhibit, continuation, redirect_pending;
    (* anyseq *) reg [23:0] spi_addr, spi_addr2;
    (* anyseq *) reg busy, early, complete;
    (* anyseq *) reg [63:0] data;
    wire rd, rd_open, act, pre, auto_pre;
    wire valid_a, valid_b;
    wire [3:0] beats_a, beats_b;
    wire [63:0] buffer_a, buffer_b;
    reg row_open = 0;

    ddr3_norbert_bridge dut (
        .clk(clk), .reset(reset),
        .ddr_rd(rd), .ddr_rd_open(rd_open), .ddr_act(act), .ddr_pre(pre),
        .ddr_auto_pre(auto_pre), .ddr_wr(), .ddr_refresh(), .ddr_addr(), .ddr_din64(),
        .ddr_busy(busy), .ddr_row_open(row_open && !busy), .ddr_init_done(1'b1),
        .ddr_data_ready_lo(early), .ddr_data_ready(complete), .ddr_dout64(data),
        .spi_active(spi_active), .spi_activity_toggle(1'b0), .spi_word(2'b00),
        .spi_inhibit_refresh(inhibit), .spi_cmd_activate(spi_activate),
        .spi_cmd_read(spi_read), .spi_addr(spi_addr), .spi_cmd_pair(spi_pair),
        .spi_addr2(spi_addr2), .spi_cmd_post_toggle(spi_post),
        .spi_cmd_continuation(continuation), .spi_redirect_pending(redirect_pending),
        .access_cmd(2'b00), .access_addr(26'b0), .inhibit_refresh(1'b0),
        .cmd_busy(), .access_accept(), .read_busy(), .write_buffer(64'b0),
        .read_buffer(buffer_a), .read_buffer_b(buffer_b),
        .read_valid_a(valid_a), .read_valid_b(valid_b),
        .read_beats_a(beats_a), .read_beats_b(beats_b)
    );

    // Observe CS on the same sampling boundary as the bridge, but track
    // transaction lifetime from DDR commands, not the DUT's rd_stale bit.
    reg [1:0] spi_sample = 0;
    wire selected = spi_sample[1];
    reg pending = 0, saw_early = 0, cancelled = 0;
    wire issue = !busy && (row_open ? rd_open : rd);
    wire stale_response = pending && (cancelled || !selected) && (early || complete);
    reg stale_early_after_reselect = 0, stale_complete_after_reselect = 0;
    reg fresh_read_after_stale = 0;
    reg fresh_early = 0;
    reg [31:0] fresh_low_data;

    always @(posedge clk) begin
        if (reset) begin
            assume(!early && !complete);
        end else begin
            spi_sample <= {spi_sample[0], spi_active};

            // Operational controller contract: accept a read in IDLE or
            // ROW_OPEN, pulse lower then final data once, remain busy until
            // the final response. The proof does not need exact PHY latency.
            assume(!early || (pending && !saw_early && !complete));
            assume(!complete || (pending && saw_early && !busy));
            assume(!pending || complete || busy);
            if (!busy) begin
                if (act) row_open <= 1;
                if (pre || (rd_open && auto_pre)) row_open <= 0;
            end
            if (issue) begin
                assert(!pending);
                pending <= 1;
                saw_early <= 0;
                cancelled <= !selected;
                fresh_read_after_stale <= stale_complete_after_reselect && selected;
                stale_early_after_reselect <= 0;
                fresh_early <= 0;
            end
            if (pending && !selected) cancelled <= 1;
            if (early) begin
                saw_early <= 1;
                if (selected && cancelled) stale_early_after_reselect <= 1;
                if (selected && !cancelled && fresh_read_after_stale)
                    fresh_low_data <= data[31:0];
            end
            if ($past(!reset && early && selected && !cancelled && fresh_read_after_stale))
                fresh_early <= (beats_a[1:0] == 2'b11 && buffer_a[31:0] == fresh_low_data) ||
                               (beats_b[1:0] == 2'b11 && buffer_b[31:0] == fresh_low_data);
            if (complete) begin
                pending <= 0;
                if (selected && cancelled && stale_early_after_reselect)
                    stale_complete_after_reselect <= 1;
            end

            // No stale partial *or* full publish to either ping-pong buffer.
            if ($past(!reset && stale_response)) begin
                assert({valid_a, valid_b, beats_a, beats_b} == 0);
                assert({buffer_a, buffer_b} == $past({buffer_a, buffer_b}));
            end

            cover(selected && cancelled && early);
            cover(selected && cancelled && complete);
            // Positive control: after exercising both stale strobes, a new
            // read can publish both its lower beat and its complete payload.
            cover($past(!reset && complete && selected && !cancelled && fresh_early) &&
                  ((valid_a && buffer_a == $past(data)) ||
                   (valid_b && buffer_b == $past(data))));
        end
    end
endmodule
`default_nettype wire
