`timescale 1ns/1ps
`default_nettype none

// Behavioral stubs for Gowin GW2A-18C SERDES/DQS primitives used by ddr3_controller
// under -DSIM to verify:
//   1. Interior per-lane READ_EYE_CAL centering with disjoint decoy islands, Q0/Q1
//      corruption, periodic AUTO REFRESH, and RLOADN=1 freeze.
//   2. WRITE_TRAIN read-tap fallback when a lane fails at nominal DLLSTEP.
//   3. Fail-closed behavior when a lane's passing window is narrower than EYE_MIN_WIDTH.

module OSER8 (
    input  wire D0, D1, D2, D3, D4, D5, D6, D7,
    input  wire FCLK, PCLK, RESET,
    output reg  Q0 = 1'b1
);
    wire _unused = &{1'b0, D0, D1, D2, D3, D5, D6, D7, FCLK};
    always @(posedge PCLK) begin
        if (RESET) Q0 <= 1'b1;
        else       Q0 <= D4; // slot 2
    end
endmodule

module OSER8_MEM #(
    parameter TCLK_SOURCE = "DQSW0"
) (
    input  wire D0, D1, D2, D3, D4, D5, D6, D7,
    input  wire TX0, TX1, TX2, TX3,
    input  wire FCLK, PCLK, TCLK, RESET,
    output reg  Q0 = 1'b0,
    output reg  Q1 = 1'b1
);
    wire _unused = &{1'b0, D0, D1, D2, D3, D4, D5, D6, D7, TX0, TX1, TX2, TX3, FCLK, TCLK};
    always @(posedge PCLK) begin
        if (RESET) begin
            Q0 <= 1'b0;
            Q1 <= 1'b1;
        end else begin
            Q0 <= D0;
            Q1 <= TX0;
        end
    end
endmodule

module DQS #(
    parameter DQS_MODE = "X4",
    parameter HWL      = "false"
) (
    input  wire       FCLK, PCLK, DQSIN, RESET, HOLD,
    input  wire       RLOADN, WLOADN, RMOVE, RDIR, WMOVE,
    input  wire [7:0] DLLSTEP, WSTEP,
    input  wire [2:0] RCLKSEL,
    input  wire [3:0] READ,
    output wire       DQSR90, DQSW0, DQSW270,
    output wire [2:0] WPOINT, RPOINT,
    output reg        RBURST = 1'b0
);
    wire _unused = &{1'b0, FCLK, DQSIN, HOLD, WLOADN, WMOVE, WSTEP};
    assign DQSR90  = PCLK;
    assign DQSW0   = PCLK;
    assign DQSW270 = PCLK;
    assign WPOINT  = 3'd0;
    assign RPOINT  = 3'd0;

    // Per Gowin UG286 Table 5-40, RMOVE steps on its falling edge with RDIR=0
    // increasing delay and RDIR=1 decreasing delay; clamp to [0..127].
    reg [7:0] tap = 8'd0;
    reg       rmove_prev = 1'b0;
    always @(posedge PCLK) begin
        if (RESET || !RLOADN) begin
            tap        <= DLLSTEP;
            rmove_prev <= 1'b0;
        end else begin
            rmove_prev <= RMOVE;
            if (!RMOVE && rmove_prev) begin
                if (RDIR)
                    tap <= (tap > 8'd0)   ? (tap - 8'd1) : 8'd0;
                else
                    tap <= (tap < 8'd127) ? (tap + 8'd1) : 8'd127;
            end
        end
    end

    // Clocks the latest gate was open
    integer gate_len = 0;
    reg     gate_was = 1'b0;
    always @(posedge PCLK) begin
        gate_was <= READ == 4'b1111;
        if (READ == 4'b1111) gate_len <= gate_was ? gate_len + 1 : 1;
    end

    // Driven by testbench to inject per-lane RBURST passing windows
    reg rburst_en = 1'b0;
    always @(posedge PCLK) begin
        if (RESET) RBURST <= 1'b0;
        else       RBURST <= (READ == 4'b1111) && rburst_en;
    end
endmodule

module IDES8_MEM (
    input  wire       D, ICLK, FCLK, PCLK, CALIB, RESET,
    input  wire [2:0] WADDR, RADDR,
    output reg        Q0 = 1'b0,
    output reg        Q1 = 1'b0,
    output wire       Q2, Q3, Q4, Q5, Q6, Q7
);
    wire _unused = &{1'b0, D, ICLK, FCLK, CALIB, WADDR, RADDR};
    assign {Q2, Q3, Q4, Q5, Q6, Q7} = 6'b0;
    reg sim_q0 = 1'b0;
    reg sim_q1 = 1'b0;
    always @(posedge PCLK) begin
        if (RESET) begin
            Q0 <= 1'b0;
            Q1 <= 1'b0;
        end else begin
            Q0 <= sim_q0;
            Q1 <= sim_q1;
        end
    end
endmodule

module ddr3_calib_tb;
    reg pclk = 0;
    always #5 pclk = ~pclk; // 100 MHz
    reg resetn = 0;

    wire [15:0] DDR3_DQ;
    wire [1:0]  DDR3_DQS;
    wire [12:0] DDR3_A;
    wire [2:0]  DDR3_BA;
    wire        DDR3_nRAS, DDR3_nCAS, DDR3_nWE, DDR3_nCS, DDR3_CK, DDR3_CKE, DDR3_nRESET, DDR3_ODT;
    wire [1:0]  DDR3_DM;

    reg         rd = 0, wr = 0, refresh = 0, act = 0, rd_open = 0, auto_pre = 0, pre = 0;
    reg  [25:0] addr = 0;
    reg  [63:0] din64 = 0;
    wire [63:0] dout64;
    wire        data_ready_lo, data_ready, busy, row_open, init_done;
    wire        write_level_done, read_calib_done;
    wire [7:0]  wstep, wstep1;
    wire [1:0]  rclkpos;
    wire [2:0]  rclksel;

    reg wlevel_drv = 1'b0;
    assign DDR3_DQ = wlevel_drv ? 16'h0101 : 16'hzzzz;

    ddr3_controller dut (
        .DDR3_DQ(DDR3_DQ), .DDR3_DQS(DDR3_DQS),
        .DDR3_A(DDR3_A), .DDR3_BA(DDR3_BA),
        .DDR3_nRAS(DDR3_nRAS), .DDR3_nCAS(DDR3_nCAS), .DDR3_nWE(DDR3_nWE), .DDR3_nCS(DDR3_nCS),
        .DDR3_CK(DDR3_CK), .DDR3_CKE(DDR3_CKE), .DDR3_nRESET(DDR3_nRESET),
        .DDR3_DM(DDR3_DM), .DDR3_ODT(DDR3_ODT),
        .pclk(pclk), .fclk(pclk), .ck(pclk), .resetn(resetn),
        .rd(rd), .wr(wr), .refresh(refresh), .act(act),
        .rd_open(rd_open), .auto_pre(auto_pre), .pre(pre),
        .addr(addr), .din64(din64),
        .dout64(dout64), .data_ready_lo(data_ready_lo), .data_ready(data_ready),
        .busy(busy), .row_open(row_open), .init_done(init_done),
        .write_level_done(write_level_done), .wstep(wstep), .wstep1(wstep1),
        .read_calib_done(read_calib_done), .rclkpos(rclkpos), .rclksel(rclksel)
    );

    reg [1:0] scenario = 2'd0;

    // Watchdog
    initial begin
        #3_000_000;
        $fatal(1, "FAIL ddr3_calib_tb timeout (scenario=%0d state=%0d eye_sub=%0d)",
               scenario, dut.state, dut.eye_sub);
    end

    // Simple behavioral DDR3 memory backing Row 0 Col 0..63
    reg [15:0] mem [0:63];
    integer i;
    initial for (i = 0; i < 64; i = i + 1) mem[i] = 16'h0000;

    // Scenario selector (SIM sweep is dllstep=25 +/- 12 -> [13..37])
    wire [7:0] tap0 = dut.gen_dqs_controller[0].u_dqs.tap;
    wire [7:0] tap1 = dut.gen_dqs_controller[1].u_dqs.tap;

    reg eye0_good, eye1_good;
    always @(*) begin
        case (scenario)
            2'd0: begin
                // Scenario 0: strictly interior eyes + disjoint 2-tap decoy islands
                //   Lane 0: decoy [15..16] + main [24..30] -> midpoint 27
                //   Lane 1: main [19..25] -> midpoint 22 + decoy [32..33]
                eye0_good = (tap0 >= 8'd15 && tap0 <= 8'd16) || (tap0 >= 8'd24 && tap0 <= 8'd30);
                eye1_good = (tap1 >= 8'd19 && tap1 <= 8'd25) || (tap1 >= 8'd32 && tap1 <= 8'd33);
            end
            2'd1: begin
                // Scenario 1: Lane 1 fails at nominal dllstep=25, passes at -10 (15);
                //   main eye [14..18] (strictly interior to [13..37]) -> midpoint 16.
                eye0_good = (tap0 >= 8'd23 && tap0 <= 8'd29);
                eye1_good = (tap1 >= 8'd14 && tap1 <= 8'd18);
            end
            default: begin
                // Scenario 2: Lane 0 has a 2-tap eye (< EYE_MIN_WIDTH=3) -> must fail closed
                eye0_good = (tap0 >= 8'd25 && tap0 <= 8'd26);
                eye1_good = (tap1 >= 8'd22 && tap1 <= 8'd28);
            end
        endcase
    end

    // Track READ_CALIB passing windows (leading-edge lock):
    //   Lane 0 locks at 10 (rclkpos=1, rclksel=2), Lane 1 locks at 12 (rclkpos=1, rclksel=4)
    wire [4:0] pos0 = {dut.rclkpos0, dut.rclksel0};
    wire [4:0] pos1 = {dut.rclkpos1, dut.rclksel1};
    always @(*) begin
        dut.gen_dqs_controller[0].u_dqs.rburst_en = (pos0 >= 5'd10 && pos0 <= 5'd16);
        dut.gen_dqs_controller[1].u_dqs.rburst_en = (pos1 >= 5'd12 && pos1 <= 5'd18);
    end

    // Model writes & reads into/out of mem[] with realistic 8-pclk read pipeline latency
    reg [5:0]  rd_pipe [0:3];
    reg [3:0]  rd_valid_pipe = 4'd0;
    reg [5:0]  rd_col = 6'd0, rd_col_before = 6'd0;
    integer    rd_age = 8, rd_age_before = 8;   // Clocks since each arrived
    // Extra fclks each lane's FIFO holds the first pair of a burst
    integer    move_on [0:1];
    initial begin move_on[0] = 0; move_on[1] = 0; end
    reg [15:0] q0_drv, q1_drv;
    integer    eye_ref_count = 0;

    always @(posedge pclk) begin
        wlevel_drv <= (dut.state == dut.WRITE_LEVELING);

        // Count AUTO REFRESH commands issued during READ_EYE_CAL
        if (dut.wtrain_done && !dut.eye_cal_done &&
            DDR3_nRAS === 1'b0 && DDR3_nCAS === 1'b0 && DDR3_nWE === 1'b1) begin
            eye_ref_count <= eye_ref_count + 1;
        end

        // Capture writes (CMD_Write = {1,0,0})
        if (DDR3_nRAS === 1'b1 && DDR3_nCAS === 1'b0 && DDR3_nWE === 1'b0) begin
            if (!dut.wtrain_done) begin
                mem[DDR3_A[5:0]] <= dut.din64_q[15:0];
            end else begin
                mem[DDR3_A[5:0] + 6'd0] <= dut.din64_q[15:0];
                mem[DDR3_A[5:0] + 6'd1] <= dut.din64_q[31:16];
                mem[DDR3_A[5:0] + 6'd2] <= dut.din64_q[47:32];
                mem[DDR3_A[5:0] + 6'd3] <= dut.din64_q[63:48];
            end
        end

        // 4-stage pipeline (+1 OSER8 +1 rd_col +1 IDES8_MEM +1 sample = 8 pclk from c2 to c10)
        rd_pipe[0] <= DDR3_A[5:0];
        rd_pipe[1] <= rd_pipe[0];
        rd_pipe[2] <= rd_pipe[1];
        rd_pipe[3] <= rd_pipe[2];
        rd_valid_pipe <= {rd_valid_pipe[2:0],
                          (DDR3_nRAS === 1'b1 && DDR3_nCAS === 1'b0 && DDR3_nWE === 1'b1)};
        rd_age        <= rd_age + 1;
        rd_age_before <= rd_age_before + 1;
        if (rd_valid_pipe[3]) begin
            rd_col        <= rd_pipe[3];
            rd_age        <= 0;
            rd_col_before <= rd_col;
            rd_age_before <= rd_age + 1;
        end
    end

    // Drive IDES8_MEM Q0/Q1, the first fclk of each pclk: the first pair of a
    // burst until the FIFO moves on, then the others for one fclk each. A burst
    // shows once the one before has passed. Q0+Q1 errors outside each lane's eye.
    integer    lane, pair, pair_before;
    reg [5:0]  col;
    reg [15:0] even, odd;
    always @(*) begin
        for (lane = 0; lane < 2; lane = lane + 1) begin
            pair        = rd_age * 4 - move_on[lane];
            pair_before = rd_age_before * 4 - move_on[lane];
            col         = rd_col;
            if (pair_before <= 3) begin
                pair = pair_before;
                col  = rd_col_before;
            end
            if (pair < 0) pair = 0;
            even = pair > 3 ? 16'hDEAD : mem[{col[5:3], col[2:0] ^ 3'(2*pair)}];
            odd  = pair > 3 ? 16'hBEEF : mem[{col[5:3], col[2:0] ^ 3'(2*pair + 1)}];
            q0_drv[lane*8 +: 8] = even[lane*8 +: 8];
            q1_drv[lane*8 +: 8] = odd[lane*8 +: 8];
        end
        if (!eye0_good) begin
            q0_drv[4] = ~q0_drv[4];
            q1_drv[3] = ~q1_drv[3];
        end
        if (!eye1_good) begin
            q1_drv[15] = ~q1_drv[15];
        end
    end

    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_ides_drv
            always @(*) begin
                dut.gen_dq[g].iser_dq.sim_q0 = q0_drv[g];
                dut.gen_dq[g].iser_dq.sim_q1 = q1_drv[g];
            end
        end
    endgenerate

    // Verify DQS.HOLD pulses on READ and READ_OPEN
    reg hold_seen_rd = 1'b0;
    reg hold_seen_rd_open = 1'b0;
    always @(posedge pclk) begin
        if (dut.state == dut.READ && dut.cycle == 5'd3 && dut.dqs_hold)
            hold_seen_rd <= 1'b1;
        if (dut.state == dut.READ_OPEN && dut.cycle == 5'd2 && dut.dqs_hold)
            hold_seen_rd_open <= 1'b1;
    end

    reg [63:0] got;
    integer    m, latency;

    initial begin
        // --- Scenario 0: interior eyes + decoy islands + refresh + normal r/w ---
        scenario <= 2'd0;
        repeat (5) @(posedge pclk);
        resetn <= 1'b1;

        while (!init_done) @(posedge pclk);
        repeat (2) @(posedge pclk);

        if ({dut.rclkpos0, dut.rclksel0} !== 5'd10)
            $fatal(1, "FAIL S0 Lane 0 READ_CALIB pos=%0d expected 10", {dut.rclkpos0, dut.rclksel0});
        if ({dut.rclkpos1, dut.rclksel1} !== 5'd12)
            $fatal(1, "FAIL S0 Lane 1 READ_CALIB pos=%0d expected 12", {dut.rclkpos1, dut.rclksel1});
        if (tap0 !== 8'd27)
            $fatal(1, "FAIL S0 Lane 0 DQSR90 tap=%0d expected 27", tap0);
        if (tap1 !== 8'd22)
            $fatal(1, "FAIL S0 Lane 1 DQSR90 tap=%0d expected 22", tap1);
        if (!dut.dqs_rloadn0 || !dut.dqs_rloadn1)
            $fatal(1, "FAIL S0 RLOADN not frozen: %b %b", dut.dqs_rloadn0, dut.dqs_rloadn1);
        if (eye_ref_count < 4)
            $fatal(1, "FAIL S0 expected periodic AUTO REFRESH during READ_EYE_CAL (got %0d)", eye_ref_count);

        // Normal write + full READ + split READ_OPEN
        while (busy) @(posedge pclk);
        addr <= 26'd16; din64 <= 64'hCAFE_BABE_1234_5678; wr <= 1'b1;
        @(posedge pclk); wr <= 1'b0;
        @(posedge pclk); while (busy) @(posedge pclk);

        addr <= 26'd16; rd <= 1'b1;
        @(posedge pclk); rd <= 1'b0;
        while (!data_ready) @(posedge pclk);
        got = dout64;
        if (got !== 64'hCAFE_BABE_1234_5678)
            $fatal(1, "FAIL S0 full READ got=%h", got);
        while (busy) @(posedge pclk);

        addr <= 26'd16; act <= 1'b1;
        @(posedge pclk); act <= 1'b0;
        while (!row_open) @(posedge pclk);

        addr <= 26'd16; rd_open <= 1'b1; auto_pre <= 1'b1;
        @(posedge pclk); rd_open <= 1'b0;
        while (!data_ready) @(posedge pclk);
        got = dout64;
        if (got !== 64'hCAFE_BABE_1234_5678)
            $fatal(1, "FAIL S0 READ_OPEN got=%h", got);

        // Any lane may move on at any time, and at another one by the next read
        while (busy) @(posedge pclk);
        addr <= 26'd16; act <= 1'b1;
        @(posedge pclk); act <= 1'b0;
        while (!row_open) @(posedge pclk);
        for (m = 0; m < 25; m = m + 1) begin
            while (busy) @(posedge pclk);
            move_on[0] = m % 5; move_on[1] = m / 5;
            addr <= 26'd16; rd_open <= 1'b1; auto_pre <= 1'b0;
            @(posedge pclk); rd_open <= 1'b0; latency = 0;
            while (!data_ready) begin @(posedge pclk); latency = latency + 1; end
            if (dout64 !== 64'hCAFE_BABE_1234_5678)
                $fatal(1, "FAIL S0 lanes move on after %0d/%0d: got=%h", m % 5, m / 5, dout64);
            if (latency != 10)
                $fatal(1, "FAIL S0 64 bits after %0d clocks, expected 10", latency);
            if (dut.gen_dqs_controller[0].u_dqs.gate_len != 4 || dut.gen_dqs_controller[1].u_dqs.gate_len != 4)
                $fatal(1, "FAIL S0 gate does not cover both bursts");
        end
        if (!hold_seen_rd || !hold_seen_rd_open)
            $fatal(1, "FAIL S0 DQS.HOLD missing (rd=%b rd_open=%b)", hold_seen_rd, hold_seen_rd_open);

        // --- Scenario 1: Lane 1 fails at nominal DLLSTEP -> WRITE_TRAIN -10 fallback ---
        resetn <= 1'b0;
        scenario <= 2'd1;
        repeat (10) @(posedge pclk);
        resetn <= 1'b1;

        while (!init_done) @(posedge pclk);
        repeat (2) @(posedge pclk);
        if (tap0 !== 8'd26)
            $fatal(1, "FAIL S1 Lane 0 tap=%0d expected 26", tap0);
        if (tap1 !== 8'd16)
            $fatal(1, "FAIL S1 Lane 1 tap=%0d expected 16 (after WRITE_TRAIN -10 fallback)", tap1);

        // --- Scenario 2: Lane 0 eye too narrow (2 taps < 3) -> must fail closed ---
        resetn <= 1'b0;
        scenario <= 2'd2;
        repeat (10) @(posedge pclk);
        resetn <= 1'b1;

        while (!dut.eye_cal_done) @(posedge pclk);
        repeat (5) @(posedge pclk);
        if (init_done !== 1'b0 || busy !== 1'b1)
            $fatal(1, "FAIL S2 expected fail-closed (init_done=%b busy=%b)", init_done, busy);

        $display("PASS ddr3_calib_tb (S0 tap0=27 tap1=22 ref=%0d; S1 fallback tap1=16; S2 fail-closed ok)",
                 eye_ref_count);
        $finish(0);
    end
endmodule
