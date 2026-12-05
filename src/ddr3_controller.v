// Low-latency DDR3-800 PHY + controller for Tang Primer 20K (GW2A-18C).
//
// Based on nand2mario's silicon-proven DDR3-800 PHY for SKHynix H5TQ1G63EFR-PBC
// (1Gb = 128MB, x16, 8 banks x 8192 rows x 1024 cols), extended for NORbert:
//   - Split ACTIVATE / READ_OPEN / PRECHARGE (with tRAS enforcement) to hide
//     tRCD during SPI address reception.
//   - 64-bit BL8 reads (2x 32-bit back-to-back with early data_ready_lo for
//     progressive SPI beat publish) and single-shot 64-bit BC4 writes (din64).
//   - Per-lane write leveling, read calibration, and fail-closed boot-time
//     write-phase auto-training (WRITE_TRAIN).
//   - JEDEC-compliant tRFC = 12 pclk (120 ns) for 1Gb DDR3 auto-refresh.
//   - Shared RESET net (~rst_lock_n) across OSER8_MEM and IDES8_MEM for clean
//     Siloom IOLOGIC packing.
`default_nettype none

module ddr3_controller #(
    parameter ROW_WIDTH  = 13,
    parameter COL_WIDTH  = 10,
    parameter BANK_WIDTH = 3,

    // DDR3-800 timing parameters in nCK (tCK = 2.5 ns, pclk = 100 MHz = 4 nCK)
    parameter CAS = 6,   // CL = 6
    parameter CWL = 5,   // CWL = 5
    parameter WR  = 6,   // 15 ns write recovery
    parameter MRD = 8,   // >= 4 nCK mode register set delay
    parameter RP  = 6,   // 13.75 ns precharge to active
    parameter RCD = 6,   // 13.75 ns active to r/w
    parameter RFC = 48,  // 120 ns auto-refresh cycle (1Gb DDR3 tRFC = 110 ns)
    parameter MOD = 12   // 12 nCK / 15 ns after MRS
) (
    // DDR3 physical pins
    inout  wire [15:0]            DDR3_DQ,
    inout  wire [1:0]             DDR3_DQS,
    output wire [ROW_WIDTH-1:0]   DDR3_A,
    output wire [BANK_WIDTH-1:0]  DDR3_BA,
    output wire                   DDR3_nRAS,
    output wire                   DDR3_nCAS,
    output wire                   DDR3_nWE,
    output wire                   DDR3_nCS,
    output wire                   DDR3_CK,
    output reg                    DDR3_CKE,
    output wire                   DDR3_nRESET,
    output wire [1:0]             DDR3_DM,
    output wire                   DDR3_ODT,

    // System interface (pclk domain, ~100 MHz)
    input  wire                   pclk,
    input  wire                   fclk,      // 4x pclk (~400 MHz)
    input  wire                   ck,        // 90-deg shifted fclk
    input  wire                   resetn,

    // Commands (sampled when busy == 0)
    // From IDLE:
    input  wire                   rd,        // ACTIVATE + BL8 READ + auto-precharge
    input  wire                   wr,        // ACTIVATE + BL8 WRITE + auto-precharge
    input  wire                   refresh,   // AUTO REFRESH (tRFC = 120 ns)
    input  wire                   act,       // ACTIVATE bank/row -> enters ROW_OPEN
    // From ROW_OPEN:
    input  wire                   rd_open,   // BL8 READ on already-open bank/row
    input  wire                   auto_pre,  // 1: auto-precharge after rd_open (-> IDLE), 0: stay ROW_OPEN
    input  wire                   pre,       // PRECHARGE open bank -> IDLE

    input  wire [BANK_WIDTH+ROW_WIDTH+COL_WIDTH-1:0] addr, // 16-bit word address (BC4 aligned for wr)
    input  wire [63:0]            din64,     // 64-bit (4 x 16-bit) BC4 burst write data

    output wire [63:0]            dout64,       // 4 x 16-bit words from BL8: {w(addr+3..2), w(addr+1..0)}
    output reg                    data_ready_lo = 1'b0, // Early lower-32b strobe (for progressive SPI publish)
    output reg                    data_ready = 1'b0,
    output reg                    busy       = 1'b1,
    output wire                   row_open,  // 1 when in ROW_OPEN and ready for rd_open/pre
    output wire                   init_done, // 1 when write leveling + read calib + write train passed

    // Calibration diagnostics
    output wire                   write_level_done,
    output wire [7:0]             wstep,
    output wire [7:0]             wstep1,
    output wire                   read_calib_done,
    output wire [1:0]             rclkpos,
    output wire [2:0]             rclksel
);
    localparam WLMRD  = 44;
    localparam SERDES = 16;
    localparam USEC   = 100;

    // DLL lock & reset: synchronize/debounce DLL.LOCK into pclk, then release
    // IOLOGIC/DQS async RESET while HCLK (fclk) is stopped via DHCEN (UG289
    // sequence) so every OSER8, OSER8_MEM, IDES8_MEM, and DQS across the chip
    // starts on the exact same first fclk edge with zero reset-skew sensitivity.
    wire dlllock;
    reg  [1:0] dlllock_sync = 2'b00;
    reg  [3:0] dlllock_cnt  = 4'd0;
    reg        rst_lock_n   = 1'b0;
    reg  [3:0] hclk_cnt     = 4'd0;
    reg        serdes_rst   = 1'b1;
    reg        hclk_en_p    = 1'b0;
    always @(posedge pclk) begin
        if (!resetn) begin
            dlllock_sync <= 2'b00;
            dlllock_cnt  <= 4'd0;
            rst_lock_n   <= 1'b0;
            hclk_cnt     <= 4'd0;
            serdes_rst   <= 1'b1;
            hclk_en_p    <= 1'b0;
        end else begin
            dlllock_sync <= {dlllock_sync[0], dlllock};
            if (!dlllock_sync[1]) begin
                dlllock_cnt <= 4'd0;
                rst_lock_n  <= 1'b0;
                hclk_cnt    <= 4'd0;
                serdes_rst  <= 1'b1;
                hclk_en_p   <= 1'b0;
            end else if (&dlllock_cnt) begin
                rst_lock_n <= 1'b1;
                if (hclk_cnt != 4'd15)
                    hclk_cnt <= hclk_cnt + 4'd1;
                // 0..3 : fclk ON,  serdes_rst=1 (latch RESET into FCLK flops)
                // 4..7 : fclk OFF, serdes_rst=1 (stop HCLK cleanly)
                // 8..11: fclk OFF, serdes_rst=0 (release RESET with 40ns margin)
                // 12.. : fclk ON,  serdes_rst=0 (all IOLOGIC/DQS start together)
                serdes_rst <= (hclk_cnt < 4'd8);
                hclk_en_p  <= (hclk_cnt < 4'd4) || (hclk_cnt >= 4'd12);
            end else begin
                dlllock_cnt <= dlllock_cnt + 4'd1;
            end
        end
    end

    reg hclk_en = 1'b0;
    always @(negedge pclk) begin
        hclk_en <= hclk_en_p;
    end

    wire fclk_top;
    wire fclk_left;
`ifdef SIM
    assign fclk_top  = fclk;
    assign fclk_left = fclk;
`else
    // Per Gowin UG286 Table 4-1, DHCEN.CE is active-low (CE=0 passes CLKIN, CE=1 stops HCLK).
    DHCEN u_dhcen_top (
        .CLKIN(fclk),
        .CE(~hclk_en),
        .CLKOUT(fclk_top)
    );
    DHCEN u_dhcen_left (
        .CLKIN(fclk),
        .CE(~hclk_en),
        .CLKOUT(fclk_left)
    );
`endif
    reg  resetn_delay = 1'b0;
    assign DDR3_nRESET = rst_lock_n & resetn_delay;
    assign DDR3_ODT    = 1'b1;
    assign DDR3_CK     = ck;
    assign DDR3_nCS    = 1'b0;

    // SERDES I/O registers (per-lane write timing to compensate 1-tCK HCLK/DQS lane skew)
    reg  [15:0] dq_out   [0:7];
    reg  [0:3]  dq_oen0;
    reg  [0:3]  dq_oen1;
    wire [15:0] dq_in    [0:7];
    reg  [0:7]  dqs_out0;
    reg  [0:7]  dqs_out1;
    reg  [0:3]  dqs_oen0;
    reg  [0:3]  dqs_oen1;
    reg  [0:7]  dm_out0;
    reg  [0:7]  dm_out1;

    reg                 nRAS [0:3];
    reg                 nCAS [0:3];
    reg                 nWE  [0:3];
    reg [ROW_WIDTH-1:0] A    [0:3];
    reg [2:0]           BA   [0:3];

    // 64-bit BL8 read output:
    //   - On data_ready_lo (early lower-32b strobe): {dq_in[1], dq_in[0]} holds lower 32 bits
    //   - On data_ready (full 64-bit strobe):        {dq_in[1], dq_in[0], dout64_lo} holds all 64 bits
    reg [31:0] dout64_lo = 32'd0;
    assign dout64 = {dq_in[1], dq_in[0], data_ready_lo ? {dq_in[1], dq_in[0]} : dout64_lo};

    // FSM states
    localparam [3:0]
        RST_WAIT       = 4'd0,
        CKE_WAIT       = 4'd1,
        CONFIG         = 4'd2,
        ZQCL           = 4'd3,
        IDLE           = 4'd4,
        READ           = 4'd5,
        WRITE          = 4'd6,
        REFRESH        = 4'd7,
        WRITE_LEVELING = 4'd8,
        READ_CALIB     = 4'd9,
        ACT_WAIT       = 4'd10,
        ROW_OPEN       = 4'd11,
        READ_OPEN      = 4'd12,
        PRE_WAIT       = 4'd13,
        WRITE_TRAIN    = 4'd14,
        PRE_HOLD       = 4'd15;

    reg [3:0]  state = RST_WAIT;
    reg [4:0]  cycle = 5'd0;
    reg [2:0]  ras_cnt = 3'd0; // pclk cycles since split ACTIVATE (tRAS >= 15 nCK = 4 pclk)
    reg        tick  = 1'b0;
    reg [16:0] tick_counter = 17'd50_000;

    // Latched command parameters
    reg [BANK_WIDTH+ROW_WIDTH+COL_WIDTH-1:0] addr_q = 0;
    reg [2:0]  open_bank = 3'd0;
    reg        rd_open_auto_pre = 1'b0;
    reg [63:0] din64_q = 64'd0;

    assign row_open  = (state == ROW_OPEN) && !busy;
    assign init_done = wtrain_ok0 && wtrain_ok1 && wtrain_done;

    // {nRAS, nCAS, nWE} commands
    localparam [2:0]
        CMD_SetModeReg   = 3'b000,
        CMD_AutoRefresh  = 3'b001,
        CMD_PreCharge    = 3'b010,
        CMD_BankActivate = 3'b011,
        CMD_Write        = 3'b100,
        CMD_Read         = 3'b101,
        CMD_ZQCL         = 3'b110,
        CMD_NOP          = 3'b111;

    // Mode registers (DDR3-800: CL=6, CWL=5, WR=6, BL8/BC4 OTF)
    localparam [1:0] M_BL         = 2'b01;
    localparam [3:0] M_CAS        = 4'b0100; // CL = 6
    localparam [2:0] M_CWL        = 3'b000;  // CWL = 5
    localparam [2:0] M_WR         = 3'b010;  // WR = 6
    localparam       M_DLLReset   = 1'b1;
    localparam [2:0] M_RTT_NOM    = 3'b000;
    localparam [1:0] M_RTT_WR     = 2'b01;   // 60 ohm dynamic ODT
    localparam [1:0] M_RTT_WR_off = 2'b00;
    localparam [1:0] M_DRIVE      = 2'b00;
    localparam [1:0] M_AL         = 2'b00;

    wire [15:0] MR0        = {3'b000, 1'b0, M_WR, M_DLLReset, 1'b0, M_CAS[3:1], 1'b0, M_CAS[0], M_BL};
    wire [15:0] MR1        = {3'b001, 3'b0, M_RTT_NOM[2], 2'b0, M_RTT_NOM[1], M_DRIVE[1], M_AL, M_RTT_NOM[0], M_DRIVE[0], 1'b0};
    wire [15:0] MR2        = {3'b010, 2'b0, M_RTT_WR_off, 3'b0, M_CWL, 3'b0};
    wire [15:0] MR2_RTT_WR = {3'b010, 2'b0, M_RTT_WR,     3'b0, M_CWL, 3'b0};
    wire [15:0] MR3        = {3'b011, 13'b0};

    // Calibration state (independent write-leveling per DQS byte lane)
    reg        wlevel_done  = 1'b0;
    reg        wlevel_done0 = 1'b0;
    reg        wlevel_done1 = 1'b0;
    reg [3:0]  wlevel_cnt0  = 4'd0;
    reg [3:0]  wlevel_cnt1  = 4'd0;
    reg [7:0]  wstep_lane0  = 8'd0;
    reg [7:0]  wstep_lane1  = 8'd0;
    assign write_level_done = wlevel_done;
    assign wstep            = wstep_lane0;
    assign wstep1           = wstep_lane1;

    // Per-lane write phase auto-training:
    //   2'd0 = -2 beats (1 tCK early)
    //   2'd1 =  0 beats (nominal DDR3-800)
    //   2'd2 = +2 beats (1 tCK late)
    reg [1:0]  wr_phase0    = 2'd1;
    reg [1:0]  wr_phase1    = 2'd0;
    reg        wtrain_done  = 1'b0;
    reg        wtrain_ok0   = 1'b0;
    reg        wtrain_ok1   = 1'b0;
    reg [2:0]  wtrain_step  = 3'd0;   // 0..3: write col 0..3, 4: read col 0..1, 5: read col 2..3
    reg [1:0]  wtrain_pass0 = 2'd0;
    reg [1:0]  wtrain_pass1 = 2'd0;
    reg [3:0]  wtrain_tries = 4'd0;

    reg [3:0]  dqs_read0    = 4'b0;
    reg [3:0]  dqs_read1    = 4'b0;
    reg        dqs_hold     = 1'b0;
    wire [1:0] rburst;
    reg [1:0]  rburst_seen  = 2'b0;
    reg        rcalib_done  = 1'b0;
    reg        rcalib_done0 = 1'b0;
    reg        rcalib_done1 = 1'b0;
    reg [3:0]  rcalib_cnt0  = 4'd0;
    reg [3:0]  rcalib_cnt1  = 4'd0;
    reg [1:0]  rclkpos0     = 2'd0;
    reg [1:0]  rclkpos1     = 2'd0;
    reg [2:0]  rclksel0     = 3'd0;
    reg [2:0]  rclksel1     = 3'd0;
    assign read_calib_done  = rcalib_done;
    assign rclkpos          = rclkpos0;
    assign rclksel          = rclksel0;

`ifdef SIM
    localparam WLEVEL_COUNT = 2;
    localparam RCALIB_COUNT = 2;
`else
    localparam WLEVEL_COUNT = 8;
    localparam RCALIB_COUNT = 8;
`endif

    // Main FSM
    always @(posedge pclk) begin
        if (rst_lock_n) begin
            cycle        <= (cycle == 5'd31) ? 5'd31 : (cycle + 5'd1);
            tick         <= (tick_counter == 17'd1);
            tick_counter <= (tick_counter == 17'd0) ? 17'd0 : (tick_counter - 17'd1);

            // Safe per-cycle defaults
            {nRAS[0], nCAS[0], nWE[0]} <= CMD_NOP;
            {nRAS[1], nCAS[1], nWE[1]} <= CMD_NOP;
            {nRAS[2], nCAS[2], nWE[2]} <= CMD_NOP;
            {nRAS[3], nCAS[3], nWE[3]} <= CMD_NOP;
            A[0]  <= {ROW_WIDTH{1'b0}}; A[1]  <= {ROW_WIDTH{1'b0}};
            A[2]  <= {ROW_WIDTH{1'b0}}; A[3]  <= {ROW_WIDTH{1'b0}};
            BA[0] <= 3'd0; BA[1] <= 3'd0; BA[2] <= 3'd0; BA[3] <= 3'd0;
            dm_out0    <= 8'b1111_1111;
            dm_out1    <= 8'b1111_1111;
            dqs_oen0   <= 4'b1111;
            dqs_oen1   <= 4'b1111;
            dq_oen0    <= 4'b1111;
            dq_oen1    <= 4'b1111;
            dqs_hold      <= 1'b0;
            data_ready_lo <= 1'b0;
            data_ready    <= 1'b0;

            case (state)
                RST_WAIT: begin
                    if (tick) begin
                        resetn_delay <= 1'b1;
`ifdef SIM
                        tick_counter <= 17'd19;
`else
                        tick_counter <= 17'd500 * USEC + 17'd20;
`endif
                        state <= CKE_WAIT;
                    end
                end

                CKE_WAIT: begin
                    if (tick_counter == 17'd15)
                        DDR3_CKE <= 1'b1;
                    if (tick) begin
                        state <= CONFIG;
                        cycle <= 5'd0;
                    end
                end

                CONFIG: begin
                    if (cycle == 5'd0) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR2; {BA[1], A[1][12:0]} <= MR2;
                        {BA[2], A[2][12:0]} <= MR2; {BA[3], A[3][12:0]} <= MR2;
                    end else if (cycle == 5'(MRD/4)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR3; {BA[1], A[1][12:0]} <= MR3;
                        {BA[2], A[2][12:0]} <= MR3; {BA[3], A[3][12:0]} <= MR3;
                    end else if (cycle == 5'(MRD/2)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR1; {BA[1], A[1][12:0]} <= MR1;
                        {BA[2], A[2][12:0]} <= MR1; {BA[3], A[3][12:0]} <= MR1;
                    end else if (cycle == 5'(MRD*3/4)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR0; {BA[1], A[1][12:0]} <= MR0;
                        {BA[2], A[2][12:0]} <= MR0; {BA[3], A[3][12:0]} <= MR0;
                    end else if (cycle == 5'(MRD*3/4 + MOD/4 + 1)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_ZQCL;
                        A[0][10] <= 1'b1; A[1][10] <= 1'b1; A[2][10] <= 1'b1; A[3][10] <= 1'b1;
`ifdef SIM
                        tick_counter <= 17'd2;
`else
                        tick_counter <= 17'd514;
`endif
                        state <= ZQCL;
                    end
                end

                ZQCL: begin
                    if (tick) begin
                        state <= WRITE_LEVELING;
                        cycle <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // IDLE: accept full rd, full wr, refresh, or split act
                // Issue ACTIVATE on slot 2 so A[0..1]/BA[0..1] provide 5 ns
                // setup margin on left-edge pins (A[3], A[9]) before CK.
                // ---------------------------------------------------------
                IDLE: begin
                    if (rd || wr || act) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_BankActivate;
                        BA[0] <= addr[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[1] <= addr[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[2] <= addr[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[3] <= addr[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        A[0]  <= addr[ROW_WIDTH+COL_WIDTH-1 : COL_WIDTH];
                        A[1]  <= addr[ROW_WIDTH+COL_WIDTH-1 : COL_WIDTH];
                        A[2]  <= addr[ROW_WIDTH+COL_WIDTH-1 : COL_WIDTH];
                        A[3]  <= addr[ROW_WIDTH+COL_WIDTH-1 : COL_WIDTH];
                        addr_q    <= addr;
                        open_bank <= addr[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        din64_q   <= din64;
                        cycle     <= 5'd1;
                        busy      <= 1'b1;
                        if (rd) begin
                            state    <= READ;
                            dqs_hold <= 1'b1;
                        end else if (wr) begin
                            state    <= WRITE;
                        end else begin
                            ras_cnt  <= 3'd1; // ACTIVATE on c0.s2 -> ras_cnt reaches 4 at c4 (16 nCK = 40 ns > tRAS)
                            state    <= ACT_WAIT;
                        end
                    end else if (refresh) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_AutoRefresh;
                        state <= REFRESH;
                        cycle <= 5'd1;
                        busy  <= 1'b1;
                    end
                end

                // ---------------------------------------------------------
                // Split ACTIVATE wait -> ROW_OPEN (tRCD = 6 nCK = 1.5 pclk)
                // ---------------------------------------------------------
                ACT_WAIT: begin
                    // ACTIVATE was on slot 2 of cycle 0. At cycle 2 (8 nCK),
                    // tRCD=6 nCK is satisfied and rd_open can fire on slot 2.
                    if (ras_cnt != 3'd4)
                        ras_cnt <= ras_cnt + 3'd1;
                    if (cycle == 5'd1) begin
                        busy  <= 1'b0;
                        state <= ROW_OPEN;
                    end
                end

                // ---------------------------------------------------------
                // ROW_OPEN: bank/row is open; accept rd_open or pre (tRAS-safe)
                // ---------------------------------------------------------
                ROW_OPEN: begin
                    if (ras_cnt != 3'd4)
                        ras_cnt <= ras_cnt + 3'd1;
                    if (rd_open) begin
                        // Issue lower-32b READ on slot 2 (drive A/BA across all 4 NOP-padded slots)
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_Read;
                        BA[0] <= open_bank; BA[1] <= open_bank; BA[2] <= open_bank; BA[3] <= open_bank;
                        A[0]  <= {1'b1, 1'b0, 1'b0, addr[COL_WIDTH-1:0]};
                        A[1]  <= {1'b1, 1'b0, 1'b0, addr[COL_WIDTH-1:0]};
                        A[2]  <= {1'b1, 1'b0, 1'b0, addr[COL_WIDTH-1:0]};
                        A[3]  <= {1'b1, 1'b0, 1'b0, addr[COL_WIDTH-1:0]};
                        addr_q           <= addr;
                        rd_open_auto_pre <= auto_pre;
                        dqs_hold         <= 1'b1;
                        busy             <= 1'b1;
                        cycle            <= 5'd1;
                        state            <= READ_OPEN;
                    end else if (pre) begin
                        busy <= 1'b1;
                        if (ras_cnt >= 3'd4) begin
                            {nRAS[2], nCAS[2], nWE[2]} <= CMD_PreCharge;
                            BA[0] <= open_bank; BA[1] <= open_bank; BA[2] <= open_bank; BA[3] <= open_bank;
                            A[0][10] <= 1'b0; A[1][10] <= 1'b0; A[2][10] <= 1'b0; A[3][10] <= 1'b0;
                            cycle <= 5'd1;
                            state <= PRE_WAIT;
                        end else begin
                            // Defer PRECHARGE until tRAS (16 nCK = 40 ns) is satisfied
                            state <= PRE_HOLD;
                        end
                    end
                end

                // ---------------------------------------------------------
                // PRE_HOLD: wait for tRAS before issuing PRECHARGE on slot 2
                // ---------------------------------------------------------
                PRE_HOLD: begin
                    if (ras_cnt >= 3'd4) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_PreCharge;
                        BA[0] <= open_bank; BA[1] <= open_bank; BA[2] <= open_bank; BA[3] <= open_bank;
                        A[0][10] <= 1'b0; A[1][10] <= 1'b0; A[2][10] <= 1'b0; A[3][10] <= 1'b0;
                        cycle <= 5'd1;
                        state <= PRE_WAIT;
                    end else begin
                        ras_cnt <= ras_cnt + 3'd1;
                    end
                end

                // ---------------------------------------------------------
                // READ_OPEN: back-to-back lower-32b (c0) + upper-32b (c8)
                //            returns full 64 bits in 15 pclk (50+ MB/s)
                // ---------------------------------------------------------
                READ_OPEN: begin
                    if (ras_cnt != 3'd4)
                        ras_cnt <= ras_cnt + 3'd1;
                    if (cycle == 5'd1 || cycle == 5'd9) begin
                        dqs_hold <= 1'b1;
                    end
                    if (cycle == 5'd7) begin
                        data_ready_lo <= 1'b1;
                    end
                    if (cycle == 5'd8) begin
                        dout64_lo <= {dq_in[1], dq_in[0]};
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_Read;
                        BA[0] <= open_bank; BA[1] <= open_bank; BA[2] <= open_bank; BA[3] <= open_bank;
                        A[0]  <= {1'b1, 1'b0, rd_open_auto_pre, addr_q[COL_WIDTH-1:2], 2'b10};
                        A[1]  <= {1'b1, 1'b0, rd_open_auto_pre, addr_q[COL_WIDTH-1:2], 2'b10};
                        A[2]  <= {1'b1, 1'b0, rd_open_auto_pre, addr_q[COL_WIDTH-1:2], 2'b10};
                        A[3]  <= {1'b1, 1'b0, rd_open_auto_pre, addr_q[COL_WIDTH-1:2], 2'b10};
                        dqs_hold <= 1'b1;
                    end
                    if (cycle == 5'd15) begin
                        data_ready <= 1'b1;
                        busy       <= 1'b0;
                        state      <= rd_open_auto_pre ? IDLE : ROW_OPEN;
                    end
                end

                PRE_WAIT: begin
                    // tRP = 6 nCK -> 2 pclk cycles
                    if (cycle == 5'd2) begin
                        busy  <= 1'b0;
                        state <= IDLE;
                    end
                end

                // ---------------------------------------------------------
                // Full READ (ACTIVATE on c0.s2 + lower-32b READ on c2.s2 +
                //            upper-32b READ+AP on c9.s2 when wtrain_done)
                // ---------------------------------------------------------
                READ: begin
                    if (cycle == 5'(RCD/4 + 1)) begin // cycle 2 (8 nCK after ACTIVATE)
                        {nRAS[RCD%4], nCAS[RCD%4], nWE[RCD%4]} <= CMD_Read;
                        BA[0] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[1] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[2] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[3] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        A[0]  <= {1'b1, 1'b0, !wtrain_done, addr_q[COL_WIDTH-1:0]};
                        A[1]  <= {1'b1, 1'b0, !wtrain_done, addr_q[COL_WIDTH-1:0]};
                        A[2]  <= {1'b1, 1'b0, !wtrain_done, addr_q[COL_WIDTH-1:0]};
                        A[3]  <= {1'b1, 1'b0, !wtrain_done, addr_q[COL_WIDTH-1:0]};
                        dqs_hold <= 1'b1;
                    end else if (cycle == 5'((RCD + CAS + SERDES)/4 + 2)) begin // cycle 9
                        if (wtrain_done)
                            data_ready_lo <= 1'b1;
                    end else if (cycle == 5'((RCD + CAS + SERDES)/4 + 3)) begin // cycle 10
                        if (wtrain_done) begin
                            dout64_lo <= {dq_in[1], dq_in[0]};
                            {nRAS[RCD%4], nCAS[RCD%4], nWE[RCD%4]} <= CMD_Read;
                            BA[0] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                            BA[1] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                            BA[2] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                            BA[3] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                            A[0]  <= {1'b1, 1'b0, 1'b1, addr_q[COL_WIDTH-1:2], 2'b10};
                            A[1]  <= {1'b1, 1'b0, 1'b1, addr_q[COL_WIDTH-1:2], 2'b10};
                            A[2]  <= {1'b1, 1'b0, 1'b1, addr_q[COL_WIDTH-1:2], 2'b10};
                            A[3]  <= {1'b1, 1'b0, 1'b1, addr_q[COL_WIDTH-1:2], 2'b10};
                            dqs_hold <= 1'b1;
                        end else begin
                            if (wtrain_step == 3'd4) begin
                                wtrain_pass0[0] <= (dq_in[0][7:0]  == (8'h11 ^ {wtrain_tries[2:0], 5'b0}) &&
                                                    dq_in[1][7:0]  == (8'h22 ^ {wtrain_tries[2:0], 5'b0}));
                                wtrain_pass1[0] <= (dq_in[0][15:8] == (8'hA1 ^ {wtrain_tries[2:0], 5'b0}) &&
                                                    dq_in[1][15:8] == (8'hA2 ^ {wtrain_tries[2:0], 5'b0}));
                            end else if (wtrain_step == 3'd5) begin
                                wtrain_pass0[1] <= (dq_in[0][7:0]  == (8'h33 ^ {wtrain_tries[2:0], 5'b0}) &&
                                                    dq_in[1][7:0]  == (8'h44 ^ {wtrain_tries[2:0], 5'b0}));
                                wtrain_pass1[1] <= (dq_in[0][15:8] == (8'hA3 ^ {wtrain_tries[2:0], 5'b0}) &&
                                                    dq_in[1][15:8] == (8'hA4 ^ {wtrain_tries[2:0], 5'b0}));
                            end
                            wtrain_step <= wtrain_step + 3'd1;
                            cycle       <= 5'd0;
                            state       <= WRITE_TRAIN;
                        end
                    end else if (cycle == 5'd11 && wtrain_done) begin
                        dqs_hold <= 1'b1;
                    end else if (cycle == 5'd17 && wtrain_done) begin
                        data_ready <= 1'b1;
                        busy       <= 1'b0;
                        state      <= IDLE;
                    end
                end

                // ---------------------------------------------------------
                // Full WRITE (ACTIVATE on c0.s2 + BC4 16-bit WRITE on c2.s2 + AP)
                // Per-lane write phase (wr_phase0/wr_phase1):
                //   0 = -2 beats (1 tCK early)
                //   1 =  0 beats (nominal DDR3-800)
                //   2 = +2 beats (1 tCK late)
                // ---------------------------------------------------------
                WRITE: begin
                    if (cycle == 5'(RCD/4 + 1)) begin // cycle 2 (8 nCK after ACTIVATE)
                        {nRAS[RCD%4], nCAS[RCD%4], nWE[RCD%4]} <= CMD_Write;
                        BA[0] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[1] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[2] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        BA[3] <= addr_q[ROW_WIDTH+COL_WIDTH+BANK_WIDTH-1 : ROW_WIDTH+COL_WIDTH];
                        A[0]  <= {1'b0, 1'b0, 1'b1, addr_q[COL_WIDTH-1:0]}; // BC4 + auto-precharge
                        A[1]  <= {1'b0, 1'b0, 1'b1, addr_q[COL_WIDTH-1:0]};
                        A[2]  <= {1'b0, 1'b0, 1'b1, addr_q[COL_WIDTH-1:0]};
                        A[3]  <= {1'b0, 1'b0, 1'b1, addr_q[COL_WIDTH-1:0]};
                    end else if (cycle == 5'((RCD + CWL)/4 + 1)) begin // cycle 3
                        // Lane 0 (DQ[7:0], DM[0], DQS[0])
                        if (wr_phase0 == 2'd0) begin
                            dqs_out0       <= 8'b1111_1010;
                            dqs_oen0       <= 4'b1100;
                            dq_out[4][7:0] <= 8'd0;
                            dq_out[5][7:0] <= din64_q[7:0];
                            dq_out[6][7:0] <= din64_q[23:16];
                            dq_out[7][7:0] <= din64_q[39:32];
                            dq_oen0        <= 4'b1100;
                            dm_out0[5]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                            dm_out0[6]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out0[7]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                        end else if (wr_phase0 == 2'd1) begin
                            dqs_out0       <= 8'b1111_1110;
                            dqs_oen0       <= 4'b1110;
                            dq_out[4][7:0] <= 8'd0;
                            dq_out[5][7:0] <= 8'd0;
                            dq_out[6][7:0] <= 8'd0;
                            dq_out[7][7:0] <= din64_q[7:0];
                            dq_oen0        <= 4'b1100;
                            dm_out0[7]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                        end else begin
                            dqs_out0       <= 8'b1111_1111;
                            dqs_oen0       <= 4'b1111;
                            dq_out[6][7:0] <= 8'd0;
                            dq_out[7][7:0] <= 8'd0;
                            dq_oen0        <= 4'b1110;
                        end

                        // Lane 1 (DQ[15:8], DM[1], DQS[1])
                        if (wr_phase1 == 2'd0) begin
                            dqs_out1        <= 8'b1111_1010;
                            dqs_oen1        <= 4'b1100;
                            dq_out[4][15:8] <= 8'd0;
                            dq_out[5][15:8] <= din64_q[15:8];
                            dq_out[6][15:8] <= din64_q[31:24];
                            dq_out[7][15:8] <= din64_q[47:40];
                            dq_oen1         <= 4'b1100;
                            dm_out1[5]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                            dm_out1[6]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out1[7]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                        end else if (wr_phase1 == 2'd1) begin
                            dqs_out1        <= 8'b1111_1110;
                            dqs_oen1        <= 4'b1110;
                            dq_out[4][15:8] <= 8'd0;
                            dq_out[5][15:8] <= 8'd0;
                            dq_out[6][15:8] <= 8'd0;
                            dq_out[7][15:8] <= din64_q[15:8];
                            dq_oen1         <= 4'b1100;
                            dm_out1[7]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                        end else begin
                            dqs_out1        <= 8'b1111_1111;
                            dqs_oen1        <= 4'b1111;
                            dq_out[6][15:8] <= 8'd0;
                            dq_out[7][15:8] <= 8'd0;
                            dq_oen1         <= 4'b1110;
                        end
                    end else if (cycle == 5'((RCD + CWL)/4 + 2)) begin // cycle 4
                        // Lane 0
                        if (wr_phase0 == 2'd0) begin
                            dqs_out0       <= 8'b1000_0000;
                            dqs_oen0       <= 4'b0111;
                            dq_out[0][7:0] <= din64_q[55:48];
                            dq_out[1][7:0] <= 8'd0;
                            dq_out[2][7:0] <= 8'd0;
                            dq_out[3][7:0] <= 8'd0;
                            dq_oen0        <= 4'b0011;
                            dm_out0[0]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end else if (wr_phase0 == 2'd1) begin
                            dqs_out0       <= 8'b1010_0000;
                            dqs_oen0       <= 4'b0011;
                            dq_out[0][7:0] <= din64_q[23:16];
                            dq_out[1][7:0] <= din64_q[39:32];
                            dq_out[2][7:0] <= din64_q[55:48];
                            dq_out[3][7:0] <= 8'd0;
                            dq_oen0        <= 4'b0011;
                            dm_out0[0]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out0[1]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                            dm_out0[2]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end else begin
                            dqs_out0       <= 8'b1010_1000;
                            dqs_oen0       <= 4'b0001;
                            dq_out[0][7:0] <= 8'd0;
                            dq_out[1][7:0] <= din64_q[7:0];
                            dq_out[2][7:0] <= din64_q[23:16];
                            dq_out[3][7:0] <= din64_q[39:32];
                            dq_out[4][7:0] <= din64_q[55:48];
                            dq_out[5][7:0] <= 8'd0;
                            dq_out[6][7:0] <= 8'd0;
                            dq_oen0        <= 4'b0001;
                            dm_out0[1]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                            dm_out0[2]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out0[3]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                            dm_out0[4]     <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end

                        // Lane 1
                        if (wr_phase1 == 2'd0) begin
                            dqs_out1        <= 8'b1000_0000;
                            dqs_oen1        <= 4'b0111;
                            dq_out[0][15:8] <= din64_q[63:56];
                            dq_out[1][15:8] <= 8'd0;
                            dq_out[2][15:8] <= 8'd0;
                            dq_out[3][15:8] <= 8'd0;
                            dq_oen1         <= 4'b0011;
                            dm_out1[0]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end else if (wr_phase1 == 2'd1) begin
                            dqs_out1        <= 8'b1010_0000;
                            dqs_oen1        <= 4'b0011;
                            dq_out[0][15:8] <= din64_q[31:24];
                            dq_out[1][15:8] <= din64_q[47:40];
                            dq_out[2][15:8] <= din64_q[63:56];
                            dq_out[3][15:8] <= 8'd0;
                            dq_oen1         <= 4'b0011;
                            dm_out1[0]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out1[1]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                            dm_out1[2]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end else begin
                            dqs_out1        <= 8'b1010_1000;
                            dqs_oen1        <= 4'b0001;
                            dq_out[0][15:8] <= 8'd0;
                            dq_out[1][15:8] <= din64_q[15:8];
                            dq_out[2][15:8] <= din64_q[31:24];
                            dq_out[3][15:8] <= din64_q[47:40];
                            dq_out[4][15:8] <= din64_q[63:56];
                            dq_out[5][15:8] <= 8'd0;
                            dq_out[6][15:8] <= 8'd0;
                            dq_oen1         <= 4'b0001;
                            dm_out1[1]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b00);
                            dm_out1[2]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b01);
                            dm_out1[3]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b10);
                            dm_out1[4]      <= wtrain_done ? 1'b0 : !(addr_q[1:0] == 2'b11);
                        end
                    end else if (cycle == 5'd7) begin // 28 nCK -> full tWR+tRP margin
                        if (wtrain_done) begin
                            busy  <= 1'b0;
                            state <= IDLE;
                        end else begin
                            wtrain_step <= wtrain_step + 3'd1;
                            cycle       <= 5'd0;
                            state       <= WRITE_TRAIN;
                        end
                    end
                end

                // ---------------------------------------------------------
                // AUTO REFRESH (tRFC = 120 ns = 12 pclk)
                // ---------------------------------------------------------
                REFRESH: begin
                    if (cycle == 5'(RFC/4)) begin // cycle 12
                        busy  <= 1'b0;
                        state <= IDLE;
                    end
                end

                // ---------------------------------------------------------
                // Write Leveling (independent per byte lane, WLEVEL_COUNT=8)
                // ---------------------------------------------------------
                WRITE_LEVELING: begin
                    if (cycle == 5'd0) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR1 | 16'h0084; {BA[1], A[1][12:0]} <= MR1 | 16'h0084;
                        {BA[2], A[2][12:0]} <= MR1 | 16'h0084; {BA[3], A[3][12:0]} <= MR1 | 16'h0084;
                        wlevel_done0 <= 1'b0;
                        wlevel_done1 <= 1'b0;
                        wlevel_cnt0  <= 4'd0;
                        wlevel_cnt1  <= 4'd0;
                        wstep_lane0  <= 8'd0;
                        wstep_lane1  <= 8'd0;
                    end else if (cycle == 5'(WLMRD/4 - 1) ||
                                 (cycle >= 5'(WLMRD/4 + 1) && cycle <= 5'(WLMRD/4 + 5))) begin
                        dqs_out0 <= 8'b0;
                        dqs_out1 <= 8'b0;
                        dqs_oen0 <= 4'b0;
                        dqs_oen1 <= 4'b0;
                    end else if (cycle == 5'(WLMRD/4)) begin
                        dqs_out0 <= 8'b1010_1010;
                        dqs_out1 <= 8'b1010_1010;
                        dqs_oen0 <= 4'b0;
                        dqs_oen1 <= 4'b0;
                    end else if (cycle == 5'(WLMRD/4 + 6)) begin
                        dqs_out0 <= 8'b0;
                        dqs_out1 <= 8'b0;
                        dqs_oen0 <= 4'b0;
                        dqs_oen1 <= 4'b0;
                        if (!wlevel_done0) begin
                            if (~DDR3_DQ[0]) begin
                                wstep_lane0 <= wstep_lane0 + 8'd1;
                                wlevel_cnt0 <= 4'd0;
                            end else if (wlevel_cnt0 == 4'(WLEVEL_COUNT - 1)) begin
                                wlevel_done0 <= 1'b1;
                            end else begin
                                wlevel_cnt0 <= wlevel_cnt0 + 4'd1;
                            end
                        end
                        if (!wlevel_done1) begin
                            if (~DDR3_DQ[8]) begin
                                wstep_lane1 <= wstep_lane1 + 8'd1;
                                wlevel_cnt1 <= 4'd0;
                            end else if (wlevel_cnt1 == 4'(WLEVEL_COUNT - 1)) begin
                                wlevel_done1 <= 1'b1;
                            end else begin
                                wlevel_cnt1 <= wlevel_cnt1 + 4'd1;
                            end
                        end
                        if ((wlevel_done0 || (DDR3_DQ[0] && wlevel_cnt0 == 4'(WLEVEL_COUNT - 1))) &&
                            (wlevel_done1 || (DDR3_DQ[8] && wlevel_cnt1 == 4'(WLEVEL_COUNT - 1)))) begin
                            wlevel_done <= 1'b1;
                            {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                            {BA[0], A[0][12:0]} <= MR1; {BA[1], A[1][12:0]} <= MR1;
                            {BA[2], A[2][12:0]} <= MR1; {BA[3], A[3][12:0]} <= MR1;
                        end else begin
                            cycle <= 5'(WLMRD/4 - 1);
                        end
                    end else if (cycle == 5'((WLMRD + MRD)/4 + 6)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_SetModeReg;
                        {BA[0], A[0][12:0]} <= MR2_RTT_WR; {BA[1], A[1][12:0]} <= MR2_RTT_WR;
                        {BA[2], A[2][12:0]} <= MR2_RTT_WR; {BA[3], A[3][12:0]} <= MR2_RTT_WR;
                    end else if (cycle == 5'((WLMRD + MRD + MOD)/4 + 6)) begin
                        state <= READ_CALIB;
                        cycle <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // Read Calibration (independent per DQS byte lane)
                // ---------------------------------------------------------
                READ_CALIB: begin
                    if (cycle == 5'd0) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_BankActivate;
                        BA[0] <= 3'd0; BA[1] <= 3'd0; BA[2] <= 3'd0; BA[3] <= 3'd0;
                        A[0]  <= {ROW_WIDTH{1'b0}}; A[1] <= {ROW_WIDTH{1'b0}};
                        A[2]  <= {ROW_WIDTH{1'b0}}; A[3] <= {ROW_WIDTH{1'b0}};
                        rcalib_done0 <= 1'b0;
                        rcalib_done1 <= 1'b0;
                        rcalib_cnt0  <= 4'd0;
                        rcalib_cnt1  <= 4'd0;
`ifdef SIM
                        rclkpos0 <= 2'd1; rclksel0 <= 3'd6;
                        rclkpos1 <= 2'd1; rclksel1 <= 3'd6;
`endif
                    end else if (cycle == 5'(RCD/4 + 1)) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_Read;
                        A[0] <= 13'h1000; A[1] <= 13'h1000; A[2] <= 13'h1000; A[3] <= 13'h1000; // BL8, col 0
                    end else if (cycle == 5'(RCD/4 + 11)) begin
                        if (!rcalib_done0) begin
                            if (!rburst_seen[0]) begin
                                rclksel0    <= rclksel0 + 3'd1;
                                rclkpos0    <= (rclksel0 == 3'd7) ? (rclkpos0 + 2'd1) : rclkpos0;
                                rcalib_cnt0 <= 4'd0;
                            end else if (rcalib_cnt0 == 4'(RCALIB_COUNT - 1)) begin
                                rcalib_done0 <= 1'b1;
                            end else begin
                                rcalib_cnt0 <= rcalib_cnt0 + 4'd1;
                            end
                        end
                        if (!rcalib_done1) begin
                            if (!rburst_seen[1]) begin
                                rclksel1    <= rclksel1 + 3'd1;
                                rclkpos1    <= (rclksel1 == 3'd7) ? (rclkpos1 + 2'd1) : rclkpos1;
                                rcalib_cnt1 <= 4'd0;
                            end else if (rcalib_cnt1 == 4'(RCALIB_COUNT - 1)) begin
                                rcalib_done1 <= 1'b1;
                            end else begin
                                rcalib_cnt1 <= rcalib_cnt1 + 4'd1;
                            end
                        end
                        if ((rcalib_done0 || (rburst_seen[0] && rcalib_cnt0 == 4'(RCALIB_COUNT - 1))) &&
                            (rcalib_done1 || (rburst_seen[1] && rcalib_cnt1 == 4'(RCALIB_COUNT - 1)))) begin
                            rcalib_done <= 1'b1;
                            {nRAS[2], nCAS[2], nWE[2]} <= CMD_PreCharge;
                            BA[0] <= 3'd0; BA[1] <= 3'd0; BA[2] <= 3'd0; BA[3] <= 3'd0;
                            A[0]  <= {ROW_WIDTH{1'b0}}; A[1] <= {ROW_WIDTH{1'b0}};
                            A[2]  <= {ROW_WIDTH{1'b0}}; A[3] <= {ROW_WIDTH{1'b0}};
                        end else begin
                            cycle <= 5'(RCD/4 + 1);
                        end
                    end else if (cycle == 5'(RCD/4 + 11 + RP/4 + 1)) begin
`ifdef SIM
                        wtrain_ok0  <= 1'b1;
                        wtrain_ok1  <= 1'b1;
                        wtrain_done <= 1'b1;
                        busy        <= 1'b0;
                        state       <= IDLE;
`else
                        wtrain_step  <= 3'd0;
                        wtrain_pass0 <= 2'd0;
                        wtrain_pass1 <= 2'd0;
                        wtrain_tries <= 4'd0;
                        wr_phase0    <= 2'd1;
                        wr_phase1    <= 2'd0;
                        cycle        <= 5'd0;
                        state        <= WRITE_TRAIN;
`endif
                    end
                end

                // ---------------------------------------------------------
                // Per-lane write phase auto-training (fail-closed, fresh
                // pattern per try, single 64-bit BL8 readback verification)
                // ---------------------------------------------------------
                WRITE_TRAIN: begin
                    if (wtrain_step <= 3'd3) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_BankActivate;
                        BA[0] <= 3'd0; BA[1] <= 3'd0; BA[2] <= 3'd0; BA[3] <= 3'd0;
                        A[0]  <= {ROW_WIDTH{1'b0}}; A[1] <= {ROW_WIDTH{1'b0}};
                        A[2]  <= {ROW_WIDTH{1'b0}}; A[3] <= {ROW_WIDTH{1'b0}};
                        addr_q <= {24'd0, wtrain_step[1:0]};
                        case (wtrain_step[1:0])
                            2'd0: din64_q <= {4{8'hA1 ^ {wtrain_tries[2:0], 5'b0}, 8'h11 ^ {wtrain_tries[2:0], 5'b0}}};
                            2'd1: din64_q <= {4{8'hA2 ^ {wtrain_tries[2:0], 5'b0}, 8'h22 ^ {wtrain_tries[2:0], 5'b0}}};
                            2'd2: din64_q <= {4{8'hA3 ^ {wtrain_tries[2:0], 5'b0}, 8'h33 ^ {wtrain_tries[2:0], 5'b0}}};
                            2'd3: din64_q <= {4{8'hA4 ^ {wtrain_tries[2:0], 5'b0}, 8'h44 ^ {wtrain_tries[2:0], 5'b0}}};
                        endcase
                        cycle <= 5'd1;
                        state <= WRITE;
                    end else if (wtrain_step == 3'd4 || wtrain_step == 3'd5) begin
                        {nRAS[2], nCAS[2], nWE[2]} <= CMD_BankActivate;
                        BA[0] <= 3'd0; BA[1] <= 3'd0; BA[2] <= 3'd0; BA[3] <= 3'd0;
                        A[0]  <= {ROW_WIDTH{1'b0}}; A[1] <= {ROW_WIDTH{1'b0}};
                        A[2]  <= {ROW_WIDTH{1'b0}}; A[3] <= {ROW_WIDTH{1'b0}};
                        addr_q   <= (wtrain_step == 3'd4) ? 26'd0 : 26'd2;
                        dqs_hold <= 1'b1;
                        cycle    <= 5'd1;
                        state    <= READ;
                    end else begin
                        if (wtrain_pass0 == 2'b11 && wtrain_pass1 == 2'b11) begin
                            wtrain_ok0  <= 1'b1;
                            wtrain_ok1  <= 1'b1;
                            wtrain_done <= 1'b1;
                            busy        <= 1'b0;
                            state       <= IDLE;
                        end else if (wtrain_tries == 4'd8) begin
                            // Fail closed: keep busy=1 and init_done=0
                            wtrain_ok0  <= (wtrain_pass0 == 2'b11);
                            wtrain_ok1  <= (wtrain_pass1 == 2'b11);
                            wtrain_done <= 1'b1;
                            busy        <= 1'b1;
                        end else begin
                            if (wtrain_pass0 != 2'b11)
                                wr_phase0 <= (wr_phase0 == 2'd2) ? 2'd0 : (wr_phase0 + 2'd1);
                            if (wtrain_pass1 != 2'b11)
                                wr_phase1 <= (wr_phase1 == 2'd2) ? 2'd0 : (wr_phase1 + 2'd1);
                            wtrain_tries <= wtrain_tries + 4'd1;
                            wtrain_pass0 <= 2'd0;
                            wtrain_pass1 <= 2'd0;
                            wtrain_step  <= 3'd0;
                        end
                    end
                end

                default: state <= RST_WAIT;
            endcase
        end else begin
            busy          <= 1'b1;
            data_ready_lo <= 1'b0;
            data_ready    <= 1'b0;
            DDR3_CKE     <= 1'b0;
            {nRAS[0], nCAS[0], nWE[0]} <= CMD_NOP;
            {nRAS[1], nCAS[1], nWE[1]} <= CMD_NOP;
            {nRAS[2], nCAS[2], nWE[2]} <= CMD_NOP;
            {nRAS[3], nCAS[3], nWE[3]} <= CMD_NOP;
`ifdef SIM
            tick_counter <= 17'd1;
`else
            tick_counter <= 17'd60_000;
`endif
            tick         <= 1'b0;
            cycle        <= 5'd0;
            ras_cnt      <= 3'd0;
            wlevel_done  <= 1'b0;
            wlevel_done0 <= 1'b0;
            wlevel_done1 <= 1'b0;
            wlevel_cnt0  <= 4'd0;
            wlevel_cnt1  <= 4'd0;
            wstep_lane0  <= 8'd0;
            wstep_lane1  <= 8'd0;
            wr_phase0    <= 2'd1;
            wr_phase1    <= 2'd0;
            wtrain_done  <= 1'b0;
            wtrain_ok0   <= 1'b0;
            wtrain_ok1   <= 1'b0;
            wtrain_step  <= 3'd0;
            wtrain_pass0 <= 2'd0;
            wtrain_pass1 <= 2'd0;
            wtrain_tries <= 4'd0;
            rcalib_done  <= 1'b0;
            rcalib_done0 <= 1'b0;
            rcalib_done1 <= 1'b0;
            rcalib_cnt0  <= 4'd0;
            rcalib_cnt1  <= 4'd0;
            rclkpos0     <= 2'd0;
            rclkpos1     <= 2'd0;
            rclksel0     <= 3'd0;
            rclksel1     <= 3'd0;
            resetn_delay <= 1'b0;
            state        <= RST_WAIT;
        end
    end

    // Monitor rburst pulses during read calibration
    always @(posedge pclk) begin
        if (~rst_lock_n) begin
            rburst_seen <= 2'b0;
        end else if (state == READ_CALIB && cycle == 5'(RCD/4 + 1)) begin
            rburst_seen <= 2'b0;
        end else begin
            if (rburst[0]) rburst_seen[0] <= 1'b1;
            if (rburst[1]) rburst_seen[1] <= 1'b1;
        end
    end

    // DQS READ gate pulses (per-lane aligned for READ [c2 & c10], READ_OPEN [c0 & c8], READ_CALIB [c2])
    always @(posedge pclk) begin
        dqs_read0 <= 4'b0;
        dqs_read1 <= 4'b0;
        if (state == READ && (cycle == 5'(rclkpos0 + RCD/4 + 2) ||
                              (wtrain_done && cycle == 5'(rclkpos0 + RCD/4 + 10))))
            dqs_read0 <= 4'b1111;
        else if (state == READ_CALIB && cycle == 5'(rclkpos0 + RCD/4 + 2))
            dqs_read0 <= 4'b1111;
        else if (state == READ_OPEN && (cycle == 5'(rclkpos0 + 1) || cycle == 5'(rclkpos0 + 9)))
            dqs_read0 <= 4'b1111;

        if (state == READ && (cycle == 5'(rclkpos1 + RCD/4 + 2) ||
                              (wtrain_done && cycle == 5'(rclkpos1 + RCD/4 + 10))))
            dqs_read1 <= 4'b1111;
        else if (state == READ_CALIB && cycle == 5'(rclkpos1 + RCD/4 + 2))
            dqs_read1 <= 4'b1111;
        else if (state == READ_OPEN && (cycle == 5'(rclkpos1 + 1) || cycle == 5'(rclkpos1 + 9)))
            dqs_read1 <= 4'b1111;
    end

    // -------------------------------------------------------------------------
    // Gowin GW2A-18C SERDES IOLOGIC for DDR3
    // -------------------------------------------------------------------------
    wire [7:0] dllstep;

`ifdef SIM
    assign dllstep = 8'd25;
    assign dlllock = 1'b1;
`else
    DLL #(
        .SCAL_EN("true"),
        .CODESCAL("101")
    ) dll (
        .CLKIN(fclk),
        .RESET(~resetn),
        .STOP(1'b0),
        .UPDNCNTL(1'b0),
        .STEP(dllstep),
        .LOCK(dlllock)
    );
`endif

    wire [2:0] dqs_waddr [0:1];
    wire [2:0] dqs_raddr [0:1];
    wire       clk_dqsr    [0:1];
    wire       clk_dqsw    [0:1];
    wire       clk_dqsw270 [0:1];

    // Shift Lane 1 DQSR90 read strobe into the center of the DQ[15] eye (10 distinct
    // RMOVE pulses, RDIR=1) after READ_CALIB to compensate Tang Primer 20K Lane 1 skew/SSO;
    // Lane 0 stays at nominal DLLSTEP (RLOADN=0).
    reg        dqs1_rloadn   = 1'b0;
    reg        dqs1_rmove    = 1'b0;
    reg  [4:0] dqs1_rcal_cnt = 5'd0;
    always @(posedge pclk) begin
        if (serdes_rst || !rcalib_done) begin
            dqs1_rloadn   <= 1'b0;
            dqs1_rmove    <= 1'b0;
            dqs1_rcal_cnt <= 5'd0;
        end else if (dqs1_rcal_cnt == 5'd0) begin
            dqs1_rloadn   <= 1'b1; // Release load 1 cycle before stepping
            dqs1_rmove    <= 1'b0;
            dqs1_rcal_cnt <= 5'd1;
        end else if (dqs1_rcal_cnt <= 5'd20) begin
            dqs1_rloadn   <= 1'b1;
            dqs1_rmove    <= dqs1_rcal_cnt[0]; // 10 distinct 1-cycle RMOVE pulses (RDIR=1)
            dqs1_rcal_cnt <= dqs1_rcal_cnt + 5'd1;
        end else begin
            dqs1_rloadn   <= 1'b1;
            dqs1_rmove    <= 1'b0;
        end
    end

    genvar i0, i1, i2, i3, i4;
    generate
        for (i0 = 0; i0 < 2; i0 = i0 + 1) begin : gen_dqs_controller
            DQS #(
                .DQS_MODE("X4"),
                .HWL("false")
            ) u_dqs (
                .FCLK(fclk_top),
                .PCLK(pclk),
                .DQSIN(DDR3_DQS[i0]),
                .RESET(serdes_rst),
                .HOLD(dqs_hold),
                .RLOADN(i0 == 1 ? dqs1_rloadn : 1'b0),
                .WLOADN(1'b0),
                .RMOVE(i0 == 1 ? dqs1_rmove : 1'b0),
                .RDIR(1'b1),
                .WMOVE(1'b0),
                .DLLSTEP(dllstep),
                .WSTEP(i0 == 0 ? wstep_lane0 : wstep_lane1),
                .RCLKSEL(i0 == 0 ? rclksel0 : rclksel1),
                .READ(i0 == 0 ? dqs_read0 : dqs_read1),
                .DQSR90(clk_dqsr[i0]),
                .WPOINT(dqs_waddr[i0]),
                .RPOINT(dqs_raddr[i0]),
                .DQSW0(clk_dqsw[i0]),
                .DQSW270(clk_dqsw270[i0]),
                .RBURST(rburst[i0])
            );
        end
    endgenerate

    wire [15:0] dq_buf, dq_buf_oen;
    generate
        for (i1 = 0; i1 < 16; i1 = i1 + 1) begin : gen_dq
            OSER8_MEM #(.TCLK_SOURCE("DQSW270")) oser_dq (
                .D0(dq_out[0][i1]), .D1(dq_out[1][i1]), .D2(dq_out[2][i1]), .D3(dq_out[3][i1]),
                .D4(dq_out[4][i1]), .D5(dq_out[5][i1]), .D6(dq_out[6][i1]), .D7(dq_out[7][i1]),
                .TX0(i1 < 8 ? dq_oen0[0] : dq_oen1[0]),
                .TX1(i1 < 8 ? dq_oen0[1] : dq_oen1[1]),
                .TX2(i1 < 8 ? dq_oen0[2] : dq_oen1[2]),
                .TX3(i1 < 8 ? dq_oen0[3] : dq_oen1[3]),
                .FCLK(fclk_top), .PCLK(pclk), .TCLK(clk_dqsw270[i1/8]),
                .RESET(serdes_rst),
                .Q0(dq_buf[i1]), .Q1(dq_buf_oen[i1])
            );
            assign DDR3_DQ[i1] = dq_buf_oen[i1] ? 1'bz : dq_buf[i1];

            IDES8_MEM iser_dq (
                .D(DDR3_DQ[i1]), .ICLK(clk_dqsr[i1/8]), .FCLK(fclk_top), .PCLK(pclk),
                .CALIB(1'b0), .RESET(serdes_rst),
                .Q0(dq_in[0][i1]), .Q1(dq_in[1][i1]), .Q2(dq_in[2][i1]), .Q3(dq_in[3][i1]),
                .Q4(dq_in[4][i1]), .Q5(dq_in[5][i1]), .Q6(dq_in[6][i1]), .Q7(dq_in[7][i1]),
                .WADDR(dqs_waddr[i1/8]), .RADDR(dqs_raddr[i1/8])
            );
        end
    endgenerate

    wire [1:0] dqs_buf, dqs_buf_oen;
    generate
        for (i2 = 0; i2 < 2; i2 = i2 + 1) begin : gen_dqs
            OSER8_MEM oser_dqs (
                .D0(i2 == 0 ? dqs_out0[0] : dqs_out1[0]),
                .D1(i2 == 0 ? dqs_out0[1] : dqs_out1[1]),
                .D2(i2 == 0 ? dqs_out0[2] : dqs_out1[2]),
                .D3(i2 == 0 ? dqs_out0[3] : dqs_out1[3]),
                .D4(i2 == 0 ? dqs_out0[4] : dqs_out1[4]),
                .D5(i2 == 0 ? dqs_out0[5] : dqs_out1[5]),
                .D6(i2 == 0 ? dqs_out0[6] : dqs_out1[6]),
                .D7(i2 == 0 ? dqs_out0[7] : dqs_out1[7]),
                .TX0(i2 == 0 ? dqs_oen0[0] : dqs_oen1[0]),
                .TX1(i2 == 0 ? dqs_oen0[1] : dqs_oen1[1]),
                .TX2(i2 == 0 ? dqs_oen0[2] : dqs_oen1[2]),
                .TX3(i2 == 0 ? dqs_oen0[3] : dqs_oen1[3]),
                .FCLK(fclk_top), .PCLK(pclk), .TCLK(clk_dqsw[i2]), .RESET(serdes_rst),
                .Q0(dqs_buf[i2]), .Q1(dqs_buf_oen[i2])
            );
            assign DDR3_DQS[i2] = dqs_buf_oen[i2] ? 1'bz : dqs_buf[i2];

            OSER8_MEM #(.TCLK_SOURCE("DQSW270")) oser_dm (
                .D0(i2 == 0 ? dm_out0[0] : dm_out1[0]),
                .D1(i2 == 0 ? dm_out0[1] : dm_out1[1]),
                .D2(i2 == 0 ? dm_out0[2] : dm_out1[2]),
                .D3(i2 == 0 ? dm_out0[3] : dm_out1[3]),
                .D4(i2 == 0 ? dm_out0[4] : dm_out1[4]),
                .D5(i2 == 0 ? dm_out0[5] : dm_out1[5]),
                .D6(i2 == 0 ? dm_out0[6] : dm_out1[6]),
                .D7(i2 == 0 ? dm_out0[7] : dm_out1[7]),
                .FCLK(fclk_top), .PCLK(pclk), .TCLK(clk_dqsw270[i2]), .RESET(serdes_rst),
                .Q0(DDR3_DM[i2])
            );
        end
    endgenerate

    OSER8 oser_nras (
        .D0(nRAS[0]), .D1(nRAS[0]), .D2(nRAS[1]), .D3(nRAS[1]),
        .D4(nRAS[2]), .D5(nRAS[2]), .D6(nRAS[3]), .D7(nRAS[3]),
        .FCLK(fclk_top), .PCLK(pclk), .RESET(serdes_rst), .Q0(DDR3_nRAS)
    );
    OSER8 oser_ncas (
        .D0(nCAS[0]), .D1(nCAS[0]), .D2(nCAS[1]), .D3(nCAS[1]),
        .D4(nCAS[2]), .D5(nCAS[2]), .D6(nCAS[3]), .D7(nCAS[3]),
        .FCLK(fclk_top), .PCLK(pclk), .RESET(serdes_rst), .Q0(DDR3_nCAS)
    );
    OSER8 oser_nwe (
        .D0(nWE[0]), .D1(nWE[0]), .D2(nWE[1]), .D3(nWE[1]),
        .D4(nWE[2]), .D5(nWE[2]), .D6(nWE[3]), .D7(nWE[3]),
        .FCLK(fclk_top), .PCLK(pclk), .RESET(serdes_rst), .Q0(DDR3_nWE)
    );

    generate
        for (i3 = 0; i3 < ROW_WIDTH; i3 = i3 + 1) begin : gen_a
            OSER8 oser_a (
                .D0(A[0][i3]), .D1(A[0][i3]), .D2(A[1][i3]), .D3(A[1][i3]),
                .D4(A[2][i3]), .D5(A[2][i3]), .D6(A[3][i3]), .D7(A[3][i3]),
                .FCLK((i3 == 0 || i3 == 3 || i3 == 4 || i3 == 5 || i3 == 7 || i3 == 9 || i3 == 11) ? fclk_left : fclk_top),
                .PCLK(pclk), .RESET(serdes_rst), .Q0(DDR3_A[i3])
            );
        end
    endgenerate

    generate
        for (i4 = 0; i4 < 3; i4 = i4 + 1) begin : gen_ba
            OSER8 oser_ba (
                .D0(BA[0][i4]), .D1(BA[0][i4]), .D2(BA[1][i4]), .D3(BA[1][i4]),
                .D4(BA[2][i4]), .D5(BA[2][i4]), .D6(BA[3][i4]), .D7(BA[3][i4]),
                .FCLK(fclk_top), .PCLK(pclk), .RESET(serdes_rst), .Q0(DDR3_BA[i4])
            );
        end
    endgenerate
endmodule
