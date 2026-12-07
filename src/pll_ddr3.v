// GW2A-18C rPLL for DDR3-800 on Tang Primer 20K (27 MHz input):
//   clkout  = 398.25 MHz (fclk, 4x pclk)
//   clkoutp = 398.25 MHz @ 90 deg (DDR3_CK)
//   clkoutd = 99.5625 MHz (pclk, system & DDR3 controller clock)
//
// Parameters are passed inline (no defparam) for Siloom --sv compatibility.
`default_nettype none

module pll_ddr3 (
    input  wire clkin,
    output wire clkout,
    output wire clkoutp,
    output wire clkoutd,
    output wire lock
);
    wire clkoutd3_o;
    wire gw_gnd = 1'b0;

    rPLL #(
        .FCLKIN("27"),
        .DYN_IDIV_SEL("false"),
        .IDIV_SEL(3),
        .DYN_FBDIV_SEL("false"),
        .FBDIV_SEL(58),
        .DYN_ODIV_SEL("false"),
        .ODIV_SEL(2),
        .PSDA_SEL("0100"),
        .DYN_DA_EN("false"),
        .DUTYDA_SEL("1000"),
        .CLKOUT_FT_DIR(1'b1),
        .CLKOUTP_FT_DIR(1'b1),
        .CLKOUT_DLY_STEP(0),
        .CLKOUTP_DLY_STEP(0),
        .CLKFB_SEL("internal"),
        .CLKOUT_BYPASS("false"),
        .CLKOUTP_BYPASS("false"),
        .CLKOUTD_BYPASS("false"),
        .DYN_SDIV_SEL(4),
        .CLKOUTD_SRC("CLKOUT"),
        .CLKOUTD3_SRC("CLKOUT"),
        .DEVICE("GW2A-18C")
    ) rpll_inst (
        .CLKOUT(clkout),
        .LOCK(lock),
        .CLKOUTP(clkoutp),
        .CLKOUTD(clkoutd),
        .CLKOUTD3(clkoutd3_o),
        .RESET(gw_gnd),
        .RESET_P(gw_gnd),
        .CLKIN(clkin),
        .CLKFB(gw_gnd),
        .FBDSEL({6{gw_gnd}}),
        .IDSEL({6{gw_gnd}}),
        .ODSEL({6{gw_gnd}}),
        .PSDA({4{gw_gnd}}),
        .DUTYDA({4{gw_gnd}}),
        .FDLY({4{gw_gnd}})
    );
endmodule
