# Clock constraints for the open-source flow (Siloom).
#
# PLL outputs are plain frequency targets; there is no phase STA or IO timing,
# so the SDRAM capture and SPI pin timing are not analysed. This is NOT the
# Gowin sign-off model (tangprimer25k.sdc).
# Ideal PLL offsets are SDRAM +7.5 ns, aux +5 ns from clk;
# these are not measured board/pin arrival times.
# See docs/rtl-timing.md for CDC contracts and missing board I/O budgets.
create_clock -name osc_clk -period 20.000 [get_ports {clk_50mhz}]
create_clock -name clk -period 8.333 [get_nets {clk}]
create_clock -name aux_clk -period 8.333 [get_nets {aux_clk}]
create_clock -name sdram_clk -period 8.333 [get_nets {clk_133_sdram}]
create_clock -name spi_clk -period 14.286 [get_ports {spi_clk_pin}]

# SPI and system clocks are unrelated: bound the crossings, as in
# tangprimer25k.sdc.
set_max_delay -from [get_clocks {spi_clk}] -to [get_clocks {clk}] 8.333
set_min_delay -from [get_clocks {spi_clk}] -to [get_clocks {clk}] 0.000
set_max_delay -from [get_clocks {clk}] -to [get_clocks {spi_clk}] 8.333
set_min_delay -from [get_clocks {clk}] -to [get_clocks {spi_clk}] 0.000

# The PLL lock, which holds the reset counter, is asynchronous.
set_false_path -from [get_clocks {osc_clk}] -to [get_regs {top.reset_cnt*}]
