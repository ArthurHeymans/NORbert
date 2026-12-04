// Timing constraints for NORbert 20K on Tang Primer 20K (GW2A-18C)
create_clock -name sys_clk  -period 37.037 -waveform {0 18.518} [get_ports {sys_clk}]
create_clock -name clk      -period 10.044 -waveform {0 5.022}  [get_nets {clk}]
create_clock -name clk_x4   -period 2.511  -waveform {0 1.255}  [get_nets {clk_x4}]
create_clock -name ulpi_clk -period 16.667 -waveform {0 8.333}  [get_ports {ulpi_clk}]
create_clock -name spi_clk  -period 25.000 -waveform {0 12.500} [get_ports {spi_clk_pin}]

// Note: clk_x4 is a 4x PLL clock feeding SERDES/DLL only; DLL.LOCK -> clk
// is a quasi-static reset/lock path and must not be timed at 2.5 ns.
set_clock_groups -asynchronous \
    -group [get_clocks {sys_clk}] \
    -group [get_clocks {clk}] \
    -group [get_clocks {clk_x4}] \
    -group [get_clocks {ulpi_clk}] \
    -group [get_clocks {spi_clk}]
