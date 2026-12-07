// Timing constraints for NORbert 20K on Tang Primer 20K (GW2A-18C)
create_clock -name sys_clk  -period 37.037 -waveform {0 18.518} [get_ports {sys_clk}]
// Route for 9.80 ns to leave setup margin at the PLL's 10.044 ns period.
create_clock -name clk      -period 9.80   -waveform {0 4.90}   [get_nets {clk}]
create_clock -name clk_x4   -period 2.511  -waveform {0 1.255}  [get_nets {clk_x4}]
create_clock -name ulpi_clk -period 16.667 -waveform {0 8.333}  [get_ports {ulpi_clk}]
create_clock -name eth_ref_clk -period 20.000 -waveform {0 10.000} [get_ports {eth_ref_clk}]
create_clock -name spi_clk  -period 25.000 -waveform {0 12.500} [get_ports {spi_clk_pin}]
create_clock -name sd_clk   -period 20.000 -waveform {0 10.000} [get_ports {sd_clk_pin}]
// The SD pad timing is fixed by placement: the registers that sample and drive
// CMD/DAT are pinned next to their pads in tangprimer20k.cst.  The payloads
// that cross between sd_clk and clk with a synchronized toggle (sd_card slot
// sector/op, logger command fields) are held for many cycles around it.

// Keep RMII RX/TX registers tight to their I/O pads so all lanes sample cleanly
set_input_delay  -clock [get_clocks {eth_ref_clk}] -max 14.0 [get_ports {eth_crs_dv eth_rxd[0] eth_rxd[1] eth_rx_er}]
set_output_delay -clock [get_clocks {eth_ref_clk}] -max 6.0  [get_ports {eth_tx_en eth_txd[0] eth_txd[1]}]

// Note: clk_x4 is a 4x PLL clock feeding SERDES/DLL only; DLL.LOCK -> clk
// is a quasi-static reset/lock path and must not be timed at 2.5 ns.
set_clock_groups -asynchronous \
    -group [get_clocks {sys_clk}] \
    -group [get_clocks {clk}] \
    -group [get_clocks {clk_x4}] \
    -group [get_clocks {ulpi_clk}] \
    -group [get_clocks {eth_ref_clk}] \
    -group [get_clocks {spi_clk}] \
    -group [get_clocks {sd_clk}]
