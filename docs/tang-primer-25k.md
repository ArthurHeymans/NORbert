# Tang Primer 25K

The Tang Primer 25K build targets the **Sipeed Tang Primer 25K** (Gowin GW5A-LV25MG121) on the Tang Primer 25K Dock ext-board with 64 MiB of dual-chip SDRAM, 2 Mbaud USB-UART, and optional FT2232H FT245 asynchronous FIFO transport.

## Hardware

- [Sipeed Tang Primer 25K](https://wiki.sipeed.com/hardware/en/tang/tang-primer-25k/primer-25k.html) (GW5A-LV25MG121)
- Tang Primer 25K Dock ext-board (SDRAM + BL616 USB-UART/JTAG)
- Optional: FT2232H breakout board (Channel A configured for 245 FIFO mode via `ftdi_eeprom` / FT_PROG)

## SPI Flash Pin Mapping

Exposed on **PMOD 1** in `tangprimer25k.cst` (positions count away from the GND/3V3 pins):

| SPI Signal | FPGA Pin | PMOD 1 position | Notes |
|---|---|---|---|
| `/CS#` | `G11` | top 1 | Chip Select (active-low, pulled up) |
| `SCK` | `D11` | top 2 | SPI Clock (pulled down) |
| `D0/DI` | `B11` | top 3 | IO0: data in, output in dual/quad reads |
| `D1/DO` | `C11` | top 4 | IO1: data out |
| `D2` | `G10` | bottom 1 | IO2 / `/WP` (quad reads) |
| `D3` | `D10` | bottom 2 | IO3 / `/HOLD` (quad reads, hold control) |
| Power det. | `B10` | bottom 3 | Optional; bypassed by default (`BYPASS_POWER_DETECT` in `src/top.v`) |
| Debug | `C10` | bottom 4 | Debug output |
| `GND` / `VCC` | — | 5 / 6 (both rows) | Ground / 3.3 V |

## FT245 Wiring (FT2232H)

Connect FT2232H Channel A (3.3 V LVCMOS) for ~5 MB/s bulk transfers (`spi-flash-tool --ft245`):

| FT2232H Pin | Signal | FPGA Pin | Dock Location (`tangprimer25k.cst`) |
|---|---|---|---|
| AD0–AD3 | `D[0:3]` | `H5, H8, G7, F5` | PMOD 3 top 4, 3, 2, 1 |
| AD4–AD7 | `D[4:7]` | `H7, G8, G5, J5` | PMOD 3 bottom 3, 2, 1, 4 |
| `RXF#` | `ft_rxf_n` | `A11` | PMOD 2 top 1 |
| `TXE#` | `ft_txe_n` | `E11` | PMOD 2 top 2 |
| `RD#` | `ft_rd_n` | `K11` | PMOD 2 top 3 |
| `WR#` | `ft_wr_n` | `L5` | PMOD 2 top 4 |

## Browser JTAG Wiring (External FT2232H)

The Dock's onboard debugger is a BL616, so WebUSB bitstream programming from the browser requires an external FT2232H wired to Dock header **J7** (schematic rev 60033):

| FT2232H Channel A | J7 Pin | Signal |
|---|---|---|
| AD3 / CS | 1 | `TMS` |
| AD1 / DO | 2 | `TDI` |
| AD0 / SK | 3 | `TCK` |
| AD2 / DI | 5 | `TDO` |
| GND | 6 | `GND` |
| VIO reference | 7 | `3.3 V` (reference only, do not power Dock) |
| GND | 8 | `BL616_EN` (disables onboard debugger) |

Leave J7 pin 4 (`+5V`) unconnected.

## Releases & Building

Pre-built bitstreams (`spi_flash.fs` + `SHA256SUMS`) are published on [GitHub Releases](https://github.com/ArthurHeymans/NORbert/releases/latest):

```sh
openFPGALoader -b tangprimer25k spi_flash.fs     # volatile SRAM
openFPGALoader -b tangprimer25k -f spi_flash.fs  # persistent flash
```

Build locally:

```sh
make build        # Gowin IDE (gw_sh)
make build-oss    # experimental open-source Yosys + nextpnr-himbaechel + Apicula
make test-gate    # gate-level simulation of Yosys GW5A netlist
```

See [docs/oss-toolchain.md](oss-toolchain.md) and [docs/rtl-timing.md](rtl-timing.md) for open-source flow caveats and timing contracts.

## SPI Read Performance

Validated in simulation (`make test`, `tests/quad_fast_tb.sv`) across all start offsets 0–7, row/bank crossings, and SDRAM refresh sweeps (120 MHz SDRAM, CL2, one-burst lookahead with ping-pong buffers):

| Command | Mode | Simulated Max (all offsets) | Notes |
|---|---|---|---|
| `0x03` Read | 1-1-1 | 40 MHz | No dummy clocks; hardest first burst |
| `0x0B` Fast Read | 1-1-1 | 70 MHz | 8 dummy clocks |
| `0x3B` Dual Output | 1-1-2 | 50 MHz (spot) | 8 dummy clocks |
| `0xBB` Dual I/O | 1-2-2 | 70 MHz | 4 mode clocks |
| `0x6B` Quad Output | 1-1-4 | 70 MHz | 8 dummy clocks |
| `0xEB` Quad I/O | 1-4-4 | 70 MHz | 6 mode clocks |

Run `spi-flash-tool prefetch` after a target read to verify no underrun (`0x01`) or thin-margin (`0x02`) flags were latched.
