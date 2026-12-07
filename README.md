# NORbert

A friendly FPGA that pretends to be your SPI NOR flash.

NORbert turns a **Sipeed Tang Primer 25K** or **Sipeed Tang Primer 20K** into a runtime-configurable SPI NOR flash emulator. Load a firmware image over USB, UART, FT245, or Ethernet, and NORbert serves it to your target system in single, dual, or quad SPI read modes with pipelined memory prefetch.

## Supported Boards

| Feature | [Tang Primer 25K](docs/tang-primer-25k.md) | [Tang Primer 20K](docs/tang-primer-20k.md) |
|---|---|---|
| FPGA | Gowin GW5A-LV25MG121 | Gowin GW2A-LV18PG256C8/I7 |
| Backing Memory | 64 MiB dual-chip SDRAM | 128 MiB DDR3-800 |
| Host Transports | 2 Mbaud UART, FT2232H FT245 | USB 2.0 HS ULPI, 100 Mbps Ethernet (UDP `:5346` + WebSocket `/ws`) |
| On-Device Web UI | Host-served (`make webui-serve`) | Served directly from SPI flash (`http://<board-ip>/`) |
| Synthesis Flow | Gowin IDE (`gw_sh`) or experimental OSS | Open-source (`siloom` + `gowin_pack`) |

## Features

- **Full SPI NOR emulation**: single, dual, and quad I/O reads (1-1-1, 1-1-2, 1-2-2, 1-1-4, 1-4-4, XIP continuous read), 3- and 4-byte addressing, page program, sector/block/chip erase, JEDEC ID, status registers, and SFDP.
- **Runtime chip profiles**: configure any chip from [rflasher](https://github.com/benpye/rflasher)'s RON database (JEDEC ID, capacity, erase geometry, addressing, SFDP; defaults to Winbond W25Q64FV). See [docs/chip-profiles.md](docs/chip-profiles.md).
- **Live SPI bus monitoring**: real-time decoded transaction stream (`spi-flash-tool monitor`) with automatic TOCTOU double-read detection.
- **TOCTOU traps**: four independent address-match entries that redirect reads to a replacement image on the second access.
- **Target flash `#HOLD` control**: drive IO3 low to silence a real flash chip sharing the SPI bus.
- **Browser Web UI**: `egui` WebAssembly frontend supporting WebUSB (FT245), Web Serial (UART), and Ethernet WebSocket (`/ws`).

## Quick Start

Enter the Nix development shell (provides Rust + `wasm32`, Trunk, `wasm-bindgen-cli`, Verilator, Yosys, `siloom`, `openFPGALoader`):

```sh
nix develop .#oss   # open-source toolchain (Tang Primer 20K + experimental 25K)
nix develop         # full shell including proprietary Gowin EDA (Tang Primer 25K)
```

### Build & Flash

```sh
# Host CLI tool (tool/target/release/spi-flash-tool)
make tool

# Tang Primer 25K (Gowin EDA)
make build && make flash

# Tang Primer 20K (open-source Siloom + RV32IM firmware + on-device Web UI)
make build-20k && make flash-20k
make fw-flash
make webui-flash-20k
```

### CLI Usage

```sh
# Check connection (default UART; pass --ft245, --usb, or --eth <ip> as needed)
spi-flash-tool version
spi-flash-tool status

# Configure emulated chip identity
spi-flash-tool configure --chip "W25Q128.V" --uid 0123456789abcdef

# Load and verify a firmware image (stops/starts emulation automatically)
spi-flash-tool load firmware.bin --verify

# Dump memory or stream live SPI bus activity
spi-flash-tool dump output.bin --length 0x100000
spi-flash-tool monitor

# Tang Primer 20K over Ethernet
spi-flash-tool --eth 192.168.0.112 load firmware.bin --verify
```

For Tang Primer 20K with `webui.nrbw` flashed, open `http://<board-ip>/` in a browser and click **Connect Ethernet (WebSocket)**.

> **Network security note:** Ethernet UDP (`:5346`) and WebSocket (`/ws`) control transports are unauthenticated (WebSocket enforces `Origin == Host` against cross-site hijacking, and only one session owns Protocol 9 at a time). Use NORbert's Ethernet interface on an isolated lab LAN.

### Running Tests

```sh
make lint          # Yosys synthesis checks and Verilator lint
make test          # SPI, host protocol, SDRAM, TOCTOU, FIFO, logger, UART, FT245
make test-20k      # Tang Primer 20K DDR3 bridge and ULPI USB 2.0
make test-soc      # Tang Primer 20K RV32IM XIP SoC + smoltcp HTTP/WS + UDP P9
cargo test --manifest-path tool/Cargo.toml
```

## Documentation

- [docs/tang-primer-25k.md](docs/tang-primer-25k.md) — Tang Primer 25K pinout, FT245 & browser JTAG wiring, releases, and SPI read performance
- [docs/tang-primer-20k.md](docs/tang-primer-20k.md) — Tang Primer 20K DDR3/USB/Ethernet SoC architecture, flash layout, and UART console
- [docs/web-ui.md](docs/web-ui.md) — WebAssembly frontend, WebUSB/Web Serial/WebSocket transports, and on-device `NRBW` bundle
- [docs/protocol.md](docs/protocol.md) — Protocol 9 wire format, opcodes, TOCTOU traps, SPI logging, and UDP/WebSocket framing
- [docs/chip-profiles.md](docs/chip-profiles.md) — Supported chip profiles and hardware limits
- [docs/oss-toolchain.md](docs/oss-toolchain.md) — Experimental open-source Gowin toolchain notes
- [docs/rtl-timing.md](docs/rtl-timing.md) — Timing and CDC contracts
- [docs/rtl-utilization.md](docs/rtl-utilization.md) — Per-change mapped LUT utilization

## Acknowledgments

- [Arisotura/spi_flash](https://github.com/Arisotura/spi_flash) — SPI flash emulation logic adapted from this project
- [ArthurHeymans/tang_20k_spi_flash](https://github.com/ArthurHeymans/tang_20k_spi_flash) — earlier Tang 20K port with 8 MiB embedded DRAM
- [Trammel Hudson's SPISpy](https://trmm.net/SPISpy) — the original FPGA-based SPI flash emulator that inspired this project
