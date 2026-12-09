# Tang Primer 20K

The Tang Primer 20K build targets the **Sipeed Tang Primer 20K** (Gowin GW2A-LV18PG256C8/I7) on the Tang Primer 20K Dock ext-board. It backs SPI NOR emulation with 128 MiB DDR3-800 and includes an embedded RV32IM XIP SoC driving the onboard 100 Mbps RMII Ethernet PHY alongside USB 2.0 HS ULPI.

## Architecture

- **Memory**: 128 MiB DDR3-800 (`src/ddr3_controller.v` + `src/ddr3_norbert_bridge.v`).
- **Port 1 (USB 2.0 HS)**: ULPI bulk endpoints (`0x01` OUT / `0x81` IN, `src/ulpi_usb2_bulk.v`).
- **Port 0 (Ethernet + RV32IM SoC)**:
  - `src/rv32_cpu.v`: RV32IM core executing in place from onboard SPI NOR flash via a 4 KiB direct-mapped I-Cache (`src/spi_xip_icache.v`, 8 MiB XIP window) and 16 KiB internal SRAM (`src/soc_top.v`).
  - `src/rmii_nic.v`: 100 Mbps RMII MAC + Clause-22 MDIO controller for the RTL8201F PHY (4×2 KiB RX ring, 2×2 KiB ping-pong TX buffers, hardware IEEE 802.3 CRC-32).
  - `src/eth_p9_bridge.v`: Zero-copy DMA streamer between NIC RX/TX BRAMs and `glue` Port 0 for UDP `:5346`, plus a backpressured 64-byte CPU reply FIFO for WebSocket `/ws`.
  - **Note on BL702 UART**: On the Tang Primer 20K, Port 0 of `glue` is wired to Ethernet (`eth_p9_bridge`), and the Dock's BL702 USB-UART (`/dev/ttyUSB1`, 115200 8N1) is connected to the RV32IM SoC debug console (press `s` for status, `p` for PHY registers, `d` to reset DHCP, `f` to flush I-Cache).

## Onboard SPI Flash Layout

The Tang Primer 20K Dock carries an 8 MiB SPI NOR flash (`0x000000`–`0x7FFFFF`, e.g. XTX XT25F64B `0b 40 17`):

| Flash Offset | Region | Contents | Target |
|---|---|---|---|
| `0x000000` | Bitstream | GW2A-18C FPGA bitstream (`impl/20k/norbert20k.fs`) | `make flash-20k` |
| `0x200000` | Firmware | RV32IM `smoltcp` + HTTP/WS + UDP P9 binary (`fw/target/norbert20k-fw.bin`) | `make fw-flash` |
| `0x400000` | Web UI | Gzip-packed `NRBW` bundle of `norbert-web` (`impl/20k/webui.nrbw`) | `make webui-flash-20k` |

## Building & Flashing

The Tang Primer 20K bitstream builds completely with open-source tools (`siloom` + `gowin_pack`):

```sh
nix develop .#oss

# Build & flash FPGA bitstream
make build-20k
make flash-20k          # persistent flash (or make prog-20k for volatile SRAM)

# Build & flash RV32IM firmware
make fw-flash

# Build, gzip-pack, and flash the on-device Web UI
make webui-flash-20k
```

## Using Ethernet

1. Connect Ethernet to the Dock RJ45 port. The SoC negotiates 100BASE-TX full duplex via MDIO and obtains an IP via DHCP (check the UART console at 115200 baud with `s` to see the assigned IP; fallback is `192.168.1.200`).
2. **CLI (UDP `:5346`)**:
   ```sh
   spi-flash-tool --eth 192.168.0.112 version
   spi-flash-tool --eth 192.168.0.112 load firmware.bin --verify
   ```
3. **Browser Web UI**: Open `http://<board-ip>/` and click **Connect Ethernet (WebSocket)**.
   - Static assets are served directly from XIP flash (`0x400000`) with `Content-Encoding: gzip` and immutable caching for fingerprinted files. Large assets (`> 4 KiB`) hand off to an I-Cache-resident `.text.hot` TCP streamer (~1.2 MiB/s cold load).
   - Live SoC telemetry is exposed at `GET /api/sys`.
   - `/ws` tunnels raw Protocol 9 binary frames to `glue` Port 0, enforces `Origin == Host` against cross-site WebSocket hijacking, and allows a single active owner at a time (concurrent UDP requests return BUSY while a WebSocket session is open).

## TF Card Boot Defaults

The Dock's TF card can hold the chip configuration and flash image the board loads at power-on, so it comes back emulating the same chip after a power cut. The card needs an MBR partition with a FAT16 or FAT32 volume, and holds two files in its root:

- `BOOT.NRB`: a manifest of at most 512 bytes. It names the image and where it goes in DDR3, the byte that fills the rest of the chip, whether to start emulation, and the chip configuration requests as `spi-flash-tool` sends them.
- The raw image (`IMAGE.BIN` unless named otherwise).

At power-on the firmware waits for DDR3, stops emulation, replays the recorded requests, fills the chip, loads the image and starts emulation if asked. Without a card or a manifest it leaves emulation stopped.

```sh
# Save over any transport: load bios.bin, configure the chip, write both to the card
spi-flash-tool --usb boot save --chip W25Q128.V --image bios.bin --start

# Or save what is already in DDR3 (default size: the rest of the chip)
spi-flash-tool --eth 192.168.0.112 boot save --chip W25Q128.V --start

# Prepare a card on a PC instead, then swap images by replacing IMAGE.BIN
spi-flash-tool boot pack --chip W25Q128.V --image bios.bin --start --out-dir /media/tfcard

spi-flash-tool --usb boot apply     # re-apply the card now
spi-flash-tool --usb boot status    # last job: progress or error
spi-flash-tool boot inspect /media/tfcard/BOOT.NRB
```

A save removes `BOOT.NRB` before writing the image and writes it again last, so a power cut during a save leaves a card that boots nothing rather than half an image. The Web UI's Device tab has the same save and apply actions.

## Security

Ethernet control (`UDP :5346` and `/ws`) is unauthenticated and can stop emulation and modify DDR3 flash contents. Connect the Tang Primer 20K Ethernet port only to an isolated lab network.
