# Browser Web UI (`norbert-web`)

`web/` and `tool/src/web*.rs` build an `egui` WebAssembly frontend for NORbert supporting three browser transports:

1. **WebUSB (FT245)** — FT2232H Channel A on Tang Primer 25K (Chromium, HTTPS/localhost).
2. **Web Serial (UART)** — 2 Mbaud UART on Tang Primer 25K (Chromium, HTTPS/localhost).
3. **Ethernet WebSocket (`/ws`)** — Direct LAN connection to Tang Primer 20K (works in any modern browser over plain HTTP on the local network).

On the Tang Primer 20K, **Save to TF card** keeps the selected chip and file for the next power-on (see [Emulate at power-on](../README.md#emulate-at-power-on-tang-primer-20k)).

## Development Server (Host-Served)

From the Nix shell (`nix develop .#oss`):

```sh
make webui-serve
```

Open `http://localhost:8081`. Without Nix, install `wasm32-unknown-unknown`, `trunk`, and `wasm-bindgen-cli` matching `tool/Cargo.lock`:

```sh
rustup target add wasm32-unknown-unknown
cargo install trunk
cargo install wasm-bindgen-cli --version 0.2.127
make webui-serve
```

## On-Device Hosting (Tang Primer 20K)

`make webui-bundle-20k` builds `norbert-web` with Cargo's `[profile.wasm-release]` (`opt-level = "s"`, LTO, stripped) + `wasm-opt -Os`, gzip-compresses every file in `dist/`, and packs them into an `NRBW` v1 bundle (`impl/20k/webui.nrbw`).

`make webui-flash-20k` flashes `impl/20k/webui.nrbw` to offset `0x400000` in the Tang Primer 20K's onboard SPI NOR flash, where the RV32IM firmware serves it directly from XIP flash at `http://<board-ip>/`.

### `NRBW` Bundle Format

- **Header (16 bytes, little-endian)**: magic `"NRBW"`, version `1` (`u32`), entry count (`u32`, `<= 64`), total size (`u32`, `<= 4 MiB`).
- **Directory entries (`count × 96` bytes)**:
  - `0..48`: NUL-padded path (e.g. `"/index.html"`)
  - `48..80`: NUL-padded `Content-Type`
  - `80..84`: encoding (`1` = gzip)
  - `84..88`: cache control (`1` = `public, max-age=31536000, immutable` for fingerprinted assets, `0` = `no-cache`)
  - `88..92`: 4-byte-aligned payload offset from start of bundle
  - `92..96`: compressed payload length

## Browser Bitstream Programming (Tang Primer 25K)

The **Bitstream** tab programs Gowin `.fs` files to volatile SRAM or persistent flash over WebUSB using an external FT2232H wired to Dock header J7 (see [Browser JTAG wiring](../README.md#browser-jtag-wiring)). Disconnect any active FT245 session and unbind `ftdi_sio` on Linux (or use WinUSB via Zadig on Windows) for FT2232H interface A before programming.
