# Host Protocol (Protocol 9)

`src/host_protocol.vh` defines the opcodes for the FPGA; the `norbert-proto` crate (`proto/`) defines them for the host tool and the Tang Primer 20K firmware, and `cargo test` in `tool/` verifies the two stay in sync.

All opcodes reply with a single `0x01` ACK unless noted otherwise. The parser accepts commands from whichever port (Port 0 or Port 1) delivers a byte while idle and routes replies back to that port. A parser left mid-command returns to idle after ~546 µs without a byte in a header, or ~35–42 ms inside a `RAMWRITE` payload.

`VERSION` reports protocol `0x0A`. The host tool supports versions 3 through 10 and enables features by capability.

## Opcodes

| Opcode | Name | Args | Reply |
|---|---|---|---|
| `0x30` | `VERSION` | none | 1 byte (current: `0x0A`) |
| `0x31` | `RAMREAD` | 3-byte burst addr + 2-byte burst count | `count * 8` data bytes |
| `0x32` | `RAMWRITE` | 3-byte burst addr + 2-byte burst count + data | `0x01` |
| `0x33` | `CHIPCONFIG` | JEDEC(3) + flags + erase_bursts(3) + `sfdp_len` + SFDP | `0x01` |
| `0x34` | `START` | none — enable SPI emulation | `0x01` (or `0x02` invalid config) |
| `0x35` | `STOP` | none — drain barrier & hold `spi_trx` in reset | `0x01` |
| `0x36` | `STATUS` | none | `0x01` running / `0x02` stopped |
| `0x37` | `HOLDCTL` | 1 byte: `0x01` assert, `0x00` release | `0x01` |
| `0x38` | `LOGCTL` | 1 byte: `0x01` start capture, `0x00` stop capture | `0x01` |
| `0x39` | `TOCTOU` | sub-command + args (below) | `0x01` |
| `0x3A` | `LOGPOLL` | none | escaped log bytes terminated by `0xA0` |
| `0x3B` | `PREFETCH` | none | `0x80` valid \| `0x01` underrun \| `0x02` thin |
| `0x3C` | `CHIPPROFILE` | 128-byte format-2 profile (while stopped) | `0x01` accepted / `0x02` invalid |
| `0x3F` | `FWCALL` | job + 2-byte big-endian length + payload (at most 512 bytes) | `0x01` queued / `0x02` busy / `0x03` rejected |
| `0x40` | `FWSTAT` | none | 4 bytes: state, job, error, progress |

`RAMREAD`, `RAMWRITE`, `CHIPCONFIG`, and `CHIPPROFILE` require stopped emulation. `STOP` acts as a drain barrier and ACKs only after accepted SPI program/erase work finishes. `HOLDCTL`, `LOGCTL`, `TOCTOU`, `STATUS`, `VERSION`, `LOGPOLL`, and `PREFETCH` are always-safe while running.

## Firmware Jobs (`FWCALL`, `FWSTAT`)

`FWCALL` hands a job to the Tang Primer 20K firmware from any port, so USB and Ethernet hosts reach the TF card the same way. The payload is always consumed in full. A job is refused with `0x02` while another is queued or running, and with `0x03` on boards without firmware or for an oversized payload. The firmware reaches DDR3 through Port 0 like any host, one whole request at a time between other Port 0 traffic.

| Job | Name | Payload |
|---|---|---|
| `0x01` | apply | none — apply the card's boot defaults, as at power-on |
| `0x02` | save | a `BOOT.NRB` manifest — copy its image from DDR3 to the card, then write the manifest |

`FWSTAT` returns the state (`0x80` no firmware, `0x81` idle, `0x82` queued, `0x83` busy, `0x84` done, `0x85` failed), the job, an error code when failed (`norbert_proto::fw::Error`), and progress in percent. The mailbox sets "queued" as it accepts a call, so a host polling after `0x01` never sees the previous job's result.

## TOCTOU Sub-Commands (`0x39`)

| Sub | Name | Args |
|---|---|---|
| `0x01` | `SET` | index (`0..3`) + start(3) + mask(3) + replace(3), big-endian byte addresses |
| `0x02` | `ARM` | index |
| `0x03` | `DISARM` | index |
| `0x04` | `RESET` | index — clear triggered flag |
| `0x05` | `RESET_ALL` | none — disarm and clear all four |

The first matching array read arms/triggers the trap and returns original data (first 8-byte burst always original); subsequent matching reads redirect masked address bits to `replace`.

## SPI Activity Logging (`LOGPOLL`)

`CMD_LOGPOLL` (`0x3A`) drains a 503-byte ring FIFO backed by 6 capture frames. Packet types:
- `0xA1`: SPI command opcode
- `0xA2`: 24/32-bit address
- `0xA3`: transaction end + byte count
- `0xA4`: TOCTOU trap fired
- `0xA6`: dropped event count (2-byte big-endian, saturated at 65535)
- `0xA0`: per-poll terminator (`0xA0` and `0xA5` inside payloads are escaped as `0xA5 0x00` / `0xA5 0x05`)

## Ethernet UDP Framing (Tang Primer 20K, Port `5346`)

UDP datagrams carry an 8-byte little-endian envelope ahead of raw Protocol 9 bytes:

| Offset | Size | Field |
|---|---|---|
| `0` | 1 | Magic/version (`0x4E`) |
| `1` | 1 | Flags: `0x01` = `TERM_A0` (`LOGPOLL`), `0x02` = `FLAG_ONCE` (at-most-once) |
| `2` | 2 | Sequence number (`u16` LE) |
| `4` | 2 | Request: expected reply length (`u16` LE) / Reply: actual reply length |
| `6` | 2 | Request: `0` / Reply: status (`0` = OK, `1` = timeout, `2` = replay unavailable, `3` = bad request or Port 0 busy) |
| `8..` | N | Raw Protocol 9 payload |

## WebSocket Framing (Tang Primer 20K, `/ws`)

RFC 6455 binary frames carry raw Protocol 9 byte streams directly to and from `glue` Port 0. Client frames must be masked; replies are sent as unmasked binary frames.
