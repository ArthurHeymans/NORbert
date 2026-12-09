# Timing and clock-domain contracts

These are design requirements, not a hardware timing certificate. The RTL
and zero-delay mapped tests check functional ordering and deadlines, not
metastability, routing skew, external setup/hold, or signal integrity.

## Clocks

The 50 MHz oscillator drives a 1200 MHz PLL VCO. All three enabled outputs
have divider 10 and zero fine phase:

| Clock | Frequency | Coarse steps | Rising-edge offset from main |
|---|---:|---:|---:|
| Main/system (`CLKOUT0`) | 120 MHz | 0 | 0 ns |
| SDRAM pin (`CLKOUT1`) | 120 MHz | 9 | +7.500 ns / 324 degrees |
| DQ capture (`CLKOUT2`) | 120 MHz | 6 | +5.000 ns / 216 degrees |

Gowin UG306-1.0.4E section 5.1 (page 46) specifies
`phase = (COARSE + FINE/8) / ODIV * 360`: a coarse step is a **full**
VCO period, not half a period. These are ideal PLL offsets, not measured
board/pin arrival times. The former 162/90-degree declarations were wrong;
correcting the constraints does not change the RTL PLL settings or calibrate
a new placement. `make test-clocks` guards the formula against the live
PLL parameters.

`tangprimer25k.sdc` declares these as related generated clocks. In particular,
aux-to-main transfers are **not asynchronous exceptions**. The SDRAM pin
clock is constrained at `O_sdram_clk`; its internal alias is optimized away
by Gowin. Keep constraints and `src/pll.v` defparams in sync.

The external SPI clock is unrelated and may stop indefinitely. It is
constrained at 70 MHz, the fastest documented read mode in simulation, so
place-and-route closes the SPI domain for it; Gowin's timing-driven flow
stops at the constraint, so a lower one would leave it to chance. The
per-command limits (40 MHz for 0x03) come from the first-burst budget, not
this clock domain. Profile-selected waits change that budget and need their
own per-mode margins; configured framing checks are not a blanket guarantee
for every latency setting. Faster modes in the fast-read bench are
exploratory, not hardware promises.
Mode-0 inputs are sampled on rising SCK and read outputs change on falling
SCK. Output enables also turn on at that falling edge, with the first output
bit, so a master may hold its address, mode or dummy lanes until then. CS
directly frames transactions and releases output enables; it is not
debounced. Supply CS/SCK setup, hold, duty-cycle and reset-recovery margins
for the actual master. START/STOP and reconfiguration require a quiescent
master; configuration must not change during a transaction. STOP nevertheless
fails closed with held CS/stopped SCK: it cancels uncommitted mutations and
waits for accepted array work and page-buffer scrubbing before acknowledging.
That guard is not permission to START in the middle of an active master frame.

The nextpnr file is only a frequency-based placement target. That flow does
not model these PLL phase relationships or board I/O timing. Its independent
clock declarations must not be used as a phase-aware sign-off model.
The pinned nextpnr preserves the external SPI input-port constraint through
packing; constrain `spi_clk_pin`, not its optimized-away internal alias.
Every OSS build checks the routed report's required system and SPI targets
and rejects unmatched selectors. This coverage check deliberately permits
reported experimental Fmax failures; it does not establish timing closure.

## Crossings and ownership

| Crossing | Contract |
|---|---|
| SPI requests/address to `sdram` | Synchronized control with a bundled, held address/post selector. A new post identifies a new descriptor; the in-flight fill and next posted fill have independent ownership. The source must retain its payload through destination capture. The controller registers the (redirected) post address on every clock and decides ACTIVATEs from that copy and its registered open-row lookups, at the post level's third synchronizer stage, so the crossing itself is a plain register capture. |
| SPI burst pair to `sdram` | One level per array read, raised when the address phase ends, with the second burst's address bundled and held until the next transaction's address phase. Three synchronizer stages, so the level is never seen before the TOCTOU address event it races; the controller captures the (redirected) address only after the redirect decision is final. The pair burst is fetched in dispatch order right behind the first burst and accounted as the transaction's first lookahead post. |
| SPI bytes/command to `spi_program` | Two-stage control sampling; no logic reads the first stage. A byte is committed from the held offset/value once the second stage shows its strobe; they stay stable until the next completed SPI byte. The write command level, type/address/length and the partial-byte flag are held until completion clears WIP, so the engine may start long after later (status-only) transactions began. It starts only after the last byte of its transaction is committed and cannot preempt an outstanding host SDRAM operation. |
| `spi_program.done` to SPI WIP | Completion toggle synchronized into SCK and consumed even when deselected. With stopped SCK the toggle remains held until clocks resume; no pulse must survive an arbitrary stopped-clock interval. |
| SDRAM buffers/readiness to SPI output | Deliberately low-latency progressive data, **not a conventional fully handshaked async FIFO**. Readiness is tracked per beat and checked for each consumed sample. Both data and qualifying metadata need bounded routing and worst-phase analysis; fault detection alone does not establish CDC safety. |
| Logger CMD/ADDR/END to system | Three-stage event sampling with held payloads. The address payload is consumed only on its event, two system clocks after its first stage, so the SDC gives it two periods. Pulses must span a system sampling opportunity and events/payloads must not be overwritten before capture. Frames serialize in capture order; overflow drops new frames and reports a saturated event count. |
| Configuration/SFDP to SPI | Configure only while stopped, after the STOP drain acknowledgement. The 460-bit decoded control bundle and 32-bit completion epoch are held configuration, not a per-bit synchronized stream. On the first SCK clock of each transaction the SPI side captures the runtime fields it needs (JEDEC ID, capacity mask, flags, UID, page mask, erase opcodes) into SCK-domain shadow registers; command decode reads only the shadows, so the bundle crossing reduces to that one capture per transaction plus the status reseed values read at the same edge. Configuration must be stable from CS falling through that clock. Geometry is compiled into dual-clock erase RAM; its final system-clock write and complete validation precede publication. Keep controls and both RAMs unchanged through START and while running. The SPI side detects the epoch and reseeds before accepting a new command. SFDP and erase RAM read ports belong to SCK. START acknowledgement also waits for page-buffer initialization. The SDC therefore false-paths configuration registers (`cfg_*`, the profile store, SFDP control) into the SPI clock, and the run control (`spi_reset`, `spi_run_requested`, page-buffer `init_done`), which only changes with a quiescent master. |
| UART/FT245 flags to system | Scalar input synchronizers; FT245 data is sampled only after the RD setup interval. Output strobes and bus turnaround must meet the FT2232H timing specification plus actual board skew. |
| Host/program requests to `sdram` | Same clock domain. Hold command/address/write snapshot until `access_accept`; wait for access completion before issuing the next command. Ownership cannot switch across an outstanding request or open-row pair. |

The SDC bounds both SPI/system directions to one system period (8.333 ns)
and sets their minimum path delay to zero, replacing meaningless arbitrary
phase setup/hold checks **only for that unrelated clock pair**. It does not
false-path all CDC logic, suppress same-domain synchronizer settling paths,
or exempt related PLL clocks. This routing bound is necessary but not a
proof that every bundle/qualifier has adequate settling or skew margin.
Audit the actual destination-capture interval and tighten individual path
budgets if needed. Never replace these bounds with blanket asynchronous
clock groups merely to obtain a clean report. The few individual exceptions
in the SDC each name the register group and the contract above that backs
it; hold is also released into the write-completion synchronizer's first
stage and into the sticky first-beat margin diagnostic.

## Erase-table lookup

Configuration verifies that region ends are 256-byte aligned. An addressed
single-lane erase therefore has its complete region-selection address before
the last eight address bits arrive, including EAR or native four-byte prefixes.
The SPI side then reads the five descriptor rows synchronously, using one
comparator and retaining only the first matching region's burst mask. The scan
uses six of the final eight SCK edges, leaving the mask stable before dispatch.
No free-running SCK is assumed: a pause holds the scan state; CS/reset aborts it.
This is an ordering budget, not a routed RAM-to-comparator timing guarantee.

## Refresh scheduling

At 120 MHz the nominal per-chip period is 468 clocks (a conservative
32 ms / 8192 schedule). Refresh events alternate between the chips, one
chip per event, so an event is due every 234 clocks and stalls dispatch
for a single tRC instead of a back-to-back pair. The normal hard-refresh
bound is twice the per-chip period plus bounded safe-row-closure/access
service time. See the address-phase exception below.
Each event pays only one event period of elapsed time; it does not discard
overdue time. This preserves the nominal average rate even when SCK and CS
stall indefinitely. The saturating counter has service-latency headroom
above the dispatch deadline. Registered, increment-predicted deadline flags
remove arithmetic/comparison from the command/data dispatch critical path
without postponing the deadline. The refresh bench checks both maximum
gaps and sustained refresh rate.

SPI reads inhibit refresh from the first clock of every transaction until
the opcode turns out not to be an array read, so a refresh cannot start
late enough to delay the first burst. Throughout an array read the
controller only starts a refresh in a window: after it dispatched a
lookahead (continuation) READ and until the SPI side re-arms that post. The
second burst, which the controller fetches itself, opens the same window:
from its READ until the SPI side drops the pair level at the first burst's
re-arm point. The next post is then at least the re-arm-to-post gap away,
so a 9-clock refresh event overlaps it by only part of that gap, well
inside the burst's margin. A refresh in the gap before a post would instead
delay the post by the whole event. Stopped SCK outside a window falls back
to the deadline (hard) refresh. If an early SPI ACTIVATE is waiting for
its first READ, a hard refresh waits until SCK has been quiet for about
1.1 µs or the age counter reaches 960 clocks at 120 MHz. This
avoids tearing down a row while the master is still sending its address,
without letting a stalled or noisy master starve refresh. SCK activity
crosses into the system domain as a synchronized toggle, not a pulse.
`quad_fast_tb` sweeps the refresh due time across one full event period
for every documented read limit; `refresh_tb` tests a progressing address
phase at the hard deadline and recovery after stopped SCK.

Reads too short to post a lookahead burst, back to back with little
deselect time (firmware fetching code in place), only get the pair's
window. Without it the backlog reaches the hard deadline, and a hard
refresh between the first burst's ACTIVATE and READ outlasts the READ
request, so the burst is never fetched. A Foxconn D41S (ICH7) hung in
early boot on it; `quad_fast_tb` runs 2000 such reads at 20 MHz with
15 ns deselect time.

## Required external I/O profile

No universal SPI-master/board timing profile is available. The checked-in
SDC intentionally does **not** fabricate input/output delays. Before hardware
sign-off, add min **and** max constraints for:

- SPI IO0–IO3 input clock-to-data plus board data-vs-SCK flight-time skew,
  relative to the master's falling launch edge. Include CS framing and
  output-enable/release requirements separately.
- SPI IO0–IO3 output: master setup plus data-vs-SCK skew as maximum output
  delay, and negative master hold plus minimum skew as minimum output delay,
  relative to the following rising sample edge.
- SDRAM DQ input: datasheet clock-to-Q min/max plus clock-out and return-data
  board delays, relative to the generated SDRAM pin clock. Check capture at
  the intended following aux edge, not just equal clock frequencies.
- SDRAM address/bank/CS/RAS/CAS/WE/DQM and output DQ: SDRAM setup/hold and
  board clock/data skew, relative to the SDRAM pin clock.
- FT245 data, RD/WR and bus turnaround: FT2232H access/setup/hold limits plus
  board delay. Its handshake-derived sampling is not a synchronous external
  clock interface; constrain that access window explicitly.

Example syntax (replace symbols with measured/datasheet-derived numbers;
this is a template, not a usable default profile):

```tcl
set_input_delay -clock spi_clk -clock_fall -max SPI_TCO_MAX_PLUS_SKEW [get_ports {spi_mosi_pin spi_miso_pin spi_io2_pin spi_io3_pin}]
set_input_delay -clock spi_clk -clock_fall -min SPI_TCO_MIN_PLUS_SKEW [get_ports {spi_mosi_pin spi_miso_pin spi_io2_pin spi_io3_pin}]
set_output_delay -clock spi_clk -max SPI_SETUP_PLUS_SKEW [get_ports {spi_mosi_pin spi_miso_pin spi_io2_pin spi_io3_pin}]
set_output_delay -clock spi_clk -min NEG_SPI_HOLD_PLUS_SKEW [get_ports {spi_mosi_pin spi_miso_pin spi_io2_pin spi_io3_pin}]
set_input_delay -clock sdram_clk -max SDRAM_TCO_MAX_PLUS_FLIGHT [get_ports {IO_sdram_dq[*]}]
set_input_delay -clock sdram_clk -min SDRAM_TCO_MIN_PLUS_FLIGHT [get_ports {IO_sdram_dq[*]}]
```

## Validation and remaining sign-off

### CH32V307 single-lane bench

The previous image corrupted the first bit on 6 of 600 short `0x13`
reads with the bridge's former top setting (nominal 18 MHz). The
address-phase refresh guard and the last-word-first ordering for
no-dummy single-lane reads passed 6,000 short reads at nominal 36 MHz:
`0x13` and `0x0C`, with and without a preceding address-only abort, and
with starts on either side of and crossing the 32 MiB SDRAM boundary.
There were no byte mismatches or prefetch flags. Three 1 MiB bulk SPI
reads crossing the boundary and one UART readback also matched.
Gowin placement option 1 has zero reported setup/hold violations with
the checked-in constraints. The CH32V307 SPI2 `/2` setting (nominal
72 MHz) failed JEDEC at this bench; `/4` was the fastest tested working
setting. These rates are derived from the MCU clock configuration, not
measured at the FPGA pins; no dual/quad or board-level timing sign-off
is implied.

### Protocol 9 release checklist

- Qualify the complete stack, not the controller-compatibility layer on its
  own. Re-run `make test`, `make test-gate`, and `make test-rflasher` on the
  release candidate. Route that exact revision with the board/master I/O
  profile above; check actual exception coverage and both setup and hold.
- On hardware, check byte-exact reads at the advertised per-command rates,
  including short reads, CS release with stopped SCK, and the 32 MiB
  SDRAM-chip boundary on a 64 MiB profile. Verify that refresh and host
  reads resume after a deselect. An internal Fmax report alone does not
  qualify 70 MHz on the board.
- Upgrading the FPGA to protocol 9 requires a protocol-9-aware CLI or web
  UI. The new UI retains legacy operations with protocol 7, but chip
  selection is disabled. A `master` push updates Pages, not the `latest`
  release bitstream. Once qualified, bump the CLI package version and tag
  the same revision; verify that Pages and `releases/latest/download/spi_flash.fs`
  work together. Keep the previous CLI and bitstream available as a pair
  for rollback.

### Timing recovery after the burst-pair fix

The host now fetches each erase descriptor one cycle ahead of its opcode
check, beginning during the header check. Publication and ACK are unchanged:
the same four descriptors are checked before the reply, at the same cycle
with or without TX backpressure. The SDRAM command dispatcher factors its
pair row-hit decision without changing command or data cycles; Yosys proved
all 610 matched equivalence points at 120 MHz / BL4.

Gowin 1.9.11.03 reports zero setup and hold violations on placement
options 0, 1 and 2 with the existing constraints. This is internal STA,
not board/master I/O sign-off.

### Burst-pair fix validation (before timing recovery)

With the burst-pair fix, Gowin 1.9.11.03 reports 18 setup-violated
endpoints (worst slack −0.199 ns) at placement option 1 and 87 (worst
slack −0.422 ns) at option 0; option 2 reports 16 setup violations.
All three builds report zero hold violations. These placements are not
release candidates, even before adding the board/master I/O profile. The
local OSS flow packs the bitstream but misses both the 120 MHz system
and 70 MHz SPI targets in its experimental timing model. An isolated
simulation of a cold four-byte quad-I/O read starting one byte before
the SDRAM-chip boundary passes at 70 MHz with the fix; this is not a
board timing measurement.

### Corrected-clock stack validation (before the burst-pair fix)

The controller-compatibility base and full performance stack were rebased
onto the toolchain pins merged in #62. PLL parameter values, functional RTL
and operating frequencies are unchanged; the vendor constraints now use
324/180 degrees, and the OSS input-port constraint survives packing.
`tests/check_clocks.py` verifies both the source contract and nextpnr's actual
system/SPI target frequencies before packing a bitstream. Missing clocks,
unmatched selectors and the former 12 MHz fallback are fatal; modeled
experimental Fmax failures are still permitted and remain visible.

With these corrections, all 17 clock regressions, strict lint, 16 behavioral
benches, 13 mapped benches, 15 real-rflasher tests, 64 native Rust tests and
the Wasm library/browser build checks pass. Every intermediate PR's source
clock contract was checked too. Fresh Gowin 1.9.11.03 builds use the corrected
phase edges: the base retains its 210 setup/79 hold violated endpoints, while
the complete stack reports zero under its stated coverage and exceptions.
This does not supply the missing board I/O constraints or establish margin
across placements/PVT; the OSS model still fails the system-frequency target.

The new full-stack OSS image passed five distinct 64 KiB UART/SDRAM writes
across the lower 32 MiB, followed by two complete read rounds: zero mismatches
in 655,360 byte comparisons. Its SHA-256 is
`0a16d834bef65fd9c5cc84984e2be4de4e4c49ba6ca32a9feec25d426a62b5d6`.
The base OSS and both vendor configuration payloads are identical to their
previously hardware-tested payloads (vendor file-header timestamps differ).
No SPI master or separate FT245 transport was attached: this is bounded
host/SDRAM functional evidence, not external SPI or 64 MiB qualification.
Commands, frozen base sources, reports and payload comparisons are under
`/tmp/norbert-stack-fixes-gtdY3l/` on the test host.

**Historical phase caveat:** the reports below used the former half-VCO
phase declarations (3.750/2.083333 ns). Those numbers describe the old SDC,
not the actual PLL offsets. Retain the measurements as historical evidence,
but do not use their clean path counts or Fmax as related-clock closure
under the corrected 324/180-degree model. Re-run STA and board validation
for each newly placed image; the external I/O profiles remain required.

### SPI read prefetch: open rows, burst pair, critical word first

Gowin Education 1.9.11.03 placed/routed every revision of the read
performance stack with the checked-in constraints (setup/hold counts are
the violated paths among the 2000 worst reported; all are SPI/system
inter-clock paths, same-clock TNS is zero unless the system Fmax is below
120 MHz):

| Revision | SPI Fmax | System Fmax | Setup / hold violations |
|---|---:|---:|---:|
| Controller compatibility (base) | 68.799 MHz | 121.281 MHz | 210 / 78 |
| Refresh one chip per event | 57.647 MHz | 120.124 MHz | 94 / 91 |
| Fresh read byte in `spi_prefetch` | 63.882 MHz | 121.534 MHz | 187 / 104 |
| SPI-domain configuration snapshot | 67.937 MHz | 121.589 MHz | 96 / 246 |
| Open rows, unregistered row lookup | 66.594 MHz | **101.407 MHz** | 127 / 219 |
| Open rows | 55.382 MHz | 120.937 MHz | 64 / 242 |
| Controller-fetched burst pair | 69.844 MHz | 120.205 MHz | 11 / 257 |
| Critical word first | 73.260 MHz | 120.038 MHz | 129 / 202 |

These Fmax values only show how far place-and-route went past the
constraints: the timing-driven flow stops once 40/120 MHz are met, so they
cluster just above 120 MHz and the SPI figures swing with placement. The
one real regression was the open-row lookup behind the redirect mux, until
both the SPI and pair lookups were registered. Constrained for 150 MHz
system and 100 MHz SPI clocks, with three placement algorithms each:

| Revision | SPI Fmax | System Fmax |
|---|---:|---:|
| Controller compatibility (base) | 77.2-79.7 MHz | 122.7-125.9 MHz |
| Critical word first | 79.0-83.5 MHz | 125.2-130.1 MHz |

The system clock has a few percent of real headroom. The SPI clock domain
closed near 80 MHz, limited by the half-period falling-edge output path
(`addr`/`consume_sel` through the fresh-byte mux to the `spi_ioN_out`
flops). The fresh byte now comes from an AND-OR of both buffers with a
one-hot select registered when the burst starts; constrained for 100 MHz,
the SPI clock closes at 90.5-98.5 MHz (previously 76.0-84.9 MHz with the
same placement options), still limited by that half-period path and by
full-period command decode. No board was tested.

With the SPI clock constrained at 70 MHz and the explicit exceptions for
held configuration, run control, the logger payload and the two
asynchronous hold endpoints, Gowin (placement options 1 and 0) reports no
setup or hold violations at all: 70.5/121.8 MHz and 73.2/120.1 MHz SPI/
system. The remaining violation, the SPI post address reaching the
controller's row lookup within one system clock, was removed in RTL by
registering the address first. Placement option 3 misses both clocks;
placement results vary by several MHz between options and small RTL
changes, so every timing change should be checked with more than one.

### Rebased protocol9 controller compatibility

The PR integrates the upstream refresh/row interlocks, UART buffering, busy
and partial-command handling, continuous reads and power-detect bypass from
`feb4f6a5`. Continuous reads retain their accepted address/latency framing;
Micron profile BB/EB dummy clocks are not interpreted as mode bytes. The
refresh classifier shares profile-aware read admission with the decoder,
and every issued mutation initializes its partial-byte flag.

Gowin Education 1.9.11.03 placed/routed the source-hashed snapshot
`/tmp/norbert-gowin-pr-rebase/` with unchanged constraints:

| Clock | Required | Reported Fmax | Same-domain setup-violated endpoints |
|---|---:|---:|---:|
| SPI | 40 MHz | 68.799 MHz | 0 |
| System | 120 MHz | 121.281 MHz | 0 |

Same-clock setup/hold TNS and violated-endpoint counts are zero, but system
margin is still only approximately **0.088 ns**. Overall STA reports **210
setup and 79 hold violations on inter-clock paths**. The worst reported
setup path is configuration epoch to SPI address state: 11.635 ns data delay
and −2.139 ns slack. **Full timing sign-off still fails.** Configuration CDC
snapshotting, progressive-data crossing analysis, PR1014 clock routing and
board/master I/O constraints remain follow-up work; no clocks or timing
exceptions were relaxed and no board was tested.

Native resource and timing reports are `impl/pnr/spi_flash.rpt.txt` and
`impl/pnr/spi_flash_tr_content.html` under that snapshot. Its `source.sha256`
matches all live RTL, headers, build script and constraints. Yosys sequential
equivalence proves **380/380 matched SDRAM signals** against upstream
`feb4f6a5` at 120 MHz / burst length4, including the new row/refresh interlocks.
The proof uses `equiv_simple` and `equiv_induct`; artifacts are
`/tmp/norbert-pr-integration/sdram-equiv.ys` and `sdram-equiv.log`. This is
RTL equivalence, not proof of physical PLL or I/O margins. Strict lint and
the complete RTL suite pass, including upstream host/SDRAM/output-enable
checks, partial-abort-to-valid-erase cases and profile-configured continuous
reads. All 63 host tests, native Clippy, WASM checks and 15 real-rflasher tests
using production-generated profiles also pass. Earlier timing and equivalence
measurements below do not certify this rebased RTL.

### Protocol9 local system-timing fixes before upstream integration (historical)

The system-clock repair changes only four RTL modules, without changing
protocol9/profile2, clock constraints, SPI framing or mutation ownership:

- Logger events and payloads are captured on their original edge, then queued
  one cycle later. Registered event/loss presence drives the wide FIFO enable.
- SDRAM predicts `cmdcount < cmdtarget` into a register whenever either changes.
  Command dispatch, write beats and refresh cycles remain unchanged.
- Host descriptor validation selects constant slices, avoiding the dynamic
  three-bit count index that inferred a multiplier on the publication path.
- Geometry validation registers individual checks before reducing them into
  `bad`; capacity is sampled at profile start. RAM writes retain their original
  stage, and completion waits for the final validation reduction as well.

Gowin Education 1.9.11.03 placed/routed the source-hashed snapshot
`/tmp/norbert-gowin-timing-p0/` with the unchanged SDC:

| Clock | Required | Reported Fmax | Same-domain setup-violated endpoints |
|---|---:|---:|---:|
| SPI | 40 MHz | 65.383 MHz | 0 |
| System | 120 MHz | 121.239 MHz | 0 |

The report's same-clock setup/hold TNS and violated-endpoint counts are all
zero. System margin is only approximately **0.085 ns**, below the desired
0.3 ns engineering margin; placement changes can erase it. Overall STA still
reports **141 setup and 122 hold violations on inter-clock paths**. The worst
reported setup path is from a compiled erase opcode to SPI output control:
11.776 ns data delay and −2.532 ns slack under the system-to-SPI bound.
These remaining crossings are not waived; **full timing sign-off still fails**.
Configuration snapshotting, progressive-data CDC auditing, PR1014 clock routing,
and external board/master delay constraints remain outstanding. No clocks or
exceptions were relaxed, and no board was tested.

Strict lint, the complete behavioral and mapped suites, and all 15
real-rflasher tests using production-generated profiles pass. Independent source review found no
blockers. Yosys sequential equivalence proves all 377 matched SDRAM signals against revision `40c88ded`
at 120 MHz / burst length4 (`equiv_simple` followed by `equiv_induct`), including
DQ driver registers, command timing and read/refresh ownership. That proof
compares digital RTL; it does not validate physical PLL phases or I/O margins.
Verification artifacts are `/tmp/norbert-timing-p0/sdram-equiv.ys` and
`sdram-equiv.log`; the baseline is retrieved with
`jj file show -r 40c88ded src/sdram.v`. Native resource/STA reports remain
`impl/pnr/spi_flash.rpt.txt` and `spi_flash_tr_content.html` under the snapshot.

### Protocol9 before local system-timing fixes (historical)

The format2/protocol9 redesign uses a BRAM opcode ROM, a shared command engine
and compiled geometry, without protection maps or falling-edge read-lock
qualification. Gowin Education 1.9.11.03 generated a placed/routed bitstream
with unchanged constraints from `/tmp/norbert-gowin-compat-verify/`.
All RTL/constraint hashes matched the tested snapshot afterward.

| Clock | Required | Reported Fmax | Same-domain setup-violated endpoints |
|---|---:|---:|---:|
| SPI | 40 MHz | 65.517 MHz | 0 |
| System | 120 MHz | 105.104 MHz | 128 |

SPI same-domain timing now passes the declared requirement, but **system
same-domain timing still fails**. Overall STA reports 351 setup-violated and
124 hold-violated endpoints across 19,458 paths, including constrained
crossings. The then-declared PLL offsets were 0, 3.750 and 2.083 ns. Resource fit/bitstream
creation is not timing sign-off; the design is not a timing-closed release.

The three-stage stopped-state geometry compiler and serial descriptor
validation reduce control depth, but do not establish 120 MHz closure.
Remaining system paths and the quiescent configuration CDC contract need
explicit inspection. No declared clock was lowered and no crossing blanket
false path was added. Generic PMOD clock routing warning PR1014 remains;
external input/output delays still require a board/master profile.

Native evidence is in `impl/pnr/spi_flash_tr_content.html` and
`impl/pnr/spi_flash.rpt.txt` under the source-hashed snapshot. Functional RTL,
mapped-ROM tests and real rflasher operations check protocol/data behavior,
not routed margins. No board test was performed; USB enumeration contained
no FPGA/FTDI device. See [utilization](rtl-utilization.md) for resource results.

### Historical optimized protocol8 chip-profile design

Gowin Education 1.9.11.03 successfully synthesized and placed/routed revision
`f16dccc1` with the checked-in constraints, but **internal timing fails**:

| Clock | Required | Reported Fmax | Same-domain setup-violated endpoints |
|---|---:|---:|---:|
| SPI | 40 MHz | 35.377 MHz | 7 |
| System | 120 MHz | 77.453 MHz | 186 |

The report records 120 MHz PLL clocks and the now-superseded declared
offsets of 0, 3.750 and 2.083 ns. Across all analyzed paths it reports 831 setup-violated and
131 hold-violated endpoints, including the explicitly constrained crossings.
The worst reported setup path is from
`glue_i/host_i/cfg_chip_erase_bursts_9_s0/Q` to
`spi_trx_i/write_addr_17_s0/CE`: 27.189 ns data delay, −17.960 ns slack under
the 8.333 ns system-to-SPI bound. Worst reported hold slack is −0.673 ns,
from the compiled initial-status header to an SPI status-register bit.

The configuration bundle is held while running; its crossing paths need an
explicit quiescent-configuration timing audit. That does not excuse the
independent same-domain failures. Do not lower declared clocks or blanket
false-path the crossings to label this build closed. Protection decoding also
qualifies falling-edge SPI output paths, and external paths still lack a
board/master delay profile. PR1014 still warns about generic routing of the
PMOD SPI clock.

Reports and the generated bitstream are under
`/tmp/norbert-gowin-area-verify/impl/pnr/`; `spi_flash_tr_content.html` contains
the STA details and `spi_flash.rpt.txt` the resource usage. Source and constraint
hashes match the tested snapshot. Full RTL/mapped functional suites and all
18 rflasher integration tests pass, but **this is not a timing-closed release**.
No board was tested; no FPGA/FTDI device was present in the USB enumeration.

### Historical pre-profile design

The following results apply only to the smaller pre-profile implementation.
Gowin Education 1.9.11.03 successfully parsed and placed/routed the pre-profile
design with the generated clocks and inter-clock bounds. Its clock report confirmed
120 MHz offsets of 0, 3.750 and 2.083 ns; the 40 MHz SPI clock and 120 MHz
system clock had no negative reported setup/hold slack in the final build
(internal reported Fmax: SPI 74.356 MHz, system 127.979 MHz). Those are STA
results for the declared coverage, not usable pin-frequency guarantees.
**External paths remain unconstrained**, so those results are not full timing
closure. Gowin also reports generic routing for the PMOD SPI clock (PR1014):
inspect clock insertion delay/skew and minimum SCK pulse width explicitly.

For release: supply the external profile, audit constraint endpoint coverage
and exception application, examine related-clock and CDC path/skew reports,
and re-run the SDRAM phase sweep on the actual board after placement changes.
Exercise worst SPI phase/duty cycle, stopped clocks, simultaneous host/target
traffic, long FT245 stalls and bus release on hardware. Previous PLL sweep
results are not a certificate for a newly placed netlist.
