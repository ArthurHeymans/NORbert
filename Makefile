# Makefile for Tang Primer 25K SPI Flash Emulator
# Uses Gowin IDE (Education Edition) via gw_sh for CLI synthesis.
# build-oss is an experimental open-source flow (Yosys, nextpnr-himbaechel,
# Apicula). It builds, but its GW5A timing model is not trusted yet.

# GW5A-LV25MG121NC1/I0 - Tang Primer 25K FPGA (MBGA121N package)
DEVICE = GW5A-LV25MG121NC1/I0
FAMILY = GW5A-25B

# Source files
VERILOG_FILES = \
	src/top.v \
	src/spi_trx.v \
	src/spi_prefetch.v \
	src/sdram.v \
	src/glue.v \
	src/spi_program.v \
	src/host_protocol.v \
	src/chip_profile_store.v \
	src/sdram_client_mux.v \
	src/uart.v \
	src/ft245.v \
	src/fifo.v \
	src/logger.v \
	src/util.v \
	src/pll.v

# Included by the sources above
VERILOG_HEADERS = \
	src/spi_flash_cmds.vh \
	src/spi_chip_profile.vh \
	src/host_protocol.vh

# Constraints
CST_FILE = tangprimer25k.cst

# Gowin IDE output
BITSTREAM = impl/pnr/spi_flash.fs

# Open-source flow output. Apicula's GW5A-25A database covers the Tang
# Primer 25K part.
OSS_DIR = impl/oss
OSS_BITSTREAM = $(OSS_DIR)/spi_flash.fs
OSS_SDC = tangprimer25k.oss.sdc
OSS_CST = $(CST_FILE)
OSS_SOURCES = $(VERILOG_FILES)
OSS_SYNTH_FLAGS = -nolutram -nowidelut
OSS_PNR_FLAGS =

# Open-source lint tools use Yosys' GW5A primitive declarations so the
# generated PLL wrapper can be elaborated without the proprietary simulator.
GOWIN_CELLS = $(shell yosys-config --datdir)/gowin/cells_xtra_gw5a.v

.PHONY: all build build-oss build-20k lint lint-yosys lint-verilator test test-20k test-gate prog prog-oss prog-20k flash flash-20k clean tool webui webui-serve ftdi-setup help

all: build

# Full build: synthesis + PnR via Gowin CLI
build: $(BITSTREAM)

.PHONY: check-clocks test-clocks
check-clocks:
	python3 tests/check_clocks.py --oss-sdc $(OSS_SDC)

test-clocks: check-clocks
	python3 -m unittest discover -s tests -p check_clocks_test.py

$(BITSTREAM): $(VERILOG_FILES) $(VERILOG_HEADERS) $(CST_FILE) tangprimer25k.sdc build.tcl | check-clocks
	gw_sh build.tcl

# The baseline build does not use shadow SRAM. The tuned build opts into
# RAM16 and independent register packing with the pinned fork tools.
# The dual-purpose pins are released as GPIO like in build.tcl: without
# i2c_as_gpio, IO_sdram_dq[12] on the I2C SDA pin always reads 1.
# Timing failures are reported but not fatal: the GW5A delays are largely
# borrowed from GW2A, so the Gowin build stays the reference.
build-oss: $(OSS_BITSTREAM)

.PHONY: build-oss-tuned
build-oss-tuned:
	$(MAKE) build-oss OSS_DIR=impl/oss-tuned OSS_CST=impl/oss-tuned/tangprimer25k.cst \
		OSS_SOURCES='$(sort $(VERILOG_FILES))' \
		OSS_SYNTH_FLAGS='-nowidelut -abc9-flow2-resyn -abc9-wire-delay 150 -alu-min-width 7 -prefer-bram' \
		OSS_PNR_FLAGS='--vopt independent_ff --vopt pack_alu_ff --placer-heap-timingweight 60 --seed 2'

# Only nextpnr understands the output-register packing directive.
impl/oss-tuned/tangprimer25k.cst: $(CST_FILE) tangprimer25k.oss-tuned.cst
	mkdir -p "$(@D)"
	cat "$<" tangprimer25k.oss-tuned.cst > "$@"

# Make does not track command-line variable changes. Record the selected
# inputs and flags without touching the stamp on an unchanged build.
oss_quote = '$(subst ','"'"',$(1))'
.PHONY: oss-config-force
$(OSS_DIR)/build-config: oss-config-force
	mkdir -p "$(@D)"
	printf '%s\n' $(foreach var,DEVICE OSS_SOURCES OSS_CST OSS_SDC OSS_SYNTH_FLAGS OSS_PNR_FLAGS,$(call oss_quote,$(var)=$($(var)))) > "$@.tmp"
	cmp -s "$@.tmp" "$@" || mv "$@.tmp" "$@"
	rm -f "$@.tmp"

$(OSS_BITSTREAM): $(OSS_SOURCES) $(VERILOG_HEADERS) $(OSS_CST) $(OSS_SDC) tests/check_clocks.py Makefile flake.lock $(OSS_DIR)/build-config | check-clocks
	mkdir -p $(OSS_DIR)
	yosys -q -l $(OSS_DIR)/yosys.log \
		-p "read_verilog -Isrc $(OSS_SOURCES); synth_gowin -family gw5a $(OSS_SYNTH_FLAGS) -top top -json $(OSS_DIR)/top.json"
	nextpnr-himbaechel --json $(OSS_DIR)/top.json --write $(OSS_DIR)/pnr.json \
		--device $(DEVICE) --vopt family=GW5A-25A --vopt cst=$(OSS_CST) \
		--vopt i2c_as_gpio --vopt sspi_as_gpio \
		--sdc $(OSS_SDC) $(OSS_PNR_FLAGS) --timing-allow-fail -l $(OSS_DIR)/nextpnr.log --report $(OSS_DIR)/timing.json
	python3 tests/check_clocks.py --oss-sdc $(OSS_SDC) --report $(OSS_DIR)/timing.json --log $(OSS_DIR)/nextpnr.log
	gowin_pack -d GW5A-25A --i2c_as_gpio --sspi_as_gpio --mspi_as_gpio \
		--ready_as_gpio --done_as_gpio --cpu_as_gpio -o $@ $(OSS_DIR)/pnr.json

# Open-source syntax, elaboration, and synthesis checks. Match build-oss's
# plain-LUT/BSRAM mapping. Acknowledge only ABC9's experimental XAIG writer;
# genuine design warnings still fail the build.
lint: lint-yosys lint-verilator

# The pinned ABC9 backend uses the experimental XAIG writer. Acknowledge
# that feature explicitly; genuine design warnings still fail lint.
lint-yosys:
	yosys -Q -q -x write_xaiger2 \
		-w "define gw1n not used.*" \
		-w "Yosys has only limited support for tri-state logic.*" \
		-e ".*" \
		-p "read_verilog -lib $(GOWIN_CELLS); read_verilog -Isrc $(VERILOG_FILES); synth_gowin -family gw5a -nolutram -nowidelut -top top -noflatten; check"

# Width warnings are on deliberately: the address arithmetic here is 23-bit
# burst addresses wrapped by a mask, so a silent truncation is the most
# likely class of bug. Where Verilog-2001 has no cast to size a parameter
# expression, the site carries a lint_off with the reason inline.
lint-verilator:
	verilator --lint-only --top-module top -Isrc \
		-Wno-CASEINCOMPLETE -Wno-DEFPARAM -Wno-PINMISSING \
		$(GOWIN_CELLS) $(VERILOG_FILES)

# Behavioral tests use a clock-only PLL stub, not proprietary primitives.
# Keep generated C++ and binaries outside the working tree.
#
# Width warnings are not suppressed here either: the testbenches must see
# the same width discipline as the lint build, so a testbench cannot hide a
# width bug in the RTL it is exercising.
test: test-clocks
	@set -eu; build=$$(mktemp -d); trap 'rm -rf "$$build"' EXIT; \
	for test in chip_profile spi_flash host_protocol top_io sdram_controller refresh sdram_protocol access_handshake write_completion prefetch_health toctou quad_fast fifo logger uart ft245; do \
		echo "Testing $$test"; \
		verilator --binary --timing -j 2 --top-module $${test}_tb -Isrc \
			-Wno-CASEINCOMPLETE -Wno-PINMISSING -Wno-TIMESCALEMOD \
			--Mdir "$$build/$$test" tests/$${test}_tb.sv tests/sdram_bank_checker.sv tests/pll_stub.v \
			$(filter-out src/pll.v,$(VERILOG_FILES)) >"$$build/$$test.log" 2>&1 \
			|| { cat "$$build/$$test.log"; exit 1; }; \
		"$$build/$$test/V$${test}_tb"; \
	done

# The same testbenches against the Yosys GW5A netlist.
.PHONY: test-rflasher
test-rflasher:
	$(MAKE) -C tests/rflasher test-rflasher

test-gate:
	tests/gate.sh

# Program the device (volatile - lost on power cycle)
prog: $(BITSTREAM)
	openFPGALoader -b tangprimer25k $<

prog-oss: $(OSS_BITSTREAM)
	openFPGALoader -b tangprimer25k $<

# Program to flash (persistent)
flash: $(BITSTREAM)
	openFPGALoader -b tangprimer25k -f $<

# ---------------------------------------------------------------------------
# Tang Primer 20K (GW2A-LV18PG256C8/I7, DDR3-800 + USB 2.0 HS ULPI)
# Pure open-source flow via Siloom + Apicula (gowin_pack).
# ---------------------------------------------------------------------------
SILOOM         ?= siloom
APICULA_DIR    ?=
GW2A_DB        ?= $(if $(APICULA_DIR),$(APICULA_DIR)/apycula/GW2A-18C.msgpack.xz,$(shell python3 -c "import apycula, pathlib; print(pathlib.Path(apycula.__file__).parent / 'GW2A-18C.msgpack.xz')"))
GW2A_PART      ?= GW2A-LV18PG256C8/I7
BUILD_20K_DIR  ?= impl/20k
PNR_20K_JSON   := $(BUILD_20K_DIR)/norbert20k_pnr.json
BITSTREAM_20K  := $(BUILD_20K_DIR)/norbert20k.fs
BUSDEV_20K     ?=

VERILOG_20K_FILES := \
	src/top_20k.v \
	src/pll_ddr3.v \
	src/ddr3_controller.v \
	src/ddr3_norbert_bridge.v \
	src/ulpi_usb2_bulk.v \
	src/async_fifo.v \
	src/rv32_cpu.v \
	src/spi_xip_icache.v \
	src/rmii_nic.v \
	src/eth_p9_bridge.v \
	src/tf_spi.v \
	src/fw_mailbox.v \
	src/soc_top.v \
	src/uart.v \
	src/fifo.v \
	src/util.v \
	src/logger.v \
	src/chip_profile_store.v \
	src/spi_prefetch.v \
	src/spi_trx.v \
	src/spi_program.v \
	src/sdram_client_mux.v \
	src/host_protocol.v \
	src/glue.v

build-20k: $(BITSTREAM_20K)

$(PNR_20K_JSON): $(VERILOG_20K_FILES) $(VERILOG_HEADERS) tangprimer20k.cst tangprimer20k.sdc
	mkdir -p $(BUILD_20K_DIR)
	$(SILOOM) gowin \
		$(if $(GW2A_DB),--db $(GW2A_DB)) \
		--part $(GW2A_PART) \
		$(addprefix --sv ,$(VERILOG_20K_FILES)) \
		--top top \
		--cst tangprimer20k.cst \
		--sdc tangprimer20k.sdc \
		--opt \
		--report-timing 5 \
		--pnr-json $(PNR_20K_JSON)

$(BITSTREAM_20K): $(PNR_20K_JSON)
	$(if $(APICULA_DIR),PYTHONPATH=$(APICULA_DIR)) gowin_pack \
		-d GW2A-18C \
		--mspi_as_gpio --sspi_as_gpio --done_as_gpio --ready_as_gpio \
		-o $(BITSTREAM_20K) \
		$(PNR_20K_JSON)

prog-20k: $(BITSTREAM_20K)
	openFPGALoader -b tangprimer20k $(if $(BUSDEV_20K),--busdev-num $(BUSDEV_20K)) $<

flash-20k: $(BITSTREAM_20K)
	openFPGALoader -b tangprimer20k $(if $(BUSDEV_20K),--busdev-num $(BUSDEV_20K)) -f $<

test-20k:
	@set -eu; build=$$(mktemp -d); trap 'rm -rf "$$build"' EXIT; \
	iverilog -g2012 -I src -o "$$build/ddr3_bridge_tb" \
		src/ddr3_norbert_bridge.v tests/ddr3_bridge_tb.sv; \
	vvp "$$build/ddr3_bridge_tb"; \
	iverilog -g2012 -DSIM -I src -o "$$build/ddr3_calib_tb" \
		src/ddr3_controller.v tests/ddr3_calib_tb.sv; \
	vvp "$$build/ddr3_calib_tb"; \
	iverilog -g2012 -I src -o "$$build/ulpi_usb2_tb" \
		src/ulpi_usb2_bulk.v src/async_fifo.v tests/ulpi_usb2_tb.sv; \
	vvp "$$build/ulpi_usb2_tb"

.PHONY: fw-build fw-flash webui-bundle-20k webui-flash-20k test-soc
fw-build:
	cd fw && RUSTC_BOOTSTRAP=1 cargo build --release -Z build-std=core
	llvm-objcopy -O binary fw/target/riscv32im-unknown-none-elf/release/norbert20k-fw fw/target/norbert20k-fw.bin

fw-flash: fw-build
	openFPGALoader -b tangprimer20k $(if $(BUSDEV_20K),--busdev-num $(BUSDEV_20K)) -f --external-flash -o 0x200000 fw/target/norbert20k-fw.bin

webui-bundle-20k: webui
	mkdir -p $(BUILD_20K_DIR)
	python3 -c 'import gzip, os, re, struct, sys; ct = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8", ".js": "application/javascript", ".wasm": "application/wasm"}; files = sorted(os.path.relpath(os.path.join(r, f), "dist").replace(os.sep, "/") for r, _, fs in os.walk("dist") for f in fs); assert 0 < len(files) <= 64, f"bundle file count {len(files)} exceeds 64"; off = 16 + len(files) * 96; blobs = []; entries = []; [((p := ("/" + f).encode()), (assert_ok := (len(p) < 48 or sys.exit(f"path too long: {f}"))), (gz := gzip.compress(open(os.path.join("dist", f), "rb").read(), 9)), (imm := 1 if re.search(r"-[0-9a-f]{16}(?:_bg)?\.(?:js|css|wasm)$$", f) else 0), entries.append(p.ljust(48, b"\0") + ct.get(os.path.splitext(f)[1], "application/octet-stream").encode()[:31].ljust(32, b"\0") + struct.pack("<IIII", 1, imm, off, len(gz))), blobs.append(gz), (off := off + len(gz)), (pad := (4 - off % 4) % 4), blobs.append(b"\0" * pad), (off := off + pad)) for f in files]; assert off <= 4 * 1024 * 1024, f"bundle size {off} exceeds 4 MiB"; out = b"NRBW" + struct.pack("<III", 1, len(files), off) + b"".join(entries) + b"".join(blobs); open("$(BUILD_20K_DIR)/webui.nrbw", "wb").write(out); print(f"Packed {len(files)} files into $(BUILD_20K_DIR)/webui.nrbw ({len(out)} bytes)")'

webui-flash-20k: webui-bundle-20k
	openFPGALoader -b tangprimer20k $(if $(BUSDEV_20K),--busdev-num $(BUSDEV_20K)) --external-flash -o 0x400000 $(BUILD_20K_DIR)/webui.nrbw

# The SoC test boots the firmware against a FAT16 TF card holding boot
# defaults packed by spi-flash-tool for a 128 KiB chip: a 4 KiB image at
# 0x1000 over a 0xA5 fill. The save it requests names a new file, SAVED.BIN.
test-soc: fw-build
	@set -eu; build=$$(mktemp -d); trap 'rm -rf "$$build"' EXIT; \
	python3 -c 'data = open("fw/target/norbert20k-fw.bin","rb").read(); open("fw/target/norbert20k-fw.hex","w").write("".join(f"{b:02x}\n" for b in data))'; \
	cargo build --quiet --manifest-path tool/Cargo.toml --bin spi-flash-tool; \
	python3 -c 'import random; random.seed(20); open("'"$$build"'/image.bin","wb").write(bytes(random.randrange(256) for _ in range(4096)))'; \
	mkdir "$$build/card" "$$build/save"; \
	tool/target/debug/spi-flash-tool boot pack --chip W25X10 --offset 0x1000 --fill 0xa5 --start \
		--image "$$build/image.bin" --out-dir "$$build/card" >/dev/null; \
	tool/target/debug/spi-flash-tool boot pack --chip W25X10 --offset 0x1000 --fill 0xa5 --start \
		--image "$$build/image.bin" --name SAVED.BIN --out-dir "$$build/save" >/dev/null; \
	truncate -s 32M "$$build/tf.img"; \
	echo 'start=63, type=06' | sfdisk --quiet "$$build/tf.img"; \
	mkfs.fat -F 16 -s 8 --offset 63 "$$build/tf.img" 32736 >/dev/null; \
	mcopy -i "$$build/tf.img@@32256" "$$build/card/BOOT.NRB" "$$build/card/IMAGE.BIN" ::; \
	verilator --binary --timing -j 4 --top-module rv32_soc_tb -Isrc \
		-Wno-CASEINCOMPLETE -Wno-PINMISSING -Wno-TIMESCALEMOD \
		--Mdir "$$build/rv32_soc_tb" \
		src/rv32_cpu.v src/spi_xip_icache.v src/rmii_nic.v src/eth_p9_bridge.v \
		src/tf_spi.v src/fw_mailbox.v src/soc_top.v \
		src/glue.v src/host_protocol.v src/chip_profile_store.v src/spi_program.v \
		src/sdram_client_mux.v \
		src/uart.v src/fifo.v src/util.v tests/rv32_soc_tb.sv >"$$build/rv32_soc_tb.log" 2>&1 \
		|| { cat "$$build/rv32_soc_tb.log"; exit 1; }; \
	"$$build/rv32_soc_tb/Vrv32_soc_tb" +tfimg="$$build/tf.img" \
		+tfimage="$$build/image.bin" +tfmanifest="$$build/card/BOOT.NRB" \
		+tfsave="$$build/save/BOOT.NRB"

clean:
	rm -rf impl

# Program FT2232H EEPROM for async 245 FIFO mode on Channel A
ftdi-setup:
	ftdi_eeprom --flash-eeprom ft2232h.conf
	@echo ""
	@echo "EEPROM programmed. Unplug and replug the FT2232H now."

# Build the spi-flash-tool (default: ftdi-nusb backend, pure Rust)
tool:
	cargo build --release --manifest-path tool/Cargo.toml
	@echo "Tool built: tool/target/release/spi-flash-tool"

# Build and serve the browser UI with Trunk.
webui:
	trunk build --release

webui-serve:
	trunk serve

help:
	@echo "Tang Primer 25K SPI Flash Emulator"
	@echo ""
	@echo "  make build   - Synthesize + PnR (default, requires gw_sh)"
	@echo "  make build-oss - Experimental open-source build (yosys/nextpnr/apicula)"
	@echo "  make build-oss-tuned - Tuned Tang Primer 25K open-source build"
	@echo "  make prog-oss  - Program the open-source bitstream (volatile)"
	@echo "  make prog    - Program FPGA (volatile)"
	@echo "  make flash   - Program to flash (persistent)"
	@echo "  make test-clocks - Check PLL/SDC consistency and required OSS clock targets"
	@echo "  make lint    - Check Verilog with Yosys and Verilator"
	@echo "  make test    - Simulate SPI, SDRAM, TOCTOU, FIFO, logger, UART and FT245"
	@echo "  make test-gate - Run the testbenches on the Yosys GW5A netlist"
	@echo "  make tool    - Build spi-flash-tool (ftdi-nusb backend, default)"
	@echo "  make webui  - Build the WebUSB/Web Serial browser UI"
	@echo "  make webui-serve - Build and serve the UI at http://localhost:8081"
	@echo "  make ftdi-setup - Program FT2232H EEPROM for 245 FIFO"
	@echo "  make clean   - Clean build artifacts"
