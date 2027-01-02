// Host bus protocol: framing, register map and log records. Included inside
// the modules that implement them.
//
// tool/src/rtl_sync.rs parses this file and checks tool/src/protocol.rs
// against it, so `cargo test` fails if the two drift apart.
//
// Every transfer is made of 64-bit little-endian words. A request starts with
// a header word:
//
//   [7:0]   BUS_READ or BUS_WRITE; anything else here is skipped as line noise
//   [15:8]  tag, echoed in the status word
//   [31:16] length in words, not zero
//   [63:32] address in words; increments by one per word
//
// followed by the data words of a write. The reply is the data words of a
// read followed by one status word: BUS_STATUS, tag, and the error flag in
// bit 16. An error means at least one word was refused; refused reads return
// zero.
//
// Addresses below REG_BASE are DRAM bursts. They are refused unless emulation
// is stopped and drained.

localparam VERSION = 8'h0B;  // Version 11: framed register/memory bus

localparam
    BUS_READ   = 8'hB0,
    BUS_WRITE  = 8'hB1,
    BUS_STATUS = 8'hB2;

localparam REG_BASE = 32'h10000000;

// Registers, as offsets from REG_BASE. "Stopped" registers refuse writes
// unless emulation is stopped and drained.
localparam
    REG_ID         = 8'h00,  // RO [63:32] ID_MAGIC, [31:16] DRAM MiB, [8] SD support, [7:0] VERSION
    REG_STATUS     = 8'h01,  // RO see STATUS_*
    REG_RUN        = 8'h02,  // [0] run emulation; refused while draining or NOR is unconfigured
    REG_HOLD       = 8'h03,  // [0] assert the target flash's #HOLD
    REG_LOG_ENABLE = 8'h04,  // [0] capture activity
    REG_FAULTS     = 8'h05,  // RO prefetch faults, see FAULT_*; cleared by the read
    REG_MODE       = 8'h06,  // Stopped. [0] 0 = SPI NOR, 1 = SD card
    REG_SD_CONFIG  = 8'h07,  // Stopped. [23:0] sectors (0 = all), [24] read-only, [25] high speed, [26] falling launch
    REG_TRAP_CTL   = 8'h08,  // [3:0] arm, [7:4] disarm, [11:8] clear triggered
    REG_NOR_CHIP   = 8'h09,  // Stopped. [23:0] JEDEC ID, [24] 4-byte, [55:32] capacity in bursts - 1
    REG_NOR_HINTS  = 8'h0A,  // Stopped. Four words: profile bytes 0-31
    REG_NOR_OPS    = 8'h0E,  // Stopped. Erase opcodes, {native, plain} per descriptor
    REG_NOR_COMMIT = 8'h0F,  // Stopped. [11:0] regions per descriptor, [12] profile valid; writing it completes a configuration
    REG_TRAPS      = 8'h10,  // Two words per trap: [23:0] start and [47:24] mask, then [23:0] replacement; the second commits both
    REG_CARD       = 8'h18,  // TF card, see CARD_*
    REG_ERASE      = 8'h20,  // Stopped. 32 rows {[51:24] region end, [23:0] burst mask}, eight per descriptor
    REG_SFDP       = 8'h40,  // Stopped. 16 words
    REG_LOG        = 8'h80;  // RO 128-word window; every word read pops one log record, 0 = empty

localparam ID_MAGIC = 32'h4E4F5262;  // "NORb"

// REG_STATUS bits
localparam
    STATUS_RUNNING    = 0,  // The target is being served
    STATUS_BUSY       = 1,  // Not stopped, or stopped with accepted work still draining
    STATUS_CONFIGURED = 2,  // No NOR configuration is half written
    STATUS_MODE_SD    = 3;

// REG_CARD. At power-on, and when asked to, the Tang Primer 20K's firmware
// stops emulation and plays back BOOT.NRB from its TF card: one BUS_WRITE frame
// in every 512-byte sector, with VERSION as the tag, until the end of the file
// or a header of zeros. Any other write to REG_RUN ends that, so that a host can
// always take over.
//
// Write: [0] one of these, [31:8] sectors to save. Refused without a firmware
// or while it is busy.
localparam
    CARD_PLAY = 0,
    CARD_SAVE = 1;  // Make a file of DRAM, from address 0; stops emulation
// Read: [7:0] one of these, [15:8] why it failed, [23:16] percentage done
localparam
    CARD_NONE   = 0,  // There is no firmware
    CARD_IDLE   = 1,
    CARD_BUSY   = 2,
    CARD_DONE   = 3,
    CARD_FAILED = 4;
localparam
    CARD_ERROR_NO_CARD   = 1,
    CARD_ERROR_NO_FILE   = 2,
    CARD_ERROR_ACCESS    = 3,  // The card, or its FAT file system
    CARD_ERROR_BAD_FILE  = 4,  // Not a recording, or one for another VERSION
    CARD_ERROR_REFUSED   = 5,  // By the bus
    CARD_ERROR_TAKEN     = 6,  // A host started or stopped emulation
    CARD_ERROR_NOT_READY = 7;  // DRAM, or the target's last operation

// REG_FAULTS bits
localparam
    FAULT_UNDERRUN = 0,  // An output sample used an unready SDRAM beat
    FAULT_THIN     = 1;  // The next burst had not landed when needed

// Log records: [35:32] type, [31:0] payload
localparam
    LOG_CMD    = 4'h1,  // SPI opcode
    LOG_ADDR   = 4'h2,  // SPI address
    LOG_END    = 4'h3,  // Bytes read in the transaction
    LOG_TRAP   = 4'h4,  // [25:24] index, [23:0] address
    LOG_SD_CMD = 4'h5,  // [7] ACMD, [6] CRC error, [5:0] index; LOG_SD_ARG follows
    LOG_SD_ARG = 4'h6,
    LOG_LOST   = 4'h7;  // Events dropped at this point, saturating
