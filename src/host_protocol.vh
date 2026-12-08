// Host serial protocol shared by the UART and FT245 transports: command
// opcodes, TOCTOU sub-commands and the CMD_LOGPOLL framing and packet
// types. Included inside glue.v and logger.v.
//
// tool/src/rtl_sync.rs parses this file and checks tool/src/protocol.rs
// against it, so `cargo test` fails if the two drift apart.

localparam VERSION = 8'h0A;  // Version 10: 4-bit native SD card emulation

localparam
    CMD_NOP          = 8'h00,
    CMD_VERSION      = 8'h30,
    CMD_RAMREAD      = 8'h31,
    CMD_RAMWRITE     = 8'h32,
    CMD_CHIPCONFIG   = 8'h33,
    CMD_START        = 8'h34,  // Enable emulation (NOR or SD)
    CMD_STOP         = 8'h35,  // Disable emulation
    CMD_STATUS       = 8'h36,  // Query running state
    CMD_HOLDCTL      = 8'h37,  // Assert/release target flash #HOLD
    CMD_LOGCTL       = 8'h38,  // Enable/disable bus logging capture
    CMD_TOCTOU       = 8'h39,  // TOCTOU trap management
    CMD_LOGPOLL      = 8'h3A,  // Drain logger ring FIFO
    CMD_PREFETCH     = 8'h3B,  // Read and clear the SDRAM prefetch fault flags
    CMD_CHIPPROFILE  = 8'h3C,  // 128-byte behavior profile; only while stopped
    CMD_MODE         = 8'h3D,  // Query/select emulation mode (0xFF=query, 0=NOR, 1=SD)
    CMD_SDCONFIG     = 8'h3E;  // 4-byte SD config: sectors[23:0] BE + flags (ro, hs, fall_launch)

// Emulation modes (CMD_MODE argument & internal selector)
localparam
    MODE_NOR         = 8'h00,
    MODE_SD          = 8'h01,
    MODE_QUERY       = 8'hFF;

// CMD_MODE reply bytes (non-zero, non-0xFF so read_ack never skips them)
localparam
    MODE_REPLY_NOR    = 8'h01,
    MODE_REPLY_SD     = 8'h02,
    MODE_REPLY_REJECT = 8'h03;

// CMD_PREFETCH reply byte. The FPGA keeps both flags set until a host read
// reports and clears them, so a fault hit during a long read is still
// visible once the transaction has ended.
localparam
    PREFETCH_UNDERRUN = 8'h01,  // An output sample used an unready SDRAM beat
    PREFETCH_THIN     = 8'h02,  // The next burst had not landed when needed
    PREFETCH_VALID    = 8'h80;  // Always set: a clean reply must not be 0x00 noise

// CMD_TOCTOU sub-commands
localparam
    TOCTOU_SET       = 8'h01,
    TOCTOU_ARM       = 8'h02,
    TOCTOU_DISARM    = 8'h03,
    TOCTOU_RESET     = 8'h04,
    TOCTOU_RESET_ALL = 8'h05;

// Terminator byte appended to every CMD_LOGPOLL response.  Log data
// bytes equal to the terminator or escape byte are byte-stuffed as
// 0xA5 0x00 (for 0xA0) or 0xA5 0x05 (for 0xA5), so the terminator is
// unambiguous even when raw packet payloads contain 0xA0.
localparam LOG_POLL_TERMINATOR = 8'hA0;
localparam LOG_POLL_ESCAPE     = 8'hA5;

// Log packet types written by logger.v (payload lengths in bytes)
localparam
    LOG_PKT_CMD      = 8'hA1,  // opcode (1)
    LOG_PKT_ADDR     = 8'hA2,  // address (4)
    LOG_PKT_END      = 8'hA3,  // byte count (3)
    LOG_PKT_TRAP     = 8'hA4,  // trap index, address (3), pad (1)
    LOG_PKT_LOST     = 8'hA6,  // dropped event count (2), saturated at 65535
    LOG_PKT_SD_CMD   = 8'hA7;  // {is_acmd, crc_err, cmd_idx[5:0]} (1), arg (4)
