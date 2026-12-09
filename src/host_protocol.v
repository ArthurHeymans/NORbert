// Host protocol, transport selection, configuration and TOCTOU control.
// SDRAM requests use the host client port; program/RMW is a separate owner.
//
// Ported for Tang Primer 25K with 64MB external SDRAM (23-bit burst addresses)
// Serial path uses 25-bit access_addr = {chip, row[12:0], bank[1:0], col[8:0]}
//
// Accepts bytes from EITHER UART or FT245, each through its own receive
// FIFO.  When idle (no active command), whichever port has a byte first
// becomes the "active port" for that entire command; bytes from the other
// port wait in their FIFO until the command ends.  Responses are routed
// back to the same port.
//
// A byte is only popped when it can be processed, never dropped: bytes of
// the SDRAM/configuration commands (RAMREAD, RAMWRITE, CHIPCONFIG) wait
// while the SPI bus is selected or the program engine owns SDRAM. All
// other commands (including HOLDCTL, LOGCTL and TOCTOU and their argument
// bytes) touch neither and are processed regardless of the SPI bus.
//
// SPI emulation is gated by `spi_running`, controlled by the START (0x34)
// and STOP (0x35) serial commands.  At power-on/reset the FPGA starts in
// STOPPED state, which means spi_trx is held in reset via top.v (so SPI
// pin state never blocks serial traffic) and all serial commands are
// accepted.  When RUNNING, the SDRAM/configuration commands (RAMREAD,
// RAMWRITE, CHIPCONFIG) are rejected until the host sends STOP; all other
// commands keep working so the host can reach NORbert regardless of what
// the emulated master is doing.

`default_nettype none

module host_protocol #(
    parameter integer MAX_BURST_BITS = 23
) (
    input wire clk,
    input wire reset,

    // UART / Port-0 byte interface
    input wire rxd_abort,
    input wire rxd_strobe,
    input wire [7:0] rxd_data,
    output wire rxd_ready,

    input wire txd_ready,
    output reg txd_strobe,
    output reg [7:0] txd_data,

    // FT245 / USB Bulk byte interface (pull-based via RX FIFO)
    input wire ft_bus_reset,
    input wire ft_rx_data_available,
    input wire [7:0] ft_rx_data,
    output reg ft_rx_pop,

    input wire ft_txd_ready,
    output reg ft_txd_strobe,
    output reg [7:0] ft_txd_data,

    // SDRAM control signals
    output wire [1:0] sdram_access_cmd, // 00=nop 01=read 10=write 11=activate
    output wire [25:0] sdram_access_addr,  // 26-bit: {24-bit burst addr, 2'b00}
    output reg sdram_inhibit_refresh,
    input wire sdram_cmd_busy,
    input wire sdram_access_accept, // A posted command was actually dispatched

    input wire [63:0] sdram_read_buffer,
    input wire sdram_read_busy,

    output wire [63:0] sdram_write_buffer,
    
    // SPI signals
    input wire spi_reset,
    input wire spi_csel,
    
    input wire spi_writing,
    input wire pp_init_done, pp_init_finishing,
    output wire program_allowed,
    output reg [3:0] trap_triggered,
    
    
    // Chip configuration outputs (from CHIPCONFIG command)
    output reg [23:0] cfg_jedec_id,
    output reg cfg_4byte,
    output reg [23:0] cfg_chip_erase_bursts,
    output wire [459:0] cfg_profile,
    output wire cfg_erase_wren,
    output wire [4:0] cfg_erase_waddr,
    output wire [51:0] cfg_erase_wdata,
    output reg cfg_profile_valid,
    output reg [31:0] cfg_profile_epoch,
    
    // SFDP table read interface (for spi_trx)
    input wire spi_clk,              // SPI clock: read-port clock for the SFDP BSRAM
    input wire [6:0] sfdp_raddr,
    output wire [7:0] sfdp_rdata,     // Synchronous BSRAM read, invalid bytes read as 0xFF
    
    // SPI emulation enable (1 = running, 0 = stopped).
    // Exported to top.v which uses it to gate spi_reset feeding both
    // spi_trx and back into this module -- so while stopped the SPI pins
    // are ignored and serial commands always have a clear path.
    output wire spi_running,

    // Target flash HOLD control (active high: 1 = assert #HOLD on target)
    output reg hold_out,

    // Logging control: 1 = logger captures SPI events into the ring
    // FIFO; 0 = logger ignores events.  The host drains the FIFO via
    // CMD_LOGPOLL regardless of this flag (so residual bytes remain
    // retrievable after LOGCTL stop).
    output reg log_active,

    // Logger ring FIFO read interface -- glue pops bytes here while
    // serving a CMD_LOGPOLL response.
    input wire log_fifo_data_available,
    input wire [7:0] log_fifo_read_data,
    output reg log_fifo_read_strobe,

    // TOCTOU trap interface
    // Structured log inputs (synchronized from SPI domain)
    input wire log_addr_valid_sync, // Pulse: address phase complete (system clock)
    input wire [23:0] log_addr_sync,// Flash byte address (latched when valid)
    input wire spi_active_sync,     // SPI CS active (synchronized)

    // SDRAM prefetch diagnostics (spi_prefetch, SPI clock domain). These
    // are per-transaction flags, cleared at the next transaction's first
    // clock; glue latches them so a host read still sees them afterwards.
    input wire prefetch_underrun,
    input wire prefetch_thin,

    // TOCTOU redirect outputs (directly to address mux in top.v)
    output reg redirect_active,
    // The trap comparison for the previous cycle's address event is still
    // running. With that event cycle (in top.v) this covers the whole time
    // the redirect decision is not final.
    output reg trap_check_pending,
    output reg [23:0] redirect_mask,    // Burst address mask bits
    output reg [23:0] redirect_base,    // Burst address replacement base

    // TOCTOU trap notification (to logger)
    output reg trap_notify_strobe,
    output reg [1:0] trap_notify_index,
    output reg [23:0] trap_notify_addr,

    // Firmware mailbox (fw_mailbox). Boards without firmware tie
    // fw_accept low and fw_status to FW_STATE_ABSENT.
    output reg fw_open,
    output reg [7:0] fw_op,
    output reg fw_wr,
    output reg [7:0] fw_wdata,
    output reg fw_commit,
    input wire fw_accept,
    input wire [31:0] fw_status,

    // Nothing from Port 0 is queued, being parsed or waiting to be answered,
    // so a Port 0 client may start a new command without splitting another.
    output wire port0_idle,

    output reg [7:0] led
);

    `include "host_protocol.vh"

    // Max log bytes sent per poll.  Bounds response length so the host
    // cannot be starved by a busy SPI master filling the FIFO faster
    // than it can be drained.  Remaining data is delivered on the next
    // poll.
    localparam [7:0] LOG_POLL_MAX = 8'd255;

    reg [7:0] cmd;
    reg [7:0] in_count;
    reg profile_check_active;
    
    // Idle timeout: reset the parser if no byte arrives while waiting for
    // the next input byte of a multi-byte command. Handles spurious bytes
    // from the USB-UART bridge on port open/close. Headers time out after
    // 2^16 cycles (~546us). Incoming payloads (RAMWRITE, CHIPCONFIG SFDP,
    // and CHIPPROFILE) get 2^22 cycles (~35ms): after a timeout the
    // remaining payload bytes would be parsed as commands, so a USB stall
    // inside a block must not trigger it. Hosts wait longer than that
    // before resynchronizing (tool/src/protocol.rs).
    reg [22:0] serial_idle_count;
    wire serial_payload_timeout = (cmd == CMD_RAMWRITE && in_count > 8'd5) ||
                                  (cmd == CMD_CHIPCONFIG && in_count == 8'd9) ||
                                  (cmd == CMD_CHIPPROFILE && !profile_check_active) ||
                                  (cmd == CMD_FWCALL && in_count == 8'd4);
    wire serial_idle_expired_next = serial_payload_timeout ?
                                    serial_idle_count[22] : serial_idle_count[16];
    reg serial_idle_expired_q;

    reg [23:0] addr;       // 24-bit burst address (128 MiB)
    reg [15:0] len;        // 16-bit burst count (v3: 2 header bytes)
    reg [15:0] write_rx_len; // Remaining RAMWRITE bursts to receive from RX FIFO

    reg [2:0] read_state;
    reg [2:0] read_pos;
    reg [63:0] read_tx_buf;
    reg        read_tx_active;
    reg [2:0]  read_tx_pos;

    reg [2:0] write_state;
    reg [2:0] write_pos;

    // CMD_LOGPOLL state machine.
    //   log_poll_state 0 = idle
    //                  1 = fetch next byte from logger FIFO into log_poll_byte
    //                  2 = emit/escape log_poll_byte via reply slot
    //                  3 = emit escaped byte payload via reply slot
    //                  4 = emit 0xA0 terminator via reply slot and return to idle
    reg [2:0] log_poll_state;
    reg [7:0] log_poll_remain;       // raw log bytes still allowed before terminator
    reg [7:0] log_poll_byte;         // staged raw byte from logger FIFO
    reg [7:0] log_poll_escape_code;  // second byte after LOG_POLL_ESCAPE

    reg txd_strobe_buf;
    reg txd_port_buf;
    reg [7:0] txd_data_buf;
    
    reg rxd_strobe_buf;
    reg [7:0] rxd_data_buf;

    wire sdram_busy = (sdram_access_cmd != 0) || sdram_cmd_busy || sdram_read_busy;
    
    reg [63:0] write_buffer;
    reg write_buf_full;  // One complete RAMWRITE burst owned until SDRAM retirement
    
    reg [1:0] spi_csel_buf;

    // -----------------------------------------------------------
    // SDRAM prefetch fault latch
    //
    // spi_prefetch's flags live in the SPI clock domain and stay high until
    // the next transaction. Synchronize them, then latch each rising edge:
    // latching levels would re-report the same fault after a host read while
    // the SPI transaction (or the gap before the next one) is still active.
    // An address phase leaves plenty of clocks with the flags low before a
    // subsequent transaction can raise them again.
    //
    // The synchronizer and edge history keep tracking through reset: a flag
    // still high from before a reset is then an old level, not a new edge,
    // so reset clears a latched fault without it coming straight back.
    // -----------------------------------------------------------
    reg [1:0] prefetch_faults;
    reg [1:0] prefetch_faults_sync1 = 2'b00;
    reg [1:0] prefetch_faults_sync2 = 2'b00;
    reg [1:0] prefetch_faults_prev = 2'b00;
    wire [1:0] prefetch_faults_event = prefetch_faults_sync2 & ~prefetch_faults_prev;
    wire [1:0] prefetch_faults_now = prefetch_faults | prefetch_faults_event;

    always @(posedge clk) begin
        prefetch_faults_sync1 <= {prefetch_thin, prefetch_underrun};
        prefetch_faults_sync2 <= prefetch_faults_sync1;
        prefetch_faults_prev <= prefetch_faults_sync2;
    end
    
    // Active port selection: 0 = UART, 1 = FT245
    // Latched when a command byte arrives while idle.
    reg active_port;

    // Retained single-byte replies: {port, byte} stay latched until the
    // destination transport accepts them, decoupled from command side effects.
    // Deferred boot START has its own slot so another port can still issue
    // status/version queries while page-buffer initialization finishes.
    reg reply_pending;
    reg reply_port;
    reg [7:0] reply_data;
    reg stop_ack_pending;
    reg stop_ack_port;
    reg start_ack_pending;
    reg start_ack_port;

    // CMD_FWCALL payload bookkeeping and the CMD_FWSTAT reply shifter.
    reg [15:0] fw_call_left;
    reg [7:0]  fw_call_reply;
    wire       fw_call_ok = fw_call_reply == FWCALL_QUEUED;
    // Decided from the header: the length and whether the mailbox is free.
    wire [15:0] fw_call_len = {fw_call_left[15:8], rxd_data_buf};
    wire [7:0]  fw_call_decision = fw_status[7:0] == FW_STATE_ABSENT ? FWCALL_REJECTED :
                                   fw_call_len > 16'd512             ? FWCALL_REJECTED :
                                   fw_accept                         ? FWCALL_QUEUED :
                                                                       FWCALL_BUSY;
    reg [1:0]  fw_stat_left;
    reg [23:0] fw_stat_rest;

    wire cmd_idle = !reply_pending && !stop_ack_pending && (fw_stat_left == 2'd0) &&
                    !profile_check_active &&
                    (cmd == CMD_NOP) && (in_count == 0) &&
                    (read_state == 3'd0) && !read_tx_active && (write_state == 3'd0) &&
                    !write_buf_full && (log_poll_state == 0);

    // SDRAM/configuration commands wait while SPI or accepted program work
    // owns RAM. With SPI stopped the gate reduces to !spi_writing; STOP may
    // still be draining accepted work while cancelling uncommitted commands.
    wire serial_gate = (spi_reset || spi_csel_buf[1]) && !spi_writing;

    // Commands that never touch SDRAM, chip configuration or spi_trx state.
    // They and their argument bytes bypass the SDRAM gate.
    function ungated_opcode;
        input [7:0] op;
        begin
            case (op)
            CMD_VERSION, CMD_START, CMD_STOP, CMD_STATUS, CMD_PREFETCH,
            CMD_LOGPOLL, CMD_HOLDCTL, CMD_LOGCTL, CMD_TOCTOU,
            CMD_FWCALL, CMD_FWSTAT:
                ungated_opcode = 1'b1;
            default:
                ungated_opcode = 1'b0;
            endcase
        end
    endfunction

    // UART receive FIFO. The UART has no flow control, so its bytes are
    // buffered here like the FT245's (in top.v) instead of being dropped
    // while they cannot be processed.
    wire uart_rx_available;
    wire [7:0] uart_rx_data;
    wire uart_rx_space;
    assign rxd_ready = uart_rx_space;
    reg uart_rx_pop;
    wire uart_rx_flush = rxd_abort;
    fifo #(.WIDTH(8), .NUM(16), .FREESPACE(3)) uart_rx_fifo(
        .clk(clk), .reset(reset || uart_rx_flush),
        .write_data(rxd_data), .write_strobe(rxd_strobe && uart_rx_space),
        .space_available(uart_rx_space),
        .data_available(uart_rx_available), .more_available(),
        .read_data(uart_rx_data), .read_strobe(uart_rx_pop));

    // Pull arbitration. Between commands either port may start one; during
    // a command only its port is read, and nothing is read while LOGPOLL
    // drains, a RAMREAD response streams, a RAMWRITE burst is owned by
    // SDRAM, CHIPPROFILE validates, or a reply byte waits for TX. A byte is
    // popped only if it will be processed: the next one opens or continues
    // an ungated command, or the SDRAM gate is open. Both FIFOs pop with
    // registered strobes, so rx_hold spaces pops two cycles apart (well
    // within the FT245's ~22-cycle byte delivery).
    reg rx_hold;
    wire cmd_ungated = cmd == CMD_HOLDCTL || cmd == CMD_LOGCTL || cmd == CMD_TOCTOU ||
                       cmd == CMD_FWCALL;
    wire fast_write_rx_ok = (cmd == CMD_RAMWRITE) &&
                            (in_count == 8'd6) && !write_buf_full && (write_rx_len != 16'd0);
    wire rx_waiting_for_byte = (in_count != 0) &&
                               (read_state == 3'd0) &&
                               ((write_state == 3'd0) || fast_write_rx_ok) &&
                               !write_buf_full &&
                               !profile_check_active &&
                               (log_poll_state == 3'd0);
    wire rx_expecting_data = rx_waiting_for_byte && !serial_idle_expired_q;
    wire rx_parser_ready = !rx_hold && (cmd_idle || rx_expecting_data);
    wire ft_rx_take = rx_parser_ready && ft_rx_data_available &&
                      (cmd_idle || active_port) &&
                      (serial_gate || (cmd_idle ? ungated_opcode(ft_rx_data) : cmd_ungated));
    wire uart_rx_take = !uart_rx_flush && rx_parser_ready && uart_rx_available && !ft_rx_take &&
                        (cmd_idle || !active_port) &&
                        (serial_gate || (cmd_idle ? ungated_opcode(uart_rx_data) : cmd_ungated));

    // Pipeline-aware per-port TX flow control.
    // UART needs a 2-cycle cooldown after txd_strobe_buf fires; port 1
    // (USB bulk FIFO or FT245) reports immediate back-pressure via ft_txd_ready.
    // The !txd_strobe_buf term serializes the shared output staging register.
    reg [1:0] uart_tx_wait;
    wire uart_can_send = txd_ready && (uart_tx_wait == 2'd0) && !txd_strobe_buf;
    wire ft_can_send   = ft_txd_ready && !txd_strobe_buf;
    wire reply_can_send = reply_port     ? ft_can_send : uart_can_send;
    wire stop_can_send  = stop_ack_port  ? ft_can_send : uart_can_send;
    wire start_can_send = start_ack_port ? ft_can_send : uart_can_send;

    wire reply_tx_fire = reply_pending && reply_can_send;
    wire stop_tx_fire  = !reply_tx_fire && stop_ack_pending &&
                         spi_reset && !spi_writing && pp_init_done && stop_can_send;
    wire start_tx_fire = !reply_tx_fire && !stop_tx_fire && start_ack_pending &&
                         (pp_init_done || pp_init_finishing) && start_can_send;

    // Heartbeat counter
    reg [25:0] heartbeat;
    

    reg [1:0] host_access_cmd;
    reg [25:0] host_access_addr;
    reg [63:0] host_write_data;
    reg spi_run_requested;
    assign spi_running = spi_run_requested && pp_init_done;

    // A program command can take ownership only between host commands: a
    // multi-byte command's remaining bytes must not wait behind it.
    assign program_allowed = spi_csel_buf[1] && in_count == 0 &&
                             !profile_check_active &&
                             read_state == 0 && !read_tx_active && write_state == 0 &&
                             !write_buf_full && host_access_cmd == 0 &&
                             !sdram_cmd_busy && !sdram_read_busy;
    assign port0_idle = !uart_rx_available && !rxd_strobe_buf &&
                        !(reply_pending && !reply_port) &&
                        !(fw_stat_left != 2'd0 && !reply_port) &&
                        !(txd_strobe_buf && !txd_port_buf) && !txd_strobe &&
                        !(stop_ack_pending && !stop_ack_port) &&
                        !(start_ack_pending && !start_ack_port) &&
                        (active_port ||
                         (cmd == CMD_NOP && in_count == 0 && !profile_check_active &&
                          read_state == 3'd0 && write_state == 3'd0 && !write_buf_full &&
                          log_poll_state == 3'd0));
    assign sdram_access_cmd = host_access_cmd;
    assign sdram_access_addr = host_access_addr;
    assign sdram_write_buffer = host_write_data;

    // SFDP table storage: 128 bytes in a dual-clock BSRAM.  A valid
    // length makes unwritten bytes read as 0xFF without a boot scrub
    // competing with CHIPCONFIG for the write port.  Configuration is
    // stable while SPI runs; a zero/shorter table hides old contents.
    reg [7:0] sfdp_mem [0:127];
    reg [6:0] sfdp_waddr;
    reg [7:0] sfdp_wdata;
    reg sfdp_wren;
    reg [7:0] sfdp_valid_len;
    reg [7:0] sfdp_read_byte;
    reg sfdp_read_valid;
    assign sfdp_rdata = sfdp_read_valid ? sfdp_read_byte : 8'hFF;
    
    // CHIPCONFIG state
    reg [23:0] cfg_jedec_buf;
    reg cfg_4byte_buf;
    reg [23:0] cfg_erase_buf;
    reg cfg_sfdp_reject;
    reg [6:0] sfdp_wr_pos;
    reg [7:0] cfg_sfdp_remaining;
    reg profile_incomplete;
    reg [2:0] profile_check_index = 0;
    reg profile_header_good;
    reg profile_start, profile_byte_valid;
    reg [7:0] profile_byte_data;
    wire profile_done, profile_bad;
    wire [27:0] profile_capacity = {1'b0, cfg_chip_erase_bursts, 3'b000} + 28'd8;
    chip_profile_store profile_store(
        .clk(clk), .reset(reset), .start(profile_start),
        .byte_valid(profile_byte_valid), .byte_data(profile_byte_data),
        .capacity(profile_capacity), .profile(cfg_profile),
        .done(profile_done), .bad(profile_bad), .erase_wren(cfg_erase_wren),
        .erase_waddr(cfg_erase_waddr), .erase_wdata(cfg_erase_wdata)
    );

    // Fixed commands must never be reinterpreted as addressed erasers.
    function profile_reserved_opcode;
        input [7:0] opcode;
        begin
            case (opcode)
                8'h00,8'hff,8'h01,8'h02,8'h03,8'h04,8'h05,8'h06,
                8'h0b,8'h0c,8'h12,8'h13,8'h15,8'h16,8'h17,8'h31,
                8'h35,8'h36,8'h39,8'h3b,8'h3c,8'h42,8'h4b,8'h5a,
                8'h60,8'h62,8'h66,8'h6b,8'h6c,8'h72,8'h98,8'h99,
                8'h9e,8'h9f,8'had,8'hb7,8'hbb,8'hbc,8'hc5,8'hc7,
                8'hc8,8'he9,8'heb,8'hec,8'h11,8'h32,8'h34,8'h38: profile_reserved_opcode = 1;
                default: profile_reserved_opcode = 0;
            endcase
        end
    endfunction
    function profile_header_valid;
        input [459:0] p;
        begin
            profile_header_valid = p[7:0] == 2 && p[15:8] <= 5 && p[15:8] != 1 && p[231:224] <= 8 &&
                p[255:232] == 0 && p[127:120] == 0 && p[55:48] == 0 && p[223:200] == 0 &&
                (p[103:96] & (p[23:16] | p[63:56] | 8'h83)) == 0 &&
                ((p[23:16] | p[63:56]) & 8'h03) == 0 &&
                (cfg_jedec_id[7:0] == 8'hc2 || (p[111:104] & 8'h41) == 0) &&
                !p[79] && p[87:85] == 0 && p[199:195] == 0 && profile_capacity >= 28'd256 &&
                (profile_capacity & (profile_capacity - 1'b1)) == 0;
        end
    endfunction
    // Fetch the first descriptor while checking the header, then fetch
    // each next descriptor while validating the current one. Registering
    // the fixed slices separates the mux from opcode validation without
    // adding a cycle before publication or ACK.
    reg [18:0] profile_check_descriptor, profile_descriptor_q;
    reg [2:0] profile_previous_mask, profile_previous_mask_q;
    always @* begin
        profile_check_descriptor = 0;
        profile_previous_mask = 0;
        case (profile_check_index)
            0: profile_check_descriptor = {cfg_profile[322:320],cfg_profile[271:256]};
            1: begin
                profile_check_descriptor = {cfg_profile[325:323],cfg_profile[287:272]};
                profile_previous_mask = 3'b001;
            end
            2: begin
                profile_check_descriptor = {cfg_profile[328:326],cfg_profile[303:288]};
                profile_previous_mask = 3'b011;
            end
            3: begin
                profile_check_descriptor = {cfg_profile[331:329],cfg_profile[319:304]};
                profile_previous_mask = 3'b111;
            end
        endcase
    end
    // Validate one descriptor per clock; all previous-opcode slices are
    // constant at elaboration, including cross regular/native collisions.
    function profile_descriptor_valid;
        input [18:0] descriptor_data;
        input [63:0] opcodes;
        input [2:0] previous_mask;
        integer previous;
        reg [7:0] op, native_op;
        begin
            op = descriptor_data[7:0]; native_op = descriptor_data[15:8];
            profile_descriptor_valid = 1;
            if (descriptor_data[18:16] == 0) begin
                if (op != 0 || native_op != 0) profile_descriptor_valid = 0;
            end else begin
                if (profile_reserved_opcode(op) || (native_op != 0 && profile_reserved_opcode(native_op)) ||
                    op == native_op) profile_descriptor_valid = 0;
                for (previous=0; previous<3; previous=previous+1)
                    if (previous_mask[previous] && (op == opcodes[previous*16 +:8] || op == opcodes[previous*16+8 +:8] ||
                        (native_op != 0 && (native_op == opcodes[previous*16 +:8] || native_op == opcodes[previous*16+8 +:8]))))
                        profile_descriptor_valid = 0;
            end
        end
    endfunction
    
    // TOCTOU trap table (4 entries). Keep in flip-flops so Gowin does not
    // infer SSRAMs with deep reset/mux paths for a 4x24-bit table.
    (* syn_ramstyle = "registers" *) reg [23:0] trap_start [0:3];   // Byte address match value, pre-masked at SET
    (* syn_ramstyle = "registers" *) reg [23:0] trap_mask  [0:3];   // Byte address mask (1 = must match)
    (* syn_ramstyle = "registers" *) reg [23:0] trap_replace [0:3]; // Byte address replacement base
    reg [3:0]  trap_armed;           // Trap is active

    // Separate address comparison from the priority/redirect mux. This
    // adds one system clock, well inside the first (unredirected) SPI
    // burst; subsequent bursts still see the replacement address.
    reg [3:0] trap_match_pending;
    
    // TOCTOU command parsing state
    reg [7:0]  toctou_sub_cmd;
    reg [1:0]  toctou_index;
    reg [23:0] toctou_start_buf;
    reg [23:0] toctou_mask_buf;
    reg [15:0] toctou_replace_buf;
    
    // TOCTOU address check: detect rising edge of log_addr_valid_sync
    reg log_addr_valid_prev;
    // spi_trx only signals array reads: SFDP reads use a separate address
    // space, and program/erase addresses are not reads a trap could serve.
    wire log_addr_event = log_addr_valid_sync && !log_addr_valid_prev;
    
    // Convert 23-bit burst address to 25-bit access_addr for SDRAM controller
    // Burst address: [22]=chip, [21:9]=row, [8:7]=bank, [6:0]=col_burst
    // Access addr: [25:2]=24-bit burst address (128 MiB), [1:0]=2'b00 (burst-4 aligned)
    wire [25:0] addr_to_access = {addr, 2'b00};

    integer i;

    // SFDP BSRAM read port (SPI clock domain -- same domain as the
    // sfdp_raddr source and sfdp_rdata consumer in spi_trx, so there is
    // no clock-domain crossing on this path).
    always @(posedge spi_clk) begin
        sfdp_read_byte <= sfdp_mem[sfdp_raddr];
        sfdp_read_valid <= {1'b0, sfdp_raddr} < sfdp_valid_len;
    end

    always @(posedge clk) begin
        if (reset) begin
            cmd <= CMD_NOP;
            in_count <= 0;
            serial_idle_count <= 0;
            serial_idle_expired_q <= 0;
            addr <= 0;
            len <= 0;
            write_rx_len <= 0;

            read_state <= 0;
            read_pos <= 0;
            read_tx_buf <= 64'd0;
            read_tx_active <= 1'b0;
            read_tx_pos <= 3'd0;

            write_state <= 0;
            write_pos <= 0;

            log_poll_state <= 0;
            log_poll_remain <= 0;
            log_poll_byte <= 0;
            log_poll_escape_code <= 0;
            log_fifo_read_strobe <= 0;

            host_access_cmd <= 0;
            sdram_inhibit_refresh <= 0;

            write_buf_full <= 0;

            txd_strobe_buf <= 0;
            txd_port_buf <= 0;
            txd_data_buf <= 0;
            txd_strobe <= 0;
            txd_data <= 0;
            
            rxd_strobe_buf <= 0;
            rxd_data_buf <= 0;
            
            active_port <= 0;
            reply_pending <= 0;
            reply_port <= 0;
            reply_data <= 0;
            ft_rx_pop <= 0;
            uart_rx_pop <= 0;
            rx_hold <= 0;
            ft_txd_strobe <= 0;
            ft_txd_data <= 0;
            
            led <= 0;
            prefetch_faults <= 2'b00;
            
            host_access_addr <= 0;
            host_write_data <= 0;
            write_buffer <= 0;
            
            hold_out <= 0;
            log_active <= 0;
            
            redirect_active <= 0;
            redirect_mask <= 0;
            redirect_base <= 0;
            trap_notify_strobe <= 0;
            
            trap_armed <= 0;
            trap_triggered <= 0;
            toctou_sub_cmd <= 0;
            toctou_index <= 0;
            toctou_start_buf <= 0;
            toctou_mask_buf <= 0;
            toctou_replace_buf <= 0;
            
            log_addr_valid_prev <= 0;
            trap_match_pending <= 0;
            trap_check_pending <= 0;
            
            cfg_jedec_id <= {8'h17, 8'h40, 8'hEF};  // Default: W25Q64FV (EF 40 17)
            cfg_4byte <= 0;
            cfg_jedec_buf <= 0;
            cfg_4byte_buf <= 0;
            cfg_erase_buf <= 0;
            cfg_sfdp_reject <= 0;
            profile_start <= 0; profile_byte_valid <= 0; profile_byte_data <= 0;
            cfg_profile_valid <= 0;
            cfg_profile_epoch <= 0;
            profile_incomplete <= 0;
            profile_check_active <= 0;
            cfg_chip_erase_bursts <= 24'h0FFFFF;     // 8MB = 1M bursts - 1
            sfdp_wr_pos <= 0;
            cfg_sfdp_remaining <= 0;

            // Start with SPI emulation STOPPED so the host can always
            // reach the FPGA regardless of target-board state; the host
            // tool sends START explicitly after loading firmware.
            spi_run_requested <= 0;
            stop_ack_pending <= 0;
            stop_ack_port <= 0;
            start_ack_pending <= 0;
            start_ack_port <= 0;
            fw_call_left <= 0;
            fw_call_reply <= 0;
            fw_stat_left <= 0;
            fw_stat_rest <= 0;
            fw_open <= 0;
            fw_op <= 0;
            fw_wr <= 0;
            fw_wdata <= 0;
            fw_commit <= 0;

            for (i = 0; i < 4; i = i + 1) begin
                trap_start[i] <= 0;
                trap_mask[i] <= 0;
                trap_replace[i] <= 0;
            end
            
            uart_tx_wait <= 0;

            sfdp_waddr <= 0;
            sfdp_wdata <= 8'hFF;
            sfdp_wren <= 0;
            sfdp_valid_len <= 0;
        end
        else begin
            txd_strobe_buf <= 0;
            log_fifo_read_strobe <= 0;
            sfdp_wren <= 0;
            profile_start <= 0; profile_byte_valid <= 0;
            fw_open <= 0; fw_wr <= 0; fw_commit <= 0;

            // UART TX pipeline cooldown
            if (txd_strobe_buf && !txd_port_buf)
                uart_tx_wait <= 2'd2;
            else if (uart_tx_wait != 2'd0)
                uart_tx_wait <= uart_tx_wait - 2'd1;

            // Route TX using the byte's latched destination port so a
            // subsequent command on the other port cannot hijack it.
            if (txd_strobe_buf && txd_port_buf) begin
                ft_txd_strobe <= 1'b1;
                ft_txd_data   <= txd_data_buf;
                txd_strobe    <= 1'b0;
            end else if (txd_strobe_buf && !txd_port_buf) begin
                txd_strobe    <= 1'b1;
                txd_data      <= txd_data_buf;
                ft_txd_strobe <= 1'b0;
            end else begin
                txd_strobe    <= 1'b0;
                ft_txd_strobe <= 1'b0;
            end

            // Abort any active USB/port-1 session command on bus reset or
            // SET_CONFIGURATION (after retiring any accepted memory operation),
            // without disturbing Port 0 (UART/Ethernet) or SPI state.
            if (ft_bus_reset) begin
                read_tx_active <= 1'b0;
                read_tx_pos    <= 3'd0;
                if (reply_port)
                    reply_pending <= 1'b0;
                if (stop_ack_port)
                    stop_ack_pending <= 1'b0;
                if (start_ack_port)
                    start_ack_pending <= 1'b0;
                if (reply_port)
                    fw_stat_left <= 2'd0;
                if (active_port) begin
                    cmd            <= CMD_NOP;
                    in_count       <= 8'd0;
                    read_state     <= 3'd0;
                    read_pos       <= 3'd0;
                    write_state    <= 3'd0;
                    write_pos      <= 3'd0;
                    write_buf_full <= 1'b0;
                    write_rx_len   <= 16'd0;
                    log_poll_state <= 3'd0;
                end
            end

            // Overlapped 1-byte/cycle RAMREAD TX shifter for port 1:
            // drains read_tx_buf while memory fetches the next 64-bit burst.
            if (!ft_bus_reset && read_tx_active && ft_txd_ready &&
                !txd_strobe_buf && !reply_pending && !start_tx_fire && !stop_tx_fire) begin
                ft_txd_strobe <= 1'b1;
                ft_txd_data   <= read_tx_buf[read_tx_pos*8 +: 8];
                if (read_tx_pos == 3'd7) begin
                    read_tx_active <= 1'b0;
                    read_tx_pos    <= 3'd0;
                end else begin
                    read_tx_pos <= read_tx_pos + 3'd1;
                end
            end

            // Pull-based RX mux (see ft_rx_take/uart_rx_take): FT245 first
            // between commands, otherwise only the command's own port.
            ft_rx_pop <= ft_rx_take;
            uart_rx_pop <= uart_rx_take;
            rx_hold <= ft_rx_take || uart_rx_take;
            rxd_strobe_buf <= ft_rx_take || uart_rx_take;
            if (ft_rx_take) begin
                rxd_data_buf <= ft_rx_data;
                if (cmd_idle) active_port <= 1;
            end else if (uart_rx_take) begin
                rxd_data_buf <= uart_rx_data;
                if (cmd_idle) active_port <= 0;
            end

            // Single-byte reply arbiter: emit retained command replies, STOP
            // drain ACKs, and deferred boot START ACKs only when their
            // destination port is ready.
            if (reply_tx_fire) begin
                reply_pending  <= 1'b0;
                txd_strobe_buf <= 1'b1;
                txd_port_buf   <= reply_port;
                txd_data_buf   <= reply_data;
            end else if (stop_tx_fire) begin
                stop_ack_pending <= 1'b0;
                txd_strobe_buf   <= 1'b1;
                txd_port_buf     <= stop_ack_port;
                txd_data_buf     <= 8'h01;
            end else if (start_tx_fire) begin
                start_ack_pending <= 1'b0;
                txd_strobe_buf    <= 1'b1;
                txd_port_buf      <= start_ack_port;
                txd_data_buf      <= 8'h01;
            end

            // The streaming compiler waits for the final RAM write before
            // completing. Publish only after geometry and header validation,
            // then retain the reply until the destination transport accepts it.
            if (!profile_check_active) profile_check_index <= 0;
            else if (profile_done) begin
                if (profile_check_index < 4) begin
                    profile_descriptor_q <= profile_check_descriptor;
                    profile_previous_mask_q <= profile_previous_mask;
                end
                if (profile_check_index == 0) begin
                    profile_header_good <= profile_header_valid(cfg_profile);
                    profile_check_index <= 1;
                end else if (profile_check_index < 5) begin
                    profile_header_good <= profile_header_good &&
                        profile_descriptor_valid(profile_descriptor_q,cfg_profile[319:256],profile_previous_mask_q);
                    profile_check_index <= profile_check_index + 1'b1;
                end else begin
                    cfg_profile_valid <= !profile_bad && profile_header_good;
                    profile_incomplete <= profile_bad || !profile_header_good;
                    if (!profile_bad && profile_header_good) cfg_profile_epoch <= cfg_profile_epoch + 1'b1;
                    reply_pending <= 1'b1;
                    reply_port <= active_port;
                    reply_data <= (profile_bad || !profile_header_good) ? 8'h02 : 8'h01;
                    profile_check_active <= 0; cmd <= CMD_NOP; in_count <= 0;
                end
            end

            // CHIPCONFIG owns the SFDP write port.
            if (sfdp_wren)
                sfdp_mem[sfdp_waddr] <= sfdp_wdata;

            host_access_addr <= addr_to_access;
            
            // Protect only the ACTIVATE -> READ/WRITE pair. Once the
            // auto-precharged burst completes, transport backpressure and
            // BSRAM merging must not block refresh. cmd_busy prevents the
            // next ACTIVATE pulse from racing an already-started refresh.
            sdram_inhibit_refresh <= (read_state == 3'd1 || read_state == 3'd2) ||
                                    (write_state == 3'd1 || write_state == 3'd2);
    
            // Hold the request/address until the controller grants it.
            // busy describes progress, not acceptance; a refresh or another
            // owner can defer dispatch after the caller posts a request.
            if (sdram_access_accept)
                host_access_cmd <= 0;
                
            spi_csel_buf <= {spi_csel_buf[0], spi_csel};
            heartbeat <= heartbeat + 1;

            led[7] <= !spi_reset && !spi_csel_buf[1];  // SPI active
            led[6] <= sdram_cmd_busy;
            led[5] <= spi_writing;
            led[4] <= spi_reset;
            led[3] <= !spi_csel_buf[1];
            led[2] <= hold_out;                         // Target flash held
            led[0] <= heartbeat[25];                    // Heartbeat ~2Hz at 132MHz
            
            // Sticky before the dispatcher below, so that CMD_PREFETCH's
            // clear is the last assignment and wins for that cycle.
            prefetch_faults <= prefetch_faults_now;

            // -------------------------------------------------------
            // TOCTOU trap check: on address phase completion, compare
            // against all 4 trap entries. All matches trigger; the highest
            // already-triggered matching index selects the redirect.
            //
            // - Armed && !Triggered: mark triggered (serve original data)
            // - Armed && Triggered:  activate redirect (serve replacement)
            // -------------------------------------------------------
            log_addr_valid_prev <= log_addr_valid_sync;
            trap_check_pending <= log_addr_event;
            trap_notify_strobe <= 0;

            if (log_addr_event) begin
                // Address payload and match bits advance together. The
                // logger consumes the payload only with the later strobe.
                trap_notify_addr <= log_addr_sync;
                for (i = 0; i < 4; i = i + 1)
                    trap_match_pending[i] <= trap_armed[i] &&
                        ((log_addr_sync & trap_mask[i]) == trap_start[i]);
            end
            if (trap_check_pending) begin
                for (i = 0; i < 4; i = i + 1) begin
                    if (trap_match_pending[i]) begin
                        if (!trap_triggered[i]) begin
                            // First access: mark triggered, serve original data
                            trap_triggered[i] <= 1;
                        end
                        else begin
                            // Second+ access: activate redirect
                            redirect_active <= 1;
                            // The redirect is applied to the 23-bit burst
                            // address, so the byte-granular mask and
                            // replacement base enter it >>3. The low three
                            // byte bits are not expressible: an SDRAM burst
                            // is 8 bytes, so a match finer than that cannot
                            // be redirected to a different offset.
                            redirect_mask <= {3'b000, trap_mask[i][23:3]};
                            // Compute replacement burst addr via bitwise mux:
                            // new_burst = (replace & mask) | (original & ~mask)
                            redirect_base <= {3'b000, trap_replace[i][23:3]};
                            
                            trap_notify_strobe <= 1;
                            trap_notify_index  <= i[1:0];
                        end
                    end
                end
            end
            
            // Also suppress a pending redirect that completes after CS
            // deasserts; it must not leak into the following transaction.
            if (!spi_active_sync)
                redirect_active <= 0;
                
            // Serial protocol idle timeout: reset parser if stuck waiting
            // for host input bytes (~546us in headers, ~35ms in incoming
            // payloads). Only runs while expecting input bytes, never while
            // draining SDRAM, validating CHIPPROFILE, or waiting for TX.
            // rx_expecting_data masks new pops once serial_idle_expired_q
            // asserts, and any byte popped the cycle prior sets
            // rxd_strobe_buf/rx_hold, so the counter never needs
            // ft_rx_take/uart_rx_take on its reset.
            if (rx_waiting_for_byte && !rxd_strobe_buf && !rx_hold) begin
                serial_idle_count <= serial_idle_count + 1;
                serial_idle_expired_q <= serial_idle_expired_next;
                if (serial_idle_expired_q) begin
                    serial_idle_count <= 0;
                    serial_idle_expired_q <= 0;
                    in_count <= 0;
                    cmd <= CMD_NOP;
                    write_pos <= 0;
                    cfg_sfdp_remaining <= 0;
                    cfg_sfdp_reject <= 0;
                    if (cmd == CMD_CHIPPROFILE) begin
                        profile_check_active <= 0; cfg_profile_valid <= 0;
                        profile_incomplete <= 1;
                    end
                end
            end
            else begin
                serial_idle_count <= 0;
                serial_idle_expired_q <= 0;
            end
            
            // -----------------------------------------------------------
            // Always-safe command dispatcher.
            //
            // Handles VERSION/START/STOP/STATUS/PREFETCH and starts
            // LOGPOLL regardless of SPI state.
            // None of these touch SDRAM, chip configuration, or spi_trx
            // state, so processing them while SPI emulation is live is
            // safe -- and is exactly what lets the host recover control
            // (via STOP) when a target is hammering the SPI bus.  The
            // parser must be idle (cmd_idle) so we do not collide with
            // an in-progress multi-byte command.
            // -----------------------------------------------------------
            if (rxd_strobe_buf && cmd_idle) begin
                case (rxd_data_buf)
                CMD_VERSION: begin
                    reply_pending <= 1'b1;
                    reply_port <= active_port;
                    reply_data <= VERSION;
                end
                CMD_START: begin
                    spi_run_requested <= !profile_incomplete;
                    // The init completion path replies to an earlier START.
                    // Include this edge's final write to avoid losing an
                    // ACK when START coincides with initialization completion.
                    if (profile_incomplete || pp_init_done || pp_init_finishing) begin
                        start_ack_pending <= 1'b0;
                        reply_pending <= 1'b1;
                        reply_port <= active_port;
                        reply_data <= profile_incomplete ? 8'h02 : 8'h01;
                    end else begin
                        start_ack_pending <= 1'b1;
                        start_ack_port <= active_port;
                    end
                end
                CMD_STOP: begin
                    spi_run_requested <= 0;
                    start_ack_pending <= 1'b0;
                    stop_ack_pending <= 1'b1;
                    stop_ack_port <= active_port;
                end
                CMD_STATUS: begin
                    reply_pending <= 1'b1;
                    reply_port <= active_port;
                    // 0x01 = running, 0x02 = stopped.  Using two non-zero
                    // codes (rather than 0x00 for stopped) lets the host
                    // tool's transparent 0x00 skipping still work around
                    // the FT2232H's occasional leaked modem-status bytes.
                    reply_data <= spi_running ? 8'h01 : 8'h02;
                end
                CMD_PREFETCH: begin
                    // Reports and clears the latched flags, so a host can
                    // tell whether the fast read path ever came up short
                    // while the target was reading. Safe to issue at any
                    // time: it touches neither SDRAM nor spi_trx.
                    reply_pending <= 1'b1;
                    reply_port <= active_port;
                    // read_ack skips 0x00 and 0xFF as transport noise;
                    // include a marker even when neither fault is set.
                    reply_data <= PREFETCH_VALID | {6'd0, prefetch_faults_now};
                    prefetch_faults <= 2'b00;
                end
                CMD_FWSTAT: begin
                    // Four bytes, least significant first: state, job,
                    // error, progress. The first byte always has bit 7 set.
                    reply_pending <= 1'b1;
                    reply_port <= active_port;
                    reply_data <= fw_status[7:0];
                    fw_stat_rest <= fw_status[31:8];
                    fw_stat_left <= 2'd3;
                end
                CMD_LOGPOLL: begin
                    // LOGPOLL: no argument bytes.  Enter drain state
                    // machine which emits up to LOG_POLL_MAX bytes from
                    // the logger FIFO followed by a 0xA0 terminator.
                    // The state machine runs outside the SPI-gated
                    // dispatcher so polls complete even while a flash
                    // read is in progress on the SPI pins.
                    cmd             <= CMD_LOGPOLL;
                    log_poll_state  <= 3'd1;
                    log_poll_remain <= LOG_POLL_MAX;
                end
                default: ;  // fall through to gated dispatcher below
                endcase
            end

            // -----------------------------------------------------------
            // CMD_LOGPOLL drain state machine (always runs, ungated).
            //
            // LOGPOLL only touches the logger FIFO and the host TX path,
            // so it is safe to process even while the SPI master is
            // actively hammering the bus.  Running ungated also means
            // monitor tools can poll while logging real-time traffic.
            //
            //   State 1: pop one raw byte from the logger FIFO into the
            //            local log_poll_byte register (keeps logger FIFO
            //            status off the shared host TX mux).
            //   State 2: emit/escape log_poll_byte through reply_pending.
            //   State 3: emit second byte of an escaped raw log byte.
            //   State 4: emit 0xA0 terminator and return to idle.
            // -----------------------------------------------------------
            if (fw_stat_left != 2'd0 && !reply_pending) begin
                reply_pending <= 1'b1;
                reply_port    <= active_port;
                reply_data    <= fw_stat_rest[7:0];
                fw_stat_rest  <= {8'd0, fw_stat_rest[23:8]};
                fw_stat_left  <= fw_stat_left - 2'd1;
            end

            if (log_poll_state == 3'd1) begin
                if (log_fifo_data_available && log_poll_remain != 0) begin
                    log_fifo_read_strobe <= 1'b1;
                    log_poll_remain      <= log_poll_remain - 8'd1;
                    log_poll_byte        <= log_fifo_read_data;
                    log_poll_state       <= 3'd2;
                end
                else begin
                    log_poll_state <= 3'd4;
                end
            end
            else if (log_poll_state == 3'd2 && !reply_pending) begin
                reply_pending <= 1'b1;
                reply_port    <= active_port;
                if (log_poll_byte == LOG_POLL_TERMINATOR) begin
                    reply_data           <= LOG_POLL_ESCAPE;
                    log_poll_escape_code <= 8'h00;
                    log_poll_state       <= 3'd3;
                end
                else if (log_poll_byte == LOG_POLL_ESCAPE) begin
                    reply_data           <= LOG_POLL_ESCAPE;
                    log_poll_escape_code <= 8'h05;
                    log_poll_state       <= 3'd3;
                end
                else begin
                    reply_data     <= log_poll_byte;
                    log_poll_state <= 3'd1;
                end
            end
            else if (log_poll_state == 3'd3 && !reply_pending) begin
                reply_pending  <= 1'b1;
                reply_port     <= active_port;
                reply_data     <= log_poll_escape_code;
                log_poll_state <= 3'd1;
            end
            else if (log_poll_state == 3'd4 && !reply_pending) begin
                reply_pending  <= 1'b1;
                reply_port     <= active_port;
                reply_data     <= LOG_POLL_TERMINATOR;
                log_poll_state <= 3'd0;
                cmd            <= CMD_NOP;
            end

            // -----------------------------------------------------------
            // Command parser and SDRAM state machines.
            //
            // Popped bytes were already checked against the SDRAM gate
            // (ft_rx_take/uart_rx_take), so every popped byte is parsed.
            // The serial SDRAM read/write state machines themselves run
            // only while the gate is open, so they never race an in-flight
            // SPI transaction or the program engine. RAMREAD, RAMWRITE and
            // CHIPCONFIG are additionally only accepted while emulation is
            // stopped, so the host cannot disturb live emulation.
            // -----------------------------------------------------------
            begin
                if (rxd_strobe_buf && !(uart_rx_flush && !active_port)) begin
                    serial_idle_count <= 0;
                    serial_idle_expired_q <= 0;

                    if (in_count == 0) begin
                        // The always-safe opcodes are handled above.
                        // HOLDCTL/LOGCTL/TOCTOU only flip flags/GPIO and
                        // do not touch SDRAM or spi_trx state, so they
                        // are safe to accept in either spi_running state.
                        // Destructive commands (RAMREAD/RAMWRITE/CHIPCONFIG)
                        // are only accepted when SPI emulation is stopped
                        // so they cannot contend for SDRAM or cfg registers.
                        if (rxd_data_buf == CMD_HOLDCTL) begin
                            cmd <= CMD_HOLDCTL;
                            in_count <= 1;
                        end
                        else if (rxd_data_buf == CMD_LOGCTL) begin
                            cmd <= CMD_LOGCTL;
                            in_count <= 1;
                        end
                        else if (rxd_data_buf == CMD_TOCTOU) begin
                            cmd <= CMD_TOCTOU;
                            in_count <= 1;
                        end
                        else if (rxd_data_buf == CMD_FWCALL) begin
                            // Only queues work for the firmware, which
                            // reaches SDRAM through Port 0 like any host.
                            cmd <= CMD_FWCALL;
                            in_count <= 1;
                        end
                        else if (!spi_run_requested) begin
                            if (rxd_data_buf == CMD_RAMREAD ||
                                rxd_data_buf == CMD_RAMWRITE) begin
                                cmd <= rxd_data_buf;
                                in_count <= 1;

                                read_state <= 0;
                                read_pos <= 0;

                                write_state <= 0;
                                write_pos <= 0;
                                write_buf_full <= 0;
                            end
                            else if (rxd_data_buf == CMD_CHIPCONFIG) begin
                                cmd <= CMD_CHIPCONFIG;
                                in_count <= 1;
                                cfg_sfdp_reject <= 0;
                                cfg_profile_valid <= 0;
                                profile_incomplete <= 1;
                            end
                            else if (rxd_data_buf == CMD_CHIPPROFILE) begin
                                cmd <= CMD_CHIPPROFILE;
                                in_count <= 1;
                                profile_start <= 1;
                                cfg_profile_valid <= 0;
                                profile_incomplete <= 1;
                            end
                        end
                    end
                    else if (cmd == CMD_CHIPPROFILE && !profile_check_active) begin
                        // Configuration is inaccessible to SPI until the full
                        // fixed-size payload has arrived. A timeout keeps START
                        // blocked instead of enabling a partially loaded chip.
                        profile_byte_valid <= 1;
                        profile_byte_data <= rxd_data_buf;
                        if (in_count == 8'd128) profile_check_active <= 1;
                        else in_count <= in_count + 1'b1;
                    end
                    else if (cmd == CMD_CHIPCONFIG) begin
                        // -----------------------------------------------
                        // CHIPCONFIG protocol:
                        //   Byte 1:   JEDEC manufacturer ID
                        //   Byte 2:   JEDEC device ID high
                        //   Byte 3:   JEDEC device ID low
                        //   Byte 4:   Flags (bit 0 = 4-byte addr support)
                        //   Byte 5-7: Chip erase burst count (23-bit MSB)
                        //   Byte 8:   SFDP table length (0-128)
                        //   Byte 9+:  SFDP table data
                        // Response: 0x01 on success, 0x02 if SFDP length > 128
                        // -----------------------------------------------
                        
                        // Stage header bytes and commit only when SFDP length
                        // is valid (<= 128). Hold in_count at 9 while draining
                        // SFDP bytes so lengths 248-255 cannot wrap in_count
                        // back to 0 and reinterpret payload bytes as opcodes.
                        if (in_count == 8'd1) begin
                            cfg_jedec_buf[7:0] <= rxd_data_buf;   // manufacturer
                            in_count <= 8'd2;
                        end
                        else if (in_count == 8'd2) begin
                            cfg_jedec_buf[15:8] <= rxd_data_buf;  // device high (type)
                            in_count <= 8'd3;
                        end
                        else if (in_count == 8'd3) begin
                            cfg_jedec_buf[23:16] <= rxd_data_buf; // device low (capacity)
                            in_count <= 8'd4;
                        end
                        else if (in_count == 8'd4) begin
                            cfg_4byte_buf <= rxd_data_buf[0];
                            in_count <= 8'd5;
                        end
                        else if (in_count == 8'd5) begin
                            cfg_erase_buf[23:16] <= rxd_data_buf;
                            in_count <= 8'd6;
                        end
                        else if (in_count == 8'd6) begin
                            cfg_erase_buf[15:8] <= rxd_data_buf;
                            in_count <= 8'd7;
                        end
                        else if (in_count == 8'd7) begin
                            cfg_erase_buf[7:0] <= rxd_data_buf;
                            in_count <= 8'd8;
                        end
                        else if (in_count == 8'd8) begin
                            sfdp_valid_len <= 0;
                            sfdp_wr_pos <= 0;
                            if ((MAX_BURST_BITS == 23) && cfg_erase_buf[23]) begin
                                // Configured flash size exceeds 64 MiB backing store:
                                // drain any declared SFDP bytes without updating config,
                                // then reply 0x02.
                                if (rxd_data_buf == 8'd0) begin
                                    reply_pending <= 1'b1;
                                    reply_port <= active_port;
                                    reply_data <= 8'h02;
                                    in_count <= 0;
                                    cmd <= CMD_NOP;
                                end else begin
                                    cfg_sfdp_remaining <= rxd_data_buf;
                                    cfg_sfdp_reject <= 1'b1;
                                    in_count <= 8'd9;
                                end
                            end
                            else if (rxd_data_buf == 8'd0) begin
                                cfg_jedec_id <= cfg_jedec_buf;
                                cfg_4byte <= cfg_4byte_buf;
                                cfg_chip_erase_bursts <= cfg_erase_buf;
                                cfg_sfdp_remaining <= 0;
                                cfg_sfdp_reject <= 0;
                                profile_incomplete <= 0;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else if (rxd_data_buf <= 8'd128) begin
                                cfg_jedec_id <= cfg_jedec_buf;
                                cfg_4byte <= cfg_4byte_buf;
                                cfg_chip_erase_bursts <= cfg_erase_buf;
                                cfg_sfdp_remaining <= rxd_data_buf;
                                cfg_sfdp_reject <= 0;
                                in_count <= 8'd9;
                            end
                            else begin
                                // Declared SFDP payload exceeds 128-byte BSRAM:
                                // drain the declared bytes without writing
                                // config/SFDP, then reply 0x02 while keeping
                                // profile_incomplete set.
                                cfg_sfdp_remaining <= rxd_data_buf;
                                cfg_sfdp_reject <= 1'b1;
                                in_count <= 8'd9;
                            end
                        end
                        // SFDP data bytes (in_count == 9): write or discard.
                        else begin
                            if (!cfg_sfdp_reject) begin
                                sfdp_waddr <= sfdp_wr_pos;
                                sfdp_wdata <= rxd_data_buf;
                                sfdp_wren <= 1'b1;
                                sfdp_valid_len <= sfdp_valid_len + 1'b1;
                                sfdp_wr_pos <= sfdp_wr_pos + 1'b1;
                            end
                            cfg_sfdp_remaining <= cfg_sfdp_remaining - 1'b1;
                            if (cfg_sfdp_remaining == 8'd1) begin
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                if (cfg_sfdp_reject) begin
                                    reply_data <= 8'h02;
                                end
                                else begin
                                    profile_incomplete <= 0;
                                    reply_data <= 8'h01;
                                end
                                cfg_sfdp_reject <= 0;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                        end
                    end
                    else if (cmd == CMD_FWCALL) begin
                        // -----------------------------------------------
                        // FWCALL protocol:
                        //   Byte 1: job opcode
                        //   Bytes 2-3: payload length (big endian)
                        //   Then the payload, always consumed in full.
                        // Response: FWCALL_QUEUED, FWCALL_BUSY while a job
                        // is pending or running, FWCALL_REJECTED without
                        // firmware or for a payload over 512 bytes.
                        // -----------------------------------------------
                        if (in_count == 8'd1) begin
                            fw_op <= rxd_data_buf;
                            in_count <= 8'd2;
                        end
                        else if (in_count == 8'd2) begin
                            fw_call_left[15:8] <= rxd_data_buf;
                            in_count <= 8'd3;
                        end
                        else if (in_count == 8'd3) begin
                            fw_call_left[7:0] <= rxd_data_buf;
                            fw_call_reply <= fw_call_decision;
                            fw_open <= fw_call_decision == FWCALL_QUEUED;
                            if (fw_call_len == 16'd0) begin
                                fw_commit <= fw_call_decision == FWCALL_QUEUED;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= fw_call_decision;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else in_count <= 8'd4;
                        end
                        else begin
                            fw_wr <= fw_call_ok;
                            fw_wdata <= rxd_data_buf;
                            fw_call_left <= fw_call_left - 16'd1;
                            if (fw_call_left == 16'd1) begin
                                fw_commit <= fw_call_ok;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= fw_call_reply;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                        end
                    end
                    else if (cmd == CMD_HOLDCTL) begin
                        // -----------------------------------------------
                        // HOLDCTL protocol:
                        //   Byte 1: 0x01 = assert #HOLD (silence target flash)
                        //           0x00 = release #HOLD (target flash active)
                        // Response: 0x01
                        //
                        // Mutually exclusive with quad I/O: when hold is
                        // asserted, IO3 is driven low continuously to keep
                        // the target flash in hold state.
                        // -----------------------------------------------
                        hold_out <= rxd_data_buf[0];
                        reply_pending <= 1'b1;
                        reply_port <= active_port;
                        reply_data <= 8'h01;
                        in_count <= 0;
                        cmd <= CMD_NOP;
                    end
                    else if (cmd == CMD_LOGCTL) begin
                        // -----------------------------------------------
                        // LOGCTL protocol:
                        //   Byte 1: 0x01 = start logging, 0x00 = stop
                        // Response: 0x01
                        // -----------------------------------------------
                        log_active <= rxd_data_buf[0];
                        reply_pending <= 1'b1;
                        reply_port <= active_port;
                        reply_data <= 8'h01;
                        in_count <= 0;
                        cmd <= CMD_NOP;
                    end
                    else if (cmd == CMD_TOCTOU) begin
                        // -----------------------------------------------
                        // TOCTOU protocol:
                        //   Byte 1: sub-command
                        //     0x01 SET:  +index(1) +start(3) +mask(3) +replace(3)
                        //     0x02 ARM:  +index(1)
                        //     0x03 DISARM: +index(1)
                        //     0x04 RESET:  +index(1)
                        //     0x05 RESET_ALL: (no extra bytes)
                        // Response: 0x01 on completion, 0x02 on unknown sub-command
                        // -----------------------------------------------
                        if (in_count == 1) begin
                            toctou_sub_cmd <= rxd_data_buf;
                            if (rxd_data_buf == TOCTOU_RESET_ALL) begin
                                // Cancel comparisons captured on this edge too.
                                trap_match_pending <= 0;
                                trap_armed <= 0;
                                trap_triggered <= 0;
                                redirect_active <= 0;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else if (rxd_data_buf == TOCTOU_SET ||
                                     rxd_data_buf == TOCTOU_ARM ||
                                     rxd_data_buf == TOCTOU_DISARM ||
                                     rxd_data_buf == TOCTOU_RESET) begin
                                in_count <= 2;
                            end
                            else begin
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h02;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                        end
                        else if (in_count == 2) begin
                            toctou_index <= rxd_data_buf[1:0];
                            if (toctou_sub_cmd == TOCTOU_ARM) begin
                                trap_armed[rxd_data_buf[1:0]] <= 1;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else if (toctou_sub_cmd == TOCTOU_DISARM) begin
                                trap_match_pending[rxd_data_buf[1:0]] <= 0;
                                trap_armed[rxd_data_buf[1:0]] <= 0;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else if (toctou_sub_cmd == TOCTOU_RESET) begin
                                trap_match_pending[rxd_data_buf[1:0]] <= 0;
                                trap_triggered[rxd_data_buf[1:0]] <= 0;
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else if (toctou_sub_cmd == TOCTOU_SET) begin
                                in_count <= 3;
                            end
                            else begin
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                        end
                        // TOCTOU SET: stage start(3), mask(3), replace(3) and
                        // publish the entire entry atomically on the final byte.
                        else if (in_count == 3)  begin toctou_start_buf[23:16] <= rxd_data_buf; in_count <= 4; end
                        else if (in_count == 4)  begin toctou_start_buf[15:8]  <= rxd_data_buf; in_count <= 5; end
                        else if (in_count == 5)  begin toctou_start_buf[7:0]   <= rxd_data_buf; in_count <= 6; end
                        else if (in_count == 6)  begin toctou_mask_buf[23:16]  <= rxd_data_buf; in_count <= 7; end
                        else if (in_count == 7)  begin toctou_mask_buf[15:8]   <= rxd_data_buf; in_count <= 8; end
                        else if (in_count == 8)  begin toctou_mask_buf[7:0]    <= rxd_data_buf; in_count <= 9; end
                        else if (in_count == 9)  begin toctou_replace_buf[15:8] <= rxd_data_buf; in_count <= 10; end
                        else if (in_count == 10) begin toctou_replace_buf[7:0]  <= rxd_data_buf; in_count <= 11; end
                        else if (in_count == 11) begin
                            trap_start[toctou_index] <= toctou_start_buf & toctou_mask_buf;
                            trap_mask[toctou_index]  <= toctou_mask_buf;
                            trap_replace[toctou_index] <= {toctou_replace_buf, rxd_data_buf};
                            trap_match_pending[toctou_index] <= 0;
                            trap_triggered[toctou_index] <= 0;
                            reply_pending <= 1'b1;
                            reply_port <= active_port;
                            reply_data <= 8'h01;
                            in_count <= 0;
                            cmd <= CMD_NOP;
                        end
                    end
                    else if (cmd == CMD_RAMREAD || cmd == CMD_RAMWRITE) begin
                        // RAMREAD / RAMWRITE handling (v3: 6-byte header)
                        // Header: cmd, addr[2], addr[1], addr[0], len_hi, len_lo
                        if (in_count <= 8'd3) begin
                            addr <= {addr[15:0], rxd_data_buf};
                            in_count <= in_count + 1'b1;
                        end
                        else if (in_count == 8'd4) begin
                            len[15:8] <= rxd_data_buf;
                            in_count <= 8'd5;
                        end
                        else if (in_count == 8'd5) begin
                            len[7:0] <= rxd_data_buf;
                            write_rx_len <= {len[15:8], rxd_data_buf};
                            if (len[15:8] == 8'd0 && rxd_data_buf == 8'd0) begin
                                // Reject zero-length transfers before starting
                                // SDRAM work. RAMREAD emits nothing into its
                                // unframed data stream; RAMWRITE replies 0x02.
                                if (cmd == CMD_RAMWRITE) begin
                                    reply_pending <= 1'b1;
                                    reply_port <= active_port;
                                    reply_data <= 8'h02;
                                end
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else begin
                                in_count <= 8'd6;
                                if (cmd == CMD_RAMREAD)
                                    read_state <= 3'd2;
                            end
                        end
                        else if (cmd == CMD_RAMWRITE) begin
                            write_buffer[write_pos*8 +: 8] <= rxd_data_buf;
                            if (write_pos == 3'd7) begin
                                write_buf_full <= 1'b1;
                                write_pos <= 3'd0;
                                if (write_rx_len != 16'd0)
                                    write_rx_len <= write_rx_len - 16'd1;
                            end
                            else begin
                                write_pos <= write_pos + 1'b1;
                            end
                        end
                    end

                end
                else if (serial_gate) begin

                    if (read_state != 3'd0) begin
                        if ((read_state == 2) && !sdram_busy) begin
                            // Read (memory controller auto-activates if needed)
                            host_access_cmd <= 2'b01;
                            read_state <= 3;
                        end
                        else if ((read_state == 3) && !sdram_busy && !reply_pending) begin
                            if (active_port) begin
                                // Latch 64-bit burst into read_tx_buf and immediately start next fetch
                                if (!read_tx_active) begin
                                    read_tx_buf    <= sdram_read_buffer;
                                    read_tx_active <= 1'b1;
                                    read_tx_pos    <= 3'd0;
                                    if (len == 1) begin
                                        read_state <= 0;
                                        in_count <= 0;
                                        cmd <= CMD_NOP;
                                    end
                                    else begin
                                        addr <= addr + 1;
                                        len <= len - 1;
                                        read_state <= 2;
                                    end
                                end
                            end
                            else begin
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= sdram_read_buffer[read_pos*8 +: 8];

                                if (read_pos == 7) begin
                                    if (len == 1) begin
                                        read_state <= 0;
                                        in_count <= 0;
                                        cmd <= CMD_NOP;
                                    end
                                    else begin
                                        addr <= addr + 1;
                                        len <= len - 1;
                                        read_state <= 3'd2;
                                        read_pos <= 0;
                                    end
                                end
                                else
                                    read_pos <= read_pos + 1;
                            end
                        end
                    end
                    else if (write_state != 3'd0) begin
                        if ((write_state == 2) && !sdram_busy) begin
                            // Write (memory controller auto-activates if needed)
                            host_access_cmd <= 2'b10;
                            write_state <= 3;
                        end
                        else if ((write_state == 3) && !sdram_busy) begin
                            if (len == 1) begin
                                reply_pending <= 1'b1;
                                reply_port <= active_port;
                                reply_data <= 8'h01;
                                write_buf_full <= 0;
                                write_state <= 0;
                                in_count <= 0;
                                cmd <= CMD_NOP;
                            end
                            else begin
                                write_state <= 0;
                                addr <= addr + 1;
                                len <= len - 1;
                            end
                        end
                    end
                    else if (write_buf_full && !sdram_busy) begin
                        host_write_data <= write_buffer;
                        write_buf_full <= 1'b0;
                        write_state <= 3'd2;
                    end
                end
            end

            // Abort any active Port 0 (Ethernet) command at the end of the clocked
            // block so same-cycle parser/memory updates cannot override it, without
            // disturbing Port 1 (USB, including read_tx_active) or SPI state.
            if (rxd_abort) begin
                if (!reply_port)
                    reply_pending <= 1'b0;
                if (!stop_ack_port)
                    stop_ack_pending <= 1'b0;
                if (!start_ack_port)
                    start_ack_pending <= 1'b0;
                if (!reply_port)
                    fw_stat_left <= 2'd0;
                if (!active_port) begin
                    rxd_strobe_buf <= 1'b0;
                    cmd            <= CMD_NOP;
                    in_count       <= 8'd0;
                    read_state     <= 3'd0;
                    read_pos       <= 3'd0;
                    write_state    <= 3'd0;
                    write_pos      <= 3'd0;
                    write_buf_full <= 1'b0;
                    write_rx_len   <= 16'd0;
                    log_poll_state <= 3'd0;
                end
            end
        end
    end

endmodule
