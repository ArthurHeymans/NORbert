// Activity log: fixed 36-bit records in one block RAM, read by the host bus.
//
// Events of one clock form a batch, written one record per clock in the order
// CMD, ADDR, TRAP, END. The next batch is taken once the last record of this
// one is being written, which outpaces the target; when the ring is full, new
// events are only counted. The count is written before the first event after
// the gap, so the stream shows where it was.
`default_nettype none

module logger(
    input  wire        clk, reset, enable,
    input  wire        spi_log_cmd_valid,
    input  wire [7:0]  spi_log_cmd_opcode,
    input  wire        spi_log_addr_valid,
    input  wire [31:0] spi_log_addr,
    input  wire        spi_active,
    input  wire [23:0] spi_log_byte_count,
    input  wire        trap_notify_strobe,
    input  wire [1:0]  trap_notify_index,
    input  wire [23:0] trap_notify_addr,
    input  wire        sd_enable,
    input  wire        sd_log_cmd_toggle,
    input  wire        sd_log_is_acmd,
    input  wire        sd_log_crc_err,
    input  wire [5:0]  sd_log_cmd_idx,
    input  wire [31:0] sd_log_cmd_arg,

    // Oldest record; zero when there is none.
    output wire [35:0] out_record,
    input  wire        out_pop      // Harmless when there is none
);
    `include "host_protocol.vh"

    reg [2:0] cmd_sync, addr_sync, active_sync, sd_toggle_sync, sd_enable_sync;
    always @(posedge clk) begin
        if (reset) begin
            cmd_sync       <= 0;
            addr_sync      <= 0;
            active_sync    <= 0;
            sd_toggle_sync <= 0;
            sd_enable_sync <= 0;
        end else begin
            cmd_sync       <= {cmd_sync[1:0], spi_log_cmd_valid};
            addr_sync      <= {addr_sync[1:0], spi_log_addr_valid};
            active_sync    <= {active_sync[1:0], spi_active};
            sd_toggle_sync <= {sd_toggle_sync[1:0], sd_log_cmd_toggle};
            sd_enable_sync <= {sd_enable_sync[1:0], sd_enable};
        end
    end

    // The SD toggle resets on STOP; only edges inside a session are commands.
    wire sd_cmd = sd_toggle_sync[2] != sd_toggle_sync[1] && sd_enable_sync[2:1] == 2'b11;
    localparam integer CMD = 0, ADDR = 1, TRAP = 2, END = 3, SD_CMD = 4, SD_ARG = 5, EVENTS = 6;
    wire [EVENTS-1:0] now = {EVENTS{enable}} & {
        sd_cmd, sd_cmd,
        active_sync[2] && !active_sync[1],
        trap_notify_strobe,
        addr_sync[1] && !addr_sync[2],
        cmd_sync[1] && !cmd_sync[2]
    };

    reg [EVENTS-1:0] events, batch;
    reg [31:0] address, sd_arg, address_q, sd_arg_q;
    reg [7:0]  opcode, sd_cmd_byte, opcode_q, sd_cmd_byte_q;
    reg [23:0] count, count_q;
    reg [25:0] trap, trap_q;
    reg [15:0] lost;

    // Ring with a registered oldest record.
    reg [35:0] ring [0:511];
    reg [35:0] head;
    reg        head_valid;
    reg [9:0]  write_ptr, read_ptr;
    wire full  = write_ptr == {~read_ptr[9], read_ptr[8:0]};
    wire fetch = write_ptr != read_ptr && (!head_valid || out_pop);
    assign out_record = head_valid ? head : 36'b0;

    wire [EVENTS-1:0] next = batch & (~batch + 1'b1);
    wire write      = !full && (batch != 0 || lost != 0);
    wire batch_done = batch == 0 || (write && batch == next);
    wire lost_done  = lost == 0 || (write && batch == 0);
    wire take       = batch_done && lost_done;
    reg [35:0] record;
    always @* begin
        record = {LOG_LOST, 16'b0, lost};
        if (batch[SD_ARG]) record = {LOG_SD_ARG, sd_arg_q};
        if (batch[SD_CMD]) record = {LOG_SD_CMD, 24'b0, sd_cmd_byte_q};
        if (batch[END])    record = {LOG_END, 8'b0, count_q};
        if (batch[TRAP])   record = {LOG_TRAP, 6'b0, trap_q};
        if (batch[ADDR])   record = {LOG_ADDR, address_q};
        if (batch[CMD])    record = {LOG_CMD, 24'b0, opcode_q};
    end

    reg [2:0] event_count;
    integer i;
    always @* begin
        event_count = 0;
        for (i = 0; i < SD_ARG; i = i + 1)  // SD_ARG belongs to SD_CMD
            event_count = event_count + {2'b0, events[i]};
    end
    wire [16:0] lost_sum = {1'b0, lost} + {14'b0, event_count};

    always @(posedge clk) begin
        // Sample payloads with their event; the edge decode must not reach
        // the batch logic in the same clock.
        events      <= now;
        opcode      <= spi_log_cmd_opcode;
        address     <= spi_log_addr;
        count       <= spi_log_byte_count;
        trap        <= {trap_notify_index, trap_notify_addr};
        sd_cmd_byte <= {sd_log_is_acmd, sd_log_crc_err, sd_log_cmd_idx};
        sd_arg      <= sd_log_cmd_arg;

        if (write) begin
            ring[write_ptr[8:0]] <= record;
            write_ptr            <= write_ptr + 1'b1;
            batch                <= batch & ~next;
            if (batch == 0) lost <= 0;
        end
        if (events != 0) begin
            if (take) begin
                batch         <= events;
                opcode_q      <= opcode;
                address_q     <= address;
                count_q       <= count;
                trap_q        <= trap;
                sd_cmd_byte_q <= sd_cmd_byte;
                sd_arg_q      <= sd_arg;
            end else
                lost <= lost_sum[16] ? 16'hffff : lost_sum[15:0];
        end

        if (fetch) begin
            head     <= ring[read_ptr[8:0]];
            read_ptr <= read_ptr + 1'b1;
        end
        head_valid <= fetch || (head_valid && !out_pop);

        if (reset) begin
            events     <= 0;
            batch      <= 0;
            lost       <= 0;
            write_ptr  <= 0;
            read_ptr   <= 0;
            head_valid <= 0;
        end
    end
endmodule
