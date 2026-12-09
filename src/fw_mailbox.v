/*
 * Mailbox between host_protocol and the RV32 firmware.
 *
 * CMD_FWCALL hands the firmware a job (an opcode and up to 512 payload
 * bytes) from whichever host port sent it; CMD_FWSTAT reads back the status
 * word the firmware maintains.  Both run in the system clock domain.
 *
 * Host side (host_protocol): host_open starts a call and latches its opcode,
 * host_wr appends payload bytes, host_commit queues it.  host_accept is low
 * while a call is pending or the firmware reports a job as queued or busy, so
 * host_protocol can refuse a second call without touching the first.
 *
 * MMIO Registers (0x2000_0800 .. 0x2000_0FFF):
 *   0x000 CTRL   : R [0]=pending, [15:8]=op, [25:16]=payload length
 *                  W [0]=1 take the pending call
 *   0x004 STATUS : R/W status word returned by CMD_FWSTAT (byte 0 first)
 *   0x400 DATA   : R payload, one byte per address (byte loads)
 */
`default_nettype none

module fw_mailbox (
    input  wire        clk,
    input  wire        reset,

    // CPU MMIO register interface (read data is valid the cycle after reg_valid)
    input  wire        reg_valid,
    input  wire [3:0]  reg_wstrb,
    input  wire [10:0] reg_addr,
    input  wire [31:0] reg_wdata,
    output wire [31:0] reg_rdata,

    // host_protocol side
    input  wire        host_open,
    input  wire [7:0]  host_op,
    input  wire        host_wr,
    input  wire [7:0]  host_wdata,
    input  wire        host_commit,
    output wire        host_accept,
    output wire [31:0] host_status
);
    `include "host_protocol.vh"

    reg        pending;
    reg [7:0]  op;
    reg [9:0]  len;
    reg [31:0] status;

    // Payload block RAM: written by the host side, read by the CPU.
    reg [7:0] payload [0:511];
    reg [7:0] payload_q;
    always @(posedge clk) begin
        if (host_wr && !len[9])
            payload[len[8:0]] <= host_wdata;
        payload_q <= payload[reg_addr[8:0]];
    end

    wire [7:0] state = status[7:0];
    assign host_accept = !reset && !pending &&
                         state != FW_STATE_QUEUED && state != FW_STATE_BUSY;
    assign host_status = status;

    wire reg_wr = reg_valid && (reg_wstrb != 4'b0000);

    reg [31:0] reg_q;
    reg        data_q;
    assign reg_rdata = data_q ? {4{payload_q}} : reg_q;

    always @(posedge clk) begin
        if (reset) begin
            pending <= 1'b0;
            op      <= 8'd0;
            len     <= 10'd0;
            status  <= {24'd0, FW_STATE_IDLE};
            reg_q   <= 32'd0;
            data_q  <= 1'b0;
        end else begin
            if (host_open) begin
                op  <= host_op;
                len <= 10'd0;
            end else if (host_wr && !len[9]) begin
                len <= len + 10'd1;
            end
            if (host_commit) begin
                pending <= 1'b1;
                status  <= {24'd0, FW_STATE_QUEUED};
            end

            if (reg_valid) begin
                data_q <= !reg_wr && reg_addr[10];
                reg_q  <= 32'd0;
                if (reg_wr) begin
                    if (reg_addr == 11'h000 && reg_wdata[0])
                        pending <= 1'b0;
                    if (reg_addr == 11'h004 && !host_commit)
                        status <= reg_wdata;
                end else begin
                    case (reg_addr[2])
                    1'b0: reg_q <= {6'd0, len, op, 7'd0, pending};
                    1'b1: reg_q <= status;
                    endcase
                end
            end
        end
    end
endmodule
