// Pure-Verilog USB 2.0 High-Speed ULPI Device Core (Vendor Bulk EP1 IN/OUT)
// Targeted at Microchip USB3317 on Sipeed Tang Primer 20K Dock.
//
// Features:
//   - Proper active-low ULPI RESETB pulse on startup so FPGA reconfiguration
//     always triggers a clean USB disconnect + re-enumeration.
//   - Full ULPI 1.1 PHY interface with USB 2.0 High-Speed chirp handshake
//     (and automatic Full-Speed fallback).
//   - EP0 Control (64B): Device, Configuration, Device Qualifier, and String
//     descriptors; SET_ADDRESS, SET_CONFIGURATION, GET_CONFIGURATION,
//     GET_STATUS, CLEAR_FEATURE, SET_FEATURE.
//   - Vendor-specific interface (class 0xFF, VID 0x1209, PID 0x5346) for
//     zero-driver nusb (native) and WebUSB (browser) access.
//   - EP1 OUT (0x01, 512B HS / 64B FS) & EP1 IN (0x81, 512B HS / 64B FS)
//     with 512B packet buffers for CRC16 verification, PING/NAK flow control,
//     and automatic retry on missing ACK.
//
// All user FIFO ports (rx_* and tx_*) operate in the 60 MHz ulpi_clk domain.
`default_nettype none

module ulpi_usb2_bulk #(
    parameter [15:0] VENDOR_ID  = 16'h1209,
    parameter [15:0] PRODUCT_ID = 16'h5346,
    parameter integer SIM_FAST  = 0
) (
    // 27 MHz board clock for ULPI PHY power-on reset pulse (before ulpi_clk starts)
    input  wire        sys_clk,
    input  wire        sys_rst_n,

    // ULPI PHY pins (USB3317)
    input  wire        ulpi_clk,      // 60 MHz clock from USB3317
    input  wire        ulpi_dir,
    input  wire        ulpi_nxt,
    output reg         ulpi_stp = 1'b0,
    output reg         ulpi_rst = 1'b0, // Active-low RESETB to USB3317
    inout  wire [7:0]  ulpi_data,

    // Status (ulpi_clk domain)
    output reg         usb_rst_out    = 1'b1, // Active-high registered reset for ulpi_clk-domain FIFOs
    output reg         usb_hs_mode    = 1'b0,
    output reg         usb_configured = 1'b0,

    // Host -> FPGA byte stream (EP1 OUT, ulpi_clk domain)
    output reg         rx_valid = 1'b0,
    output reg  [7:0]  rx_data  = 8'd0,
    input  wire        rx_ready,      // Space available in downstream RX FIFO
    input  wire [11:0] rx_fifo_free,  // Free bytes in downstream RX FIFO (unused when ping-pong buffered)

    // FPGA -> Host byte stream (EP1 IN, ulpi_clk domain)
    input  wire        tx_valid,      // !tx_fifo_empty
    input  wire [7:0]  tx_data,
    output wire        tx_ready       // Combinational FWFT pop strobe to upstream TX FIFO
);
    // -------------------------------------------------------------------------
    // 1. USB3317 / RTL8201F shared RESETB pulse generator (sys_clk domain, 27 MHz)
    //    Hold ulpi_rst=0 for ~12 ms (or 32 cycles in SIM_FAST) on startup so both
    //    USB3317 and RTL8201F (>=10 ms PHYRSTB) receive a clean hardware reset.
    // -------------------------------------------------------------------------
    localparam integer RST_HOLD_CYCLES = SIM_FAST ? 32 : 324000;
    reg [18:0] phy_rst_cnt = 19'd0;

    always @(posedge sys_clk) begin
        if (!sys_rst_n) begin
            phy_rst_cnt <= 19'd0;
            ulpi_rst    <= 1'b0;
        end else if (phy_rst_cnt < RST_HOLD_CYCLES[18:0]) begin
            phy_rst_cnt <= phy_rst_cnt + 19'd1;
            ulpi_rst    <= 1'b0;
        end else begin
            ulpi_rst    <= 1'b1;
        end
    end

    // Async-assert, sync-release reset into ulpi_clk domain so a reset while
    // USB3317 stops CLKOUT (RESETB=0) is never missed.
    reg [2:0] rst_sync = 3'b000;
    always @(posedge ulpi_clk or negedge ulpi_rst) begin
        if (!ulpi_rst)
            rst_sync <= 3'b000;
        else
            rst_sync <= {rst_sync[1:0], 1'b1};
    end
    wire rst = !rst_sync[2];
    reg [2:0] bus_rst_cnt = 3'd0;

    // -------------------------------------------------------------------------
    // 2. ULPI Bidirectional Data Bus
    // -------------------------------------------------------------------------
    // The PHY changes its outputs 1.5 to 3.5 ns after CLKOUT rises (USB3317
    // table 4.3), which is about when that edge arrives here. Sample them once,
    // half a clock later. Each user sampling the pins on its own rising edge
    // could see another value, and the CRC of a byte that is stored wrong is right.
    reg        dir_in = 1'b0, nxt_in = 1'b0;
    reg  [7:0] ulpi_data_in = 8'd0;
    always @(negedge ulpi_clk) begin
        dir_in       <= ulpi_dir;
        nxt_in       <= ulpi_nxt;
        ulpi_data_in <= ulpi_data;
    end

    reg        prev_dir = 1'b0;
    reg  [7:0] ulpi_data_out = 8'd0;
    wire       ulpi_bus_oe   = !ulpi_dir && !prev_dir;  // Off the bus at once
    assign ulpi_data = ulpi_bus_oe ? ulpi_data_out : 8'hzz;

    // ULPI RX CMD decoding
    reg [1:0] line_state = 2'b00;
    reg       rx_active  = 1'b0;
    reg       rx_error   = 1'b0;

    wire ulpi_rx_cmd_valid  = dir_in && prev_dir && !nxt_in;
    wire ulpi_rx_data_valid = dir_in && prev_dir &&  nxt_in;

    // -------------------------------------------------------------------------
    // 3. USB CRC16 helper (poly 0xA001, LSB-first)
    // -------------------------------------------------------------------------
    function [15:0] crc16_step(input [15:0] crc, input [7:0] d);
        reg [15:0] c;
        integer i;
        begin
            c = crc;
            for (i = 0; i < 8; i = i + 1) begin
                if (c[0] ^ d[i])
                    c = (c >> 1) ^ 16'hA001;
                else
                    c = c >> 1;
            end
            crc16_step = c;
        end
    endfunction

    // -------------------------------------------------------------------------
    // 4. USB Descriptors (ROM function)
    // -------------------------------------------------------------------------
    localparam integer DEV_DESC_LEN    = 18;
    localparam integer QUAL_DESC_LEN   = 10;
    localparam integer CFG_DESC_LEN    = 32;
    localparam integer STR0_DESC_LEN   = 4;
    localparam integer STR1_DESC_LEN   = 16; // "NORbert"
    localparam integer STR2_DESC_LEN   = 38; // "NORbert 20K Flash"
    localparam integer STR3_DESC_LEN   = 10; // "0001"

    function [7:0] get_desc_byte(
        input [2:0] desc_sel,
        input [5:0] idx,
        input       hs
    );
        begin
            get_desc_byte = 8'h00;
            case (desc_sel)
                // Device Descriptor (18 bytes)
                3'd0: case (idx)
                    6'd0:  get_desc_byte = 8'd18;             // bLength
                    6'd1:  get_desc_byte = 8'h01;             // bDescriptorType (Device)
                    6'd2:  get_desc_byte = 8'h00;             // bcdUSB LSB (2.00)
                    6'd3:  get_desc_byte = 8'h02;             // bcdUSB MSB
                    6'd4:  get_desc_byte = 8'hFF;             // bDeviceClass (Vendor)
                    6'd5:  get_desc_byte = 8'h00;             // bDeviceSubClass
                    6'd6:  get_desc_byte = 8'h00;             // bDeviceProtocol
                    6'd7:  get_desc_byte = 8'd64;             // bMaxPacketSize0
                    6'd8:  get_desc_byte = VENDOR_ID[7:0];    // idVendor LSB
                    6'd9:  get_desc_byte = VENDOR_ID[15:8];   // idVendor MSB
                    6'd10: get_desc_byte = PRODUCT_ID[7:0];   // idProduct LSB
                    6'd11: get_desc_byte = PRODUCT_ID[15:8];  // idProduct MSB
                    6'd12: get_desc_byte = 8'h00;             // bcdDevice LSB
                    6'd13: get_desc_byte = 8'h01;             // bcdDevice MSB (1.00)
                    6'd14: get_desc_byte = 8'd1;              // iManufacturer
                    6'd15: get_desc_byte = 8'd2;              // iProduct
                    6'd16: get_desc_byte = 8'd3;              // iSerialNumber
                    6'd17: get_desc_byte = 8'd1;              // bNumConfigurations
                    default: get_desc_byte = 8'h00;
                endcase

                // Configuration Descriptor (9 + 9 + 7 + 7 = 32 bytes)
                3'd1: case (idx)
                    // Configuration (9B)
                    6'd0:  get_desc_byte = 8'd9;
                    6'd1:  get_desc_byte = 8'h02;
                    6'd2:  get_desc_byte = 8'd32;             // wTotalLength LSB
                    6'd3:  get_desc_byte = 8'd0;              // wTotalLength MSB
                    6'd4:  get_desc_byte = 8'd1;              // bNumInterfaces
                    6'd5:  get_desc_byte = 8'd1;              // bConfigurationValue
                    6'd6:  get_desc_byte = 8'd0;              // iConfiguration
                    6'd7:  get_desc_byte = 8'h80;             // bmAttributes (bus-powered)
                    6'd8:  get_desc_byte = 8'd250;            // bMaxPower (500 mA)
                    // Interface 0 (9B)
                    6'd9:  get_desc_byte = 8'd9;
                    6'd10: get_desc_byte = 8'h04;
                    6'd11: get_desc_byte = 8'd0;              // bInterfaceNumber
                    6'd12: get_desc_byte = 8'd0;              // bAlternateSetting
                    6'd13: get_desc_byte = 8'd2;              // bNumEndpoints
                    6'd14: get_desc_byte = 8'hFF;             // bInterfaceClass (Vendor)
                    6'd15: get_desc_byte = 8'h00;             // bInterfaceSubClass
                    6'd16: get_desc_byte = 8'h00;             // bInterfaceProtocol
                    6'd17: get_desc_byte = 8'd0;              // iInterface
                    // Endpoint 1 OUT Bulk (7B)
                    6'd18: get_desc_byte = 8'd7;
                    6'd19: get_desc_byte = 8'h05;
                    6'd20: get_desc_byte = 8'h01;             // EP1 OUT
                    6'd21: get_desc_byte = 8'h02;             // Bulk
                    6'd22: get_desc_byte = hs ? 8'h00 : 8'h40;// wMaxPacketSize LSB (512 / 64)
                    6'd23: get_desc_byte = hs ? 8'h02 : 8'h00;// wMaxPacketSize MSB
                    6'd24: get_desc_byte = 8'd0;              // bInterval
                    // Endpoint 1 IN Bulk (7B)
                    6'd25: get_desc_byte = 8'd7;
                    6'd26: get_desc_byte = 8'h05;
                    6'd27: get_desc_byte = 8'h81;             // EP1 IN
                    6'd28: get_desc_byte = 8'h02;             // Bulk
                    6'd29: get_desc_byte = hs ? 8'h00 : 8'h40;// wMaxPacketSize LSB (512 / 64)
                    6'd30: get_desc_byte = hs ? 8'h02 : 8'h00;// wMaxPacketSize MSB
                    6'd31: get_desc_byte = 8'd0;              // bInterval
                    default: get_desc_byte = 8'h00;
                endcase

                // Device Qualifier Descriptor (10 bytes)
                3'd2: case (idx)
                    6'd0: get_desc_byte = 8'd10;
                    6'd1: get_desc_byte = 8'h06;
                    6'd2: get_desc_byte = 8'h00;
                    6'd3: get_desc_byte = 8'h02;
                    6'd4: get_desc_byte = 8'hFF;
                    6'd5: get_desc_byte = 8'h00;
                    6'd6: get_desc_byte = 8'h00;
                    6'd7: get_desc_byte = 8'd64;
                    6'd8: get_desc_byte = 8'd1;
                    6'd9: get_desc_byte = 8'h00;
                    default: get_desc_byte = 8'h00;
                endcase

                // String 0: LangID (0x0409)
                3'd3: case (idx)
                    6'd0: get_desc_byte = 8'd4;
                    6'd1: get_desc_byte = 8'h03;
                    6'd2: get_desc_byte = 8'h09;
                    6'd3: get_desc_byte = 8'h04;
                    default: get_desc_byte = 8'h00;
                endcase

                // String 1: "NORbert" (16 bytes)
                3'd4: case (idx)
                    6'd0:  get_desc_byte = 8'd16;
                    6'd1:  get_desc_byte = 8'h03;
                    6'd2:  get_desc_byte = "N";
                    6'd4:  get_desc_byte = "O";
                    6'd6:  get_desc_byte = "R";
                    6'd8:  get_desc_byte = "b";
                    6'd10: get_desc_byte = "e";
                    6'd12: get_desc_byte = "r";
                    6'd14: get_desc_byte = "t";
                    default: get_desc_byte = 8'h00;
                endcase

                // String 2: "NORbert 20K Flash" (36 bytes -> len 36)
                3'd5: case (idx)
                    6'd0:  get_desc_byte = 8'd36;
                    6'd1:  get_desc_byte = 8'h03;
                    6'd2:  get_desc_byte = "N";
                    6'd4:  get_desc_byte = "O";
                    6'd6:  get_desc_byte = "R";
                    6'd8:  get_desc_byte = "b";
                    6'd10: get_desc_byte = "e";
                    6'd12: get_desc_byte = "r";
                    6'd14: get_desc_byte = "t";
                    6'd16: get_desc_byte = " ";
                    6'd18: get_desc_byte = "2";
                    6'd20: get_desc_byte = "0";
                    6'd22: get_desc_byte = "K";
                    6'd24: get_desc_byte = " ";
                    6'd26: get_desc_byte = "F";
                    6'd28: get_desc_byte = "l";
                    6'd30: get_desc_byte = "a";
                    6'd32: get_desc_byte = "s";
                    6'd34: get_desc_byte = "h";
                    default: get_desc_byte = 8'h00;
                endcase

                // String 3: "0001" (10 bytes)
                3'd6: case (idx)
                    6'd0: get_desc_byte = 8'd10;
                    6'd1: get_desc_byte = 8'h03;
                    6'd2: get_desc_byte = "0";
                    6'd4: get_desc_byte = "0";
                    6'd6: get_desc_byte = "0";
                    6'd8: get_desc_byte = "1";
                    default: get_desc_byte = 8'h00;
                endcase

                default: get_desc_byte = 8'h00;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // 5. Double-Buffered (2x512B Ping-Pong) Packet Buffers for EP1 OUT & EP1 IN
    //    Each 1024x8 array fits in a single 18Kb GW2A SDPB BSRAM.
    // -------------------------------------------------------------------------
    reg  [7:0] out_buf [0:1023];
    reg        out_buf_we    = 1'b0;
    reg  [9:0] out_buf_waddr = 10'd0;
    reg  [7:0] out_buf_wdata = 8'd0;
    wire [9:0] out_buf_raddr;
    reg  [7:0] out_buf_rdata = 8'd0;
    always @(posedge ulpi_clk) begin
        if (out_buf_we)
            out_buf[out_buf_waddr] <= out_buf_wdata;
        out_buf_rdata <= out_buf[out_buf_raddr];
    end

    reg        out_wr_bank     = 1'b0;
    reg        out_rd_bank     = 1'b0;
    reg  [1:0] out_bank_full   = 2'b00;
    reg  [9:0] out_bank_len0   = 10'd0;
    reg  [9:0] out_bank_len1   = 10'd0;
    reg  [9:0] out_drain_idx   = 10'd0;
    reg        out_draining    = 1'b0;
    reg        out_drain_wait  = 1'b0; // 1-cycle BSRAM prime at start of each packet
    reg        out_rx_accepted = 1'b0; // Latched on PID_OUT token
    wire [9:0] out_rd_len      = out_rd_bank ? out_bank_len1 : out_bank_len0;
    wire       out_drain_adv   = out_draining && !out_drain_wait &&
                                 (!rx_valid || rx_ready) && (out_drain_idx < out_rd_len);
    assign out_buf_raddr = {out_rd_bank, out_drain_adv ? (out_drain_idx[8:0] + 9'd1) : out_drain_idx[8:0]};

    reg  [7:0] in_buf [0:1023];
    wire       in_buf_we;
    wire [9:0] in_buf_waddr;
    wire [7:0] in_buf_wdata;
    wire [9:0] in_buf_raddr;
    reg  [7:0] in_buf_rdata = 8'd0;
    always @(posedge ulpi_clk) begin
        if (in_buf_we)
            in_buf[in_buf_waddr] <= in_buf_wdata;
        in_buf_rdata <= in_buf[in_buf_raddr];
    end

    reg        in_wr_bank    = 1'b0;
    reg        in_rd_bank    = 1'b0;
    reg  [1:0] in_bank_ready = 2'b00;
    reg  [9:0] in_bank_len0  = 10'd0;
    reg  [9:0] in_bank_len1  = 10'd0;
    reg  [9:0] in_wr_len     = 10'd0;
    reg  [7:0] in_flush_cnt  = 8'd0;

    localparam integer IN_FLUSH_CYCLES = SIM_FAST ? 4 : 180; // 3.0 us @ 60 MHz

    wire [9:0] max_bulk_pkt = usb_hs_mode ? 10'd512 : 10'd64;
    wire       ep1_out_can_accept = usb_configured && !out_bank_full[out_wr_bank];
    wire       _unused_rx_free = &{1'b0, rx_fifo_free};

    // 1-byte/cycle combinational FWFT prefetch from async TX FIFO into active in_wr_bank
    wire       in_prefetch_fire = !rst && usb_configured && !in_bank_ready[in_wr_bank] &&
                                  tx_valid && (in_wr_len < max_bulk_pkt);
    assign tx_ready     = in_prefetch_fire;
    assign in_buf_we    = in_prefetch_fire;
    assign in_buf_waddr = {in_wr_bank, in_wr_len[8:0]};
    assign in_buf_wdata = tx_data;

    // USB 2.0 Token CRC5 (polynomial x^5 + x^2 + 1 = 5'h05, LSB-first over 11-bit {endp, addr})
    function [4:0] usb_crc5;
        input [10:0] d;
        reg [4:0] c;
        integer k;
        begin
            c = 5'b11111;
            for (k = 0; k < 11; k = k + 1) begin
                if (d[k] ^ c[4])
                    c = {c[3:0], 1'b0} ^ 5'b00101;
                else
                    c = {c[3:0], 1'b0};
            end
            // USB transmits CRC5 inverted, bit-reversed (MSB of residual first)
            usb_crc5 = ~{c[0], c[1], c[2], c[3], c[4]};
        end
    endfunction

    localparam integer HS_REVERT_CYCLES = SIM_FAST ? 16 : 12_000; // 200 us (TWTRSTHS: 100..875 us)
    reg        hs_revert_wait = 1'b0;
    reg        rx_pkt_err     = 1'b0;
    reg        rx_overlen     = 1'b0;

    // -------------------------------------------------------------------------
    // 6. ULPI / USB 2.0 SIE & PHY Control State Machine
    // -------------------------------------------------------------------------
    localparam [4:0]
        S_INIT_OTG     = 5'd0,
        S_INIT_FUNC    = 5'd1,
        S_REG_ADDR     = 5'd2,
        S_REG_DATA     = 5'd3,
        S_REG_STP      = 5'd4,
        S_IDLE         = 5'd5,
        // HS Chirp sequence
        S_CHIRP_REG    = 5'd6,
        S_CHIRP_K_CMD  = 5'd7,
        S_CHIRP_K_SEND = 5'd8,
        S_CHIRP_K_STP  = 5'd9,
        S_CHIRP_WAIT   = 5'd10,
        S_CHIRP_DONE   = 5'd11,
        // RX Packet capture
        S_RX_PKT       = 5'd12,
        S_RX_HANDLE    = 5'd13,
        // TX Handshake (ACK/NAK/STALL/NYET)
        S_TX_HS_CMD    = 5'd14,
        S_TX_HS_STP    = 5'd15,
        // TX Data packet (EP0 or EP1 IN)
        S_TX_DATA_CMD  = 5'd16,
        S_TX_DATA_BODY = 5'd17,
        S_TX_DATA_CRC0 = 5'd18,
        S_TX_DATA_CRC1 = 5'd19,
        S_TX_DATA_STP  = 5'd20,
        S_WAIT_ACK     = 5'd21;

    localparam [3:0]
        PID_OUT   = 4'h1,
        PID_IN    = 4'h9,
        PID_SOF   = 4'h5,
        PID_SETUP = 4'hD,
        PID_PING  = 4'h4,
        PID_DATA0 = 4'h3,
        PID_DATA1 = 4'hB,
        PID_ACK   = 4'h2,
        PID_NAK   = 4'hA,
        PID_STALL = 4'hE,
        PID_NYET  = 4'h6;

    // Timing constants @ 60 MHz ulpi_clk
    localparam integer PHY_SETTLE_CYCLES = SIM_FAST ? 8     : 120000; // 2.0 ms after RESETB
    localparam integer SE0_RESET_CYCLES  = SIM_FAST ? 120   : 180000; // 3.0 ms
    localparam integer CHIRP_K_CYCLES    = SIM_FAST ? 60    : 90000;  // 1.5 ms
    localparam integer CHIRP_WAIT_CYCLES = SIM_FAST ? 200   : 150000; // 2.5 ms
    localparam integer CHIRP_KJ_MIN      = SIM_FAST ? 4     : 120;    // 2.0 us
    localparam integer ACK_TIMEOUT       = 100;                       // ~1.67 us

    reg [4:0]  state        = S_INIT_OTG;
    reg [4:0]  reg_ret_state= S_IDLE;
    reg [5:0]  reg_addr     = 6'd0;
    reg [7:0]  reg_val      = 8'd0;

    // Bus reset & chirp timers
    reg [16:0] settle_cnt   = 17'd0;
    reg        seen_j       = 1'b0;
    reg [17:0] se0_cnt      = 18'd0;
    reg [17:0] chirp_cnt    = 18'd0;
    reg [7:0]  kj_dur       = 8'd0;
    reg [2:0]  kj_edges     = 3'd0;
    reg        kj_expect_j  = 1'b0;

    // USB device state
    reg [6:0]  dev_addr        = 7'd0;
    reg [6:0]  pending_addr    = 7'd0;
    reg        set_addr_armed  = 1'b0;
    reg        ep0_in_tog      = 1'b1;
    reg        ep1_out_tog     = 1'b0;
    reg        ep1_in_tog      = 1'b0;

    // Last received token
    reg [3:0]  tok_pid         = 4'd0;
    reg [6:0]  tok_addr        = 7'd0;
    reg [3:0]  tok_ep          = 4'd0;
    reg        tok_valid       = 1'b0;

    // Current RX packet tracking
    reg [3:0]  rx_pid          = 4'd0;
    reg [9:0]  rx_cnt          = 10'd0;
    reg [15:0] rx_crc          = 16'hffff;
    reg [7:0]  rx_b0           = 8'd0;
    reg [7:0]  rx_b1           = 8'd0;
    reg [7:0]  setup_buf [0:7];

    // EP0 control response state
    reg        ep0_tx_active   = 1'b0;
    reg        ep0_tx_stall    = 1'b0;
    reg        ep0_tx_is_desc  = 1'b0;
    reg [2:0]  ep0_desc_sel    = 3'd0;
    reg [5:0]  ep0_tx_idx      = 6'd0;
    reg [5:0]  ep0_tx_rem      = 6'd0;
    reg [7:0]  ep0_small_b0    = 8'd0;
    reg [7:0]  ep0_small_b1    = 8'd0;

    // TX state
    reg [3:0]  tx_pid          = 4'd0;
    reg        tx_is_ep1       = 1'b0;
    reg [9:0]  tx_idx          = 10'd0;
    reg [9:0]  tx_len          = 10'd0;
    reg [15:0] tx_crc          = 16'hffff;
    reg [7:0]  tx_cur_byte     = 8'd0;
    reg [7:0]  ack_timer       = 8'd0;

    // Temporary variables for SETUP decode
    reg [7:0]  s_req_type, s_req, s_val_lo, s_val_hi, s_len_lo, s_len_hi;
    reg [5:0]  desc_full_len, eff_len;

    // Lookahead read address for in_buf BSRAM (selected by in_rd_bank):
    //   - During S_TX_DATA_CMD: present address 0 so in_buf_rdata has byte 0
    //     on the clock nxt_in rises; next byte address is 1.
    //   - During S_TX_DATA_BODY: when nxt_in rises, advance to tx_idx+1.
    assign in_buf_raddr = {in_rd_bank,
                           (state == S_TX_DATA_CMD)  ? (nxt_in ? 9'd1 : 9'd0) :
                           (state == S_TX_DATA_BODY) ? (nxt_in ? (tx_idx[8:0] + 9'd1) : tx_idx[8:0]) :
                           9'd0};

    // -------------------------------------------------------------------------
    // Main ULPI + USB 2.0 SIE + EP1 Buffer FSM (single ulpi_clk always block)
    // -------------------------------------------------------------------------
    always @(posedge ulpi_clk) begin
        if (rst) begin
            prev_dir       <= 1'b0;
            ulpi_stp       <= 1'b0;
            ulpi_data_out  <= 8'd0;
            line_state     <= 2'b00;
            rx_active      <= 1'b0;
            rx_error       <= 1'b0;
            state          <= S_INIT_OTG;
            reg_ret_state  <= S_IDLE;
            reg_addr       <= 6'd0;
            reg_val        <= 8'd0;
            settle_cnt     <= 17'd0;
            seen_j         <= 1'b0;
            se0_cnt        <= 18'd0;
            hs_revert_wait <= 1'b0;
            rx_pkt_err     <= 1'b0;
            rx_overlen     <= 1'b0;
            bus_rst_cnt    <= 3'd0;
            usb_rst_out    <= 1'b1;
            chirp_cnt      <= 18'd0;
            kj_dur         <= 8'd0;
            kj_edges       <= 3'd0;
            kj_expect_j    <= 1'b0;
            usb_hs_mode    <= 1'b0;
            usb_configured <= 1'b0;
            dev_addr       <= 7'd0;
            pending_addr   <= 7'd0;
            set_addr_armed <= 1'b0;
            ep0_in_tog     <= 1'b1;
            ep1_out_tog    <= 1'b0;
            ep1_in_tog     <= 1'b0;
            tok_pid        <= 4'd0;
            tok_addr       <= 7'd0;
            tok_ep         <= 4'd0;
            tok_valid      <= 1'b0;
            rx_pid         <= 4'd0;
            rx_cnt         <= 10'd0;
            rx_crc         <= 16'hffff;
            ep0_tx_active  <= 1'b0;
            ep0_tx_stall   <= 1'b0;
            tx_is_ep1      <= 1'b0;
            ack_timer      <= 8'd0;
            out_wr_bank    <= 1'b0;
            out_rd_bank    <= 1'b0;
            out_bank_full  <= 2'b00;
            out_bank_len0  <= 10'd0;
            out_bank_len1  <= 10'd0;
            out_draining   <= 1'b0;
            out_drain_wait <= 1'b0;
            out_drain_idx  <= 10'd0;
            out_buf_we     <= 1'b0;
            out_buf_waddr  <= 10'd0;
            out_buf_wdata  <= 8'd0;
            rx_valid       <= 1'b0;
            rx_data        <= 8'd0;
            in_wr_bank     <= 1'b0;
            in_rd_bank     <= 1'b0;
            in_bank_ready  <= 2'b00;
            in_bank_len0   <= 10'd0;
            in_bank_len1   <= 10'd0;
            in_wr_len      <= 10'd0;
            in_flush_cnt   <= 8'd0;
        end else begin
            prev_dir    <= dir_in;
            ulpi_stp    <= 1'b0;
            out_buf_we  <= 1'b0;
            usb_rst_out <= (bus_rst_cnt != 3'd0);
            if (bus_rst_cnt != 3'd0)
                bus_rst_cnt <= bus_rst_cnt - 3'd1;

            // EP1 OUT pipelined 1-byte/cycle drain from out_rd_bank to async RX FIFO
            if (rx_valid && rx_ready)
                rx_valid <= 1'b0;
            if (!out_draining) begin
                if (out_bank_full[out_rd_bank]) begin
                    out_draining   <= 1'b1;
                    out_drain_wait <= 1'b1;
                    out_drain_idx  <= 10'd0;
                end
            end else if (out_drain_wait) begin
                // First BSRAM read (addr 0 of out_rd_bank) just landed in out_buf_rdata
                out_drain_wait <= 1'b0;
            end else if (!rx_valid || rx_ready) begin
                if (out_drain_idx < out_rd_len) begin
                    rx_data       <= out_buf_rdata;
                    rx_valid      <= 1'b1;
                    out_drain_idx <= out_drain_idx + 10'd1;
                end else begin
                    out_draining               <= 1'b0;
                    out_drain_idx              <= 10'd0;
                    out_bank_full[out_rd_bank] <= 1'b0;
                    out_rd_bank                <= ~out_rd_bank;
                end
            end

            // EP1 IN 1-byte/cycle prefetch & packet coalescing into in_wr_bank
            if (usb_configured && !in_bank_ready[in_wr_bank]) begin
                if (in_prefetch_fire) begin
                    in_flush_cnt <= 8'd0;
                    if (in_wr_len + 10'd1 >= max_bulk_pkt) begin
                        in_bank_ready[in_wr_bank] <= 1'b1;
                        if (in_wr_bank == 1'b0)
                            in_bank_len0 <= max_bulk_pkt;
                        else
                            in_bank_len1 <= max_bulk_pkt;
                        in_wr_bank <= ~in_wr_bank;
                        in_wr_len  <= 10'd0;
                    end else begin
                        in_wr_len <= in_wr_len + 10'd1;
                    end
                end else if (in_wr_len != 10'd0) begin
                    if (in_flush_cnt >= IN_FLUSH_CYCLES[7:0]) begin
                        in_bank_ready[in_wr_bank] <= 1'b1;
                        if (in_wr_bank == 1'b0)
                            in_bank_len0 <= in_wr_len;
                        else
                            in_bank_len1 <= in_wr_len;
                        in_wr_bank   <= ~in_wr_bank;
                        in_wr_len    <= 10'd0;
                        in_flush_cnt <= 8'd0;
                    end else begin
                        in_flush_cnt <= in_flush_cnt + 8'd1;
                    end
                end
            end

            // Always capture ULPI RX CMD updates
            if (ulpi_rx_cmd_valid) begin
                line_state <= ulpi_data_in[1:0];
                rx_active  <= ulpi_data_in[4];
                rx_error   <= (ulpi_data_in[5:4] == 2'b11);
                if (ulpi_data_in[1:0] == 2'b01)
                    seen_j <= 1'b1;
            end

            // Track USB bus reset (SE0 >= 3 ms, or 200 us after HS->FS revert
            // per USB 2.0 TWTRSTHS) while in S_IDLE
            if (state == S_IDLE && seen_j && !rx_active && !ulpi_rx_data_valid && line_state == 2'b00) begin
                if (se0_cnt < SE0_RESET_CYCLES[17:0])
                    se0_cnt <= se0_cnt + 18'd1;
            end else begin
                se0_cnt <= 18'd0;
                if (state == S_IDLE && line_state != 2'b00)
                    hs_revert_wait <= 1'b0;
            end

            case (state)
                // -------------------------------------------------------------
                // ULPI PHY Initialization: wait 2 ms settle, then OtgControl=0x00, FuncCtrl=0x45 (FS)
                // -------------------------------------------------------------
                S_INIT_OTG: begin
                    if (settle_cnt < PHY_SETTLE_CYCLES[16:0]) begin
                        settle_cnt <= settle_cnt + 17'd1;
                    end else begin
                        reg_addr      <= 6'h0A; // OtgControl
                        reg_val       <= 8'h00; // Device mode: pulldowns & VBUS off
                        reg_ret_state <= S_INIT_FUNC;
                        state         <= S_REG_ADDR;
                    end
                end

                S_INIT_FUNC: begin
                    reg_addr      <= 6'h04; // FunctionControl
                    reg_val       <= 8'h45; // SuspendM=1, TermSelect=1, OpMode=00, Xcvr=01 (FS)
                    reg_ret_state <= S_IDLE;
                    state         <= S_REG_ADDR;
                end

                // Generic ULPI register write sequence
                S_REG_ADDR: begin
                    if (!dir_in && !prev_dir) begin
                        ulpi_data_out <= {2'b10, reg_addr};
                        if (nxt_in) begin
                            ulpi_data_out <= reg_val;
                            state         <= S_REG_DATA;
                        end
                    end
                end

                S_REG_DATA: begin
                    if (dir_in) begin
                        // PHY interrupted write; retry
                        state <= S_REG_ADDR;
                    end else begin
                        ulpi_data_out <= reg_val;
                        if (nxt_in) begin
                            ulpi_data_out <= 8'h00;
                            ulpi_stp      <= 1'b1;
                            state         <= S_REG_STP;
                        end
                    end
                end

                S_REG_STP: begin
                    ulpi_data_out <= 8'h00;
                    state         <= reg_ret_state;
                end

                // -------------------------------------------------------------
                // USB 2.0 High-Speed Chirp Handshake
                // -------------------------------------------------------------
                S_CHIRP_REG: begin
                    // Reset USB device state on bus reset
                    dev_addr       <= 7'd0;
                    pending_addr   <= 7'd0;
                    set_addr_armed <= 1'b0;
                    usb_configured <= 1'b0;
                    usb_hs_mode    <= 1'b0;
                    ep0_in_tog     <= 1'b1;
                    ep1_out_tog    <= 1'b0;
                    ep1_in_tog     <= 1'b0;
                    ep0_tx_active  <= 1'b0;
                    tok_valid      <= 1'b0;
                    in_wr_bank     <= 1'b0;
                    in_rd_bank     <= 1'b0;
                    in_bank_ready  <= 2'b00;
                    in_wr_len      <= 10'd0;
                    in_flush_cnt   <= 8'd0;
                    out_wr_bank    <= 1'b0;
                    out_rd_bank    <= 1'b0;
                    out_bank_full  <= 2'b00;
                    out_draining   <= 1'b0;
                    out_drain_wait <= 1'b0;
                    rx_valid       <= 1'b0;
                    bus_rst_cnt    <= 3'd7; // Stretch FIFO reset pulse across 100 MHz CDC
                    usb_rst_out    <= 1'b1;
                    se0_cnt        <= 18'd0;
                    hs_revert_wait <= 1'b0;
                    rx_pkt_err     <= 1'b0;
                    rx_overlen     <= 1'b0;

                    // OpMode=10 (disable bitstuff/NRZI), TermSelect=0, XcvrSelect=00 (HS)
                    reg_addr      <= 6'h04;
                    reg_val       <= 8'h54;
                    reg_ret_state <= S_CHIRP_K_CMD;
                    state         <= S_REG_ADDR;
                end

                S_CHIRP_K_CMD: begin
                    if (!dir_in && !prev_dir) begin
                        ulpi_data_out <= 8'h40; // NOPID TX CMD
                        if (nxt_in) begin
                            ulpi_data_out <= 8'h00;
                            chirp_cnt     <= 18'd0;
                            state         <= S_CHIRP_K_SEND;
                        end
                    end
                end

                S_CHIRP_K_SEND: begin
                    ulpi_data_out <= 8'h00; // Drive Chirp-K
                    if (chirp_cnt >= CHIRP_K_CYCLES[17:0]) begin
                        ulpi_stp <= 1'b1;
                        state    <= S_CHIRP_K_STP;
                    end else begin
                        chirp_cnt <= chirp_cnt + 18'd1;
                    end
                end

                S_CHIRP_K_STP: begin
                    ulpi_data_out <= 8'h00;
                    chirp_cnt     <= 18'd0;
                    kj_dur        <= 8'd0;
                    kj_edges      <= 3'd0;
                    kj_expect_j   <= 1'b0; // Expect Host Chirp-K first (LineState=10)
                    state         <= S_CHIRP_WAIT;
                end

                S_CHIRP_WAIT: begin
                    if (chirp_cnt >= CHIRP_WAIT_CYCLES[17:0]) begin
                        // No host chirp -> fallback to Full-Speed
                        usb_hs_mode   <= 1'b0;
                        reg_addr      <= 6'h04;
                        reg_val       <= 8'h45;
                        reg_ret_state <= S_IDLE;
                        state         <= S_REG_ADDR;
                    end else begin
                        chirp_cnt <= chirp_cnt + 18'd1;
                        if ((!kj_expect_j && line_state == 2'b10) ||
                            ( kj_expect_j && line_state == 2'b01)) begin
                            if (kj_dur >= CHIRP_KJ_MIN[7:0]) begin
                                kj_dur      <= 8'd0;
                                kj_expect_j <= ~kj_expect_j;
                                kj_edges    <= kj_edges + 3'd1;
                                if (kj_edges == 3'd5) begin
                                    // Saw K-J-K-J-K-J -> enter High-Speed!
                                    usb_hs_mode   <= 1'b1;
                                    reg_addr      <= 6'h04;
                                    reg_val       <= 8'h40; // HS normal mode
                                    reg_ret_state <= S_CHIRP_DONE;
                                    state         <= S_REG_ADDR;
                                end
                            end else begin
                                kj_dur <= kj_dur + 8'd1;
                            end
                        end else begin
                            kj_dur <= 8'd0;
                        end
                    end
                end

                S_CHIRP_DONE: begin
                    // After entering HS normal mode, wait for first HS packet (SOF)
                    // so the remainder of the host's reset SE0 does not re-trigger chirp.
                    se0_cnt <= 18'd0;
                    if (rx_active || ulpi_rx_data_valid)
                        state <= S_IDLE;
                end

                // -------------------------------------------------------------
                // IDLE: wait for incoming ULPI RX packet or USB bus reset
                // -------------------------------------------------------------
                S_IDLE: begin
                    ulpi_data_out <= 8'h00;
                    if (se0_cnt >= (hs_revert_wait ? HS_REVERT_CYCLES[17:0] : SE0_RESET_CYCLES[17:0])) begin
                        se0_cnt <= 18'd0;
                        if (usb_hs_mode) begin
                            // USB 2.0 7.1.7.6: 3 ms of HS silence -> revert to FS
                            // termination and check SE0 after TWTRSTHS (200 us).
                            usb_hs_mode    <= 1'b0;
                            hs_revert_wait <= 1'b1;
                            reg_addr       <= 6'h04;
                            reg_val        <= 8'h45;
                            reg_ret_state  <= S_IDLE;
                            state          <= S_REG_ADDR;
                        end else begin
                            hs_revert_wait <= 1'b0;
                            state          <= S_CHIRP_REG;
                        end
                    end else if (ulpi_rx_data_valid) begin
                        // First byte of USB packet is PID ({ ~pid[3:0], pid[3:0] })
                        rx_pid     <= ulpi_data_in[3:0];
                        rx_cnt     <= 10'd0;
                        rx_crc     <= 16'hffff;
                        rx_pkt_err <= 1'b0;
                        rx_overlen <= 1'b0;
                        if (ulpi_data_in[7:4] == ~ulpi_data_in[3:0])
                            state <= S_RX_PKT;
                    end
                end

                // -------------------------------------------------------------
                // Receive USB packet bytes from ULPI
                // -------------------------------------------------------------
                S_RX_PKT: begin
                    if (ulpi_rx_data_valid) begin
                        rx_crc <= crc16_step(rx_crc, ulpi_data_in);
                        if (rx_cnt == 10'd0)
                            rx_b0 <= ulpi_data_in;
                        else if (rx_cnt == 10'd1)
                            rx_b1 <= ulpi_data_in;

                        // Store SETUP payload (8 bytes)
                        if (tok_valid && tok_pid == PID_SETUP && rx_cnt < 10'd8)
                            setup_buf[rx_cnt[2:0]] <= ulpi_data_in;

                        // Store EP1 OUT payload (up to max_bulk_pkt; last 2 bytes are CRC16).
                        // Detect overlength independent of out_rx_accepted so oversized packets
                        // are ignored even when both banks are full.
                        if (tok_valid && tok_pid == PID_OUT && tok_ep == 4'd1) begin
                            if (out_rx_accepted && rx_cnt < max_bulk_pkt) begin
                                out_buf_we    <= 1'b1;
                                out_buf_waddr <= {out_wr_bank, rx_cnt[8:0]};
                                out_buf_wdata <= ulpi_data_in;
                            end
                            if (rx_cnt >= (max_bulk_pkt + 10'd2))
                                rx_overlen <= 1'b1;
                        end

                        rx_cnt <= rx_cnt + 10'd1;
                    end else if (ulpi_rx_cmd_valid) begin
                        if (ulpi_data_in[5:4] == 2'b11)
                            rx_pkt_err <= 1'b1;
                        else if (ulpi_data_in[5:4] == 2'b00)
                            state <= S_RX_HANDLE;
                    end else if (!dir_in) begin
                        state <= S_RX_HANDLE;
                    end
                end

                // -------------------------------------------------------------
                // Dispatch completed RX packet
                // -------------------------------------------------------------
                S_RX_HANDLE: begin
                    state <= S_IDLE;
                    if (rx_pkt_err) begin
                        tok_valid <= 1'b0;
                    end else case (rx_pid)
                        PID_SETUP, PID_OUT, PID_IN, PID_PING: begin
                            // Token: {crc5[4:0], endp[3:0], addr[6:0]} in {rx_b1, rx_b0}
                            if (rx_cnt == 10'd2 && rx_b0[6:0] == dev_addr &&
                                rx_b1[7:3] == usb_crc5({rx_b1[2:0], rx_b0})) begin
                                tok_pid   <= rx_pid;
                                tok_addr  <= rx_b0[6:0];
                                tok_ep    <= {rx_b1[2:0], rx_b0[7]};
                                tok_valid <= 1'b1;
                                if (rx_pid == PID_OUT && {rx_b1[2:0], rx_b0[7]} == 4'd1)
                                    out_rx_accepted <= ep1_out_can_accept;

                                if (rx_pid == PID_PING) begin
                                    tok_valid <= 1'b0;
                                    if ({rx_b1[2:0], rx_b0[7]} == 4'd1) begin
                                        tx_pid <= ep1_out_can_accept ? PID_ACK : PID_NAK;
                                        state  <= S_TX_HS_CMD;
                                    end else begin
                                        tx_pid <= PID_ACK;
                                        state  <= S_TX_HS_CMD;
                                    end
                                end else if (rx_pid == PID_IN) begin
                                    tok_valid <= 1'b0;
                                    if ({rx_b1[2:0], rx_b0[7]} == 4'd0) begin
                                        // EP0 IN
                                        if (ep0_tx_stall) begin
                                            tx_pid <= PID_STALL;
                                            state  <= S_TX_HS_CMD;
                                        end else if (ep0_tx_active) begin
                                            tx_is_ep1 <= 1'b0;
                                            tx_pid    <= ep0_in_tog ? PID_DATA1 : PID_DATA0;
                                            tx_idx    <= 10'd0;
                                            tx_len    <= {4'd0, ep0_tx_rem};
                                            tx_crc    <= 16'hffff;
                                            state     <= S_TX_DATA_CMD;
                                        end else begin
                                            tx_pid <= PID_NAK;
                                            state  <= S_TX_HS_CMD;
                                        end
                                    end else if ({rx_b1[2:0], rx_b0[7]} == 4'd1) begin
                                        // EP1 IN Bulk
                                        if (usb_configured && in_bank_ready[in_rd_bank]) begin
                                            tx_is_ep1     <= 1'b1;
                                            tx_pid        <= ep1_in_tog ? PID_DATA1 : PID_DATA0;
                                            tx_idx        <= 10'd0;
                                            tx_len        <= in_rd_bank ? in_bank_len1 : in_bank_len0;
                                            tx_crc        <= 16'hffff;
                                            state         <= S_TX_DATA_CMD;
                                        end else begin
                                            tx_pid <= PID_NAK;
                                            state  <= S_TX_HS_CMD;
                                        end
                                    end
                                end
                            end else begin
                                tok_valid <= 1'b0;
                            end
                        end

                        PID_DATA0, PID_DATA1: begin
                            // CRC16 residue for valid packet is 16'hB001 (inverted 0x800D -> wait:
                            // with init 0xFFFF and poly 0xA001 without final XOR, residue is 16'hB001!)
                            if (tok_valid && rx_cnt >= 10'd2 && rx_crc == 16'hB001) begin
                                tok_valid <= 1'b0;
                                if (tok_pid == PID_SETUP && tok_ep == 4'd0 && rx_cnt == 10'd10) begin
                                    // Decode 8-byte SETUP packet
                                    s_req_type = setup_buf[0];
                                    s_req      = setup_buf[1];
                                    s_val_lo   = setup_buf[2];
                                    s_val_hi   = setup_buf[3];
                                    s_len_lo   = setup_buf[6];
                                    s_len_hi   = setup_buf[7];

                                    ep0_in_tog     <= 1'b1;
                                    ep0_tx_stall   <= 1'b0;
                                    ep0_tx_active  <= 1'b1;
                                    ep0_tx_is_desc <= 1'b0;
                                    ep0_tx_idx     <= 6'd0;
                                    ep0_tx_rem     <= 6'd0;
                                    set_addr_armed <= 1'b0;

                                    if (setup_buf[0][6:5] != 2'b00) begin
                                        // Non-standard (class/vendor) EP0 request: stall
                                        ep0_tx_stall <= 1'b1;
                                    end else case (s_req)
                                        8'h00: begin // GET_STATUS
                                            ep0_small_b0 <= 8'h00;
                                            ep0_small_b1 <= 8'h00;
                                            ep0_tx_rem   <= 6'd2;
                                        end
                                        8'h01, 8'h03: begin // CLEAR_FEATURE / SET_FEATURE
                                            if (setup_buf[4][3:0] == 4'd1) begin
                                                if (setup_buf[4][7])
                                                    ep1_in_tog  <= 1'b0;
                                                else
                                                    ep1_out_tog <= 1'b0;
                                            end
                                            ep0_tx_rem <= 6'd0;
                                        end
                                        8'h05: begin // SET_ADDRESS
                                            pending_addr   <= s_val_lo[6:0];
                                            set_addr_armed <= 1'b1;
                                            ep0_tx_rem     <= 6'd0;
                                        end
                                        8'h06: begin // GET_DESCRIPTOR
                                            ep0_tx_is_desc <= 1'b1;
                                            case (s_val_hi)
                                                8'h01: begin ep0_desc_sel <= 3'd0; desc_full_len = 6'd18; end
                                                8'h02: begin ep0_desc_sel <= 3'd1; desc_full_len = 6'd32; end
                                                8'h06: begin ep0_desc_sel <= 3'd2; desc_full_len = 6'd10; end
                                                8'h03: begin
                                                    case (s_val_lo)
                                                        8'd0: begin ep0_desc_sel <= 3'd3; desc_full_len = 6'd4;  end
                                                        8'd1: begin ep0_desc_sel <= 3'd4; desc_full_len = 6'd16; end
                                                        8'd2: begin ep0_desc_sel <= 3'd5; desc_full_len = 6'd36; end
                                                        8'd3: begin ep0_desc_sel <= 3'd6; desc_full_len = 6'd10; end
                                                        default: begin ep0_tx_stall <= 1'b1; desc_full_len = 6'd0; end
                                                    endcase
                                                end
                                                default: begin ep0_tx_stall <= 1'b1; desc_full_len = 6'd0; end
                                            endcase
                                            eff_len = (s_len_hi != 8'd0 || s_len_lo[7:6] != 2'b00 || s_len_lo[5:0] >= desc_full_len)
                                                      ? desc_full_len : s_len_lo[5:0];
                                            ep0_tx_rem <= eff_len;
                                        end
                                        8'h08: begin // GET_CONFIGURATION
                                            ep0_small_b0 <= {7'd0, usb_configured};
                                            ep0_tx_rem   <= 6'd1;
                                        end
                                        8'h09: begin // SET_CONFIGURATION
                                            usb_configured <= (s_val_lo != 8'd0);
                                            ep1_out_tog    <= 1'b0;
                                            ep1_in_tog     <= 1'b0;
                                            in_wr_bank     <= 1'b0;
                                            in_rd_bank     <= 1'b0;
                                            in_bank_ready  <= 2'b00;
                                            in_wr_len      <= 10'd0;
                                            in_flush_cnt   <= 8'd0;
                                            out_wr_bank    <= 1'b0;
                                            out_rd_bank    <= 1'b0;
                                            out_bank_full  <= 2'b00;
                                            out_draining   <= 1'b0;
                                            out_drain_wait <= 1'b0;
                                            rx_valid       <= 1'b0;
                                            bus_rst_cnt    <= 3'd7;
                                            usb_rst_out    <= 1'b1;
                                            ep0_tx_rem     <= 6'd0;
                                        end
                                        default: begin
                                            ep0_tx_stall <= 1'b1;
                                        end
                                    endcase

                                    tx_pid <= PID_ACK;
                                    state  <= S_TX_HS_CMD;
                                end else if (tok_pid == PID_OUT && tok_ep == 4'd0) begin
                                    // EP0 OUT (status stage for control-IN)
                                    ep0_tx_active <= 1'b0;
                                    tx_pid        <= PID_ACK;
                                    state         <= S_TX_HS_CMD;
                                end else if (tok_pid == PID_OUT && tok_ep == 4'd1) begin
                                    // EP1 OUT Bulk data (USB 2.0 Table 8-6):
                                    //   1. Overlength -> ignore without handshake or toggle change.
                                    //   2. Duplicate toggle (retransmitted after lost ACK/NYET) ->
                                    //      discard payload and ACK even if both banks are full.
                                    //   3. Fresh packet with no bank reserved -> NAK.
                                    if (rx_overlen) begin
                                        state <= S_IDLE;
                                    end else if ((rx_pid == PID_DATA1) != ep1_out_tog) begin
                                        tx_pid <= PID_ACK;
                                        state  <= S_TX_HS_CMD;
                                    end else if (!out_rx_accepted) begin
                                        tx_pid <= PID_NAK;
                                        state  <= S_TX_HS_CMD;
                                    end else begin
                                        ep1_out_tog <= ~ep1_out_tog;
                                        if (rx_cnt > 10'd2) begin
                                            if (out_wr_bank == 1'b0)
                                                out_bank_len0 <= rx_cnt - 10'd2;
                                            else
                                                out_bank_len1 <= rx_cnt - 10'd2;
                                            out_bank_full[out_wr_bank] <= 1'b1;
                                            out_wr_bank                <= ~out_wr_bank;
                                        end
                                        // In HS mode, reply NYET if the alternate bank is also occupied
                                        // so the host switches to PING instead of wasting 512B OUT wire time.
                                        tx_pid <= (usb_hs_mode && out_bank_full[~out_wr_bank] && (rx_cnt > 10'd2))
                                                  ? PID_NYET : PID_ACK;
                                        state  <= S_TX_HS_CMD;
                                    end
                                end
                            end else begin
                                tok_valid <= 1'b0;
                            end
                        end

                        default: ;
                    endcase
                end

                // -------------------------------------------------------------
                // Transmit Handshake (ACK / NAK / STALL / NYET)
                // -------------------------------------------------------------
                S_TX_HS_CMD: begin
                    if (!dir_in && !prev_dir) begin
                        ulpi_data_out <= {4'b0100, tx_pid};
                        if (nxt_in) begin
                            ulpi_data_out <= 8'h00;
                            ulpi_stp      <= 1'b1;
                            state         <= S_TX_HS_STP;
                        end
                    end
                end

                S_TX_HS_STP: begin
                    ulpi_data_out <= 8'h00;
                    state         <= S_IDLE;
                end

                // -------------------------------------------------------------
                // Transmit DATA0 / DATA1 Packet + CRC16
                // -------------------------------------------------------------
                S_TX_DATA_CMD: begin
                    if (!dir_in && !prev_dir) begin
                        ulpi_data_out <= {4'b0100, tx_pid};
                        if (nxt_in) begin
                            if (tx_len == 10'd0) begin
                                ulpi_data_out <= ~tx_crc[7:0];
                                state         <= S_TX_DATA_CRC0;
                            end else begin
                                // Fetch first byte
                                if (tx_is_ep1)
                                    tx_cur_byte = in_buf_rdata;
                                else if (ep0_tx_is_desc)
                                    tx_cur_byte = get_desc_byte(ep0_desc_sel, ep0_tx_idx, usb_hs_mode);
                                else
                                    tx_cur_byte = ep0_small_b0;
                                ulpi_data_out <= tx_cur_byte;
                                tx_crc        <= crc16_step(16'hffff, tx_cur_byte);
                                tx_idx        <= 10'd1;
                                state         <= S_TX_DATA_BODY;
                            end
                        end
                    end
                end

                S_TX_DATA_BODY: begin
                    if (dir_in) begin
                        ulpi_data_out <= 8'h00;
                        state         <= S_IDLE;
                    end else if (nxt_in) begin
                        if (tx_idx >= tx_len) begin
                            ulpi_data_out <= ~tx_crc[7:0];
                            state         <= S_TX_DATA_CRC0;
                        end else begin
                            if (tx_is_ep1)
                                tx_cur_byte = in_buf_rdata;
                            else if (ep0_tx_is_desc)
                                tx_cur_byte = get_desc_byte(ep0_desc_sel, ep0_tx_idx + tx_idx[5:0], usb_hs_mode);
                            else
                                tx_cur_byte = (tx_idx == 10'd1) ? ep0_small_b1 : 8'h00;
                            ulpi_data_out <= tx_cur_byte;
                            tx_crc        <= crc16_step(tx_crc, tx_cur_byte);
                            tx_idx        <= tx_idx + 10'd1;
                        end
                    end
                end

                S_TX_DATA_CRC0: begin
                    if (dir_in) begin
                        ulpi_data_out <= 8'h00;
                        state         <= S_IDLE;
                    end else if (nxt_in) begin
                        ulpi_data_out <= ~tx_crc[15:8];
                        state         <= S_TX_DATA_CRC1;
                    end
                end

                S_TX_DATA_CRC1: begin
                    if (dir_in) begin
                        ulpi_data_out <= 8'h00;
                        state         <= S_IDLE;
                    end else if (nxt_in) begin
                        ulpi_data_out <= 8'h00;
                        ulpi_stp      <= 1'b1;
                        ack_timer     <= 8'd0;
                        state         <= S_TX_DATA_STP;
                    end
                end

                S_TX_DATA_STP: begin
                    ulpi_data_out <= 8'h00;
                    state         <= S_WAIT_ACK;
                end

                // -------------------------------------------------------------
                // Wait for Host ACK after IN DATA packet
                // -------------------------------------------------------------
                S_WAIT_ACK: begin
                    if (ulpi_rx_data_valid) begin
                        if (ulpi_data_in[3:0] == PID_ACK && ulpi_data_in[7:4] == ~PID_ACK) begin
                            if (tx_is_ep1) begin
                                ep1_in_tog                <= ~ep1_in_tog;
                                in_bank_ready[in_rd_bank] <= 1'b0;
                                in_rd_bank                <= ~in_rd_bank;
                            end else begin
                                ep0_in_tog    <= ~ep0_in_tog;
                                ep0_tx_active <= 1'b0;
                                if (set_addr_armed) begin
                                    dev_addr       <= pending_addr;
                                    set_addr_armed <= 1'b0;
                                end
                            end
                        end
                        state <= S_IDLE;
                    end else if (ack_timer >= ACK_TIMEOUT[7:0]) begin
                        // Timeout: keep in_pkt_locked so next IN retransmits
                        state <= S_IDLE;
                    end else begin
                        ack_timer <= ack_timer + 8'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
