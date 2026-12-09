/*
 * SPI mode 0 master for the Dock's TF card slot.  The firmware runs the SD
 * protocol; this block only shifts bytes and words.
 *
 * MMIO Registers (0x2000_0400 .. 0x2000_040F):
 *   0x00 CTRL   : R/W [0]=cs_n (1=deasserted, 0=asserted), [15:8]=clk_div
 *                 R   [1]=busy, [2]=card_present (~tf_det_n)
 *                 f_sck = f_clk / (2 * (clk_div + 1))
 *   0x04 XFER8  : W starts 8-bit MSB-first SPI transfer (data in [7:0])
 *                 R [7:0]=last rx byte, [8]=busy
 *   0x08 XFER32 : W starts 32-bit MSB-first SPI transfer ([31:24] sent first)
 *                 R [31:0]=last 32-bit rx word ([31:24] received first)
 *   0x0C STAT   : R [0]=busy, [1]=card_present, [2]=cs_n
 */
`default_nettype none

module tf_spi #(
    parameter [7:0] INIT_CLK_DIV = 8'd124 // ~400 kHz @ 99.56 MHz
) (
    input  wire        clk,
    input  wire        reset,

    // CPU MMIO register interface
    input  wire        reg_valid,
    input  wire [3:0]  reg_wstrb,
    input  wire [3:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output reg  [31:0] reg_rdata,

    // TF card slot pins
    output reg         tf_clk,
    output reg         tf_mosi,
    input  wire        tf_miso,
    output reg         tf_cs_n,
    input  wire        tf_det_n
);
    // 2-FF synchronizer for card detect (active-low switch)
    reg [1:0] tf_det_sync;
    always @(posedge clk) begin
        if (reset)
            tf_det_sync <= 2'b11;
        else
            tf_det_sync <= {tf_det_sync[0], tf_det_n};
    end
    wire card_present = !tf_det_sync[1];

    // Configuration & shift engine state
    reg [7:0]  clk_div;
    reg [7:0]  div_cnt;
    reg        busy;
    reg        half_phase;  // 0 = low half (next edge rising), 1 = high half (next edge falling)
    reg [5:0]  bits_rem;
    reg [31:0] tx_shift;
    reg [31:0] rx_shift;
    reg [31:0] rx_data;

    wire reg_wr = reg_valid && (reg_wstrb != 4'b0000);

    always @(posedge clk) begin
        if (reset) begin
            tf_clk     <= 1'b0;
            tf_mosi    <= 1'b1;
            tf_cs_n    <= 1'b1;
            clk_div    <= INIT_CLK_DIV;
            div_cnt    <= 8'd0;
            busy       <= 1'b0;
            half_phase <= 1'b0;
            bits_rem   <= 6'd0;
            tx_shift   <= 32'hFFFF_FFFF;
            rx_shift   <= 32'hFFFF_FFFF;
            rx_data    <= 32'hFFFF_FFFF;
            reg_rdata  <= 32'd0;
        end else begin
            // -----------------------------------------------------------------
            // SPI Mode 0 Shift Engine
            // -----------------------------------------------------------------
            if (busy) begin
                if (div_cnt != 8'd0) begin
                    div_cnt <= div_cnt - 8'd1;
                end else begin
                    div_cnt <= clk_div;
                    if (!half_phase) begin
                        // Rising edge of SCK (card samples MOSI)
                        tf_clk     <= 1'b1;
                        half_phase <= 1'b1;
                    end else begin
                        // End of SCK high phase: sample MISO (full-period budget) and drive SCK low
                        tf_clk     <= 1'b0;
                        half_phase <= 1'b0;
                        rx_shift   <= {rx_shift[30:0], tf_miso};
                        if (bits_rem == 6'd1) begin
                            busy     <= 1'b0;
                            bits_rem <= 6'd0;
                            tf_mosi  <= 1'b1;
                            rx_data  <= {rx_shift[30:0], tf_miso};
                        end else begin
                            bits_rem <= bits_rem - 6'd1;
                            tx_shift <= {tx_shift[30:0], 1'b1};
                            tf_mosi  <= tx_shift[30];
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // MMIO Register Read / Write
            // -----------------------------------------------------------------
            if (reg_valid) begin
                if (reg_wr) begin
                    case (reg_addr[3:2])
                        2'd0: begin // CTRL (gated on !busy; clk_div >= 1 keeps SCK <= 25 MHz)
                            if (!busy) begin
                                if (reg_wstrb[0]) tf_cs_n <= reg_wdata[0];
                                if (reg_wstrb[1]) clk_div <= (reg_wdata[15:8] == 8'd0) ? 8'd1 : reg_wdata[15:8];
                            end
                        end
                        2'd1: begin // XFER8
                            if (!busy) begin
                                busy       <= 1'b1;
                                half_phase <= 1'b0;
                                div_cnt    <= clk_div;
                                bits_rem   <= 6'd8;
                                tx_shift   <= {reg_wdata[7:0], 24'hFF_FFFF};
                                tf_mosi    <= reg_wdata[7];
                                tf_clk     <= 1'b0;
                            end
                        end
                        2'd2: begin // XFER32
                            if (!busy) begin
                                busy       <= 1'b1;
                                half_phase <= 1'b0;
                                div_cnt    <= clk_div;
                                bits_rem   <= 6'd32;
                                tx_shift   <= reg_wdata;
                                tf_mosi    <= reg_wdata[31];
                                tf_clk     <= 1'b0;
                            end
                        end
                        default: ;
                    endcase
                    reg_rdata <= 32'd0;
                end else begin
                    case (reg_addr[3:2])
                        2'd0: reg_rdata <= {16'd0, clk_div, 5'd0, card_present, busy, tf_cs_n};
                        2'd1: reg_rdata <= {23'd0, busy, rx_data[7:0]};
                        2'd2: reg_rdata <= rx_data;
                        2'd3: reg_rdata <= {29'd0, tf_cs_n, card_present, busy};
                        default: reg_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule
