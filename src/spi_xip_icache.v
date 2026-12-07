/*
 * SPI NOR Flash XIP Controller with Direct-Mapped I-Cache
 *
 * Maps an 8 MiB XIP window (CPU addresses 0x0000_0000 .. 0x007F_FFFF) to
 * physical SPI flash addresses FLASH_BASE .. FLASH_BASE + 0x7F_FFFF
 * (default FLASH_BASE = 0x200000, safely above the GW2A-18C bitstream).
 *
 * Cache geometry:
 *   - 4 KiB direct-mapped, 256 lines x 16 bytes (4 x 32-bit words/line)
 *   - Data RAM: 1024 x 32-bit (2 BSRAMs)
 *   - Tag RAM:  256 x 12-bit (1 BSRAM: [11]=valid, [10:0]=tag; 256-cycle reset/flush)
 *   - Serves both instruction fetches (ibus) and read-only data loads (dbus)
 *   - SPI Mode 0, SCK = clk / 4 (~24.9 MHz @ 99.56 MHz), opcode 0x03 (Read Data)
 */
`default_nettype none

module spi_xip_icache #(
    parameter [23:0] FLASH_BASE = 24'h20_0000
) (
    input  wire        clk,
    input  wire        reset,
    input  wire        flush,

    // Instruction fetch port (higher priority)
    input  wire        ibus_valid,
    output reg         ibus_ready,
    input  wire [22:0] ibus_addr,   // 8 MiB byte address window
    output reg  [31:0] ibus_rdata,

    // Read-only data port (from CPU dbus when targeting XIP region)
    input  wire        dbus_valid,
    output reg         dbus_ready,
    input  wire [22:0] dbus_addr,
    output reg  [31:0] dbus_rdata,

    // Performance counters
    output reg  [31:0] stat_hits,
    output reg  [31:0] stat_misses,

    // Onboard SPI NOR Flash pins
    output reg         flash_cs_n,
    output reg         flash_clk,
    output reg         flash_mosi,
    input  wire        flash_miso
);
    // Address breakdown (23-bit byte address -> 8 MiB window):
    //   [22:12] = 11-bit tag
    //   [11:4]  = 8-bit cache line index (256 lines)
    //   [3:2]   = 2-bit word offset within 16-byte line
    //   [1:0]   = byte offset (ignored; always return full 32-bit word)

    // -------------------------------------------------------------------------
    // Cache memories (inferred as BSRAMs)
    //   tag_ram[11]   = valid bit
    //   tag_ram[10:0] = 11-bit tag
    // -------------------------------------------------------------------------
    reg [31:0] data_ram [0:1023];
    reg [11:0] tag_ram  [0:255];

    // -------------------------------------------------------------------------
    // FSM states
    // -------------------------------------------------------------------------
    localparam [2:0] S_FLUSH     = 3'd0;
    localparam [2:0] S_IDLE      = 3'd1;
    localparam [2:0] S_TAG_CHECK = 3'd2;
    localparam [2:0] S_SPI_CMD   = 3'd3;
    localparam [2:0] S_SPI_DATA  = 3'd4;
    localparam [2:0] S_SPI_DONE  = 3'd5;

    reg [2:0]  state;
    reg [7:0]  flush_idx;
    reg        req_is_dbus;
    reg [22:0] req_addr;

    wire [10:0] req_tag = req_addr[22:12];
    wire [7:0]  req_idx = req_addr[11:4];
    wire [1:0]  req_word = req_addr[3:2];

    // Synchronous read registers for BSRAM inference
    reg [31:0] data_ram_q;
    reg [11:0] tag_ram_q;

    // Next-cycle lookup address (ignore handshake completion cycle when *_ready is high)
    wire        ibus_req   = ibus_valid && !ibus_ready;
    wire        dbus_req   = dbus_valid && !dbus_ready;
    wire        start_req  = (state == S_IDLE) && (ibus_req || dbus_req) && !flush;
    wire [22:0] start_addr = ibus_req ? ibus_addr : dbus_addr;
    wire [9:0]  rd_data_addr = start_req ? start_addr[11:2] : {req_idx, req_word};
    wire [7:0]  rd_tag_addr  = start_req ? start_addr[11:4] : req_idx;

    // Refill / flush write ports
    reg        refill_we;
    reg [9:0]  refill_waddr;
    reg [31:0] refill_wdata;
    reg        tag_we;
    wire        tag_ram_we    = (state == S_FLUSH) || tag_we;
    wire [7:0]  tag_ram_waddr = (state == S_FLUSH) ? flush_idx : req_idx;
    wire [11:0] tag_ram_wdata = (state == S_FLUSH) ? 12'd0 : {1'b1, req_tag};

    always @(posedge clk) begin
        if (refill_we)
            data_ram[refill_waddr] <= refill_wdata;
        data_ram_q <= data_ram[rd_data_addr];

        if (tag_ram_we)
            tag_ram[tag_ram_waddr] <= tag_ram_wdata;
        tag_ram_q <= tag_ram[rd_tag_addr];
    end

    // SPI shift engine (Mode 0, SCK = clk / 4)
    reg [1:0]  spi_div;
    reg [31:0] spi_tx_shift; // {8'h03, flash_addr[23:0]}
    reg [5:0]  spi_bit_cnt;  // 32 command+addr bits, or 32 data bits per word
    reg [1:0]  spi_word_cnt; // 0..3 words per 16-byte cache line
    reg [7:0]  spi_rx_byte;
    reg [1:0]  spi_byte_idx; // 0..3 bytes per little-endian 32-bit word
    reg [31:0] spi_rx_word;

    wire [23:0] phys_line_addr = FLASH_BASE + {1'b0, req_addr[22:4], 4'b0000};

    always @(posedge clk) begin
        ibus_ready <= 1'b0;
        dbus_ready <= 1'b0;
        refill_we  <= 1'b0;
        tag_we     <= 1'b0;

        if (reset) begin
            state        <= S_FLUSH;
            flush_idx    <= 8'd0;
            flash_cs_n   <= 1'b1;
            flash_clk    <= 1'b0;
            flash_mosi   <= 1'b0;
            stat_hits    <= 32'd0;
            stat_misses  <= 32'd0;
            req_is_dbus  <= 1'b0;
            req_addr     <= 23'd0;
            spi_div      <= 2'd0;
            spi_bit_cnt  <= 6'd0;
            spi_word_cnt <= 2'd0;
            spi_byte_idx <= 2'd0;
            spi_rx_byte  <= 8'd0;
            spi_rx_word  <= 32'd0;
            spi_tx_shift <= 32'd0;
        end else if (flush && (state == S_IDLE)) begin
            flush_idx <= 8'd0;
            state     <= S_FLUSH;
        end else begin
            case (state)
                // -------------------------------------------------------------
                S_FLUSH: begin
                    flash_cs_n <= 1'b1;
                    flash_clk  <= 1'b0;
                    if (flush_idx == 8'd255)
                        state <= S_IDLE;
                    else
                        flush_idx <= flush_idx + 8'd1;
                end

                // -------------------------------------------------------------
                S_IDLE: begin
                    flash_cs_n <= 1'b1;
                    flash_clk  <= 1'b0;
                    if (ibus_req) begin
                        req_is_dbus <= 1'b0;
                        req_addr    <= ibus_addr;
                        state       <= S_TAG_CHECK;
                    end else if (dbus_req) begin
                        req_is_dbus <= 1'b1;
                        req_addr    <= dbus_addr;
                        state       <= S_TAG_CHECK;
                    end
                end

                // -------------------------------------------------------------
                S_TAG_CHECK: begin
                    if (tag_ram_q[11] && (tag_ram_q[10:0] == req_tag)) begin
                        // Cache HIT!
                        stat_hits <= stat_hits + 32'd1;
                        if (req_is_dbus) begin
                            dbus_rdata <= data_ram_q;
                            dbus_ready <= 1'b1;
                        end else begin
                            ibus_rdata <= data_ram_q;
                            ibus_ready <= 1'b1;
                        end
                        state <= S_IDLE;
                    end else begin
                        // Cache MISS -> start SPI 0x03 burst read of 16-byte line
                        stat_misses  <= stat_misses + 32'd1;
                        flash_cs_n   <= 1'b0;
                        flash_clk    <= 1'b0;
                        flash_mosi   <= 1'b0; // MSB of 0x03 is 0
                        spi_tx_shift <= {8'h03, phys_line_addr};
                        spi_bit_cnt  <= 6'd32;
                        spi_div      <= 2'd0;
                        state        <= S_SPI_CMD;
                    end
                end

                // -------------------------------------------------------------
                S_SPI_CMD: begin
                    spi_div <= spi_div + 2'd1;
                    case (spi_div)
                        2'd0: begin
                            flash_clk  <= 1'b0;
                            flash_mosi <= spi_tx_shift[31];
                        end
                        2'd1: begin
                            // Setup time before rising edge
                        end
                        2'd2: begin
                            flash_clk <= 1'b1;
                        end
                        2'd3: begin
                            flash_clk    <= 1'b0;
                            spi_tx_shift <= {spi_tx_shift[30:0], 1'b0};
                            if (spi_bit_cnt == 6'd1) begin
                                spi_bit_cnt  <= 6'd8;
                                spi_byte_idx <= 2'd0;
                                spi_word_cnt <= 2'd0;
                                spi_rx_byte  <= 8'd0;
                                spi_rx_word  <= 32'd0;
                                state        <= S_SPI_DATA;
                            end else begin
                                spi_bit_cnt <= spi_bit_cnt - 6'd1;
                            end
                        end
                    endcase
                end

                // -------------------------------------------------------------
                S_SPI_DATA: begin
                    spi_div <= spi_div + 2'd1;
                    case (spi_div)
                        2'd0: begin
                            flash_clk  <= 1'b0;
                            flash_mosi <= 1'b0;
                        end
                        2'd2: begin
                            // Sample MISO on rising edge of SCK (SPI Mode 0)
                            flash_clk   <= 1'b1;
                            spi_rx_byte <= {spi_rx_byte[6:0], flash_miso};
                        end
                        2'd3: begin
                            flash_clk <= 1'b0;
                            if (spi_bit_cnt == 6'd1) begin
                                spi_bit_cnt <= 6'd8;
                                // Assemble little-endian 32-bit word from 4 SPI bytes
                                case (spi_byte_idx)
                                    2'd0: spi_rx_word[7:0]   <= spi_rx_byte;
                                    2'd1: spi_rx_word[15:8]  <= spi_rx_byte;
                                    2'd2: spi_rx_word[23:16] <= spi_rx_byte;
                                    2'd3: begin
                                        // Full 32-bit word received -> write to cache line
                                        refill_we    <= 1'b1;
                                        refill_waddr <= {req_idx, spi_word_cnt};
                                        refill_wdata <= {spi_rx_byte, spi_rx_word[23:0]};
                                        if (spi_word_cnt == req_word) begin
                                            if (req_is_dbus)
                                                dbus_rdata <= {spi_rx_byte, spi_rx_word[23:0]};
                                            else
                                                ibus_rdata <= {spi_rx_byte, spi_rx_word[23:0]};
                                        end
                                        if (spi_word_cnt == 2'd3) begin
                                            tag_we <= 1'b1;
                                            state  <= S_SPI_DONE;
                                        end else begin
                                            spi_word_cnt <= spi_word_cnt + 2'd1;
                                        end
                                    end
                                endcase
                                spi_byte_idx <= spi_byte_idx + 2'd1;
                            end else begin
                                spi_bit_cnt <= spi_bit_cnt - 6'd1;
                            end
                        end
                        default: ;
                    endcase
                end

                // -------------------------------------------------------------
                S_SPI_DONE: begin
                    flash_cs_n <= 1'b1;
                    flash_clk  <= 1'b0;
                    if (req_is_dbus)
                        dbus_ready <= 1'b1;
                    else
                        ibus_ready <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
