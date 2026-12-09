/*
 * Zero-Copy Ethernet <-> NORbert Protocol 9 Hardware Streamer
 *
 * Runs entirely in the system clock (clk) domain with zero extra BSRAMs:
 *   - RX path: reads Protocol 9 request bytes directly from rmii_nic's active
 *     RX BSRAM bank (starting at rx_offset for rx_len bytes) and pushes them
 *     into glue's Port 0 (rxd_strobe / rxd_data / rxd_ready).
 *   - TX path: captures glue's Port 0 reply bytes (txd_strobe / txd_data)
 *     directly into rmii_nic's TX BSRAM (starting at tx_offset) until either
 *     tx_expect bytes are captured or (when term_a0=1) an unescaped 0xA0
 *     LOGPOLL terminator is seen (handling 0xA5 escape prefixes).
 *   - Always holds p9_txd_ready=1 so Ethernet can never stall host_protocol
 *     or interfere with concurrent USB 2.0 HS traffic.
 *
 * MMIO Registers (0x2000_0300 .. 0x2000_0313):
 *   0x00 CTRL/STAT : W [0]=go, [1]=abort, [2]=term_a0
 *                    R [0]=busy, [1]=done, [2]=timed_out, [31:16]=tx_count
 *   0x04 RX_CFG    : R/W [10:0]=rx_offset, [26:16]=rx_len
 *   0x08 TX_CFG    : R/W [10:0]=tx_offset, [26:16]=tx_expect
 *   0x0C CPU_IO    : W (when !busy) [8]=1: flush reply FIFO ([9]=1: pulse abort, [10]=cpu_rx_enable)
 *                                   [8]=0: push [7:0] byte to glue Port 0
 *                    R [7:0]=reply byte (pops FIFO), [8]=reply_valid, [9]=rxd_ready
 *   0x10 CPU_STAT  : R (non-destructive) [0]=reply_valid, [1]=rxd_ready, [2]=reply_full,
 *                      [3]=cpu_rx_enable, [4]=port_idle (glue has no Port 0
 *                      command in flight), [13:8]=reply_count
 */
`default_nettype none

module eth_p9_bridge #(
    parameter integer TIMEOUT_CYCLES = 5_000_000 // ~50 ms @ 100 MHz (> host_protocol 42 ms payload timeout)
) (
    input  wire        clk,
    input  wire        reset,

    // CPU MMIO register interface
    input  wire        reg_valid,
    input  wire [3:0]  reg_wstrb,
    input  wire [4:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output reg  [31:0] reg_rdata,

    // Shared NIC RX BSRAM port (CPU-side muxed)
    output wire        rx_dma_active,
    output wire [8:0]  rx_dma_word_addr,
    input  wire [31:0] rx_dma_rdata,

    // Shared NIC TX BSRAM write port (CPU-side muxed)
    output reg         tx_dma_we,
    output reg  [3:0]  tx_dma_wstrb,
    output reg  [8:0]  tx_dma_word_addr,
    output reg  [31:0] tx_dma_wdata,

    // NORbert glue Port 0 (rxd / txd)
    output reg         p9_rxd_abort,
    output reg         p9_rxd_strobe,
    output reg  [7:0]  p9_rxd_data,
    input  wire        p9_rxd_ready,
    output wire        p9_txd_ready,
    input  wire        p9_txd_strobe,
    input  wire [7:0]  p9_txd_data,
    input  wire        p9_port_idle
);
    // Configuration registers
    reg [10:0] cfg_rx_offset;
    reg [10:0] cfg_rx_len;
    reg [10:0] cfg_tx_offset;
    reg [10:0] cfg_tx_expect;

    // Runtime state
    reg        busy;
    reg        done;
    reg        timed_out;
    reg        term_a0;

    // RX streamer sub-FSM: 0=idle/done, 1=bsram_wait, 2=push
    reg [1:0]  rx_state;
    reg [10:0] rx_pos;
    reg [10:0] rx_rem;

    // TX capture state
    reg        tx_done;
    reg [10:0] tx_pos;
    reg [10:0] tx_count;
    reg        tx_escape;

    // Progress timeout counter (23-bit: holds up to 8.38M cycles)
    reg [22:0] idle_cnt;

    // Small 64-byte reply ring FIFO for direct CPU Protocol 9 access (when !busy && cpu_rx_enable)
    reg [7:0] cpu_rx_fifo [0:63];
    reg [5:0] cpu_rx_wr;
    reg [5:0] cpu_rx_rd;
    reg       cpu_rx_enable;
    wire [5:0] cpu_rx_count = cpu_rx_wr - cpu_rx_rd;
    wire       cpu_rx_empty = (cpu_rx_wr == cpu_rx_rd);
    wire       cpu_rx_full  = ((cpu_rx_wr + 6'd1) == cpu_rx_rd);
    wire [7:0] cpu_rx_head  = cpu_rx_fifo[cpu_rx_rd];

    assign rx_dma_active    = busy && (rx_state != 2'd0);
    assign rx_dma_word_addr = rx_pos[10:2];
    // In DMA mode, stream straight into 2 KiB TX BRAM at 1 B/cycle (always ready).
    // In CPU WebSocket mode, apply backpressure with 8 bytes of pipeline margin so
    // bulk reads never overflow the 64-byte ring FIFO.
    assign p9_txd_ready     = busy ? 1'b1 : (!cpu_rx_enable || (cpu_rx_count < 6'd56));

    reg [7:0] rx_lane_byte;
    always @* begin
        case (rx_pos[1:0])
            2'd0: rx_lane_byte = rx_dma_rdata[7:0];
            2'd1: rx_lane_byte = rx_dma_rdata[15:8];
            2'd2: rx_lane_byte = rx_dma_rdata[23:16];
            2'd3: rx_lane_byte = rx_dma_rdata[31:24];
        endcase
    end

    wire reg_wr = reg_valid && (reg_wstrb != 4'b0000);
    wire go_pulse    = reg_wr && (reg_addr[4:2] == 3'd0) && reg_wdata[0];
    wire abort_pulse = reg_wr && (reg_addr[4:2] == 3'd0) && reg_wdata[1];

    always @(posedge clk) begin
        p9_rxd_abort  <= 1'b0;
        p9_rxd_strobe <= 1'b0;
        tx_dma_we     <= 1'b0;

        if (reset) begin
            cfg_rx_offset    <= 11'd50;
            cfg_rx_len       <= 11'd0;
            cfg_tx_offset    <= 11'd50;
            cfg_tx_expect    <= 11'd0;
            busy             <= 1'b0;
            done             <= 1'b0;
            timed_out        <= 1'b0;
            term_a0          <= 1'b0;
            rx_state         <= 2'd0;
            rx_pos           <= 11'd0;
            rx_rem           <= 11'd0;
            tx_done          <= 1'b1;
            tx_pos           <= 11'd0;
            tx_count         <= 11'd0;
            tx_escape        <= 1'b0;
            idle_cnt         <= 23'd0;
            p9_rxd_data      <= 8'd0;
            tx_dma_wstrb     <= 4'd0;
            tx_dma_word_addr <= 9'd0;
            tx_dma_wdata     <= 32'd0;
            reg_rdata        <= 32'd0;
            cpu_rx_wr        <= 6'd0;
            cpu_rx_rd        <= 6'd0;
            cpu_rx_enable    <= 1'b0;
        end else begin
            // Config register writes
            if (reg_wr) begin
                case (reg_addr[4:2])
                    3'd1: begin
                        cfg_rx_offset <= reg_wdata[10:0];
                        cfg_rx_len    <= reg_wdata[26:16];
                    end
                    3'd2: begin
                        cfg_tx_offset <= reg_wdata[10:0];
                        cfg_tx_expect <= reg_wdata[26:16];
                    end
                    3'd3: begin
                        if (!busy) begin
                            if (reg_wdata[8]) begin
                                cpu_rx_wr     <= 6'd0;
                                cpu_rx_rd     <= 6'd0;
                                cpu_rx_enable <= reg_wdata[10];
                                if (reg_wdata[9])
                                    p9_rxd_abort <= 1'b1;
                            end else if (p9_rxd_ready) begin
                                p9_rxd_strobe <= 1'b1;
                                p9_rxd_data   <= reg_wdata[7:0];
                            end
                        end
                    end
                    default: ;
                endcase
            end

            // Register reads
            case (reg_addr[4:2])
                3'd0: reg_rdata <= {5'd0, tx_count, 13'd0, timed_out, done, busy};
                3'd1: reg_rdata <= {5'd0, cfg_rx_len, 5'd0, cfg_rx_offset};
                3'd2: reg_rdata <= {5'd0, cfg_tx_expect, 5'd0, cfg_tx_offset};
                3'd3: reg_rdata <= {22'd0, p9_rxd_ready, !cpu_rx_empty, cpu_rx_head};
                3'd4: reg_rdata <= {18'd0, cpu_rx_count, 3'd0, p9_port_idle, cpu_rx_enable, cpu_rx_full, p9_rxd_ready, !cpu_rx_empty};
                default: reg_rdata <= 32'd0;
            endcase

            // Pop CPU reply FIFO on MMIO read of 0x0C (0x10 CPU_STAT is non-destructive)
            if (reg_valid && !reg_wr && (reg_addr[4:2] == 3'd3) && !cpu_rx_empty) begin
                cpu_rx_rd <= cpu_rx_rd + 6'd1;
            end

            // Capture glue Port 0 replies into CPU FIFO only when WebSocket CPU mode is enabled
            // and no CPU FIFO flush is occurring in the same cycle.
            if (!busy && cpu_rx_enable && p9_txd_strobe && !cpu_rx_full &&
                !(reg_valid && reg_wr && (reg_addr[4:2] == 3'd3) && reg_wdata[8])) begin
                cpu_rx_fifo[cpu_rx_wr] <= p9_txd_data;
                cpu_rx_wr              <= cpu_rx_wr + 6'd1;
            end

            if (abort_pulse) begin
                p9_rxd_abort  <= 1'b1;
                busy          <= 1'b0;
                done          <= 1'b1;
                timed_out     <= 1'b0;
                rx_state      <= 2'd0;
                rx_rem        <= 11'd0;
                tx_done       <= 1'b1;
            end else if (go_pulse && !busy) begin
                busy          <= 1'b1;
                done          <= 1'b0;
                timed_out     <= 1'b0;
                cpu_rx_enable <= 1'b0;
                term_a0   <= reg_wdata[2];
                rx_pos    <= cfg_rx_offset;
                rx_rem    <= cfg_rx_len;
                rx_state  <= (cfg_rx_len != 11'd0) ? 2'd1 : 2'd0;
                tx_pos    <= cfg_tx_offset;
                tx_count  <= 11'd0;
                tx_escape <= 1'b0;
                tx_done   <= (!reg_wdata[2] && (cfg_tx_expect == 11'd0));
                idle_cnt  <= 23'd0;
            end else if (busy) begin
                // -------------------------------------------------------------
                // RX streamer: NIC RX BSRAM -> glue Port 0 rxd
                // -------------------------------------------------------------
                case (rx_state)
                    2'd1: begin
                        // 1-cycle wait for synchronous BSRAM read at rx_pos[10:2]
                        rx_state <= 2'd2;
                    end
                    2'd2: begin
                        if (p9_rxd_ready && !p9_rxd_strobe) begin
                            p9_rxd_strobe <= 1'b1;
                            p9_rxd_data   <= rx_lane_byte;
                            if (rx_rem == 11'd1) begin
                                rx_rem   <= 11'd0;
                                rx_state <= 2'd0;
                            end else begin
                                rx_rem <= rx_rem - 11'd1;
                                rx_pos <= rx_pos + 11'd1;
                                // If staying in the same 32-bit word, BSRAM data is already valid!
                                rx_state <= (rx_pos[1:0] == 2'd3) ? 2'd1 : 2'd2;
                            end
                        end
                    end
                    default: ;
                endcase

                // -------------------------------------------------------------
                // TX capture: glue Port 0 txd -> NIC TX BSRAM
                // -------------------------------------------------------------
                if (p9_txd_strobe && !tx_done) begin
                    tx_dma_we        <= 1'b1;
                    tx_dma_word_addr <= tx_pos[10:2];
                    tx_dma_wstrb     <= 4'b0001 << tx_pos[1:0];
                    tx_dma_wdata     <= {4{p9_txd_data}};
                    tx_pos           <= tx_pos + 11'd1;
                    tx_count         <= tx_count + 11'd1;

                    if (term_a0) begin
                        if (tx_escape) begin
                            tx_escape <= 1'b0;
                            if (tx_count + 11'd1 >= cfg_tx_expect)
                                tx_done <= 1'b1;
                        end else if (p9_txd_data == 8'hA5) begin
                            tx_escape <= 1'b1;
                            if (tx_count + 11'd1 >= cfg_tx_expect)
                                tx_done <= 1'b1;
                        end else if (p9_txd_data == 8'hA0 || (tx_count + 11'd1 >= cfg_tx_expect)) begin
                            tx_done <= 1'b1;
                        end
                    end else begin
                        if (tx_count + 11'd1 >= cfg_tx_expect)
                            tx_done <= 1'b1;
                    end
                end

                // -------------------------------------------------------------
                // Completion & Timeout
                // -------------------------------------------------------------
                if ((rx_state == 2'd0) && tx_done) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end else if (p9_txd_strobe || (rx_state == 2'd2 && p9_rxd_ready && !p9_rxd_strobe)) begin
                    idle_cnt <= 23'd0;
                end else if (idle_cnt >= TIMEOUT_CYCLES[22:0]) begin
                    p9_rxd_abort <= 1'b1;
                    busy         <= 1'b0;
                    done         <= 1'b1;
                    timed_out    <= 1'b1;
                    rx_state     <= 2'd0;
                end else begin
                    idle_cnt <= idle_cnt + 23'd1;
                end
            end
        end
    end
endmodule
