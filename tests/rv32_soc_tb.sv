`timescale 1ns/1ps
`default_nettype none

module rv32_soc_tb;
    // 100 MHz system clock, 50 MHz RMII reference clock
    reg clk = 1'b0;
    reg eth_ref_clk = 1'b0;
    always #5.0  clk         = ~clk;
    always #10.0 eth_ref_clk = ~eth_ref_clk;

    reg reset = 1'b1;

    // SPI Flash signals
    wire flash_cs_n, flash_clk, flash_mosi;
    reg  flash_miso = 1'b1;

    // UART signals (fast divisor = 16 for simulation)
    localparam integer SIM_UART_DIV = 16;
    reg  uart_rx = 1'b1;
    wire uart_tx;

    // RMII signals
    reg        eth_crs_dv = 1'b0;
    reg  [1:0] eth_rxd    = 2'b00;
    reg        eth_rx_er  = 1'b0;
    wire       eth_tx_en;
    wire [1:0] eth_txd;
    wire       eth_mdc;
    wire       eth_mdio;
    wire [3:0] soc_led;

    // Behavioral Protocol 9 Port 0 responder (supports VERSION, START, STOP, STATUS,
    // CHIPCONFIG, CHIPPROFILE, RAMWRITE, RAMREAD, HOLDCTL, LOGCTL)
    wire       p9_rxd_strobe, p9_txd_ready, p9_rxd_abort;
    wire [7:0] p9_rxd_data;
    reg        p9_txd_strobe = 1'b0;
    reg  [7:0] p9_txd_data   = 8'd0;
    integer    p9_exec_count = 0;

    // SD/TF Card SPI signals
    wire       sd_clk, sd_mosi, sd_cs_n;
    reg        sd_miso  = 1'b1;
    reg        sd_det_n = 1'b0; // Card inserted (active-low)

    reg [7:0]  sim_ddr [0:4095];
    reg [23:0] sim_jedec       = 24'd0;
    reg        sim_profile_ok  = 1'b0;
    reg        sim_spi_running = 1'b0;
    integer    sim_p9_state    = 0;
    integer    sim_p9_rem      = 0;
    integer    sim_p9_idx      = 0;
    reg [7:0]  sim_p9_hdr [0:7];
    reg [23:0] sim_p9_addr     = 24'd0;
    integer    sim_p9_rd_rem   = 0;
    integer    sim_p9_rd_addr  = 0;

    integer di;
    initial begin
        for (di = 0; di < 4096; di = di + 1)
            sim_ddr[di] = 8'h00;
    end

    always @(posedge clk) begin
        p9_txd_strobe <= 1'b0;
        if (reset || p9_rxd_abort) begin
            sim_p9_state  <= 0;
            sim_p9_rem    <= 0;
            sim_p9_idx    <= 0;
            sim_p9_rd_rem <= 0;
        end else if (sim_p9_rd_rem > 0) begin
            p9_txd_strobe  <= 1'b1;
            p9_txd_data    <= sim_ddr[sim_p9_rd_addr[11:0]];
            sim_p9_rd_addr <= sim_p9_rd_addr + 1;
            sim_p9_rd_rem  <= sim_p9_rd_rem - 1;
        end else if (p9_rxd_strobe) begin
            case (sim_p9_state)
                0: begin // Opcode
                    case (p9_rxd_data)
                        8'h30: begin // CMD_VERSION
                            p9_txd_strobe <= 1'b1;
                            p9_txd_data   <= 8'h09;
                            p9_exec_count <= p9_exec_count + 1;
                        end
                        8'h34: begin // CMD_START
                            sim_spi_running <= 1'b1;
                            p9_txd_strobe   <= 1'b1;
                            p9_txd_data     <= 8'h01;
                        end
                        8'h35: begin // CMD_STOP
                            sim_spi_running <= 1'b0;
                            p9_txd_strobe   <= 1'b1;
                            p9_txd_data     <= 8'h01;
                        end
                        8'h36: begin // CMD_STATUS
                            p9_txd_strobe <= 1'b1;
                            p9_txd_data   <= sim_spi_running ? 8'h01 : 8'h02;
                        end
                        8'h37, 8'h38: begin // CMD_HOLDCTL, CMD_LOGCTL (1B arg)
                            sim_p9_state <= 10;
                        end
                        8'h33: begin // CMD_CHIPCONFIG (8B header + sfdp)
                            sim_p9_state <= 1;
                            sim_p9_idx   <= 0;
                        end
                        8'h3C: begin // CMD_CHIPPROFILE (128B)
                            sim_p9_state <= 3;
                            sim_p9_rem   <= 128;
                        end
                        8'h32: begin // CMD_RAMWRITE (5B header + payload)
                            sim_p9_state <= 4;
                            sim_p9_idx   <= 0;
                        end
                        8'h31: begin // CMD_RAMREAD (5B header)
                            sim_p9_state <= 6;
                            sim_p9_idx   <= 0;
                        end
                        default: ;
                    endcase
                end
                1: begin // CHIPCONFIG header (8 bytes)
                    sim_p9_hdr[sim_p9_idx] <= p9_rxd_data;
                    if (sim_p9_idx == 7) begin
                        sim_jedec <= {sim_p9_hdr[0], sim_p9_hdr[1], sim_p9_hdr[2]};
                        if (p9_rxd_data == 8'd0) begin
                            p9_txd_strobe <= 1'b1;
                            p9_txd_data   <= 8'h01;
                            sim_p9_state  <= 0;
                        end else begin
                            sim_p9_rem   <= {24'd0, p9_rxd_data};
                            sim_p9_state <= 2;
                        end
                    end else begin
                        sim_p9_idx <= sim_p9_idx + 1;
                    end
                end
                2: begin // CHIPCONFIG SFDP payload
                    if (sim_p9_rem == 1) begin
                        p9_txd_strobe <= 1'b1;
                        p9_txd_data   <= 8'h01;
                        sim_p9_state  <= 0;
                    end else begin
                        sim_p9_rem <= sim_p9_rem - 1;
                    end
                end
                3: begin // CHIPPROFILE 128B payload
                    if (sim_p9_rem == 1) begin
                        sim_profile_ok <= 1'b1;
                        p9_txd_strobe  <= 1'b1;
                        p9_txd_data    <= 8'h01;
                        sim_p9_state   <= 0;
                    end else begin
                        sim_p9_rem <= sim_p9_rem - 1;
                    end
                end
                4: begin // RAMWRITE 5B header
                    sim_p9_hdr[sim_p9_idx] <= p9_rxd_data;
                    if (sim_p9_idx == 4) begin
                        sim_p9_addr  <= ({sim_p9_hdr[0], sim_p9_hdr[1], sim_p9_hdr[2]} << 3);
                        sim_p9_rem   <= ({16'd0, sim_p9_hdr[3], p9_rxd_data} << 3);
                        sim_p9_state <= 5;
                    end else begin
                        sim_p9_idx <= sim_p9_idx + 1;
                    end
                end
                5: begin // RAMWRITE payload bytes
                    sim_ddr[sim_p9_addr[11:0]] <= p9_rxd_data;
                    sim_p9_addr <= sim_p9_addr + 24'd1;
                    if (sim_p9_rem == 1) begin
                        p9_txd_strobe <= 1'b1;
                        p9_txd_data   <= 8'h01;
                        sim_p9_state  <= 0;
                    end else begin
                        sim_p9_rem <= sim_p9_rem - 1;
                    end
                end
                6: begin // RAMREAD 5B header
                    sim_p9_hdr[sim_p9_idx] <= p9_rxd_data;
                    if (sim_p9_idx == 4) begin
                        sim_p9_rd_addr <= ({8'd0, sim_p9_hdr[0], sim_p9_hdr[1], sim_p9_hdr[2]} << 3);
                        sim_p9_rd_rem  <= ({16'd0, sim_p9_hdr[3], p9_rxd_data} << 3);
                        sim_p9_state   <= 0;
                    end else begin
                        sim_p9_idx <= sim_p9_idx + 1;
                    end
                end
                10: begin // 1B control arg
                    p9_txd_strobe <= 1'b1;
                    p9_txd_data   <= 8'h01;
                    sim_p9_state  <= 0;
                end
                default: sim_p9_state <= 0;
            endcase
        end
    end

    soc_top #(
        .FLASH_BASE(24'h20_0000),
        .CLK_HZ(100_000),        // Fast simulated 1s tick (1 ms in sim)
        .UART_DIVISOR(SIM_UART_DIV)
    ) dut (
        .clk(clk),
        .reset(reset),
        .flash_cs_n(flash_cs_n),
        .flash_clk(flash_clk),
        .flash_mosi(flash_mosi),
        .flash_miso(flash_miso),
        .uart_rx(uart_rx),
        .uart_tx(uart_tx),
        .eth_ref_clk(eth_ref_clk),
        .eth_crs_dv(eth_crs_dv),
        .eth_rxd(eth_rxd),
        .eth_rx_er(eth_rx_er),
        .eth_tx_en(eth_tx_en),
        .eth_txd(eth_txd),
        .eth_mdc(eth_mdc),
        .eth_mdio(eth_mdio),
        .p9_rxd_strobe(p9_rxd_strobe),
        .p9_rxd_data(p9_rxd_data),
        .p9_rxd_ready(1'b1),
        .p9_rxd_abort(p9_rxd_abort),
        .p9_txd_ready(p9_txd_ready),
        .p9_txd_strobe(p9_txd_strobe),
        .p9_txd_data(p9_txd_data),
        .ddr_status(3'b111),
        .sd_clk(sd_clk),
        .sd_mosi(sd_mosi),
        .sd_miso(sd_miso),
        .sd_cs_n(sd_cs_n),
        .sd_det_n(sd_det_n),
        .soc_led(soc_led)
    );

    // -------------------------------------------------------------------------
    // Behavioral SPI SDHC Card Model (32 KiB backing store for FAT16 test image)
    // -------------------------------------------------------------------------
    reg [7:0] sd_mem [0:32767];
    integer si;
    initial begin
        for (si = 0; si < 32768; si = si + 1)
            sd_mem[si] = 8'h00;
        $readmemh("fw/target/sd_test.hex", sd_mem);
    end

    reg [7:0]  sd_resp_buf [0:520];
    integer    sd_resp_len = 0;
    integer    sd_resp_pos = 0;
    reg [7:0]  sd_cmd_buf [0:5];
    integer    sd_cmd_idx  = 0;
    reg        sd_in_cmd   = 1'b0;
    reg        sd_app_next = 1'b0;
    reg        sd_wr_wait  = 1'b0;
    reg        sd_wr_data  = 1'b0;
    integer    sd_wr_cnt   = 0;
    reg [31:0] sd_wr_lba   = 32'd0;

    reg [2:0]  sd_bit_cnt  = 3'd0;
    reg [7:0]  sd_rx_sh    = 8'hFF;
    reg [7:0]  sd_tx_byte  = 8'hFF;
    reg [7:0]  sd_next_tx  = 8'hFF;

    task sd_handle_byte(input [7:0] rx_b);
        reg [5:0] cmd;
        reg [31:0] arg;
        integer k;
        begin
            if (sd_wr_data) begin
                if (sd_wr_cnt < 512) begin
                    if (sd_wr_lba < 32'd64)
                        sd_mem[{sd_wr_lba[5:0], sd_wr_cnt[8:0]}] = rx_b;
                end
                sd_wr_cnt = sd_wr_cnt + 1;
                if (sd_wr_cnt == 514) begin // 512 data + 2 CRC
                    sd_wr_data     = 1'b0;
                    sd_resp_buf[0] = 8'h05; // Data Accepted
                    sd_resp_buf[1] = 8'hFF; // Ready
                    sd_resp_len    = 2;
                    sd_resp_pos    = 0;
                end
            end else if (sd_wr_wait) begin
                if (rx_b == 8'hFE) begin
                    sd_wr_wait = 1'b0;
                    sd_wr_data = 1'b1;
                    sd_wr_cnt  = 0;
                end
            end else if (!sd_in_cmd) begin
                if (rx_b[7:6] == 2'b01) begin
                    sd_in_cmd     = 1'b1;
                    sd_cmd_buf[0] = rx_b;
                    sd_cmd_idx    = 1;
                end
            end else begin
                sd_cmd_buf[sd_cmd_idx] = rx_b;
                sd_cmd_idx = sd_cmd_idx + 1;
                if (sd_cmd_idx == 6) begin
                    sd_in_cmd  = 1'b0;
                    sd_cmd_idx = 0;
                    cmd = sd_cmd_buf[0][5:0];
                    arg = {sd_cmd_buf[1], sd_cmd_buf[2], sd_cmd_buf[3], sd_cmd_buf[4]};
                    sd_resp_pos = 0;
                    sd_resp_len = 0;
                    if (sd_app_next && cmd == 6'd41) begin
                        sd_app_next    = 1'b0;
                        sd_resp_buf[0] = 8'h00; // Ready
                        sd_resp_len    = 1;
                    end else begin
                        sd_app_next = 1'b0;
                        case (cmd)
                            6'd0: begin // CMD0
                                sd_resp_buf[0] = 8'h01;
                                sd_resp_len    = 1;
                            end
                            6'd8: begin // CMD8
                                sd_resp_buf[0] = 8'h01;
                                sd_resp_buf[1] = 8'h00;
                                sd_resp_buf[2] = 8'h00;
                                sd_resp_buf[3] = 8'h01;
                                sd_resp_buf[4] = 8'hAA;
                                sd_resp_len    = 5;
                            end
                            6'd55: begin // CMD55
                                sd_app_next    = 1'b1;
                                sd_resp_buf[0] = 8'h01;
                                sd_resp_len    = 1;
                            end
                            6'd58: begin // CMD58 (OCR: SDHC CCS=1)
                                sd_resp_buf[0] = 8'h00;
                                sd_resp_buf[1] = 8'hC0;
                                sd_resp_buf[2] = 8'hFF;
                                sd_resp_buf[3] = 8'h80;
                                sd_resp_buf[4] = 8'h00;
                                sd_resp_len    = 5;
                            end
                            6'd9: begin // CMD9 (CSD v2: c_size=7 -> 8192 blocks = 4 MiB)
                                sd_resp_buf[0] = 8'h00;
                                sd_resp_buf[1] = 8'hFE;
                                for (k = 0; k < 16; k = k + 1)
                                    sd_resp_buf[2 + k] = 8'h00;
                                sd_resp_buf[2]  = 8'h40; // CSD v2.0
                                sd_resp_buf[11] = 8'h07; // c_size = 7 -> 8192 blocks
                                sd_resp_buf[18] = 8'hFF;
                                sd_resp_buf[19] = 8'hFF;
                                sd_resp_len     = 20;
                            end
                            6'd17: begin // CMD17 (READ_SINGLE_BLOCK)
                                sd_resp_buf[0] = 8'h00;
                                sd_resp_buf[1] = 8'hFE;
                                for (k = 0; k < 512; k = k + 1)
                                    sd_resp_buf[2 + k] = (arg < 32'd64) ? sd_mem[{arg[5:0], k[8:0]}] : 8'h00;
                                sd_resp_buf[514] = 8'hFF;
                                sd_resp_buf[515] = 8'hFF;
                                sd_resp_len      = 516;
                            end
                            6'd24: begin // CMD24 (WRITE_SINGLE_BLOCK)
                                sd_resp_buf[0] = 8'h00;
                                sd_resp_len    = 1;
                                sd_wr_wait     = 1'b1;
                                sd_wr_lba      = arg;
                            end
                            default: begin
                                sd_resp_buf[0] = 8'h00;
                                sd_resp_len    = 1;
                            end
                        endcase
                    end
                end
            end
        end
    endtask

    always @(posedge sd_clk or posedge sd_cs_n) begin
        if (sd_cs_n) begin
            sd_bit_cnt  <= 3'd0;
            sd_rx_sh    <= 8'hFF;
            sd_in_cmd   <= 1'b0;
            sd_cmd_idx  <= 0;
            sd_wr_wait  <= 1'b0;
            sd_wr_data  <= 1'b0;
            sd_resp_len <= 0;
            sd_resp_pos <= 0;
        end else begin
            sd_rx_sh <= {sd_rx_sh[6:0], sd_mosi};
            if (sd_bit_cnt == 3'd7) begin
                sd_bit_cnt <= 3'd0;
                sd_handle_byte({sd_rx_sh[6:0], sd_mosi});
                if (sd_resp_pos < sd_resp_len) begin
                    sd_next_tx  = sd_resp_buf[sd_resp_pos];
                    sd_resp_pos = sd_resp_pos + 1;
                end else begin
                    sd_next_tx = 8'hFF;
                end
            end else begin
                sd_bit_cnt <= sd_bit_cnt + 3'd1;
            end
        end
    end

    always @(negedge sd_clk or posedge sd_cs_n) begin
        if (sd_cs_n) begin
            sd_miso    <= 1'b1;
            sd_tx_byte <= 8'hFF;
            sd_next_tx <= 8'hFF;
        end else if (sd_bit_cnt == 3'd0) begin
            sd_miso    <= sd_next_tx[7];
            sd_tx_byte <= {sd_next_tx[6:0], 1'b1};
        end else begin
            sd_miso    <= sd_tx_byte[7];
            sd_tx_byte <= {sd_tx_byte[6:0], 1'b1};
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral SPI NOR Flash Model (opcode 0x03 Read Data, 128 KiB @ 0x200000)
    // -------------------------------------------------------------------------
    reg [7:0] flash_mem [0:131071];
    integer fi;
    initial begin
        for (fi = 0; fi < 131072; fi = fi + 1)
            flash_mem[fi] = 8'hFF;
        $readmemh("fw/target/norbert20k-fw.hex", flash_mem);
    end

    reg [5:0]  f_bit = 6'd0;
    reg [31:0] f_cmd_addr = 32'd0;
    reg [23:0] f_base_addr = 24'd0;
    reg [16:0] f_byte_idx = 17'd0;
    reg [2:0]  f_out_bit = 3'd7;
    reg        f_reading = 1'b0;

    always @(posedge flash_clk or posedge flash_cs_n) begin
        if (flash_cs_n) begin
            f_bit     <= 6'd0;
            f_reading <= 1'b0;
        end else if (!f_reading) begin
            f_cmd_addr <= {f_cmd_addr[30:0], flash_mosi};
            if (f_bit == 6'd31) begin
                f_reading   <= 1'b1;
                f_base_addr <= {f_cmd_addr[22:0], flash_mosi} - 24'h20_0000;
            end else begin
                f_bit <= f_bit + 6'd1;
            end
        end
    end

    always @(negedge flash_clk or posedge flash_cs_n) begin
        if (flash_cs_n) begin
            flash_miso <= 1'b1;
            f_out_bit  <= 3'd7;
            f_byte_idx <= 17'd0;
        end else if (f_reading) begin
            if ({7'd0, f_base_addr[16:0]} + {7'd0, f_byte_idx} < 24'd131072 && f_base_addr < 24'd131072)
                flash_miso <= flash_mem[f_base_addr[16:0] + f_byte_idx][f_out_bit];
            else
                flash_miso <= 1'b1;
            if (f_out_bit == 3'd0) begin
                f_out_bit  <= 3'd7;
                f_byte_idx <= f_byte_idx + 17'd1;
            end else begin
                f_out_bit <= f_out_bit - 3'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral Clause-22 MDIO PHY Responder (RTL8201F @ PHY addr 1)
    // -------------------------------------------------------------------------
    reg        mdio_drv_en = 1'b0;
    reg        mdio_drv_val = 1'b0;
    assign eth_mdio = mdio_drv_en ? mdio_drv_val : 1'bz;
    pullup(eth_mdio);

    reg [6:0]  m_cnt = 7'd0;
    reg [13:0] m_hdr = 14'd0; // ST(2)+OP(2)+PHY(5)+REG(5)
    reg [15:0] m_rdata = 16'd0;
    reg        m_in_frame = 1'b0;
    reg        m_prev_one = 1'b0;

    always @(posedge eth_mdc) begin
        if (!m_in_frame) begin
            if (m_prev_one && (eth_mdio === 1'b0)) begin
                // Start bit 0 detected after preamble 1s
                m_in_frame <= 1'b1;
                m_cnt      <= 7'd1;
                m_hdr      <= {13'd0, 1'b0};
            end
            m_prev_one <= (eth_mdio === 1'b1);
        end else begin
            if (m_cnt < 7'd14) begin
                m_hdr <= {m_hdr[12:0], eth_mdio};
                if (m_cnt == 7'd13) begin
                    // Check ST=01, OP=10 (read), PHY=5'd1
                    if ({m_hdr[12:9]} == 4'b0110 && {m_hdr[8:4]} == 5'd1) begin
                        case ({m_hdr[3:0], eth_mdio})
                            5'd0: m_rdata <= 16'h3100; // BMCR
                            5'd1: m_rdata <= 16'h786D; // BMSR: Link UP, AN complete
                            5'd2: m_rdata <= 16'h001C; // PHYID1 (Realtek)
                            5'd3: m_rdata <= 16'hC816; // PHYID2 (RTL8201F)
                            5'd4: m_rdata <= 16'h01E1; // ANAR
                            5'd5: m_rdata <= 16'h45E1; // ANLPAR
                            default: m_rdata <= 16'h0000;
                        endcase
                    end else begin
                        m_rdata <= 16'hFFFF;
                    end
                end
            end
            if (m_cnt == 7'd31) begin
                m_in_frame <= 1'b0;
                m_cnt      <= 7'd0;
            end else begin
                m_cnt <= m_cnt + 7'd1;
            end
        end
    end

    always @(negedge eth_mdc) begin
        if (m_in_frame && (m_hdr[13:10] == 4'b0110) && (m_hdr[9:5] == 5'd1)) begin
            if (m_cnt == 7'd15) begin
                mdio_drv_en  <= 1'b1;
                mdio_drv_val <= 1'b0; // TA bit 1 = 0
            end else if (m_cnt >= 7'd16 && m_cnt <= 7'd31) begin
                mdio_drv_en  <= 1'b1;
                mdio_drv_val <= m_rdata[31 - m_cnt];
            end else begin
                mdio_drv_en <= 1'b0;
            end
        end else begin
            mdio_drv_en <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // UART TX Monitor (prints firmware debug output)
    // -------------------------------------------------------------------------
    integer uart_boot_seen = 0;
    integer uart_phy_seen  = 0;
    integer uart_arp_seen  = 0;
    integer uart_icmp_seen = 0;
    integer uart_stat_seen = 0;
    reg [8*128-1:0] uart_line;
    integer uart_line_len = 0;

    task automatic sample_uart;
        reg [7:0] b;
        integer bit_i;
        begin
            forever begin
                @(negedge uart_tx);
                repeat (SIM_UART_DIV + SIM_UART_DIV/2) @(posedge clk);
                for (bit_i = 0; bit_i < 8; bit_i = bit_i + 1) begin
                    b[bit_i] = uart_tx;
                    repeat (SIM_UART_DIV) @(posedge clk);
                end
                if (b == 8'h0A) begin
                    $write("UART> ");
                    for (bit_i = uart_line_len - 1; bit_i >= 0; bit_i = bit_i - 1)
                        $write("%c", uart_line[bit_i*8 +: 8]);
                    $write("\n");
                    uart_line_len = 0;
                end else if (b != 8'h0D) begin
                    uart_line = {uart_line[8*127-1:0], b};
                    uart_line_len = uart_line_len + 1;
                    // Quick substring triggers
                    if (uart_line[39:0] == "[PHY]")  uart_phy_seen  = uart_phy_seen + 1;
                    if (uart_line[39:0] == "[ARP]")  uart_arp_seen  = uart_arp_seen + 1;
                    if (uart_line[47:0] == "[ICMP]") uart_icmp_seen = uart_icmp_seen + 1;
                    if (uart_line[47:0] == "[STAT]") uart_stat_seen = uart_stat_seen + 1;
                    if (uart_line[47:0] == "[UART]") uart_boot_seen = uart_boot_seen + 1;
                end
            end
        end
    endtask

    task automatic send_uart_byte(input [7:0] b);
        integer k;
        begin
            uart_rx = 1'b0;
            repeat (SIM_UART_DIV) @(posedge clk);
            for (k = 0; k < 8; k = k + 1) begin
                uart_rx = b[k];
                repeat (SIM_UART_DIV) @(posedge clk);
            end
            uart_rx = 1'b1;
            repeat (SIM_UART_DIV * 2) @(posedge clk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Ethernet CRC-32 & RMII Frame Injector / Monitor
    // -------------------------------------------------------------------------
    function automatic [31:0] crc32_byte(input [31:0] c, input [7:0] d);
        integer k;
        reg [31:0] tmp;
        begin
            tmp = c ^ {24'd0, d};
            for (k = 0; k < 8; k = k + 1)
                tmp = tmp[0] ? ((tmp >> 1) ^ 32'hEDB8_8320) : (tmp >> 1);
            crc32_byte = tmp;
        end
    endfunction

    reg [7:0] inj_buf [0:255];

    task automatic inject_rmii_frame(input integer len);
        integer i, d;
        reg [31:0] crc;
        reg [7:0] b;
        begin
            crc = 32'hFFFF_FFFF;
            for (i = 0; i < len; i = i + 1)
                crc = crc32_byte(crc, inj_buf[i]);
            crc = ~crc;

            // Preamble (7 x 0x55) + SFD (0xD5)
            @(negedge eth_ref_clk);
            eth_crs_dv = 1'b1;
            for (i = 0; i < 31; i = i + 1) begin
                eth_rxd = 2'b01;
                @(negedge eth_ref_clk);
            end
            eth_rxd = 2'b11;
            @(negedge eth_ref_clk);

            // Frame bytes
            for (i = 0; i < len; i = i + 1) begin
                b = inj_buf[i];
                for (d = 0; d < 4; d = d + 1) begin
                    eth_rxd = b[d*2 +: 2];
                    @(negedge eth_ref_clk);
                end
            end

            // 4-byte FCS (LSB first)
            for (i = 0; i < 4; i = i + 1) begin
                b = crc[i*8 +: 8];
                for (d = 0; d < 4; d = d + 1) begin
                    eth_rxd = b[d*2 +: 2];
                    @(negedge eth_ref_clk);
                end
            end

            eth_crs_dv = 1'b0;
            eth_rxd    = 2'b00;
            repeat (24) @(negedge eth_ref_clk);
        end
    endtask

    // RMII TX capture monitor
    reg [7:0] tx_cap [0:1535];
    integer tx_cap_len = 0;
    integer tx_arp_ok  = 0;
    integer tx_icmp_ok = 0;
    integer tx_p9_ok   = 0;
    integer tx_tcp_cnt = 0;
    reg [7:0]  last_tcp_flags = 8'd0;
    reg [31:0] last_tcp_seq   = 32'd0;
    reg [31:0] last_tcp_ack   = 32'd0;
    integer    last_tcp_plen  = 0;
    reg [7:0]  http_rx_buf [0:8191];
    integer    http_rx_len    = 0;

    function automatic [15:0] ipv4_checksum(input integer start_off, input integer byte_len);
        integer i;
        reg [31:0] sum;
        begin
            sum = 32'd0;
            for (i = 0; i < byte_len; i = i + 2) begin
                if (i + 1 < byte_len)
                    sum = sum + {16'd0, inj_buf[start_off + i], inj_buf[start_off + i + 1]};
                else
                    sum = sum + {16'd0, inj_buf[start_off + i], 8'd0};
            end
            while (sum[31:16] != 16'd0)
                sum = {16'd0, sum[15:0]} + {16'd0, sum[31:16]};
            ipv4_checksum = ~sum[15:0];
        end
    endfunction

    function automatic [15:0] tcp_checksum(input integer tcp_off, input integer tcp_len);
        integer i;
        reg [31:0] sum;
        begin
            sum = 32'd0;
            // Pseudo-header: src_ip, dst_ip, 0, proto(6), tcp_len
            sum = sum + {16'd0, inj_buf[26], inj_buf[27]} + {16'd0, inj_buf[28], inj_buf[29]};
            sum = sum + {16'd0, inj_buf[30], inj_buf[31]} + {16'd0, inj_buf[32], inj_buf[33]};
            sum = sum + 32'd6 + tcp_len;
            for (i = 0; i < tcp_len; i = i + 2) begin
                if (i + 1 < tcp_len)
                    sum = sum + {16'd0, inj_buf[tcp_off + i], inj_buf[tcp_off + i + 1]};
                else
                    sum = sum + {16'd0, inj_buf[tcp_off + i], 8'd0};
            end
            while (sum[31:16] != 16'd0)
                sum = {16'd0, sum[15:0]} + {16'd0, sum[31:16]};
            tcp_checksum = ~sum[15:0];
        end
    endfunction

    task automatic inject_tcp_frame(
        input [15:0] sport,
        input [31:0] seq,
        input [31:0] ack,
        input [7:0]  flags,
        input string payload
    );
        integer i, plen, ip_len, frame_len;
        reg [15:0] csum;
        begin
            plen = payload.len();
            ip_len = 40 + plen;
            frame_len = (14 + ip_len < 60) ? 60 : (14 + ip_len);
            for (i = 0; i < frame_len; i = i + 1) inj_buf[i] = 8'h00;
            // Ethernet: dst=OUR_MAC, src=AA:BB:CC:DD:EE:FF, type=0x0800
            inj_buf[0]=8'h02; inj_buf[1]=8'h4E; inj_buf[2]=8'h4F; inj_buf[3]=8'h52; inj_buf[4]=8'h20; inj_buf[5]=8'h4B;
            inj_buf[6]=8'hAA; inj_buf[7]=8'hBB; inj_buf[8]=8'hCC; inj_buf[9]=8'hDD; inj_buf[10]=8'hEE; inj_buf[11]=8'hFF;
            inj_buf[12]=8'h08; inj_buf[13]=8'h00;
            // IPv4: ver/ihl=0x45, len=ip_len, ttl=64, proto=6 (TCP)
            inj_buf[14]=8'h45;
            inj_buf[16]=ip_len[15:8]; inj_buf[17]=ip_len[7:0];
            inj_buf[22]=8'h40; inj_buf[23]=8'd6;
            inj_buf[26]=8'd192; inj_buf[27]=8'd168; inj_buf[28]=8'd1; inj_buf[29]=8'd1;
            inj_buf[30]=8'd192; inj_buf[31]=8'd168; inj_buf[32]=8'd1; inj_buf[33]=8'd200;
            csum = ipv4_checksum(14, 20);
            inj_buf[24]=csum[15:8]; inj_buf[25]=csum[7:0];
            // TCP header (20 bytes @ offset 34)
            inj_buf[34]=sport[15:8]; inj_buf[35]=sport[7:0];
            inj_buf[36]=8'h00;       inj_buf[37]=8'd80;
            inj_buf[38]=seq[31:24];  inj_buf[39]=seq[23:16]; inj_buf[40]=seq[15:8]; inj_buf[41]=seq[7:0];
            inj_buf[42]=ack[31:24];  inj_buf[43]=ack[23:16]; inj_buf[44]=ack[15:8]; inj_buf[45]=ack[7:0];
            inj_buf[46]=8'h50; // data_off = 5 words
            inj_buf[47]=flags;
            inj_buf[48]=8'h40; inj_buf[49]=8'h00; // window = 16384
            for (i = 0; i < plen; i = i + 1)
                inj_buf[54 + i] = payload.getc(i);
            csum = tcp_checksum(34, 20 + plen);
            inj_buf[50]=csum[15:8]; inj_buf[51]=csum[7:0];
            inject_rmii_frame(frame_len);
        end
    endtask

    task automatic http_request(
        input [15:0] sport,
        input string req
    );
        integer prev_cnt, k;
        reg [31:0] cli_seq, srv_seq;
        begin
            http_rx_len = 0;
            cli_seq = 32'h0001_0000;
            prev_cnt = tx_tcp_cnt;
            inject_tcp_frame(sport, cli_seq, 32'd0, 8'h02, ""); // SYN
            wait (tx_tcp_cnt > prev_cnt);
            if ((last_tcp_flags & 8'h12) != 8'h12)
                $fatal(1, "FAIL: Expected SYN|ACK, got flags=0x%02x", last_tcp_flags);
            cli_seq = cli_seq + 32'd1;
            srv_seq = last_tcp_seq + 32'd1;

            // Send HTTP request with ACK|PSH
            prev_cnt = tx_tcp_cnt;
            inject_tcp_frame(sport, cli_seq, srv_seq, 8'h18, req);
            cli_seq = cli_seq + req.len();

            // Receive all response segments until FIN
            forever begin
                wait (tx_tcp_cnt > prev_cnt);
                prev_cnt = tx_tcp_cnt;
                for (k = 0; k < last_tcp_plen && http_rx_len < 8192; k = k + 1) begin
                    http_rx_buf[http_rx_len] = tx_cap[34 + ({28'd0, tx_cap[46][7:4]} * 4) + k];
                    http_rx_len = http_rx_len + 1;
                end
                srv_seq = last_tcp_seq + last_tcp_plen + (last_tcp_flags[0] ? 32'd1 : 32'd0);
                // Send ACK for received data, or FIN|ACK when closing so server socket doesn't idle in FinWait2
                inject_tcp_frame(sport, cli_seq, srv_seq, last_tcp_flags[0] ? 8'h11 : 8'h10, "");
                if (last_tcp_flags[0]) begin
                    wait (tx_tcp_cnt > prev_cnt); // consume server's final ACK of our FIN
                    break;
                end
            end
        end
    endtask

    function automatic bit http_rx_contains(input string needle);
        integer i, j, nlen;
        bit matched;
        begin
            nlen = needle.len();
            http_rx_contains = 1'b0;
            for (i = 0; i <= http_rx_len - nlen; i = i + 1) begin
                matched = 1'b1;
                for (j = 0; j < nlen; j = j + 1) begin
                    if (http_rx_buf[i + j] != needle.getc(j)) begin
                        matched = 1'b0;
                        break;
                    end
                end
                if (matched) begin
                    http_rx_contains = 1'b1;
                    return 1'b1;
                end
            end
        end
    endfunction

    task automatic monitor_rmii_tx;
        reg [1:0] d;
        reg [7:0] cur;
        reg [31:0] crc;
        integer dibit, nbytes, in_data;
        begin
            forever begin
                @(posedge eth_ref_clk);
                if (eth_tx_en) begin
                    // Wait for SFD (2'b11)
                    in_data = 0;
                    nbytes  = 0;
                    dibit   = 0;
                    crc     = 32'hFFFF_FFFF;
                    while (eth_tx_en) begin
                        d = eth_txd;
                        if (in_data == 0) begin
                            if (d == 2'b11) in_data = 1;
                        end else begin
                            cur = {d, cur[7:2]};
                            if (dibit == 3) begin
                                tx_cap[nbytes] = cur;
                                crc = crc32_byte(crc, cur);
                                nbytes = nbytes + 1;
                                dibit = 0;
                            end else begin
                                dibit = dibit + 1;
                            end
                        end
                        @(posedge eth_ref_clk);
                    end
                    tx_cap_len = nbytes;
                    $display("RMII TX> captured %0d bytes (incl FCS), CRC residue=0x%08x (%s), ethertype=0x%02x%02x",
                             nbytes, crc, (crc == 32'hDEBB_20E3) ? "OK" : "BAD",
                             tx_cap[12], tx_cap[13]);
                    if (crc != 32'hDEBB_20E3) begin
                        $fatal(1, "FAIL: TX frame has bad CRC!");
                    end
                    // Check ARP Reply (ethertype 0x0806, op=2)
                    if (tx_cap[12] == 8'h08 && tx_cap[13] == 8'h06 && tx_cap[20] == 8'h00 && tx_cap[21] == 8'h02)
                        tx_arp_ok = tx_arp_ok + 1;
                    // Check ICMP Echo Reply (ethertype 0x0800, proto=1, type=0)
                    if (tx_cap[12] == 8'h08 && tx_cap[13] == 8'h00 && tx_cap[23] == 8'h01 && tx_cap[34] == 8'h00)
                        tx_icmp_ok = tx_icmp_ok + 1;
                    // Check NORbert P9 UDP Reply (src_port=5346=0x14E2, magic=0x4E, status=0, payload[0]=0x09)
                    if (tx_cap[12] == 8'h08 && tx_cap[13] == 8'h00 && tx_cap[23] == 8'h11 &&
                        tx_cap[34] == 8'h14 && tx_cap[35] == 8'hE2 &&
                        tx_cap[42] == 8'h4E && tx_cap[48] == 8'h00 && tx_cap[50] == 8'h09)
                        tx_p9_ok = tx_p9_ok + 1;
                    // Check TCP from port 80 (proto=6, src_port=80)
                    if (tx_cap[12] == 8'h08 && tx_cap[13] == 8'h00 && tx_cap[23] == 8'h06 &&
                        tx_cap[34] == 8'h00 && tx_cap[35] == 8'd80) begin
                        last_tcp_seq   = {tx_cap[38], tx_cap[39], tx_cap[40], tx_cap[41]};
                        last_tcp_ack   = {tx_cap[42], tx_cap[43], tx_cap[44], tx_cap[45]};
                        last_tcp_flags = tx_cap[47];
                        last_tcp_plen  = ({16'd0, tx_cap[16], tx_cap[17]} - 32'd20) - ({28'd0, tx_cap[46][7:4]} * 32'd4);
                        tx_tcp_cnt     = tx_tcp_cnt + 1;
                    end
                end
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    integer i;
    initial begin
        fork
            sample_uart();
            monitor_rmii_tx();
        join_none

        #200;
        reset = 1'b0;

        // Wait for firmware boot & PHY probe over XIP + I-Cache
        wait (uart_boot_seen > 0);
        #50000;

        // 1. Inject 60-byte ARP Request asking "Who has 192.168.1.200? Tell 192.168.1.1"
        for (i = 0; i < 60; i = i + 1) inj_buf[i] = 8'h00;
        // Dst MAC = broadcast, Src MAC = AA:BB:CC:DD:EE:FF, EtherType = 0x0806
        inj_buf[0]=8'hFF; inj_buf[1]=8'hFF; inj_buf[2]=8'hFF; inj_buf[3]=8'hFF; inj_buf[4]=8'hFF; inj_buf[5]=8'hFF;
        inj_buf[6]=8'hAA; inj_buf[7]=8'hBB; inj_buf[8]=8'hCC; inj_buf[9]=8'hDD; inj_buf[10]=8'hEE; inj_buf[11]=8'hFF;
        inj_buf[12]=8'h08; inj_buf[13]=8'h06;
        // HTYPE=1, PTYPE=0x0800, HLEN=6, PLEN=4, OPER=1 (request)
        inj_buf[14]=8'h00; inj_buf[15]=8'h01; inj_buf[16]=8'h08; inj_buf[17]=8'h00;
        inj_buf[18]=8'h06; inj_buf[19]=8'h04; inj_buf[20]=8'h00; inj_buf[21]=8'h01;
        // SHA = AA:BB:CC:DD:EE:FF, SPA = 192.168.1.1
        inj_buf[22]=8'hAA; inj_buf[23]=8'hBB; inj_buf[24]=8'hCC; inj_buf[25]=8'hDD; inj_buf[26]=8'hEE; inj_buf[27]=8'hFF;
        inj_buf[28]=8'd192; inj_buf[29]=8'd168; inj_buf[30]=8'd1; inj_buf[31]=8'd1;
        // THA = 0, TPA = 192.168.1.200
        inj_buf[38]=8'd192; inj_buf[39]=8'd168; inj_buf[40]=8'd1; inj_buf[41]=8'd200;

        $display("TB> Injecting ARP Request...");
        inject_rmii_frame(60);
        wait (tx_arp_ok > 0);
        #50000;

        // 2. Inject 60-byte ICMP Echo Request (Ping) from 192.168.1.1 -> 192.168.1.200
        for (i = 0; i < 60; i = i + 1) inj_buf[i] = 8'h00;
        inj_buf[0]=8'h02; inj_buf[1]=8'h4E; inj_buf[2]=8'h4F; inj_buf[3]=8'h52; inj_buf[4]=8'h20; inj_buf[5]=8'h4B;
        inj_buf[6]=8'hAA; inj_buf[7]=8'hBB; inj_buf[8]=8'hCC; inj_buf[9]=8'hDD; inj_buf[10]=8'hEE; inj_buf[11]=8'hFF;
        inj_buf[12]=8'h08; inj_buf[13]=8'h00;
        // IPv4 header: ver=4, ihl=5, len=46 (20 IP + 26 ICMP), ttl=64, proto=1 (ICMP)
        inj_buf[14]=8'h45; inj_buf[15]=8'h00; inj_buf[16]=8'h00; inj_buf[17]=8'h2E;
        inj_buf[22]=8'h40; inj_buf[23]=8'h01;
        inj_buf[26]=8'd192; inj_buf[27]=8'd168; inj_buf[28]=8'd1; inj_buf[29]=8'd1;
        inj_buf[30]=8'd192; inj_buf[31]=8'd168; inj_buf[32]=8'd1; inj_buf[33]=8'd200;
        begin
            reg [15:0] c;
            c = ipv4_checksum(14, 20);
            inj_buf[24]=c[15:8]; inj_buf[25]=c[7:0];
        end
        // ICMP Echo Request: type=8, code=0, id=0x1234, seq=0x0007
        inj_buf[34]=8'h08; inj_buf[35]=8'h00;
        inj_buf[38]=8'h12; inj_buf[39]=8'h34; inj_buf[40]=8'h00; inj_buf[41]=8'h07;
        begin
            reg [15:0] c;
            c = ipv4_checksum(34, 26);
            inj_buf[36]=c[15:8]; inj_buf[37]=c[7:0];
        end

        $display("TB> Injecting ICMP Echo Request...");
        inject_rmii_frame(60);
        wait (tx_icmp_ok > 0);
        #50000;

        // 2b. Inject 60-byte NORbert Protocol 9 UDP CMD_VERSION (port 5346)
        for (i = 0; i < 60; i = i + 1) inj_buf[i] = 8'h00;
        inj_buf[0]=8'h02; inj_buf[1]=8'h4E; inj_buf[2]=8'h4F; inj_buf[3]=8'h52; inj_buf[4]=8'h20; inj_buf[5]=8'h4B;
        inj_buf[6]=8'hAA; inj_buf[7]=8'hBB; inj_buf[8]=8'hCC; inj_buf[9]=8'hDD; inj_buf[10]=8'hEE; inj_buf[11]=8'hFF;
        inj_buf[12]=8'h08; inj_buf[13]=8'h00;
        // IPv4: len=37 (20 IP + 8 UDP + 8 env + 1 P9 byte), proto=17 (UDP)
        inj_buf[14]=8'h45; inj_buf[16]=8'h00; inj_buf[17]=8'd37;
        inj_buf[22]=8'h40; inj_buf[23]=8'd17;
        inj_buf[26]=8'd192; inj_buf[27]=8'd168; inj_buf[28]=8'd1; inj_buf[29]=8'd1;
        inj_buf[30]=8'd192; inj_buf[31]=8'd168; inj_buf[32]=8'd1; inj_buf[33]=8'd200;
        // UDP: src=12345 (0x3039), dst=5346 (0x14E2), len=17
        inj_buf[34]=8'h30; inj_buf[35]=8'h39; inj_buf[36]=8'h14; inj_buf[37]=8'hE2;
        inj_buf[38]=8'h00; inj_buf[39]=8'd17;
        // Envelope: magic=0x4E, flags=0x02 (ONCE), seq=1, resp_len=1, status=0; P9=0x30 (CMD_VERSION)
        inj_buf[42]=8'h4E; inj_buf[43]=8'h02; inj_buf[44]=8'h01; inj_buf[45]=8'h00;
        inj_buf[46]=8'h01; inj_buf[47]=8'h00; inj_buf[48]=8'h00; inj_buf[49]=8'h00;
        inj_buf[50]=8'h30;

        $display("TB> Injecting NORbert P9 UDP CMD_VERSION...");
        inject_rmii_frame(60);
        wait (tx_p9_ok == 1);
        #2000;

        // 2c. Re-inject identical FLAG_ONCE packet (seq=1) -> must replay from TX bank without re-executing!
        $display("TB> Re-injecting duplicate FLAG_ONCE P9 packet (replay test)...");
        inject_rmii_frame(60);
        wait (tx_p9_ok == 2);
        #50000;

        // 3. Test smoltcp HTTP /api/sys + RFC 6455 WebSocket /ws Protocol 9 tunnel
        $display("TB> HTTP GET /api/sys (live JSON telemetry via smoltcp)...");
        http_request(16'd40001, "GET /api/sys HTTP/1.1\r\nHost: 192.168.1.200\r\n\r\n");
        $display("TB> HTTP GET /api/sys received %0d bytes", http_rx_len);
        if (!http_rx_contains("HTTP/1.1 200 OK") || !http_rx_contains("\"ip\":\"192.168.1.200\"") || !http_rx_contains("\"p9_ok\":1") || !http_rx_contains("\"sd_loaded\":true") || !http_rx_contains("\"sd_chip\":\"W25Q128JV\""))
            $fatal(1, "FAIL: HTTP GET /api/sys JSON mismatch");
        #50000;

        // Verify boot-time SD card defaults were applied on reset
        $display("TB> Verifying boot-time SD defaults (JEDEC=0x%06x profile=%0d running=%0d)...", sim_jedec, sim_profile_ok, sim_spi_running);
        if (sim_jedec !== 24'hEF4018 || !sim_profile_ok || !sim_spi_running)
            $fatal(1, "FAIL: SD boot chip config/profile/autostart not applied");
        begin
            integer bi;
            for (bi = 0; bi < 512; bi = bi + 1) begin
                if (sim_ddr[256 + bi] !== ((bi[7:0]) ^ 8'hA5))
                    $fatal(1, "FAIL: SD boot DDR3 mismatch at 0x%04x: got 0x%02x expected 0x%02x", 256 + bi, sim_ddr[256 + bi], ((bi[7:0]) ^ 8'hA5));
            end
        end

        // Test live DDR3 -> SD save (/api/sd/save) and reload (/api/sd/load) round-trip
        $display("TB> Testing POST /api/sd/save and POST /api/sd/load round-trip...");
        begin
            integer bi;
            for (bi = 0; bi < 512; bi = bi + 1)
                sim_ddr[256 + bi] = (bi[7:0]) ^ 8'h5A;
        end
        http_request(16'd40003, "POST /api/sd/save HTTP/1.1\r\nHost: 192.168.1.200\r\nContent-Length: 0\r\n\r\n");
        if (!http_rx_contains("HTTP/1.1 200 OK") || !http_rx_contains("\"ok\":true") || !http_rx_contains("\"bytes\":512"))
            $fatal(1, "FAIL: HTTP POST /api/sd/save failed");
        #50000;
        begin
            integer bi;
            for (bi = 0; bi < 512; bi = bi + 1)
                sim_ddr[256 + bi] = 8'h00;
        end
        http_request(16'd40004, "POST /api/sd/load HTTP/1.1\r\nHost: 192.168.1.200\r\nContent-Length: 0\r\n\r\n");
        if (!http_rx_contains("HTTP/1.1 200 OK") || !http_rx_contains("\"ok\":true") || !http_rx_contains("\"bytes\":512"))
            $fatal(1, "FAIL: HTTP POST /api/sd/load failed");
        begin
            integer bi;
            for (bi = 0; bi < 512; bi = bi + 1) begin
                if (sim_ddr[256 + bi] !== ((bi[7:0]) ^ 8'h5A))
                    $fatal(1, "FAIL: SD reload DDR3 mismatch at 0x%04x: got 0x%02x expected 0x%02x", 256 + bi, sim_ddr[256 + bi], ((bi[7:0]) ^ 8'h5A));
            end
        end
        #50000;

        $display("TB> WebSocket GET /ws -> Protocol 9 CMD_VERSION (0x30 -> 0x09)...");
        begin
            integer prev_cnt, k, ws_got_reply;
            reg [31:0] cli_seq, srv_seq;
            string ws_req;
            string ws_bin;
            ws_req = "GET /ws HTTP/1.1\r\nHost: 192.168.1.200\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
            // Masked binary WS frame: FIN|BIN (0x82), MASK|len=1 (0x81), mask=0x11223344, payload=0x30^0x11=0x21
            ws_bin = {8'h82, 8'h81, 8'h11, 8'h22, 8'h33, 8'h44, 8'h21};
            http_rx_len = 0;
            cli_seq = 32'h0002_0000;
            prev_cnt = tx_tcp_cnt;
            inject_tcp_frame(16'd40002, cli_seq, 32'd0, 8'h02, "");
            wait (tx_tcp_cnt > prev_cnt);
            cli_seq = cli_seq + 32'd1;
            srv_seq = last_tcp_seq + 32'd1;
            prev_cnt = tx_tcp_cnt;
            inject_tcp_frame(16'd40002, cli_seq, srv_seq, 8'h18, ws_req);
            cli_seq = cli_seq + ws_req.len();
            // Wait for 101 Switching Protocols response
            forever begin
                wait (tx_tcp_cnt > prev_cnt);
                prev_cnt = tx_tcp_cnt;
                for (k = 0; k < last_tcp_plen && http_rx_len < 8192; k = k + 1) begin
                    http_rx_buf[http_rx_len] = tx_cap[34 + ({28'd0, tx_cap[46][7:4]} * 4) + k];
                    http_rx_len = http_rx_len + 1;
                end
                srv_seq = last_tcp_seq + last_tcp_plen;
                if (last_tcp_plen > 0) begin
                    inject_tcp_frame(16'd40002, cli_seq, srv_seq, 8'h10, "");
                    if (http_rx_contains("101 Switching Protocols") && http_rx_contains("s3pPLMBiTxaQ9kYGzzhZRbK+xOo="))
                        break;
                end
            end
            // Send masked binary WS frame carrying CMD_VERSION (0x30)
            prev_cnt = tx_tcp_cnt;
            inject_tcp_frame(16'd40002, cli_seq, srv_seq, 8'h18, ws_bin);
            cli_seq = cli_seq + 7;
            // Expect unmasked binary WS frame: [0x82, 0x01, 0x09]
            ws_got_reply = 0;
            forever begin
                wait (tx_tcp_cnt > prev_cnt);
                prev_cnt = tx_tcp_cnt;
                if (last_tcp_plen >= 3) begin
                    integer off;
                    off = 34 + ({28'd0, tx_cap[46][7:4]} * 4);
                    if (tx_cap[off] == 8'h82 && tx_cap[off + 1] == 8'h01 && tx_cap[off + 2] == 8'h09) begin
                        ws_got_reply = 1;
                        break;
                    end
                end
            end
            if (ws_got_reply != 1)
                $fatal(1, "FAIL: WebSocket P9 CMD_VERSION did not return 0x09");
        end
        #50000;

        // 4. Send 's' over UART to query SoC + I-Cache status
        $display("TB> Sending 's' command over UART...");
        send_uart_byte("s");
        wait (uart_stat_seen > 0);
        #200000;

        if (uart_phy_seen > 0 && tx_arp_ok > 0 && tx_icmp_ok > 0 && tx_p9_ok == 2 && p9_exec_count == 2 && uart_stat_seen > 0) begin
            $display("PASS: RV32IM XIP + I-Cache + MDIO + smoltcp ARP/ICMP/HTTP/WS-P9 + UDP-P9-FastPath + UART all verified!");
            $finish(0);
        end else begin
            $fatal(1, "FAIL: phy=%0d arp=%0d icmp=%0d p9=%0d exec=%0d stat=%0d",
                   uart_phy_seen, tx_arp_ok, tx_icmp_ok, tx_p9_ok, p9_exec_count, uart_stat_seen);
        end
    end

    // Safety timeout
    initial begin
        #250_000_000; // 250 ms sim time
        $fatal(1, "TIMEOUT: boot=%0d phy=%0d arp=%0d icmp=%0d p9=%0d stat=%0d",
               uart_boot_seen, uart_phy_seen, tx_arp_ok, tx_icmp_ok, tx_p9_ok, uart_stat_seen);
    end
endmodule
