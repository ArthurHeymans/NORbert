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

    // glue (host_protocol) behind Port 0, with Port 1 driven by the test as
    // the USB host, and a 128 KiB DDR3 model.
    wire       p9_rxd_strobe, p9_rxd_ready, p9_txd_ready, p9_rxd_abort, p9_txd_strobe;
    wire       p9_port_idle;
    wire [7:0] p9_rxd_data, p9_txd_data;
    wire       fw_open, fw_wr, fw_commit, fw_accept;
    wire [7:0] fw_op, fw_wdata;
    wire [31:0] fw_status;

    localparam integer FT_Q_SIZE = 8192;
    reg [7:0] ft_queue [0:FT_Q_SIZE-1];
    integer   ft_head = 0, ft_tail = 0;
    wire      ft_pop, ft_tx_strobe;
    wire [7:0] ft_tx_data;
    reg [7:0] ft_replies [$];

    wire [1:0]  ram_access;
    wire [25:0] ram_access_addr;
    wire [63:0] ram_write_buffer;
    reg  [63:0] ram_read_buffer = 64'd0;
    reg         ram_busy = 1'b0, ram_accept = 1'b0;
    integer     ram_busy_cycles = 0;
    localparam integer RAM_BURSTS = 16384;
    reg  [63:0] ram [0:RAM_BURSTS-1];
    wire        spi_running, spi_write_done;
    wire [23:0] cfg_jedec_id;

    glue #(.MAX_BURST_BITS(24)) glue_i (
        .clk(clk), .reset(reset), .spi_clk(clk),
        .rxd_abort(p9_rxd_abort), .rxd_strobe(p9_rxd_strobe), .rxd_data(p9_rxd_data),
        .rxd_ready(p9_rxd_ready), .txd_ready(p9_txd_ready), .txd_strobe(p9_txd_strobe),
        .txd_data(p9_txd_data),
        .ft_bus_reset(1'b0), .ft_rx_data_available(ft_head != ft_tail),
        .ft_rx_data(ft_queue[ft_head % FT_Q_SIZE]), .ft_rx_pop(ft_pop),
        .ft_txd_ready(1'b1), .ft_txd_strobe(ft_tx_strobe), .ft_txd_data(ft_tx_data),
        .sdram_access_cmd(ram_access), .sdram_access_addr(ram_access_addr),
        .sdram_cmd_busy(ram_busy), .sdram_access_accept(ram_accept),
        .sdram_read_buffer(ram_read_buffer), .sdram_read_busy(1'b0),
        .sdram_write_buffer(ram_write_buffer),
        .spi_reset(!spi_running), .spi_csel(1'b1), .spi_cmd_write(1'b0),
        .spi_write_type(2'd0), .spi_write_addr(24'd0), .spi_write_len(24'd0),
        .spi_write_partial(1'b0), .spi_write_done(spi_write_done),
        .spi_write_buf_strobe(1'b0), .spi_write_buf_offset(8'd0), .spi_write_buf_val(8'd0),
        .cfg_jedec_id(cfg_jedec_id), .sfdp_raddr(7'd0),
        .spi_running(spi_running),
        .log_fifo_data_available(1'b0), .log_fifo_read_data(8'd0),
        .log_addr_valid_sync(1'b0), .log_addr_sync(24'd0), .spi_active_sync(1'b0),
        .prefetch_underrun(1'b0), .prefetch_thin(1'b0),
        .fw_open(fw_open), .fw_op(fw_op), .fw_wr(fw_wr), .fw_wdata(fw_wdata),
        .fw_commit(fw_commit), .fw_accept(fw_accept), .fw_status(fw_status),
        .port0_idle(p9_port_idle));

    always @(posedge clk) begin
        ram_accept <= 1'b0;
        if (ram_busy_cycles > 0) begin
            ram_busy_cycles <= ram_busy_cycles - 1;
            if (ram_busy_cycles == 1) ram_busy <= 1'b0;
        end
        if (ram_access != 2'd0 && !ram_busy && !ram_accept) begin
            ram_accept <= 1'b1; ram_busy <= 1'b1;
            ram_busy_cycles <= ram_access == 2'd3 ? 3 : 10;
            if (ram_access_addr[25:16] == 10'd0) begin
                if (ram_access == 2'd1) ram_read_buffer <= ram[ram_access_addr[15:2]];
                if (ram_access == 2'd2) ram[ram_access_addr[15:2]] <= ram_write_buffer;
            end
        end
        if (ft_pop) ft_head <= ft_head + 1;
        if (ft_tx_strobe) ft_replies.push_back(ft_tx_data);
    end

    // Port 0 CMD_VERSION executions (UDP and WebSocket requests).
    integer p9_exec_count = 0;
    always @(posedge clk)
        if (glue_i.host_i.rxd_strobe_buf && glue_i.host_i.cmd_idle && !glue_i.host_i.active_port &&
            glue_i.host_i.rxd_data_buf == 8'h30)
            p9_exec_count <= p9_exec_count + 1;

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
        .p9_rxd_ready(p9_rxd_ready),
        .p9_rxd_abort(p9_rxd_abort),
        .p9_txd_ready(p9_txd_ready),
        .p9_txd_strobe(p9_txd_strobe),
        .p9_txd_data(p9_txd_data),
        .p9_port_idle(p9_port_idle),
        .ddr_status(3'b111),
        .fw_open(fw_open), .fw_op(fw_op), .fw_wr(fw_wr), .fw_wdata(fw_wdata),
        .fw_commit(fw_commit), .fw_accept(fw_accept), .fw_status(fw_status),
        .tf_clk(tf_clk), .tf_mosi(tf_mosi), .tf_miso(tf_miso), .tf_cs_n(tf_cs_n),
        .tf_det_n(1'b0),
        .soc_led(soc_led)
    );

    // -------------------------------------------------------------------------
    // SD card in SPI mode (SDHC, 32 MiB), backed by a FAT16 image from
    // `make test-soc`. Mode 0: MOSI is sampled on the rising edge and MISO
    // changes on the falling edge.
    // -------------------------------------------------------------------------
    wire tf_clk, tf_mosi, tf_cs_n;
    wire tf_miso;
    localparam integer TF_BYTES = 32 * 1024 * 1024;
    reg [7:0] tf_mem [0:TF_BYTES-1];
    reg [7:0] tf_tx_q [$];
    reg [7:0] tf_rx = 8'hFF, tf_tx = 8'hFF;
    integer   tf_bits = 0;
    reg       tf_load = 1'b0;
    reg [7:0] tf_cmd [0:5];
    integer   tf_cmd_len = 0;
    reg       tf_idle = 1'b1, tf_app = 1'b0;
    integer   tf_wr_lba = -1, tf_wr_len = 0;
    reg [7:0] tf_wr_buf [0:513];
    integer   tf_blocks_read = 0, tf_blocks_written = 0;
    assign tf_miso = tf_tx[7];

    function automatic [15:0] crc16(input integer base, input integer len, input reg is_csd);
        reg [15:0] c;
        reg [7:0] b;
        c = 16'd0;
        for (int i = 0; i < len; i++) begin
            b = is_csd ? tf_csd(i) : tf_mem[base + i];
            c = c ^ {b, 8'd0};
            for (int k = 0; k < 8; k++)
                c = c[15] ? {c[14:0], 1'b0} ^ 16'h1021 : {c[14:0], 1'b0};
        end
        return c;
    endfunction

    // CSD v2.0: C_SIZE = 63, (63 + 1) * 512 KiB = 32 MiB.
    function automatic [7:0] tf_csd(input integer i);
        case (i)
            0: return 8'h40;
            5: return 8'h59; // READ_BL_LEN = 9
            9: return 8'h3F;
            15: return 8'h01;
            default: return 8'h00;
        endcase
    endfunction

    task automatic tf_reply_data(input integer base, input reg is_csd, input integer len);
        reg [15:0] c;
        c = crc16(base, len, is_csd);
        tf_tx_q.push_back(8'hFF);
        tf_tx_q.push_back(8'hFE);
        for (int i = 0; i < len; i++) tf_tx_q.push_back(is_csd ? tf_csd(i) : tf_mem[base + i]);
        tf_tx_q.push_back(c[15:8]);
        tf_tx_q.push_back(c[7:0]);
    endtask

    task automatic tf_command;
        reg [5:0] cmd;
        reg [31:0] arg;
        cmd = tf_cmd[0][5:0];
        arg = {tf_cmd[1], tf_cmd[2], tf_cmd[3], tf_cmd[4]};
        tf_tx_q.push_back(8'hFF);  // N_CR
        if (tf_app) begin
            tf_app = 1'b0;
            if (cmd != 6'd41) $fatal(1, "TF: unexpected ACMD%0d", cmd);
            tf_idle = 1'b0;
            tf_tx_q.push_back(8'h00);
            return;
        end
        case (cmd)
            6'd0:  begin tf_idle = 1'b1; tf_tx_q.push_back(8'h01); end
            6'd8:  begin
                tf_tx_q.push_back(8'h01);
                tf_tx_q.push_back(8'h00); tf_tx_q.push_back(8'h00);
                tf_tx_q.push_back(8'h01); tf_tx_q.push_back(8'hAA);
            end
            6'd59: tf_tx_q.push_back(tf_idle ? 8'h01 : 8'h00);
            6'd55: begin tf_app = 1'b1; tf_tx_q.push_back(tf_idle ? 8'h01 : 8'h00); end
            6'd58: begin
                tf_tx_q.push_back(8'h00);
                tf_tx_q.push_back(8'hC0); tf_tx_q.push_back(8'hFF);
                tf_tx_q.push_back(8'h80); tf_tx_q.push_back(8'h00);
            end
            6'd9:  begin tf_tx_q.push_back(8'h00); tf_reply_data(0, 1'b1, 16); end
            6'd13: begin tf_tx_q.push_back(8'h00); tf_tx_q.push_back(8'h00); end
            6'd17: begin
                if (arg >= TF_BYTES / 512) $fatal(1, "TF: read past the card (%0d)", arg);
                tf_tx_q.push_back(8'h00);
                tf_reply_data(arg * 512, 1'b0, 512);
                tf_blocks_read++;
            end
            6'd24: begin
                if (arg >= TF_BYTES / 512) $fatal(1, "TF: write past the card (%0d)", arg);
                tf_tx_q.push_back(8'h00);
                tf_wr_lba = arg;
                tf_wr_len = -1;
            end
            default: $fatal(1, "TF: unsupported CMD%0d", cmd);
        endcase
    endtask

    task automatic tf_byte(input [7:0] b);
        if (tf_wr_lba >= 0) begin
            if (tf_wr_len < 0) begin
                if (b == 8'hFE) tf_wr_len = 0;
                else if (b != 8'hFF) $fatal(1, "TF: bad data token %h", b);
            end else begin
                tf_wr_buf[tf_wr_len] = b;
                tf_wr_len++;
                if (tf_wr_len == 514) begin
                    for (int i = 0; i < 512; i++) tf_mem[tf_wr_lba * 512 + i] = tf_wr_buf[i];
                    tf_wr_lba = -1;
                    tf_blocks_written++;
                    tf_tx_q.push_back(8'h05);  // data accepted, not busy afterwards
                end
            end
        end else if (tf_cmd_len > 0) begin
            tf_cmd[tf_cmd_len] = b;
            tf_cmd_len++;
            if (tf_cmd_len == 6) begin
                tf_cmd_len = 0;
                tf_command();
            end
        end else if (b[7:6] == 2'b01) begin
            tf_cmd[0] = b;
            tf_cmd_len = 1;
        end
    endtask

    always @(posedge tf_clk or posedge tf_cs_n) begin
        if (tf_cs_n) begin
            tf_bits = 0;
        end else begin
            tf_rx = {tf_rx[6:0], tf_mosi};
            tf_bits++;
            if (tf_bits == 8) begin
                tf_bits = 0;
                tf_byte(tf_rx);
                tf_load = 1'b1;
            end
        end
    end

    always @(negedge tf_clk) begin
        if (!tf_cs_n) begin
            if (tf_load) begin
                tf_tx = tf_tx_q.size() != 0 ? tf_tx_q.pop_front() : 8'hFF;
                tf_load = 1'b0;
            end else begin
                tf_tx = {tf_tx[6:0], 1'b1};
            end
        end
    end

    // Firmware job states, as the host would see them.
    reg [7:0] fw_state_seen = 8'h00, fw_progress_seen = 8'h00;
    always @(posedge clk)
        if (fw_status[7:0] != fw_state_seen || (fw_status[7:0] == 8'h83 && fw_status[31:24] != fw_progress_seen)) begin
            fw_progress_seen <= fw_status[31:24];
            fw_state_seen <= fw_status[7:0];
            $display("TB> FWSTAT state %h job %h error %h progress %0d at %0t", fw_status[7:0],
                     fw_status[15:8], fw_status[23:16], fw_status[31:24], $time);
        end

    // Boot defaults: the image and manifest `make test-soc` put on the card.
    localparam integer IMG_MAX = 65536;
    reg [7:0] img [0:IMG_MAX-1];
    integer   img_len = 0;
    reg [7:0] manifest [0:511];
    integer   manifest_len = 0;
    // The same, naming a file not yet on the card, for the save.
    reg [7:0] save_manifest [0:511];
    integer   save_manifest_len = 0;

    initial begin
        string path;
        integer fd, n;
        reg [7:0] b;
        if (!$value$plusargs("tfimg=%s", path)) $fatal(1, "missing +tfimg");
        fd = $fopen(path, "rb");
        if (fd == 0) $fatal(1, "cannot open %s", path);
        n = $fread(tf_mem, fd);
        $fclose(fd);
        if (n != TF_BYTES) $fatal(1, "TF image is %0d bytes", n);
        if (!$value$plusargs("tfimage=%s", path)) $fatal(1, "missing +tfimage");
        fd = $fopen(path, "rb");
        while (img_len < IMG_MAX && $fread(b, fd) == 1) begin img[img_len] = b; img_len++; end
        $fclose(fd);
        if (!$value$plusargs("tfmanifest=%s", path)) $fatal(1, "missing +tfmanifest");
        fd = $fopen(path, "rb");
        while (manifest_len < 512 && $fread(b, fd) == 1) begin manifest[manifest_len] = b; manifest_len++; end
        $fclose(fd);
        if (!$value$plusargs("tfsave=%s", path)) $fatal(1, "missing +tfsave");
        fd = $fopen(path, "rb");
        while (save_manifest_len < 512 && $fread(b, fd) == 1) begin
            save_manifest[save_manifest_len] = b;
            save_manifest_len++;
        end
        $fclose(fd);
    end

    // -------------------------------------------------------------------------
    // Port 1 (USB) host helpers
    // -------------------------------------------------------------------------
    task automatic usb_send(input reg [7:0] b);
        ft_queue[ft_tail % FT_Q_SIZE] = b;
        ft_tail = ft_tail + 1;
    endtask

    task automatic usb_reply(output reg [7:0] b);
        integer waited = 0;
        while (ft_replies.size() == 0) begin
            @(posedge clk);
            waited++;
            if (waited > 5_000_000) $fatal(1, "USB: no reply");
        end
        b = ft_replies.pop_front();
    endtask

    task automatic usb_expect(input reg [7:0] want, input string what);
        reg [7:0] b;
        usb_reply(b);
        if (b !== want) $fatal(1, "%s: reply %h, expected %h", what, b, want);
    endtask

    // Wait for the firmware job to finish; fail on a firmware error.
    task automatic usb_wait_job(input string what);
        reg [7:0] st [0:3];
        integer polls = 0;
        forever begin
            usb_send(8'h40);
            for (int i = 0; i < 4; i++) usb_reply(st[i]);
            if (st[0] == 8'h84) break;
            if (st[0] == 8'h85) $fatal(1, "%s: firmware job failed, error %h", what, st[2]);
            if (st[0] != 8'h82 && st[0] != 8'h83) $fatal(1, "%s: status %h", what, st[0]);
            polls++;
            repeat (20000) @(posedge clk);
        end
        $display("TB> %s done after %0d status polls", what, polls);
    endtask

    // RAMWRITE the test image (or zeros) at burst address `burst` over USB.
    task automatic usb_ram_write(input integer burst, input integer len, input reg invert);
        integer bursts;
        bursts = len / 8;
        usb_send(8'h32);
        usb_send(burst[23:16]); usb_send(burst[15:8]); usb_send(burst[7:0]);
        usb_send(bursts[15:8]); usb_send(bursts[7:0]);
        for (int i = 0; i < len; i++) usb_send(invert ? ~img[i] : 8'h00);
        usb_expect(8'h01, "USB RAMWRITE");
    endtask

    function automatic reg [7:0] ram_byte(input integer addr);
        reg [63:0] w;
        w = ram[addr / 8];
        return w[(addr % 8) * 8 +: 8];
    endfunction

    task automatic check_ddr_image(input integer offset, input reg invert, input string what);
        for (int i = 0; i < img_len; i++)
            if (ram_byte(offset + i) !== (invert ? ~img[i] : img[i]))
                $fatal(1, "%s: DDR3 0x%h is %h, expected %h", what, offset + i, ram_byte(offset + i),
                       invert ? ~img[i] : img[i]);
    endtask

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
                // Send ACK for received data (or FIN)
                inject_tcp_frame(sport, cli_seq, srv_seq, 8'h10, "");
                if (last_tcp_flags[0])
                    break;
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
                    // Check NORbert P9 UDP Reply (src_port=5346=0x14E2, magic=0x4E, status=0, payload[0]=0x0A)
                    if (tx_cap[12] == 8'h08 && tx_cap[13] == 8'h00 && tx_cap[23] == 8'h11 &&
                        tx_cap[34] == 8'h14 && tx_cap[35] == 8'hE2 &&
                        tx_cap[42] == 8'h4E && tx_cap[48] == 8'h00 && tx_cap[50] == 8'h0A)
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
        if (!http_rx_contains("HTTP/1.1 200 OK") || !http_rx_contains("\"ip\":\"192.168.1.200\"") || !http_rx_contains("\"p9_ok\":1"))
            $fatal(1, "FAIL: HTTP GET /api/sys JSON mismatch");
        #50000;

        $display("TB> WebSocket GET /ws -> Protocol 9 CMD_VERSION (0x30 -> 0x0A)...");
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
            // Expect unmasked binary WS frame: [0x82, 0x01, 0x0A]
            ws_got_reply = 0;
            forever begin
                wait (tx_tcp_cnt > prev_cnt);
                prev_cnt = tx_tcp_cnt;
                if (last_tcp_plen >= 3) begin
                    integer off;
                    off = 34 + ({28'd0, tx_cap[46][7:4]} * 4);
                    if (tx_cap[off] == 8'h82 && tx_cap[off + 1] == 8'h01 && tx_cap[off + 2] == 8'h0A) begin
                        ws_got_reply = 1;
                        break;
                    end
                end
            end
            if (ws_got_reply != 1)
                $fatal(1, "FAIL: WebSocket P9 CMD_VERSION did not return 0x0A");
        end
        #50000;

        // 4. Send 's' over UART to query SoC + I-Cache status
        $display("TB> Sending 's' command over UART...");
        send_uart_byte("s");
        wait (uart_stat_seen > 0);
        #200000;

        // 5. Boot defaults on the TF card, packed by `spi-flash-tool boot pack`.
        begin
            integer offset, fill_size;
            reg [7:0] fill_byte;
            reg [23:0] jedec;
            offset    = {manifest[11], manifest[10], manifest[9], manifest[8]};
            fill_byte = manifest[6];
            fill_size = {manifest[19], manifest[18], manifest[17], manifest[16]};
            // First recorded request: CHIPCONFIG, JEDEC ID in bytes 1-3 (glue
            // keeps the first byte in the low bits).
            jedec     = {manifest[43], manifest[42], manifest[41]};
            if (offset < 8 || fill_size < offset + img_len) $fatal(1, "test image layout");

            // a) Applied at power-on, alongside the network traffic above.
            $display("TB> Power-on boot defaults...");
            usb_wait_job("power-on apply");
            if (cfg_jedec_id !== jedec) $fatal(1, "JEDEC ID %h, expected %h", cfg_jedec_id, jedec);
            if (!spi_running) $fatal(1, "emulation not started at power-on");
            check_ddr_image(offset, 1'b0, "power-on apply");
            if (ram_byte(0) !== fill_byte || ram_byte(fill_size - 1) !== fill_byte)
                $fatal(1, "fill byte missing");

            // b) Save a different image over USB, to a new file.
            $display("TB> USB: STOP, load the inverted image, FWCALL save...");
            usb_send(8'h35); usb_expect(8'h01, "STOP");
            usb_ram_write(offset / 8, img_len, 1'b1);
            usb_send(8'h3F); usb_send(8'h02);
            usb_send(save_manifest_len[15:8]); usb_send(save_manifest_len[7:0]);
            for (int i = 0; i < save_manifest_len; i++) usb_send(save_manifest[i]);
            usb_expect(8'h01, "FWCALL save");
            usb_wait_job("save");

            // c) Clear DDR3 and apply the card again over USB.
            $display("TB> USB: clear the image, FWCALL apply...");
            usb_ram_write(offset / 8, img_len, 1'b0);
            usb_send(8'h3F); usb_send(8'h01); usb_send(8'h00); usb_send(8'h00);
            usb_expect(8'h01, "FWCALL apply");
            usb_wait_job("apply");
            check_ddr_image(offset, 1'b1, "apply after save");
            if (!spi_running) $fatal(1, "emulation not started by apply");
            $display("TB> TF card: %0d blocks read, %0d written", tf_blocks_read, tf_blocks_written);
        end

        // The firmware paints the stack at boot; untouched words remain.
        begin
            integer first, unused;
            first = -1;
            unused = 0;
            for (int i = 0; i < 4096; i++) begin
                if ({dut.sram3[i], dut.sram2[i], dut.sram1[i], dut.sram0[i]} == 32'h5354_414B) begin
                    if (first < 0) first = i;
                    unused++;
                end else if (first >= 0) begin
                    break;
                end
            end
            $display("TB> Stack: %0d bytes never used", unused * 4);
            if (unused * 4 < 1024) $fatal(1, "FAIL: less than 1 KiB of stack headroom");
        end

        if (uart_phy_seen > 0 && tx_arp_ok > 0 && tx_icmp_ok > 0 && tx_p9_ok == 2 && p9_exec_count == 2 && uart_stat_seen > 0) begin
            $display("PASS: RV32IM XIP + I-Cache + MDIO + smoltcp ARP/ICMP/HTTP/WS-P9 + UDP-P9-FastPath + UART + TF boot defaults all verified!");
            $finish(0);
        end else begin
            $fatal(1, "FAIL: phy=%0d arp=%0d icmp=%0d p9=%0d exec=%0d stat=%0d",
                   uart_phy_seen, tx_arp_ok, tx_icmp_ok, tx_p9_ok, p9_exec_count, uart_stat_seen);
        end
    end

    // Safety timeout
    initial begin
        #600_000_000; // 600 ms sim time
        $fatal(1, "TIMEOUT: boot=%0d phy=%0d arp=%0d icmp=%0d p9=%0d stat=%0d",
               uart_boot_seen, uart_phy_seen, tx_arp_ok, tx_icmp_ok, tx_p9_ok, uart_stat_seen);
    end
endmodule
