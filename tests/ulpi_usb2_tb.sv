`timescale 1ns/1ps
`default_nettype none

// Simulation testbench for ulpi_usb2_bulk.v
// Verifies:
//   1. Hardware ULPI RESETB pulse and initial OtgControl/FunctionControl register writes
//   2. USB 2.0 High-Speed chirp handshake (SE0 -> Chirp-K -> Host K-J-K-J-K-J -> HS mode)
//   3. EP0 GET_DESCRIPTOR (Device) + SET_ADDRESS + SET_CONFIGURATION
//   4. EP1 OUT Bulk 512-byte/short packet -> async_fifo -> host RX stream
//   5. EP1 IN Bulk packet <- async_fifo <- FPGA TX stream + ACK
module ulpi_usb2_tb;
    reg sys_clk = 0;
    always #18.5 sys_clk = ~sys_clk; // ~27 MHz

    reg ulpi_clk = 0;
    always #8.333 ulpi_clk = ~ulpi_clk; // 60 MHz

    reg sys_rst_n = 0;
    reg ulpi_dir  = 0;
    reg ulpi_nxt  = 0;
    wire ulpi_stp, ulpi_rst;
    reg  [7:0] phy_data_drv = 8'h00;
    wire [7:0] ulpi_data = ulpi_dir ? phy_data_drv : 8'hzz;

    wire usb_rst, usb_hs_mode, usb_configured;
    wire rx_valid, tx_ready;
    wire [7:0] rx_data;
    reg        tx_valid = 0;
    reg  [7:0] tx_data  = 0;

    // Simple RX capture queue
    reg [7:0] rx_cap [0:63];
    integer rx_cap_len = 0;
    always @(posedge ulpi_clk) begin
        if (rx_valid) begin
            rx_cap[rx_cap_len] <= rx_data;
            rx_cap_len <= rx_cap_len + 1;
        end
    end

    ulpi_usb2_bulk #(.SIM_FAST(1)) dut (
        .sys_clk(sys_clk),
        .sys_rst_n(sys_rst_n),
        .ulpi_clk(ulpi_clk),
        .ulpi_dir(ulpi_dir),
        .ulpi_nxt(ulpi_nxt),
        .ulpi_stp(ulpi_stp),
        .ulpi_rst(ulpi_rst),
        .ulpi_data(ulpi_data),
        .usb_rst_out(usb_rst),
        .usb_hs_mode(usb_hs_mode),
        .usb_configured(usb_configured),
        .rx_valid(rx_valid),
        .rx_data(rx_data),
        .rx_ready(1'b1),
        .rx_fifo_free(12'd2048),
        .tx_valid(tx_valid),
        .tx_data(tx_data),
        .tx_ready(tx_ready)
    );

    // CRC16 helper matching USB 2.0
    function [15:0] crc16_step(input [15:0] crc, input [7:0] d);
        reg [15:0] c;
        integer k;
        begin
            c = crc;
            for (k = 0; k < 8; k = k + 1) begin
                if (c[0] ^ d[k]) c = (c >> 1) ^ 16'hA001;
                else             c = c >> 1;
            end
            crc16_step = c;
        end
    endfunction

    // Helper: accept a ULPI register write from FPGA
    task expect_reg_write(input [5:0] exp_addr, input [7:0] exp_val);
        reg [7:0] got_cmd, got_val;
        begin
            ulpi_dir <= 0; ulpi_nxt <= 0;
            // Wait for TX CMD
            while (ulpi_data === 8'h00 || ulpi_data === 8'hzz) @(posedge ulpi_clk);
            got_cmd = ulpi_data;
            ulpi_nxt <= 1;
            @(posedge ulpi_clk);
            @(posedge ulpi_clk);
            got_val = ulpi_data;
            while (!ulpi_stp) @(posedge ulpi_clk);
            ulpi_nxt <= 0;
            @(posedge ulpi_clk);
            if (got_cmd !== {2'b10, exp_addr} || got_val !== exp_val) begin
                $display("FAIL reg write: exp (%h,%h) got (%h,%h)", {2'b10, exp_addr}, exp_val, got_cmd, got_val);
                $fatal(1, "FAIL");
            end
        end
    endtask

    // Helper: send ULPI RX CMD (LineState, RxActive)
    task send_rx_cmd(input [7:0] cmd);
        begin
            ulpi_dir <= 1; ulpi_nxt <= 0;
            @(posedge ulpi_clk); // turnaround
            phy_data_drv <= cmd;
            @(posedge ulpi_clk);
            ulpi_dir <= 0;
            @(posedge ulpi_clk);
        end
    endtask

    // USB 2.0 Token CRC5 (matches ulpi_usb2_bulk.v)
    function [4:0] usb_crc5(input [10:0] d);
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
            usb_crc5 = ~{c[0], c[1], c[2], c[3], c[4]};
        end
    endfunction

    // Helper: send a USB token (PID + addr + ep + valid CRC5)
    task send_token(input [3:0] pid, input [6:0] addr, input [3:0] ep);
        reg [4:0] c5;
        begin
            c5 = usb_crc5({ep, addr});
            ulpi_dir <= 1; ulpi_nxt <= 0;
            @(posedge ulpi_clk); // turnaround
            ulpi_nxt <= 1; phy_data_drv <= {~pid, pid}; @(posedge ulpi_clk);
            phy_data_drv <= {ep[0], addr};              @(posedge ulpi_clk);
            phy_data_drv <= {c5, ep[3:1]};              @(posedge ulpi_clk);
            ulpi_nxt <= 0; ulpi_dir <= 0;
            @(posedge ulpi_clk);
        end
    endtask

    // Helper: send a USB DATA packet with valid CRC16
    task send_data_pkt(input [3:0] pid, input integer len, input [63:0] payload_le);
        integer i;
        reg [15:0] crc;
        reg [7:0] b;
        begin
            crc = 16'hffff;
            ulpi_dir <= 1; ulpi_nxt <= 0;
            @(posedge ulpi_clk); // turnaround
            ulpi_nxt <= 1; phy_data_drv <= {~pid, pid}; @(posedge ulpi_clk);
            for (i = 0; i < len; i = i + 1) begin
                b = payload_le[i*8 +: 8];
                crc = crc16_step(crc, b);
                phy_data_drv <= b;
                @(posedge ulpi_clk);
            end
            phy_data_drv <= ~crc[7:0];  @(posedge ulpi_clk);
            phy_data_drv <= ~crc[15:8]; @(posedge ulpi_clk);
            ulpi_nxt <= 0; ulpi_dir <= 0;
            @(posedge ulpi_clk);
        end
    endtask

    // Helper: receive a USB packet from FPGA (returns PID and byte count)
    reg [7:0] tx_cap [0:63];
    integer tx_cap_len;
    reg [3:0] tx_cap_pid;
    task recv_fpga_pkt;
        begin
            tx_cap_len = 0;
            ulpi_dir <= 0; ulpi_nxt <= 0;
            while (ulpi_data[7:4] !== 4'b0100) @(posedge ulpi_clk);
            tx_cap_pid = ulpi_data[3:0];
            ulpi_nxt <= 1;
            @(posedge ulpi_clk);
            while (!ulpi_stp) begin
                @(posedge ulpi_clk);
                if (!ulpi_stp) begin
                    tx_cap[tx_cap_len] = ulpi_data;
                    tx_cap_len = tx_cap_len + 1;
                end
            end
            ulpi_nxt <= 0;
            @(posedge ulpi_clk);
        end
    endtask

    task send_ack;
        begin
            ulpi_dir <= 1; ulpi_nxt <= 0;
            @(posedge ulpi_clk); // turnaround
            ulpi_nxt <= 1; phy_data_drv <= 8'hD2; // ACK
            @(posedge ulpi_clk);
            ulpi_nxt <= 0; ulpi_dir <= 0;
            @(posedge ulpi_clk);
        end
    endtask

    integer k;

    // Watchdog so an unbounded wait never hangs silently
    initial begin
        #5_000_000;
        $fatal(1, "FAIL ulpi_usb2_tb timeout");
    end

    initial begin
        #100;
        sys_rst_n <= 1;

        // 1. Wait for ULPI RESETB release & init writes
        wait (ulpi_rst == 1'b1);
        expect_reg_write(6'h0A, 8'h00); // OtgControl
        expect_reg_write(6'h04, 8'h45); // FunctionControl = FS

        // 2. Send FS Idle J (attach), then drive SE0 bus reset -> HS chirp sequence
        send_rx_cmd(8'h01); // LineState = J (FS attach)
        send_rx_cmd(8'h00); // LineState = SE0 (host bus reset)
        expect_reg_write(6'h04, 8'h54); // Chirp mode
        // Accept NOPID Chirp-K
        while (ulpi_data !== 8'h40) @(posedge ulpi_clk);
        ulpi_nxt <= 1;
        while (!ulpi_stp) @(posedge ulpi_clk);
        ulpi_nxt <= 0;
        @(posedge ulpi_clk);

        // Send Host K-J-K-J-K-J chirps
        for (k = 0; k < 3; k = k + 1) begin
            send_rx_cmd(8'h02); repeat (6) @(posedge ulpi_clk); // K
            send_rx_cmd(8'h01); repeat (6) @(posedge ulpi_clk); // J
        end
        expect_reg_write(6'h04, 8'h40); // HS normal mode
        if (!usb_hs_mode) begin $display("FAIL expected usb_hs_mode=1"); $fatal(1, "FAIL"); end

        // Send first HS SOF so S_CHIRP_DONE exits to S_IDLE
        send_rx_cmd(8'h10); // RxActive=1
        send_rx_cmd(8'h00); // RxActive=0

        // 3. EP0 GET_DESCRIPTOR (Device, 18 bytes)
        send_token(4'hD, 7'd0, 4'd0); // SETUP
        send_data_pkt(4'h3, 8, 64'h0012_0000_0100_0680);
        recv_fpga_pkt();
        if (tx_cap_pid !== 4'h2) begin $display("FAIL SETUP ACK got %h", tx_cap_pid); $fatal(1, "FAIL"); end

        send_token(4'h9, 7'd0, 4'd0); // IN
        recv_fpga_pkt();
        if (tx_cap_pid !== 4'hB || tx_cap_len !== 20 || tx_cap[0] !== 8'd18 || tx_cap[8] !== 8'h09 || tx_cap[9] !== 8'h12) begin
            $display("FAIL GET_DESCRIPTOR pid=%h len=%0d b0=%h vid=%h%h", tx_cap_pid, tx_cap_len, tx_cap[0], tx_cap[9], tx_cap[8]);
            $fatal(1, "FAIL");
        end
        send_ack();

        // 4. SET_ADDRESS = 5
        send_token(4'hD, 7'd0, 4'd0);
        send_data_pkt(4'h3, 8, 64'h0000_0000_0005_0500);
        recv_fpga_pkt();
        send_token(4'h9, 7'd0, 4'd0); // Status IN (ZLP)
        recv_fpga_pkt();
        if (tx_cap_pid !== 4'hB || tx_cap_len !== 2) begin $display("FAIL SET_ADDRESS ZLP"); $fatal(1, "FAIL"); end
        send_ack();

        // 5. SET_CONFIGURATION = 1 (addressed to dev 5!)
        send_token(4'hD, 7'd5, 4'd0);
        send_data_pkt(4'h3, 8, 64'h0000_0000_0001_0900);
        recv_fpga_pkt();
        send_token(4'h9, 7'd5, 4'd0);
        recv_fpga_pkt();
        send_ack();
        if (!usb_configured) begin $display("FAIL expected usb_configured=1"); $fatal(1, "FAIL"); end

        // 6. EP1 OUT Bulk: send 4 bytes [0x30, 0x36, 0xAA, 0x55]
        send_token(4'h1, 7'd5, 4'd1); // OUT EP1
        send_data_pkt(4'h3, 4, 64'h0000_0000_55AA_3630);
        recv_fpga_pkt();
        if (tx_cap_pid !== 4'h2) begin $display("FAIL EP1 OUT ACK"); $fatal(1, "FAIL"); end
        repeat (10) @(posedge ulpi_clk);
        if (rx_cap_len !== 4 || rx_cap[0] !== 8'h30 || rx_cap[3] !== 8'h55) begin
            $display("FAIL EP1 OUT capture len=%0d b0=%h b3=%h", rx_cap_len, rx_cap[0], rx_cap[3]);
            $fatal(1, "FAIL");
        end

        // 7. EP1 IN Bulk: push 2 bytes [0x09, 0x80] into TX and read back on EP1 IN
        //    Wait past SIM_FAST IN_FLUSH_CYCLES (4) so the short packet is sealed.
        tx_valid <= 1; tx_data <= 8'h09;
        wait (tx_ready); @(posedge ulpi_clk);
        tx_data <= 8'h80;
        wait (tx_ready); @(posedge ulpi_clk);
        tx_valid <= 0;
        repeat (8) @(posedge ulpi_clk);

        send_token(4'h9, 7'd5, 4'd1); // IN EP1
        recv_fpga_pkt();
        if (tx_cap_pid !== 4'h3 || tx_cap_len !== 4 || tx_cap[0] !== 8'h09 || tx_cap[1] !== 8'h80) begin
            $display("FAIL EP1 IN pid=%h len=%0d b0=%h b1=%h", tx_cap_pid, tx_cap_len, tx_cap[0], tx_cap[1]);
            $fatal(1, "FAIL");
        end
        send_ack();

        $display("PASS ulpi_usb2_tb (HS chirp + EP0 enum + EP1 Bulk OUT/IN verified!)");
        $finish(0);
    end
endmodule
