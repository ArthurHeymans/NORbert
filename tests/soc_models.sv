// What the Tang Primer 20K's firmware finds on the board, for its simulations.
`timescale 1ns/1ps
`default_nettype none

// SPI NOR flash, read with opcode 0x03. The bench fills `mem`; the rest of the
// chip is erased.
module flash_rom #(
    parameter [23:0]  BASE  = 24'h20_0000,
    parameter integer BYTES = 131072
) (
    input  wire flash_cs_n, flash_clk, flash_mosi,
    output reg  flash_miso = 1'b1
);
    reg [7:0] mem [0:BYTES-1];

    reg [5:0]  f_bit = 6'd0;
    reg [31:0] f_cmd_addr = 32'd0;
    reg [23:0] f_base_addr = 24'd0;
    reg [23:0] f_byte_idx = 24'd0;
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
                f_base_addr <= {f_cmd_addr[22:0], flash_mosi} - BASE;
            end else begin
                f_bit <= f_bit + 6'd1;
            end
        end
    end

    wire [31:0] f_addr = 32'(f_base_addr) + 32'(f_byte_idx);
    always @(negedge flash_clk or posedge flash_cs_n) begin
        if (flash_cs_n) begin
            flash_miso <= 1'b1;
            f_out_bit  <= 3'd7;
            f_byte_idx <= 24'd0;
        end else if (f_reading) begin
            flash_miso <= f_addr < BYTES ? mem[f_addr][f_out_bit] : 1'b1;
            if (f_out_bit == 3'd0) begin
                f_out_bit  <= 3'd7;
                f_byte_idx <= f_byte_idx + 24'd1;
            end else begin
                f_out_bit <= f_out_bit - 3'd1;
            end
        end
    end
endmodule

// RTL8201F at MDIO address 1, with a 100 Mbit full duplex link.
module mdio_phy(
    input wire eth_mdc,
    inout wire eth_mdio
);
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
endmodule

// An SDHC card in SPI mode: the file named by +card, or an empty slot without
// one. Only what embedded-sdmmc uses, and without checksums.
module tf_card (
    input  wire tf_clk, tf_mosi, tf_cs_n,
    output wire tf_miso, tf_det_n
);
    integer file = 0, sectors = 0;
    assign tf_det_n = file == 0;
    initial begin
        string name;
        if ($value$plusargs("card=%s", name)) begin
            file = $fopen(name, "r+b");
            if (file == 0) $fatal(1, "cannot open %s", name);
            void'($fseek(file, 0, 2));
            sectors = $ftell(file) / 512;
            if (sectors == 0 || sectors % 1024 != 0) $fatal(1, "a card has a multiple of 512 KiB");
        end
    end

    reg [7:0] replies [$];
    reg [7:0] shift_in = 8'hff, shift_out = 8'hff;
    reg [2:0] bits = 0;
    reg       byte_over = 0;
    reg [7:0] command [0:5];
    integer   received = 0;     // Bytes of `command`
    reg       idle = 1, application = 0;
    integer   writing = -1;     // To this sector
    integer   written = -1;     // Bytes of it, -1 before the start token
    reg [7:0] block [0:511];
    assign tf_miso = shift_out[7];

    task automatic reply(input [39:0] bytes, input integer count);
        for (int i = count - 1; i >= 0; i--) replies.push_back(bytes[i*8 +: 8]);
    endtask

    task automatic reply_block(input integer count);
        reply(40'hfffe, 2);
        for (int i = 0; i < count; i++) replies.push_back(block[i]);
        reply(40'hffff, 2);
    endtask

    task automatic seek(input integer sector);
        if (sector < 0 || sector >= sectors) $fatal(1, "TF card: sector %0d of %0d", sector, sectors);
        void'($fseek(file, sector * 512, 0));
    endtask

    task automatic execute;
        reg [5:0]  index;
        reg [31:0] argument;
        reg [7:0]  r1;
        index    = command[0][5:0];
        argument = {command[1], command[2], command[3], command[4]};
        if (index == 0) idle = 1;
        if (application && index == 41) idle = 0;
        r1 = {7'b0, idle};
        reply(40'hff, 1);
        if (application && index != 41) $fatal(1, "TF card: unexpected ACMD%0d", index);
        application = index == 55;
        case (index)
            0, 41, 55, 59: reply(40'(r1), 1);
            8:  reply({r1, 32'h1aa}, 5);
            58: reply({r1, 32'hc0ff8000}, 5);
            13: reply(40'(r1) << 8, 2);
            9: begin
                // CSD version 2: capacity in 512 KiB less one
                for (int i = 0; i < 16; i++) block[i] = 0;
                block[0] = 8'h40;
                block[5] = 8'h59;
                {block[7], block[8], block[9]} = 24'(sectors / 1024 - 1);
                reply(40'(r1), 1);
                reply_block(16);
            end
            17: begin
                seek(argument);
                if ($fread(block, file) != 512) $fatal(1, "TF card: cannot read");
                reply(40'(r1), 1);
                reply_block(512);
            end
            24: begin
                reply(40'(r1), 1);
                writing = argument;
                written = -1;
            end
            default: $fatal(1, "TF card: unsupported CMD%0d", index);
        endcase
    endtask

    task automatic take(input [7:0] data);
        if (writing >= 0) begin
            if (written >= 0) begin
                if (written < 512) block[written] = data;
                written++;
                if (written == 514) begin
                    seek(writing);
                    for (int i = 0; i < 512; i++) $fwrite(file, "%c", block[i]);
                    $fflush(file);
                    writing = -1;
                    reply(40'h05_00_00, 3); // Accepted, then busy for a while
                end
            end else if (data == 8'hfe) written = 0;
        end else if (received != 0 || data[7:6] == 2'b01) begin
            command[received] = data;
            received = received == 5 ? 0 : received + 1;
            if (received == 0) execute();
        end
    endtask

    // Mode 0: sampled on the rising edge, changes on the falling one
    always @(posedge tf_clk or posedge tf_cs_n) begin
        if (tf_cs_n) bits = 0;
        else begin
            shift_in = {shift_in[6:0], tf_mosi};
            bits++;
            byte_over = bits == 0;
            if (byte_over) take(shift_in);
        end
    end
    always @(negedge tf_clk) begin
        if (!byte_over) shift_out = {shift_out[6:0], 1'b1};
        else shift_out = replies.size() != 0 ? replies.pop_front() : 8'hff;
    end
endmodule
