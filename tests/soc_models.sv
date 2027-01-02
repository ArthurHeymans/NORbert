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
