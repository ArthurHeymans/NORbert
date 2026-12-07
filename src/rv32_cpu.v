/*
 * Compact RV32IM Multi-Cycle RISC-V CPU Core
 *
 * Designed for low LUT footprint and high Fmax (~100 MHz on Gowin GW2A-18C).
 * Features:
 *   - Full RV32I base integer instruction set (including FENCE.I icache flush)
 *   - Full RV32M multiply/divide extension (32-cycle iterative unit)
 *   - Read-only CSRs: mcycle (0xB00/0xC00), mcycleh (0xB80/0xC80), mhartid (0xF14)
 *   - Split instruction fetch (ibus) and data (dbus) valid/ready interfaces
 */
`default_nettype none

module rv32_cpu #(
    parameter [31:0]  RESET_PC     = 32'h0000_0000,
    parameter integer ENABLE_TRAPS = 1
) (
    input  wire        clk,
    input  wire        reset,

    // Instruction fetch bus (word-aligned)
    output reg         ibus_valid,
    input  wire        ibus_ready,
    output wire [31:0] ibus_addr,
    input  wire [31:0] ibus_rdata,
    output reg         icache_flush,

    // Data bus (word-aligned address with byte write strobes)
    output reg         dbus_valid,
    input  wire        dbus_ready,
    output reg  [3:0]  dbus_wstrb,
    output reg  [31:0] dbus_addr,
    output reg  [31:0] dbus_wdata,
    input  wire [31:0] dbus_rdata
`ifdef RISCV_FORMAL
    ,
    output reg         rvfi_valid,
    output reg  [63:0] rvfi_order,
    output reg  [31:0] rvfi_insn,
    output reg         rvfi_trap,
    output reg         rvfi_halt,
    output reg         rvfi_intr,
    output reg  [1:0]  rvfi_mode,
    output reg  [1:0]  rvfi_ixl,
    output reg  [4:0]  rvfi_rs1_addr,
    output reg  [4:0]  rvfi_rs2_addr,
    output reg  [31:0] rvfi_rs1_rdata,
    output reg  [31:0] rvfi_rs2_rdata,
    output reg  [4:0]  rvfi_rd_addr,
    output reg  [31:0] rvfi_rd_wdata,
    output reg  [31:0] rvfi_pc_rdata,
    output reg  [31:0] rvfi_pc_wdata,
    output reg  [31:0] rvfi_mem_addr,
    output reg  [3:0]  rvfi_mem_rmask,
    output reg  [3:0]  rvfi_mem_wmask,
    output reg  [31:0] rvfi_mem_rdata,
    output reg  [31:0] rvfi_mem_wdata
`endif
);
    // -------------------------------------------------------------------------
    // Register file (2 mirrored SDP BSRAMs for rs1 & rs2, x0 masked to 0)
    // -------------------------------------------------------------------------
    reg [31:0] regs_a [0:31];
    reg [31:0] regs_b [0:31];
    reg [31:0] reg_q1;
    reg [31:0] reg_q2;

    wire       rf_we    = (state == S_WB) && wb_en && (rd != 5'd0);
    wire [4:0] rf_raddr1 = (state == S_FETCH) ? ibus_rdata[19:15] : ir[19:15];
    wire [4:0] rf_raddr2 = (state == S_FETCH) ? ibus_rdata[24:20] : ir[24:20];

    always @(posedge clk) begin
`ifdef RISCV_FORMAL
        if (reset) begin: rf_formal_rst
            integer i;
            for (i = 0; i < 32; i = i + 1) begin
                regs_a[i] <= 32'd0;
                regs_b[i] <= 32'd0;
            end
        end else
`endif
        if (rf_we) begin
            regs_a[rd] <= wb_data;
            regs_b[rd] <= wb_data;
        end
        reg_q1 <= regs_a[rf_raddr1];
        reg_q2 <= regs_b[rf_raddr2];
    end

    // -------------------------------------------------------------------------
    // Cycle counter (64-bit) & Minimal M-Mode Trap CSRs
    // -------------------------------------------------------------------------
    reg [63:0] mcycle;
    always @(posedge clk) begin
        if (reset)
            mcycle <= 64'd0;
        else
            mcycle <= mcycle + 64'd1;
    end

    reg        mstatus_mie;
    reg        mstatus_mpie;
    reg [31:0] mtvec;
    reg [31:0] mscratch;
    reg [31:0] mepc;
    reg [31:0] mcause;
    reg [31:0] mtval;
    reg        trap_taken;

    // -------------------------------------------------------------------------
    // CPU FSM states
    // -------------------------------------------------------------------------
    localparam [2:0] S_FETCH  = 3'd0;
    localparam [2:0] S_DECODE = 3'd1;
    localparam [2:0] S_EXEC   = 3'd2;
    localparam [2:0] S_MEM    = 3'd3;
    localparam [2:0] S_MULDIV = 3'd4;
    localparam [2:0] S_WB     = 3'd5;

    reg [2:0]  state;
    reg [31:0] pc;
    reg [31:0] ir;
    reg [31:0] rs1_val;
    reg [31:0] rs2_val;
    reg [31:0] wb_data;
    reg        wb_en;
    reg [31:0] next_pc;

    assign ibus_addr = pc;

    // -------------------------------------------------------------------------
    // Instruction decode fields
    // -------------------------------------------------------------------------
    wire [6:0]  opcode = ir[6:0];
    wire [4:0]  rd     = ir[11:7];
    wire [2:0]  funct3 = ir[14:12];
    wire [4:0]  rs1    = ir[19:15];
    wire [4:0]  rs2    = ir[24:20];
    wire [6:0]  funct7 = ir[31:25];
    wire [11:0] csr_id = ir[31:20];

    wire [31:0] imm_i = {{20{ir[31]}}, ir[31:20]};
    wire [31:0] imm_s = {{20{ir[31]}}, ir[31:25], ir[11:7]};
    wire [31:0] imm_b = {{19{ir[31]}}, ir[31], ir[7], ir[30:25], ir[11:8], 1'b0};
    wire [31:0] imm_u = {ir[31:12], 12'd0};
    wire [31:0] imm_j = {{11{ir[31]}}, ir[31], ir[19:12], ir[20], ir[30:21], 1'b0};

    localparam [6:0] OP_LUI    = 7'b0110111;
    localparam [6:0] OP_AUIPC  = 7'b0010111;
    localparam [6:0] OP_JAL    = 7'b1101111;
    localparam [6:0] OP_JALR   = 7'b1100111;
    localparam [6:0] OP_BRANCH = 7'b1100011;
    localparam [6:0] OP_LOAD   = 7'b0000011;
    localparam [6:0] OP_STORE  = 7'b0100011;
    localparam [6:0] OP_ALUI   = 7'b0010011;
    localparam [6:0] OP_ALU    = 7'b0110011;
    localparam [6:0] OP_FENCE  = 7'b0001111;
    localparam [6:0] OP_SYSTEM = 7'b1110011;

    // -------------------------------------------------------------------------
    // Combinational ALU & branch comparator
    // -------------------------------------------------------------------------
    wire        is_alu_imm = (opcode == OP_ALUI);
    wire [31:0] alu_b      = is_alu_imm ? imm_i : rs2_val;
    wire [4:0]  shamt      = alu_b[4:0];
    wire        alu_sub    = (!is_alu_imm && funct7[5]);
    wire        alu_sra    = funct7[5];

    wire [31:0] add_res    = alu_sub ? (rs1_val - alu_b) : (rs1_val + alu_b);
    wire signed [31:0] sra_res = $signed(rs1_val) >>> shamt;
    wire        lt_signed  = ($signed(rs1_val) < $signed(alu_b));
    wire        lt_unsign  = (rs1_val < alu_b);
    wire        eq_cmp     = (rs1_val == rs2_val);

    reg [31:0] alu_out;
    always @* begin
        case (funct3)
            3'b000: alu_out = add_res;
            3'b001: alu_out = rs1_val << shamt;
            3'b010: alu_out = {31'd0, lt_signed};
            3'b011: alu_out = {31'd0, lt_unsign};
            3'b100: alu_out = rs1_val ^ alu_b;
            3'b101: alu_out = alu_sra ? sra_res : (rs1_val >> shamt);
            3'b110: alu_out = rs1_val | alu_b;
            3'b111: alu_out = rs1_val & alu_b;
        endcase
    end

    reg branch_taken;
    always @* begin
        case (funct3)
            3'b000: branch_taken = eq_cmp;
            3'b001: branch_taken = !eq_cmp;
            3'b100: branch_taken = ($signed(rs1_val) < $signed(rs2_val));
            3'b101: branch_taken = !($signed(rs1_val) < $signed(rs2_val));
            3'b110: branch_taken = (rs1_val < rs2_val);
            3'b111: branch_taken = !(rs1_val < rs2_val);
            default: branch_taken = 1'b0;
        endcase
    end

    // Effective load/store address
    wire [31:0] lsu_addr = rs1_val + ((opcode == OP_STORE) ? imm_s : imm_i);

    // Load data extraction
    reg [31:0] load_data;
    reg [7:0]  load_byte;
    reg [15:0] load_half;
    always @* begin
        case (dbus_addr[1:0])
            2'b00: load_byte = dbus_rdata[7:0];
            2'b01: load_byte = dbus_rdata[15:8];
            2'b10: load_byte = dbus_rdata[23:16];
            2'b11: load_byte = dbus_rdata[31:24];
        endcase
        load_half = dbus_addr[1] ? dbus_rdata[31:16] : dbus_rdata[15:0];
        case (funct3)
            3'b000: load_data = {{24{load_byte[7]}}, load_byte};
            3'b001: load_data = {{16{load_half[15]}}, load_half};
            3'b010: load_data = dbus_rdata;
            3'b100: load_data = {24'd0, load_byte};
            3'b101: load_data = {16'd0, load_half};
            default: load_data = dbus_rdata;
        endcase
    end

    // CSR read mux & Zicsr write value
    wire [31:0] mstatus_val = {19'd0, 2'b11, 3'd0, mstatus_mpie, 3'd0, mstatus_mie, 3'd0};
    reg         csr_valid;
    reg  [31:0] csr_rdata;
    always @* begin
        csr_valid = 1'b1;
        case (csr_id)
            12'h300:          csr_rdata = (ENABLE_TRAPS != 0) ? mstatus_val : 32'd0;
            12'h301:          csr_rdata = (ENABLE_TRAPS != 0) ? 32'h4000_1100 : 32'd0; // RV32IM
            12'h305:          csr_rdata = (ENABLE_TRAPS != 0) ? mtvec : 32'd0;
            12'h340:          csr_rdata = (ENABLE_TRAPS != 0) ? mscratch : 32'd0;
            12'h341:          csr_rdata = (ENABLE_TRAPS != 0) ? mepc : 32'd0;
            12'h342:          csr_rdata = (ENABLE_TRAPS != 0) ? mcause : 32'd0;
            12'h343:          csr_rdata = (ENABLE_TRAPS != 0) ? mtval : 32'd0;
            12'hB00, 12'hC00: csr_rdata = mcycle[31:0];
            12'hB80, 12'hC80: csr_rdata = mcycle[63:32];
            12'hF14:          csr_rdata = 32'd0; // mhartid
            default: begin
                csr_valid = 1'b0;
                csr_rdata = 32'd0;
            end
        endcase
    end

    wire [31:0] csr_operand  = funct3[2] ? {27'd0, rs1} : rs1_val;
    wire        csr_do_write = (ENABLE_TRAPS != 0) && ((funct3[1:0] == 2'b01) || (rs1 != 5'd0));
    wire        csr_illegal  = (ENABLE_TRAPS != 0) && (!csr_valid || (csr_do_write && (csr_id[11:10] == 2'b11)));
    wire        alui_illegal = (ENABLE_TRAPS != 0) &&
                               ((funct3 == 3'b001 && funct7 != 7'b0000000) ||
                                (funct3 == 3'b101 && funct7 != 7'b0000000 && funct7 != 7'b0100000));
    wire        alu_illegal  = (ENABLE_TRAPS != 0) && !is_muldiv &&
                               !((funct7 == 7'b0000000) ||
                                 (funct7 == 7'b0100000 && (funct3 == 3'b000 || funct3 == 3'b101)));
    reg  [31:0] csr_wval;
    always @* begin
        case (funct3[1:0])
            2'b01:   csr_wval = csr_operand;
            2'b10:   csr_wval = csr_rdata | csr_operand;
            2'b11:   csr_wval = csr_rdata & ~csr_operand;
            default: csr_wval = csr_rdata;
        endcase
    end

    // Target address & alignment checks (stripped at synth when ENABLE_TRAPS == 0)
    wire [31:0] jal_target    = pc + imm_j;
    wire [31:0] jalr_target   = (rs1_val + imm_i) & 32'hFFFF_FFFE;
    wire [31:0] branch_target = pc + imm_b;
    wire        jal_misalign    = (ENABLE_TRAPS != 0) && jal_target[1];
    wire        jalr_misalign   = (ENABLE_TRAPS != 0) && jalr_target[1];
    wire        branch_misalign = (ENABLE_TRAPS != 0) && branch_target[1];
    wire        load_misalign   = (ENABLE_TRAPS != 0) &&
                                  (((funct3 == 3'b001 || funct3 == 3'b101) && lsu_addr[0]) ||
                                   ((funct3 == 3'b010) && (lsu_addr[1:0] != 2'b00)));
    wire        store_misalign  = (ENABLE_TRAPS != 0) &&
                                  (((funct3 == 3'b001) && lsu_addr[0]) ||
                                   ((funct3 == 3'b010) && (lsu_addr[1:0] != 2'b00)));

    // -------------------------------------------------------------------------
    // RV32M Iterative Multiply / Divide Unit (32 cycles)
    // -------------------------------------------------------------------------
    reg        md_is_div;
    reg        md_neg_result;
    reg        md_neg_rem;
    reg        md_div_zero;
    reg        md_overflow;
    reg [5:0]  md_cnt;
    reg [63:0] md_acc;    // MUL: product[63:0]; DIV: {rem[31:0], quot[31:0]}
    reg [31:0] md_op_a;   // MUL: multiplicand; DIV: divisor
    reg [31:0] md_op_b;   // MUL: multiplier

    wire md_a_signed = (funct3 == 3'b001) || (funct3 == 3'b010) || (funct3 == 3'b100) || (funct3 == 3'b110);
    wire md_b_signed = (funct3 == 3'b001) || (funct3 == 3'b100) || (funct3 == 3'b110);
    wire [31:0] md_abs_a = (md_a_signed && rs1_val[31]) ? (~rs1_val + 32'd1) : rs1_val;
    wire [31:0] md_abs_b = (md_b_signed && rs2_val[31]) ? (~rs2_val + 32'd1) : rs2_val;

    // -------------------------------------------------------------------------
    // Main FSM
    // -------------------------------------------------------------------------
    wire [31:0] pc_plus_4 = pc + 32'd4;
    wire        is_muldiv = (opcode == OP_ALU) && (funct7 == 7'b0000001);

    // Combinational next step for restoring division & signed multiply negation
    wire [63:0] div_shifted = {md_acc[62:0], 1'b0};
    wire [32:0] div_try = md_acc[63:31] - {1'b0, md_op_a};
    wire [63:0] md_neg_prod = ~md_acc + 64'd1;

    always @(posedge clk) begin
        icache_flush <= 1'b0;

        if (reset) begin
            state        <= S_FETCH;
            pc           <= RESET_PC;
            ir           <= 32'h0000_0013; // NOP
            ibus_valid   <= 1'b1;
            dbus_valid   <= 1'b0;
            dbus_wstrb   <= 4'b0000;
            dbus_addr    <= 32'd0;
            dbus_wdata   <= 32'd0;
            wb_en        <= 1'b0;
            wb_data      <= 32'd0;
            next_pc      <= RESET_PC;
            md_cnt       <= 6'd0;
            mstatus_mie  <= 1'b0;
            mstatus_mpie <= 1'b0;
            mtvec        <= 32'd0;
            mscratch     <= 32'd0;
            mepc         <= 32'd0;
            mcause       <= 32'd0;
            mtval        <= 32'd0;
            trap_taken   <= 1'b0;
        end else begin
            case (state)
                // -------------------------------------------------------------
                S_FETCH: begin
                    if (ibus_valid && ibus_ready) begin
                        ir         <= ibus_rdata;
                        ibus_valid <= 1'b0;
                        state      <= S_DECODE;
                    end else begin
                        ibus_valid <= 1'b1;
                    end
                end

                // -------------------------------------------------------------
                S_DECODE: begin
                    rs1_val <= (rs1 == 5'd0) ? 32'd0 : reg_q1;
                    rs2_val <= (rs2 == 5'd0) ? 32'd0 : reg_q2;
                    state   <= S_EXEC;
                end

                // -------------------------------------------------------------
                S_EXEC: begin
                    wb_en      <= 1'b0;
                    trap_taken <= 1'b0;
                    next_pc    <= pc_plus_4;

                    case (opcode)
                        OP_LUI: begin
                            wb_data <= imm_u;
                            wb_en   <= 1'b1;
                            state   <= S_WB;
                        end

                        OP_AUIPC: begin
                            wb_data <= pc + imm_u;
                            wb_en   <= 1'b1;
                            state   <= S_WB;
                        end

                        OP_JAL: begin
                            if (jal_misalign) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd0; // Instruction address misaligned
                                mtval        <= jal_target;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else begin
                                wb_data <= pc_plus_4;
                                wb_en   <= 1'b1;
                                next_pc <= jal_target;
                            end
                            state <= S_WB;
                        end

                        OP_JALR: begin
                            if ((ENABLE_TRAPS != 0) && funct3 != 3'b000) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2; // Illegal instruction
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else if (jalr_misalign) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd0; // Instruction address misaligned
                                mtval        <= jalr_target;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else begin
                                wb_data <= pc_plus_4;
                                wb_en   <= 1'b1;
                                next_pc <= jalr_target;
                            end
                            state <= S_WB;
                        end

                        OP_BRANCH: begin
                            if ((ENABLE_TRAPS != 0) && (funct3 == 3'b010 || funct3 == 3'b011)) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2; // Illegal instruction
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else if (branch_taken) begin
                                if (branch_misalign) begin
                                    trap_taken   <= 1'b1;
                                    mepc         <= pc;
                                    mcause       <= 32'd0; // Instruction address misaligned
                                    mtval        <= branch_target;
                                    mstatus_mpie <= mstatus_mie;
                                    mstatus_mie  <= 1'b0;
                                    next_pc      <= mtvec;
                                end else begin
                                    next_pc <= branch_target;
                                end
                            end
                            state <= S_WB;
                        end

                        OP_LOAD: begin
                            if ((ENABLE_TRAPS != 0) && (funct3 == 3'b011 || funct3 == 3'b110 || funct3 == 3'b111)) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2; // Illegal instruction
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                                state        <= S_WB;
                            end else if (load_misalign) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd4; // Load address misaligned
                                mtval        <= lsu_addr;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                                state        <= S_WB;
                            end else begin
                                dbus_valid <= 1'b1;
                                dbus_wstrb <= 4'b0000;
                                dbus_addr  <= lsu_addr;
                                state      <= S_MEM;
                            end
                        end

                        OP_STORE: begin
                            if ((ENABLE_TRAPS != 0) && (funct3[2] || funct3 == 3'b011)) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2; // Illegal instruction
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                                state        <= S_WB;
                            end else if (store_misalign) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd6; // Store/AMO address misaligned
                                mtval        <= lsu_addr;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                                state        <= S_WB;
                            end else begin
                                dbus_valid <= 1'b1;
                                dbus_addr  <= lsu_addr;
                                case (funct3)
                                    3'b000: begin // SB
                                        dbus_wdata <= {4{rs2_val[7:0]}};
                                        dbus_wstrb <= 4'b0001 << lsu_addr[1:0];
                                    end
                                    3'b001: begin // SH
                                        dbus_wdata <= {2{rs2_val[15:0]}};
                                        dbus_wstrb <= lsu_addr[1] ? 4'b1100 : 4'b0011;
                                    end
                                    default: begin // SW
                                        dbus_wdata <= rs2_val;
                                        dbus_wstrb <= 4'b1111;
                                    end
                                endcase
                                state <= S_MEM;
                            end
                        end

                        OP_ALUI: begin
                            if (alui_illegal) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2;
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else begin
                                wb_data <= alu_out;
                                wb_en   <= 1'b1;
                            end
                            state <= S_WB;
                        end

                        OP_ALU: begin
                            if (alu_illegal) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2;
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                                state        <= S_WB;
                            end else if (is_muldiv) begin
                                md_is_div     <= funct3[2];
                                md_cnt        <= 6'd32;
                                md_div_zero   <= (rs2_val == 32'd0);
                                md_overflow   <= (rs1_val == 32'h8000_0000) && (rs2_val == 32'hFFFF_FFFF) && !funct3[0];
                                md_neg_result <= (md_a_signed && rs1_val[31]) ^ (md_b_signed && rs2_val[31]);
                                md_neg_rem    <= (md_a_signed && rs1_val[31]);
                                if (funct3[2]) begin
                                    // DIV/DIVU/REM/REMU
                                    md_acc  <= {32'd0, md_abs_a};
                                    md_op_a <= md_abs_b;
                                end else begin
                                    // MUL/MULH/MULHSU/MULHU
                                    md_acc  <= 64'd0;
                                    md_op_a <= md_abs_a;
                                    md_op_b <= md_abs_b;
                                end
                                state <= S_MULDIV;
                            end else begin
                                wb_data <= alu_out;
                                wb_en   <= 1'b1;
                                state   <= S_WB;
                            end
                        end

                        OP_FENCE: begin
                            if (funct3 == 3'b001)
                                icache_flush <= 1'b1;
                            state <= S_WB;
                        end

                        OP_SYSTEM: begin
                            if (funct3 == 3'b000) begin
                                if (ENABLE_TRAPS != 0) begin
                                    if (ir == 32'h0000_0073) begin // ECALL
                                        trap_taken   <= 1'b1;
                                        mepc         <= pc;
                                        mcause       <= 32'd11;
                                        mtval        <= 32'd0;
                                        mstatus_mpie <= mstatus_mie;
                                        mstatus_mie  <= 1'b0;
                                        next_pc      <= mtvec;
                                    end else if (ir == 32'h0010_0073) begin // EBREAK
                                        trap_taken   <= 1'b1;
                                        mepc         <= pc;
                                        mcause       <= 32'd3;
                                        mtval        <= pc;
                                        mstatus_mpie <= mstatus_mie;
                                        mstatus_mie  <= 1'b0;
                                        next_pc      <= mtvec;
                                    end else if (ir == 32'h3020_0073) begin // MRET
                                        mstatus_mie  <= mstatus_mpie;
                                        mstatus_mpie <= 1'b1;
                                        next_pc      <= mepc;
                                    end else if (ir == 32'h1050_0073) begin // WFI (NOP)
                                        next_pc <= pc_plus_4;
                                    end else begin
                                        trap_taken   <= 1'b1;
                                        mepc         <= pc;
                                        mcause       <= 32'd2;
                                        mtval        <= ir;
                                        mstatus_mpie <= mstatus_mie;
                                        mstatus_mie  <= 1'b0;
                                        next_pc      <= mtvec;
                                    end
                                end
                            end else if ((ENABLE_TRAPS != 0) && (funct3 == 3'b100 || csr_illegal)) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2;
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end else begin
                                wb_data <= csr_rdata;
                                wb_en   <= 1'b1;
                                if (csr_do_write) begin
                                    case (csr_id)
                                        12'h300: begin
                                            mstatus_mie  <= csr_wval[3];
                                            mstatus_mpie <= csr_wval[7];
                                        end
                                        12'h305: mtvec    <= {csr_wval[31:2], 2'b00};
                                        12'h340: mscratch <= csr_wval;
                                        12'h341: mepc     <= {csr_wval[31:2], 2'b00};
                                        12'h342: mcause   <= csr_wval;
                                        12'h343: mtval    <= csr_wval;
                                        default: ;
                                    endcase
                                end
                            end
                            state <= S_WB;
                        end

                        default: begin
                            if (ENABLE_TRAPS != 0) begin
                                trap_taken   <= 1'b1;
                                mepc         <= pc;
                                mcause       <= 32'd2; // Illegal instruction
                                mtval        <= ir;
                                mstatus_mpie <= mstatus_mie;
                                mstatus_mie  <= 1'b0;
                                next_pc      <= mtvec;
                            end
                            state <= S_WB;
                        end
                    endcase
                end

                // -------------------------------------------------------------
                S_MEM: begin
                    if (dbus_valid && dbus_ready) begin
                        dbus_valid <= 1'b0;
                        dbus_wstrb <= 4'b0000;
                        if (opcode == OP_LOAD) begin
                            wb_data <= load_data;
                            wb_en   <= 1'b1;
                        end
                        state <= S_WB;
                    end
                end

                // -------------------------------------------------------------
                S_MULDIV: begin
                    if (md_cnt != 6'd0) begin
                        md_cnt <= md_cnt - 6'd1;
                        if (!md_is_div) begin
                            // Shift-and-add unsigned multiply
                            md_acc  <= {1'b0, md_acc[63:1]} + (md_op_b[0] ? {1'b0, md_op_a, 31'd0} : 64'd0);
                            md_op_b <= {1'b0, md_op_b[31:1]};
                        end else begin
                            // Restoring unsigned division
                            if (!div_try[32])
                                md_acc <= {div_try[31:0], div_shifted[31:1], 1'b1};
                            else
                                md_acc <= div_shifted;
                        end
                    end else begin
                        wb_en <= 1'b1;
                        if (!md_is_div) begin
                            // Apply sign to 64-bit product
                            if (md_neg_result) begin
                                if (funct3 == 3'b000)
                                    wb_data <= md_neg_prod[31:0];
                                else
                                    wb_data <= md_neg_prod[63:32];
                            end else begin
                                if (funct3 == 3'b000)
                                    wb_data <= md_acc[31:0];
                                else
                                    wb_data <= md_acc[63:32];
                            end
                        end else begin
                            // Division / remainder edge cases per RV32M spec
                            if (!funct3[1]) begin
                                // DIV / DIVU
                                if (md_div_zero)
                                    wb_data <= 32'hFFFF_FFFF;
                                else if (md_overflow)
                                    wb_data <= 32'h8000_0000;
                                else
                                    wb_data <= md_neg_result ? (~md_acc[31:0] + 32'd1) : md_acc[31:0];
                            end else begin
                                // REM / REMU
                                if (md_div_zero)
                                    wb_data <= rs1_val;
                                else if (md_overflow)
                                    wb_data <= 32'd0;
                                else
                                    wb_data <= md_neg_rem ? (~md_acc[63:32] + 32'd1) : md_acc[63:32];
                            end
                        end
                        state <= S_WB;
                    end
                end

                // -------------------------------------------------------------
                S_WB: begin
                    pc         <= next_pc;
                    ibus_valid <= 1'b1;
                    state      <= S_FETCH;
                end

                default: state <= S_FETCH;
            endcase
        end
    end

`ifdef RISCV_FORMAL
    reg [31:0] rvfi_mem_addr_q;
    reg [3:0]  rvfi_mem_rmask_q;
    reg [3:0]  rvfi_mem_wmask_q;
    reg [31:0] rvfi_mem_rdata_q;
    reg [31:0] rvfi_mem_wdata_q;

    wire rvfi_uses_rs1 = (opcode == OP_JALR) || (opcode == OP_BRANCH) ||
                         (opcode == OP_LOAD) || (opcode == OP_STORE)  ||
                         (opcode == OP_ALUI) || (opcode == OP_ALU)    ||
                         (opcode == OP_SYSTEM && (funct3 == 3'b001 || funct3 == 3'b010 || funct3 == 3'b011));
    wire rvfi_uses_rs2 = (opcode == OP_BRANCH) || (opcode == OP_STORE) || (opcode == OP_ALU);

    reg [3:0] rvfi_load_rmask;
    always @* begin
        case (funct3)
            3'b000, 3'b100: rvfi_load_rmask = 4'b0001 << dbus_addr[1:0];
            3'b001, 3'b101: rvfi_load_rmask = dbus_addr[1] ? 4'b1100 : 4'b0011;
            3'b010:         rvfi_load_rmask = 4'b1111;
            default:        rvfi_load_rmask = 4'b0000;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            rvfi_valid       <= 1'b0;
            rvfi_order       <= 64'd0;
            rvfi_insn        <= 32'd0;
            rvfi_trap        <= 1'b0;
            rvfi_halt        <= 1'b0;
            rvfi_intr        <= 1'b0;
            rvfi_mode        <= 2'd3;
            rvfi_ixl         <= 2'd1;
            rvfi_rs1_addr    <= 5'd0;
            rvfi_rs2_addr    <= 5'd0;
            rvfi_rs1_rdata   <= 32'd0;
            rvfi_rs2_rdata   <= 32'd0;
            rvfi_rd_addr     <= 5'd0;
            rvfi_rd_wdata    <= 32'd0;
            rvfi_pc_rdata    <= 32'd0;
            rvfi_pc_wdata    <= 32'd0;
            rvfi_mem_addr    <= 32'd0;
            rvfi_mem_rmask   <= 4'd0;
            rvfi_mem_wmask   <= 4'd0;
            rvfi_mem_rdata   <= 32'd0;
            rvfi_mem_wdata   <= 32'd0;
            rvfi_mem_addr_q  <= 32'd0;
            rvfi_mem_rmask_q <= 4'd0;
            rvfi_mem_wmask_q <= 4'd0;
            rvfi_mem_rdata_q <= 32'd0;
            rvfi_mem_wdata_q <= 32'd0;
        end else begin
            rvfi_valid <= 1'b0;
            if (state == S_EXEC) begin
                rvfi_mem_addr_q  <= 32'd0;
                rvfi_mem_rmask_q <= 4'd0;
                rvfi_mem_wmask_q <= 4'd0;
                rvfi_mem_rdata_q <= 32'd0;
                rvfi_mem_wdata_q <= 32'd0;
            end
            if (state == S_MEM && dbus_valid && dbus_ready) begin
                rvfi_mem_addr_q <= {dbus_addr[31:2], 2'b00};
                if (opcode == OP_LOAD) begin
                    rvfi_mem_rmask_q <= rvfi_load_rmask;
                    rvfi_mem_rdata_q <= dbus_rdata;
                end else if (opcode == OP_STORE) begin
                    rvfi_mem_wmask_q <= dbus_wstrb;
                    rvfi_mem_wdata_q <= dbus_wdata;
                end
            end
            if (state == S_WB) begin
                rvfi_valid     <= 1'b1;
                rvfi_order     <= rvfi_order + 64'd1;
                rvfi_insn      <= ir;
                rvfi_trap      <= trap_taken;
                rvfi_halt      <= 1'b0;
                rvfi_intr      <= 1'b0;
                rvfi_mode      <= 2'd3;
                rvfi_ixl       <= 2'd1;
                rvfi_rs1_addr  <= rvfi_uses_rs1 ? rs1 : 5'd0;
                rvfi_rs2_addr  <= rvfi_uses_rs2 ? rs2 : 5'd0;
                rvfi_rs1_rdata <= rvfi_uses_rs1 ? rs1_val : 32'd0;
                rvfi_rs2_rdata <= rvfi_uses_rs2 ? rs2_val : 32'd0;
                rvfi_rd_addr   <= (!trap_taken && wb_en) ? rd : 5'd0;
                rvfi_rd_wdata  <= (!trap_taken && wb_en && rd != 5'd0) ? wb_data : 32'd0;
                rvfi_pc_rdata  <= pc;
                rvfi_pc_wdata  <= next_pc;
                rvfi_mem_addr  <= trap_taken ? 32'd0 : rvfi_mem_addr_q;
                rvfi_mem_rmask <= trap_taken ? 4'd0 : rvfi_mem_rmask_q;
                rvfi_mem_wmask <= trap_taken ? 4'd0 : rvfi_mem_wmask_q;
                rvfi_mem_rdata <= trap_taken ? 32'd0 : rvfi_mem_rdata_q;
                rvfi_mem_wdata <= trap_taken ? 32'd0 : rvfi_mem_wdata_q;
            end
        end
    end
`endif
endmodule
