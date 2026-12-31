`timescale 1ns/1ps
// FMX-DF CPU Family v2 — RV32C 16-bit to 32-bit Expander
// Strict Verilog-2005 (zero SystemVerilog constructs)
module fmx_v2_rvc_dec (
    input  wire [15:0] c_inst,
    output wire        is_32b,      // (c_inst[1:0] == 2'b11)
    output wire        is_zcmp,     // 1 if cm.push / cm.pop / cm.popret / cm.popretz
    output wire        illegal_c,   // 1 if invalid 16-bit encoding (when !is_32b && !is_zcmp)
    output wire [31:0] exp_inst     // Expanded 32-bit RV32I instruction
);

    wire [1:0] op     = c_inst[1:0];
    wire [2:0] funct3 = c_inst[15:13];

    // Compressed register fields (mapped to x8..x15)
    wire [4:0] rdp    = {2'b01, c_inst[4:2]};
    wire [4:0] rs1p   = {2'b01, c_inst[9:7]};
    wire [4:0] rs2p   = {2'b01, c_inst[4:2]};

    // Full register fields
    wire [4:0] rd_full  = c_inst[11:7];
    wire [4:0] rs1_full = c_inst[11:7];
    wire [4:0] rs2_full = c_inst[6:2];

    // Common immediates
    wire [11:0] imm_addi4spn = {2'b00, c_inst[10:7], c_inst[12:11], c_inst[5], c_inst[6], 2'b00};
    wire [11:0] imm_lw_sw    = {5'b00000, c_inst[5], c_inst[12:10], c_inst[6], 2'b00};
    wire [11:0] imm_i6       = {{6{c_inst[12]}}, c_inst[12], c_inst[6:2]};
    wire [11:0] imm_addi16sp = {{2{c_inst[12]}}, c_inst[12], c_inst[4:3], c_inst[5], c_inst[2], c_inst[6], 4'b0000};
    wire [19:0] imm_lui      = {{14{c_inst[12]}}, c_inst[12], c_inst[6:2]};
    wire [4:0]  shamt        = c_inst[6:2];
    wire [11:0] imm_lwsp     = {4'b0000, c_inst[3:2], c_inst[12], c_inst[6:4], 2'b00};
    wire [11:0] imm_swsp     = {4'b0000, c_inst[8:7], c_inst[12:9], 2'b00};

    // Jump immediate: imm[20:0] (sign-extended from bit 12)
    wire [20:0] imm_j = {
        {9{c_inst[12]}},
        c_inst[12],
        c_inst[8],
        c_inst[10:9],
        c_inst[6],
        c_inst[7],
        c_inst[2],
        c_inst[11],
        c_inst[5:3],
        1'b0
    };

    // Branch immediate: imm[12:0] (sign-extended from bit 12)
    wire [12:0] imm_b = {
        {4{c_inst[12]}},
        c_inst[12],
        c_inst[6:5],
        c_inst[2],
        c_inst[11:10],
        c_inst[4:3],
        1'b0
    };

    assign is_32b  = (op == 2'b11);
    assign is_zcmp = (c_inst[15:8] == 8'b1011_1000) && (op == 2'b10);

    reg [31:0] exp_r;
    reg        ill_r;

    always @(*) begin
        exp_r = 32'h0000_0013; // Default NOP (ADDI x0, x0, 0)
        ill_r = 1'b0;

        if (!is_32b && !is_zcmp) begin
            case (op)
                // ---------------------------------------------------------
                // Quadrant 0 (op == 2'b00)
                // ---------------------------------------------------------
                2'b00: begin
                    case (funct3)
                        3'b000: begin // C.ADDI4SPN -> ADDI rd', x2, nzuimm
                            if (c_inst[12:5] == 8'd0) begin
                                ill_r = 1'b1;
                            end else begin
                                exp_r = {imm_addi4spn, 5'd2, 3'b000, rdp, 7'b0010011};
                            end
                        end
                        3'b010: begin // C.LW -> LW rd', uimm(rs1')
                            exp_r = {imm_lw_sw, rs1p, 3'b010, rdp, 7'b0000011};
                        end
                        3'b110: begin // C.SW -> SW rs2', uimm(rs1')
                            exp_r = {imm_lw_sw[11:5], rs2p, rs1p, 3'b010, imm_lw_sw[4:0], 7'b0100011};
                        end
                        default: begin
                            ill_r = 1'b1;
                        end
                    endcase
                end

                // ---------------------------------------------------------
                // Quadrant 1 (op == 2'b01)
                // ---------------------------------------------------------
                2'b01: begin
                    case (funct3)
                        3'b000: begin // C.NOP / C.ADDI -> ADDI rd, rd, imm
                            exp_r = {imm_i6, rd_full, 3'b000, rd_full, 7'b0010011};
                        end
                        3'b001: begin // C.JAL -> JAL x1, imm
                            exp_r = {imm_j[20], imm_j[10:1], imm_j[11], imm_j[19:12], 5'd1, 7'b1101111};
                        end
                        3'b010: begin // C.LI -> ADDI rd, x0, imm
                            exp_r = {imm_i6, 5'd0, 3'b000, rd_full, 7'b0010011};
                        end
                        3'b011: begin // C.ADDI16SP / C.LUI
                            if (rd_full == 5'd2) begin
                                if ({c_inst[12], c_inst[6:2]} == 6'd0) begin
                                    ill_r = 1'b1;
                                end else begin
                                    exp_r = {imm_addi16sp, 5'd2, 3'b000, 5'd2, 7'b0010011};
                                end
                            end else begin
                                if ({c_inst[12], c_inst[6:2]} == 6'd0) begin
                                    ill_r = 1'b1;
                                end else begin
                                    exp_r = {imm_lui, rd_full, 7'b0110111};
                                end
                            end
                        end
                        3'b100: begin
                            case (c_inst[11:10])
                                2'b00: begin // C.SRLI -> SRLI rd', rd', shamt
                                    if (c_inst[12]) begin
                                        ill_r = 1'b1;
                                    end else begin
                                        exp_r = {7'b0000000, shamt, rs1p, 3'b101, rs1p, 7'b0010011};
                                    end
                                end
                                2'b01: begin // C.SRAI -> SRAI rd', rd', shamt
                                    if (c_inst[12]) begin
                                        ill_r = 1'b1;
                                    end else begin
                                        exp_r = {7'b0100000, shamt, rs1p, 3'b101, rs1p, 7'b0010011};
                                    end
                                end
                                2'b10: begin // C.ANDI -> ANDI rd', rd', imm
                                    exp_r = {imm_i6, rs1p, 3'b111, rs1p, 7'b0010011};
                                end
                                2'b11: begin
                                    if (c_inst[12]) begin
                                        ill_r = 1'b1; // Reserved in RV32C
                                    end else begin
                                        case (c_inst[6:5])
                                            2'b00: exp_r = {7'b0100000, rs2p, rs1p, 3'b000, rs1p, 7'b0110011}; // C.SUB
                                            2'b01: exp_r = {7'b0000000, rs2p, rs1p, 3'b100, rs1p, 7'b0110011}; // C.XOR
                                            2'b10: exp_r = {7'b0000000, rs2p, rs1p, 3'b110, rs1p, 7'b0110011}; // C.OR
                                            2'b11: exp_r = {7'b0000000, rs2p, rs1p, 3'b111, rs1p, 7'b0110011}; // C.AND
                                            default: ill_r = 1'b1;
                                        endcase
                                    end
                                end
                                default: ill_r = 1'b1;
                            endcase
                        end
                        3'b101: begin // C.J -> JAL x0, imm
                            exp_r = {imm_j[20], imm_j[10:1], imm_j[11], imm_j[19:12], 5'd0, 7'b1101111};
                        end
                        3'b110: begin // C.BEQZ -> BEQ rs1', x0, imm
                            exp_r = {imm_b[12], imm_b[10:5], 5'd0, rs1p, 3'b000, imm_b[4:1], imm_b[11], 7'b1100011};
                        end
                        3'b111: begin // C.BNEZ -> BNE rs1', x0, imm
                            exp_r = {imm_b[12], imm_b[10:5], 5'd0, rs1p, 3'b001, imm_b[4:1], imm_b[11], 7'b1100011};
                        end
                        default: begin
                            ill_r = 1'b1;
                        end
                    endcase
                end

                // ---------------------------------------------------------
                // Quadrant 2 (op == 2'b10)
                // ---------------------------------------------------------
                2'b10: begin
                    case (funct3)
                        3'b000: begin // C.SLLI -> SLLI rd, rd, shamt
                            if (c_inst[12]) begin
                                ill_r = 1'b1;
                            end else begin
                                exp_r = {7'b0000000, shamt, rd_full, 3'b001, rd_full, 7'b0010011};
                            end
                        end
                        3'b010: begin // C.LWSP -> LW rd, uimm(x2)
                            if (rd_full == 5'd0) begin
                                ill_r = 1'b1;
                            end else begin
                                exp_r = {imm_lwsp, 5'd2, 3'b010, rd_full, 7'b0000011};
                            end
                        end
                        3'b100: begin
                            if (!c_inst[12]) begin
                                if (rs2_full == 5'd0) begin // C.JR -> JALR x0, 0(rs1)
                                    if (rs1_full == 5'd0) begin
                                        ill_r = 1'b1;
                                    end else begin
                                        exp_r = {12'd0, rs1_full, 3'b000, 5'd0, 7'b1100111};
                                    end
                                end else begin // C.MV -> ADD rd, x0, rs2
                                    exp_r = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                                end
                            end else begin
                                if (rs2_full == 5'd0) begin
                                    if (rs1_full == 5'd0) begin // C.EBREAK
                                        exp_r = 32'h0010_0073;
                                    end else begin // C.JALR -> JALR x1, 0(rs1)
                                        exp_r = {12'd0, rs1_full, 3'b000, 5'd1, 7'b1100111};
                                    end
                                end else begin // C.ADD -> ADD rd, rd, rs2
                                    exp_r = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                                end
                            end
                        end
                        3'b110: begin // C.SWSP -> SW rs2, uimm(x2)
                            exp_r = {imm_swsp[11:5], rs2_full, 5'd2, 3'b010, imm_swsp[4:0], 7'b0100011};
                        end
                        default: begin
                            ill_r = 1'b1;
                        end
                    endcase
                end

                default: begin
                    ill_r = 1'b1;
                end
            endcase
        end
    end

    assign illegal_c = ill_r;
    assign exp_inst  = exp_r;

endmodule
