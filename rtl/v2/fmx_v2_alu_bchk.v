`timescale 1ns/1ps
// FMX-DF CPU Family v2 — RV32I + Zba/Zbb/Zbs ALU + 33-bit Carry-Safe Bounds Checker
// Strict Verilog-2005 (zero SystemVerilog constructs)
module fmx_v2_alu_bchk (
    input  wire [4:0]  alu_op,      // 0:ADD 1:SUB 2:SLL 3:SLT 4:SLTU 5:XOR 6:SRL 7:SRA 8:OR 9:AND
                                    // 10:SH1ADD 11:SH2ADD 12:SH3ADD 13:ANDN 14:ORN 15:XNOR
                                    // 16:MIN 17:MAX 18:MINU 19:MAXU 20:BSET 21:BCLR 22:BINV 23:BEXT
                                    // 24:FMX_BCHK (idx=op_a, len=op_b -> fault if op_a >= op_b)
                                    // 25:FMX_BCHKR (off=op_a, len=op_b -> fault if op_a > op_b, res=op_b-op_a)
                                    // 26:FMX_BCHK_SPAN (base+off=op_a, width=op_b[15:0], limit=op_c -> 33-bit carry-safe fault if ({1'b0,op_a}+{17'd0,op_b[15:0]}) > {1'b0,op_c})
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    input  wire [31:0] op_c,        // Optional limit for FMX_BCHK_SPAN (tie 32'd0 if unused)
    output wire [31:0] alu_res,
    output wire        bchk_fault   // 1 when FMX.BCHK / FMX.BCHKR / FMX_BCHK_SPAN fails
);

    wire [4:0]  shamt     = op_b[4:0];
    wire [31:0] bit_mask  = 32'd1 << shamt;
    wire        s_lt      = ($signed(op_a) < $signed(op_b));
    wire        u_lt      = (op_a < op_b);

    // 33-bit carry-safe span check (eliminates 32-bit wraparound escape)
    wire [32:0] span_end  = {1'b0, op_a} + {17'd0, op_b[15:0]};
    wire [32:0] limit_ext = {1'b0, op_c};
    wire        span_oob  = (span_end > limit_ext);

    wire        bchk_oob  = (op_a >= op_b);
    wire        bchkr_oob = (op_a > op_b);

    reg [31:0] res_r;
    reg        fault_r;

    always @(*) begin
        res_r   = 32'd0;
        fault_r = 1'b0;

        case (alu_op)
            5'd0:  res_r = op_a + op_b;
            5'd1:  res_r = op_a - op_b;
            5'd2:  res_r = op_a << shamt;
            5'd3:  res_r = s_lt ? 32'd1 : 32'd0;
            5'd4:  res_r = u_lt ? 32'd1 : 32'd0;
            5'd5:  res_r = op_a ^ op_b;
            5'd6:  res_r = op_a >> shamt;
            5'd7:  res_r = $signed(op_a) >>> shamt;
            5'd8:  res_r = op_a | op_b;
            5'd9:  res_r = op_a & op_b;

            // Zba
            5'd10: res_r = (op_a << 1) + op_b;
            5'd11: res_r = (op_a << 2) + op_b;
            5'd12: res_r = (op_a << 3) + op_b;

            // Zbb logical / min-max
            5'd13: res_r = op_a & (~op_b);
            5'd14: res_r = op_a | (~op_b);
            5'd15: res_r = ~(op_a ^ op_b);
            5'd16: res_r = s_lt ? op_a : op_b;
            5'd17: res_r = s_lt ? op_b : op_a;
            5'd18: res_r = u_lt ? op_a : op_b;
            5'd19: res_r = u_lt ? op_b : op_a;

            // Zbs single-bit
            5'd20: res_r = op_a | bit_mask;
            5'd21: res_r = op_a & (~bit_mask);
            5'd22: res_r = op_a ^ bit_mask;
            5'd23: res_r = {31'd0, op_a[shamt]};

            // FMX custom-0 bounds checks
            5'd24: begin // FMX_BCHK
                fault_r = bchk_oob;
                res_r   = bchk_oob ? 32'd0 : op_a;
            end
            5'd25: begin // FMX_BCHKR
                fault_r = bchkr_oob;
                res_r   = bchkr_oob ? 32'd0 : (op_b - op_a);
            end
            5'd26: begin // FMX_BCHK_SPAN
                fault_r = span_oob;
                res_r   = span_oob ? 32'd0 : span_end[31:0];
            end

            default: begin
                res_r   = 32'd0;
                fault_r = 1'b0;
            end
        endcase
    end

    assign alu_res    = res_r;
    assign bchk_fault = fault_r;

endmodule
