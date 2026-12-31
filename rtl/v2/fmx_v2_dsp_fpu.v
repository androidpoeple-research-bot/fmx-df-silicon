`timescale 1ns/1ps
// FMX-DF CPU Family v2 — M-Extension + custom-1 DSP + Real IEEE-754 binary32 FPU
// Strict Verilog-2005 (zero SystemVerilog constructs)
module fmx_v2_dsp_fpu (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        req_valid,
    input  wire [3:0]  op_sel,      // 0:MUL 1:MULH 2:MULHU 3:DIV 4:DIVU 5:REM 6:REMU
                                    // 7:FMX_MACQ31 8:FMX_QADD32 9:FMX_QSUB32 10:FMX_DOT4S8
                                    // 11:FADD_S 12:FSUB_S 13:FMUL_S
    input  wire [31:0] rs1,
    input  wire [31:0] rs2,
    input  wire [31:0] acc_in,      // Accumulator input for MACQ31 / DOT4S8
    output wire        busy,
    output wire        resp_valid,
    output wire [31:0] resp_data,
    output wire [4:0]  fflags       // {NV, DZ, OF, UF, NX}
);

    localparam [3:0] OP_MUL    = 4'd0;
    localparam [3:0] OP_MULH   = 4'd1;
    localparam [3:0] OP_MULHU  = 4'd2;
    localparam [3:0] OP_DIV    = 4'd3;
    localparam [3:0] OP_DIVU   = 4'd4;
    localparam [3:0] OP_REM    = 4'd5;
    localparam [3:0] OP_REMU   = 4'd6;
    localparam [3:0] OP_MACQ31 = 4'd7;
    localparam [3:0] OP_QADD32 = 4'd8;
    localparam [3:0] OP_QSUB32 = 4'd9;
    localparam [3:0] OP_DOT4S8 = 4'd10;
    localparam [3:0] OP_FADD_S = 4'd11;
    localparam [3:0] OP_FSUB_S = 4'd12;
    localparam [3:0] OP_FMUL_S = 4'd13;

    // Canonical quiet NaN
    localparam [31:0] QNAN_F32 = 32'h7FC0_0000;

    // -------------------------------------------------------------------------
    // Combinational integer multiply & custom-1 DSP helpers
    // -------------------------------------------------------------------------
    wire signed [63:0] mul_ss = $signed(rs1) * $signed(rs2);
    wire        [63:0] mul_uu = rs1 * rs2;

    // Saturating 32-bit signed add/sub
    wire signed [32:0] qadd_ext = $signed({rs1[31], rs1}) + $signed({rs2[31], rs2});
    wire        [31:0] qadd_res = (qadd_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                  (qadd_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                  qadd_ext[31:0];

    wire signed [32:0] qsub_ext = $signed({rs1[31], rs1}) - $signed({rs2[31], rs2});
    wire        [31:0] qsub_res = (qsub_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                  (qsub_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                  qsub_ext[31:0];

    // Q1.31 saturating MAC: (-1 * -1) saturates to 0x7FFF_FFFF
    wire        [31:0] q31_prod = (rs1 == 32'h8000_0000 && rs2 == 32'h8000_0000)
                                  ? 32'h7FFF_FFFF : mul_ss[62:31];
    wire signed [32:0] macq_ext = $signed({acc_in[31], acc_in}) + $signed({q31_prod[31], q31_prod});
    wire        [31:0] macq_res = (macq_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                  (macq_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                  macq_ext[31:0];

    // DOT4S8: 4-lane signed int8 dot product + acc_in
    wire signed [15:0] d0 = $signed(rs1[7:0])   * $signed(rs2[7:0]);
    wire signed [15:0] d1 = $signed(rs1[15:8])  * $signed(rs2[15:8]);
    wire signed [15:0] d2 = $signed(rs1[23:16]) * $signed(rs2[23:16]);
    wire signed [15:0] d3 = $signed(rs1[31:24]) * $signed(rs2[31:24]);
    wire signed [31:0] dot4_sum = $signed(acc_in) + {{16{d0[15]}}, d0} + {{16{d1[15]}}, d1}
                                                  + {{16{d2[15]}}, d2} + {{16{d3[15]}}, d3};

    // -------------------------------------------------------------------------
    // Combinational IEEE-754 binary32 FADD_S / FSUB_S (full 24-bit LZC + RNE)
    // -------------------------------------------------------------------------
    wire        fa_sign_a = rs1[31];
    wire [7:0]  fa_exp_a  = rs1[30:23];
    wire [22:0] fa_frac_a = rs1[22:0];

    wire        fa_sign_b_raw = rs2[31];
    wire        fa_sign_b = (op_sel == OP_FSUB_S) ? ~fa_sign_b_raw : fa_sign_b_raw;
    wire [7:0]  fa_exp_b  = rs2[30:23];
    wire [22:0] fa_frac_b = rs2[22:0];

    wire fa_nan_a  = (fa_exp_a == 8'hFF) && (fa_frac_a != 23'd0);
    wire fa_snan_a = fa_nan_a && !fa_frac_a[22];
    wire fa_inf_a  = (fa_exp_a == 8'hFF) && (fa_frac_a == 23'd0);
    wire fa_zero_a = (fa_exp_a == 8'd0);  // Treat subnormals cleanly as zero

    wire fa_nan_b  = (fa_exp_b == 8'hFF) && (fa_frac_b != 23'd0);
    wire fa_snan_b = fa_nan_b && !fa_frac_b[22];
    wire fa_inf_b  = (fa_exp_b == 8'hFF) && (fa_frac_b == 23'd0);
    wire fa_zero_b = (fa_exp_b == 8'd0);

    // Function: full leading-zero count over 28-bit normalized sum/diff vector
    function [4:0] lzc28;
        input [27:0] v;
        begin
            if      (v[27]) lzc28 = 5'd0;
            else if (v[26]) lzc28 = 5'd1;
            else if (v[25]) lzc28 = 5'd2;
            else if (v[24]) lzc28 = 5'd3;
            else if (v[23]) lzc28 = 5'd4;
            else if (v[22]) lzc28 = 5'd5;
            else if (v[21]) lzc28 = 5'd6;
            else if (v[20]) lzc28 = 5'd7;
            else if (v[19]) lzc28 = 5'd8;
            else if (v[18]) lzc28 = 5'd9;
            else if (v[17]) lzc28 = 5'd10;
            else if (v[16]) lzc28 = 5'd11;
            else if (v[15]) lzc28 = 5'd12;
            else if (v[14]) lzc28 = 5'd13;
            else if (v[13]) lzc28 = 5'd14;
            else if (v[12]) lzc28 = 5'd15;
            else if (v[11]) lzc28 = 5'd16;
            else if (v[10]) lzc28 = 5'd17;
            else if (v[9])  lzc28 = 5'd18;
            else if (v[8])  lzc28 = 5'd19;
            else if (v[7])  lzc28 = 5'd20;
            else if (v[6])  lzc28 = 5'd21;
            else if (v[5])  lzc28 = 5'd22;
            else if (v[4])  lzc28 = 5'd23;
            else if (v[3])  lzc28 = 5'd24;
            else if (v[2])  lzc28 = 5'd25;
            else if (v[1])  lzc28 = 5'd26;
            else if (v[0])  lzc28 = 5'd27;
            else            lzc28 = 5'd28;
        end
    endfunction

    reg [31:0] fadd_res;
    reg [4:0]  fadd_flags;

    // Scratch registers for FADD/FSUB combinational block
    reg        fa_big_sign, fa_sml_sign;
    reg [7:0]  fa_big_exp;
    reg [7:0]  fa_ediff;
    reg [26:0] fa_big_sig, fa_sml_sig, fa_sml_aligned;
    reg [27:0] fa_raw_sum;
    reg [27:0] fa_norm_sig;
    reg [4:0]  fa_lz;
    reg signed [9:0] fa_exp_adj;
    reg [23:0] fa_mant_pre;
    reg [24:0] fa_mant_rnd;
    reg        fa_g, fa_r, fa_s, fa_lsb, fa_rup;
    reg        fa_sticky_shift;
    reg [26:0] fa_shifted_out_mask;
    reg        fa_inexact;

    always @(*) begin
        fadd_res   = 32'd0;
        fadd_flags = 5'd0;

        fa_big_sign = 1'b0;
        fa_sml_sign = 1'b0;
        fa_big_exp  = 8'd0;
        fa_ediff    = 8'd0;
        fa_big_sig  = 27'd0;
        fa_sml_sig  = 27'd0;
        fa_sml_aligned = 27'd0;
        fa_raw_sum  = 28'd0;
        fa_norm_sig = 28'd0;
        fa_lz       = 5'd0;
        fa_exp_adj  = 10'sd0;
        fa_mant_pre = 24'd0;
        fa_mant_rnd = 25'd0;
        fa_g        = 1'b0;
        fa_r        = 1'b0;
        fa_s        = 1'b0;
        fa_lsb      = 1'b0;
        fa_rup      = 1'b0;
        fa_sticky_shift = 1'b0;
        fa_shifted_out_mask = 27'd0;
        fa_inexact  = 1'b0;

        // Special cases
        if (fa_nan_a || fa_nan_b) begin
            fadd_res   = QNAN_F32;
            fadd_flags = {(fa_snan_a || fa_snan_b), 4'b0000};
        end else if (fa_inf_a && fa_inf_b) begin
            if (fa_sign_a != fa_sign_b) begin
                fadd_res   = QNAN_F32;
                fadd_flags = 5'b10000; // NV: Inf - Inf
            end else begin
                fadd_res   = {fa_sign_a, 8'hFF, 23'd0};
            end
        end else if (fa_inf_a) begin
            fadd_res = {fa_sign_a, 8'hFF, 23'd0};
        end else if (fa_inf_b) begin
            fadd_res = {fa_sign_b, 8'hFF, 23'd0};
        end else if (fa_zero_a && fa_zero_b) begin
            // In RNE: -0 + -0 = -0, otherwise +0
            fadd_res = {(fa_sign_a && fa_sign_b), 31'd0};
        end else if (fa_zero_a) begin
            fadd_res = {fa_sign_b, fa_exp_b, fa_frac_b};
        end else if (fa_zero_b) begin
            fadd_res = {fa_sign_a, fa_exp_a, fa_frac_a};
        end else begin
            // Order operands by magnitude (exponent, then significand)
            if ((fa_exp_a > fa_exp_b) || ((fa_exp_a == fa_exp_b) && (fa_frac_a >= fa_frac_b))) begin
                fa_big_sign = fa_sign_a;
                fa_big_exp  = fa_exp_a;
                fa_big_sig  = {1'b1, fa_frac_a, 3'b000};
                fa_sml_sign = fa_sign_b;
                fa_sml_sig  = {1'b1, fa_frac_b, 3'b000};
                fa_ediff    = fa_exp_a - fa_exp_b;
            end else begin
                fa_big_sign = fa_sign_b;
                fa_big_exp  = fa_exp_b;
                fa_big_sig  = {1'b1, fa_frac_b, 3'b000};
                fa_sml_sign = fa_sign_a;
                fa_sml_sig  = {1'b1, fa_frac_a, 3'b000};
                fa_ediff    = fa_exp_b - fa_exp_a;
            end

            // Align smaller significand with sticky bit preservation
            if (fa_ediff >= 8'd27) begin
                fa_sml_aligned  = 27'd1; // Only sticky bit set
                fa_sticky_shift = 1'b1;
            end else if (fa_ediff == 8'd0) begin
                fa_sml_aligned  = fa_sml_sig;
                fa_sticky_shift = 1'b0;
            end else begin
                fa_shifted_out_mask = (27'd1 << fa_ediff) - 27'd1;
                fa_sticky_shift     = |(fa_sml_sig & fa_shifted_out_mask);
                fa_sml_aligned      = (fa_sml_sig >> fa_ediff) | {26'd0, fa_sticky_shift};
            end

            // Add or subtract magnitudes
            if (fa_big_sign == fa_sml_sign) begin
                fa_raw_sum = {1'b0, fa_big_sig} + {1'b0, fa_sml_aligned};
            end else begin
                fa_raw_sum = {1'b0, fa_big_sig} - {1'b0, fa_sml_aligned};
            end

            // Normalize with full 24-bit (28-bit vector) leading-zero shift
            if (fa_raw_sum == 28'd0) begin
                fadd_res = 32'd0; // Exact cancellation in RNE -> +0.0
            end else if (fa_raw_sum[27]) begin
                // Carry out: shift right by 1, preserve sticky
                fa_norm_sig = {1'b0, fa_raw_sum[27:2], (fa_raw_sum[1] | fa_raw_sum[0])};
                fa_exp_adj  = $signed({2'b00, fa_big_exp}) + 10'sd1;
            end else begin
                fa_lz       = lzc28(fa_raw_sum);
                // Normal leading-1 sits at bit 26 (lz == 1)
                if (fa_lz == 5'd1) begin
                    fa_norm_sig = fa_raw_sum;
                    fa_exp_adj  = $signed({2'b00, fa_big_exp});
                end else begin
                    // Shift left by (fa_lz - 1) for full cancellation normalization
                    fa_norm_sig = fa_raw_sum << (fa_lz - 5'd1);
                    fa_exp_adj  = $signed({2'b00, fa_big_exp}) - $signed({5'd0, (fa_lz - 5'd1)});
                end
            end

            // RNE rounding & pack (only if non-zero)
            if (fa_raw_sum != 28'd0) begin
                fa_mant_pre = fa_norm_sig[26:3];
                fa_g        = fa_norm_sig[2];
                fa_r        = fa_norm_sig[1];
                fa_s        = fa_norm_sig[0];
                fa_lsb      = fa_mant_pre[0];
                fa_inexact  = fa_g | fa_r | fa_s;
                fa_rup      = fa_g && (fa_r || fa_s || fa_lsb);
                fa_mant_rnd = {1'b0, fa_mant_pre} + {24'd0, fa_rup};

                if (fa_mant_rnd[24]) begin
                    fa_mant_rnd = fa_mant_rnd >> 1;
                    fa_exp_adj  = fa_exp_adj + 10'sd1;
                end

                if (fa_exp_adj >= 10'sd255) begin
                    fadd_res   = {fa_big_sign, 8'hFF, 23'd0};
                    fadd_flags = 5'b00101; // OF | NX
                end else if (fa_exp_adj <= 10'sd0) begin
                    fadd_res   = {fa_big_sign, 31'd0};
                    fadd_flags = {3'b000, fa_inexact, fa_inexact}; // UF | NX if inexact
                end else begin
                    fadd_res   = {fa_big_sign, fa_exp_adj[7:0], fa_mant_rnd[22:0]};
                    fadd_flags = {4'b0000, fa_inexact};
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Combinational IEEE-754 binary32 FMUL_S (exact 48-bit prod + RNE)
    // -------------------------------------------------------------------------
    wire fm_sign = rs1[31] ^ rs2[31];
    reg [31:0] fmul_res;
    reg [4:0]  fmul_flags;

    reg [47:0] fm_prod;
    reg [23:0] fm_mant_pre;
    reg [24:0] fm_mant_rnd;
    reg signed [9:0] fm_exp_adj;
    reg        fm_g, fm_r, fm_s, fm_lsb, fm_rup, fm_inexact;

    always @(*) begin
        fmul_res   = 32'd0;
        fmul_flags = 5'd0;
        fm_prod    = 48'd0;
        fm_mant_pre = 24'd0;
        fm_mant_rnd = 25'd0;
        fm_exp_adj = 10'sd0;
        fm_g       = 1'b0;
        fm_r       = 1'b0;
        fm_s       = 1'b0;
        fm_lsb     = 1'b0;
        fm_rup     = 1'b0;
        fm_inexact = 1'b0;

        if (fa_nan_a || fa_nan_b) begin
            fmul_res   = QNAN_F32;
            fmul_flags = {(fa_snan_a || fa_snan_b), 4'b0000};
        end else if ((fa_inf_a && fa_zero_b) || (fa_zero_a && fa_inf_b)) begin
            fmul_res   = QNAN_F32;
            fmul_flags = 5'b10000; // NV: 0 * Inf
        end else if (fa_inf_a || fa_inf_b) begin
            fmul_res = {fm_sign, 8'hFF, 23'd0};
        end else if (fa_zero_a || fa_zero_b) begin
            fmul_res = {fm_sign, 31'd0};
        end else begin
            fm_prod    = {1'b1, fa_frac_a} * {1'b1, fa_frac_b};
            fm_exp_adj = $signed({2'b00, fa_exp_a}) + $signed({2'b00, fa_exp_b}) - 10'sd127;

            if (fm_prod[47]) begin
                fm_mant_pre = fm_prod[47:24];
                fm_g        = fm_prod[23];
                fm_r        = fm_prod[22];
                fm_s        = |fm_prod[21:0];
                fm_exp_adj  = fm_exp_adj + 10'sd1;
            end else begin
                fm_mant_pre = fm_prod[46:23];
                fm_g        = fm_prod[22];
                fm_r        = fm_prod[21];
                fm_s        = |fm_prod[20:0];
            end

            fm_lsb      = fm_mant_pre[0];
            fm_inexact  = fm_g | fm_r | fm_s;
            fm_rup      = fm_g && (fm_r || fm_s || fm_lsb);
            fm_mant_rnd = {1'b0, fm_mant_pre} + {24'd0, fm_rup};

            if (fm_mant_rnd[24]) begin
                fm_mant_rnd = fm_mant_rnd >> 1;
                fm_exp_adj  = fm_exp_adj + 10'sd1;
            end

            if (fm_exp_adj >= 10'sd255) begin
                fmul_res   = {fm_sign, 8'hFF, 23'd0};
                fmul_flags = 5'b00101; // OF | NX
            end else if (fm_exp_adj <= 10'sd0) begin
                fmul_res   = {fm_sign, 31'd0};
                fmul_flags = {3'b000, fm_inexact, fm_inexact};
            end else begin
                fmul_res   = {fm_sign, fm_exp_adj[7:0], fm_mant_rnd[22:0]};
                fmul_flags = {4'b0000, fm_inexact};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Sequential Control: 1-cycle registered MUL/DSP/FPU, iterative 32-cycle DIV
    // -------------------------------------------------------------------------
    reg        busy_q;
    reg        resp_valid_q;
    reg [31:0] resp_data_q;
    reg [4:0]  fflags_q;

    // Iterative restoring divider registers
    reg [5:0]  div_cnt_q;
    reg [3:0]  div_op_q;
    reg        div_q_neg_q;
    reg        div_r_neg_q;
    reg [31:0] div_dividend_q;
    reg [31:0] div_divisor_q;
    reg [31:0] div_rem_q;
    reg [31:0] div_quot_q;

    wire is_div_op = (op_sel == OP_DIV) || (op_sel == OP_DIVU) ||
                     (op_sel == OP_REM) || (op_sel == OP_REMU);
    wire is_signed_div = (op_sel == OP_DIV) || (op_sel == OP_REM);

    wire [31:0] abs_rs1 = (is_signed_div && rs1[31]) ? (32'd0 - rs1) : rs1;
    wire [31:0] abs_rs2 = (is_signed_div && rs2[31]) ? (32'd0 - rs2) : rs2;

    // Next step of restoring division
    wire [32:0] rem_shift = {div_rem_q, div_dividend_q[31]};
    wire [32:0] rem_sub   = rem_shift - {1'b0, div_divisor_q};
    wire        sub_ok    = ~rem_sub[32];
    wire [31:0] next_rem  = sub_ok ? rem_sub[31:0] : rem_shift[31:0];
    wire [31:0] next_quot = {div_quot_q[30:0], sub_ok};

    wire [31:0] final_quot = div_q_neg_q ? (32'd0 - next_quot) : next_quot;
    wire [31:0] final_rem  = div_r_neg_q ? (32'd0 - next_rem)  : next_rem;

    assign busy       = busy_q;
    assign resp_valid = resp_valid_q;
    assign resp_data  = resp_data_q;
    assign fflags     = fflags_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_q         <= 1'b0;
            resp_valid_q   <= 1'b0;
            resp_data_q    <= 32'd0;
            fflags_q       <= 5'd0;
            div_cnt_q      <= 6'd0;
            div_op_q       <= 4'd0;
            div_q_neg_q    <= 1'b0;
            div_r_neg_q    <= 1'b0;
            div_dividend_q <= 32'd0;
            div_divisor_q  <= 32'd0;
            div_rem_q      <= 32'd0;
            div_quot_q     <= 32'd0;
        end else begin
            resp_valid_q <= 1'b0;

            if (busy_q) begin
                div_rem_q      <= next_rem;
                div_quot_q     <= next_quot;
                div_dividend_q <= {div_dividend_q[30:0], 1'b0};

                if (div_cnt_q == 6'd31) begin
                    busy_q       <= 1'b0;
                    resp_valid_q <= 1'b1;
                    fflags_q     <= 5'd0;
                    if (div_op_q == OP_DIV || div_op_q == OP_DIVU) begin
                        resp_data_q <= final_quot;
                    end else begin
                        resp_data_q <= final_rem;
                    end
                end else begin
                    div_cnt_q <= div_cnt_q + 6'd1;
                end
            end else if (req_valid) begin
                if (is_div_op) begin
                    // RISC-V special cases for DIV/DIVU/REM/REMU
                    if (rs2 == 32'd0) begin
                        resp_valid_q <= 1'b1;
                        fflags_q     <= 5'd0;
                        if (op_sel == OP_DIV || op_sel == OP_DIVU) begin
                            resp_data_q <= 32'hFFFF_FFFF;
                        end else begin
                            resp_data_q <= rs1;
                        end
                    end else if (is_signed_div && rs1 == 32'h8000_0000 && rs2 == 32'hFFFF_FFFF) begin
                        resp_valid_q <= 1'b1;
                        fflags_q     <= 5'd0;
                        resp_data_q  <= (op_sel == OP_DIV) ? 32'h8000_0000 : 32'd0;
                    end else begin
                        busy_q         <= 1'b1;
                        div_cnt_q      <= 6'd0;
                        div_op_q       <= op_sel;
                        div_q_neg_q    <= is_signed_div && (rs1[31] ^ rs2[31]);
                        div_r_neg_q    <= is_signed_div && rs1[31];
                        div_dividend_q <= abs_rs1;
                        div_divisor_q  <= abs_rs2;
                        div_rem_q      <= 32'd0;
                        div_quot_q     <= 32'd0;
                    end
                end else begin
                    resp_valid_q <= 1'b1;
                    case (op_sel)
                        OP_MUL: begin
                            resp_data_q <= mul_ss[31:0];
                            fflags_q    <= 5'd0;
                        end
                        OP_MULH: begin
                            resp_data_q <= mul_ss[63:32];
                            fflags_q    <= 5'd0;
                        end
                        OP_MULHU: begin
                            resp_data_q <= mul_uu[63:32];
                            fflags_q    <= 5'd0;
                        end
                        OP_MACQ31: begin
                            resp_data_q <= macq_res;
                            fflags_q    <= 5'd0;
                        end
                        OP_QADD32: begin
                            resp_data_q <= qadd_res;
                            fflags_q    <= 5'd0;
                        end
                        OP_QSUB32: begin
                            resp_data_q <= qsub_res;
                            fflags_q    <= 5'd0;
                        end
                        OP_DOT4S8: begin
                            resp_data_q <= dot4_sum;
                            fflags_q    <= 5'd0;
                        end
                        OP_FADD_S, OP_FSUB_S: begin
                            resp_data_q <= fadd_res;
                            fflags_q    <= fadd_flags;
                        end
                        OP_FMUL_S: begin
                            resp_data_q <= fmul_res;
                            fflags_q    <= fmul_flags;
                        end
                        default: begin
                            resp_data_q <= 32'd0;
                            fflags_q    <= 5'd0;
                        end
                    endcase
                end
            end
        end
    end

endmodule
