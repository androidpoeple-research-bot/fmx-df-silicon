`timescale 1ns/1ps
// FMX-DF CPU Family v2 — M-Extension + custom-1 DSP + Real IEEE-754 binary32 FPU
// 3-stage pipelined MUL/DSP/FMUL_S (shared 4x17x17 partial-product array -> recombine -> norm/RNE/select),
// 3-stage pipelined FADD_S/FSUB_S (Order -> Align+Add -> LZC+RNE),
// + 32-cycle iterative restoring divider.
// Strict Verilog-2005 (zero SystemVerilog constructs, zero inferred latches).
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
    // Stage 1: Shared 4x 17x17 Partial Products (MUL/MULH/MULHU/MACQ31/FMUL_S)
    // -------------------------------------------------------------------------
    wire        fa_sign_a     = rs1[31];
    wire [7:0]  fa_exp_a      = rs1[30:23];
    wire [22:0] fa_frac_a     = rs1[22:0];

    wire        fa_sign_b_raw = rs2[31];
    wire        fa_sign_b     = (op_sel == OP_FSUB_S) ? ~fa_sign_b_raw : fa_sign_b_raw;
    wire [7:0]  fa_exp_b      = rs2[30:23];
    wire [22:0] fa_frac_b     = rs2[22:0];

    wire fa_nan_a  = (fa_exp_a == 8'hFF) && (fa_frac_a != 23'd0);
    wire fa_snan_a = fa_nan_a && !fa_frac_a[22];
    wire fa_inf_a  = (fa_exp_a == 8'hFF) && (fa_frac_a == 23'd0);
    wire fa_zero_a = (fa_exp_a == 8'd0);

    wire fa_nan_b  = (fa_exp_b == 8'hFF) && (fa_frac_b != 23'd0);
    wire fa_snan_b = fa_nan_b && !fa_frac_b[22];
    wire fa_inf_b  = (fa_exp_b == 8'hFF) && (fa_frac_b == 23'd0);
    wire fa_zero_b = (fa_exp_b == 8'd0);

    wire is_fmul_op   = (op_sel == OP_FMUL_S);
    wire mul_unsigned = is_fmul_op || (op_sel == OP_MULHU);

    wire [15:0] mul_a_lo_u = is_fmul_op ? fa_frac_a[15:0]               : rs1[15:0];
    wire [15:0] mul_b_lo_u = is_fmul_op ? fa_frac_b[15:0]               : rs2[15:0];
    wire [15:0] mul_a_hi_u = is_fmul_op ? {8'd0, 1'b1, fa_frac_a[22:16]} : rs1[31:16];
    wire [15:0] mul_b_hi_u = is_fmul_op ? {8'd0, 1'b1, fa_frac_b[22:16]} : rs2[31:16];

    wire signed [16:0] mul_a_lo = {1'b0, mul_a_lo_u};
    wire signed [16:0] mul_b_lo = {1'b0, mul_b_lo_u};
    wire signed [16:0] mul_a_hi = mul_unsigned ? {1'b0, mul_a_hi_u} : {mul_a_hi_u[15], mul_a_hi_u};
    wire signed [16:0] mul_b_hi = mul_unsigned ? {1'b0, mul_b_hi_u} : {mul_b_hi_u[15], mul_b_hi_u};

    wire signed [33:0] pp_ll = mul_a_lo * mul_b_lo;
    wire signed [33:0] pp_lh = mul_a_lo * mul_b_hi;
    wire signed [33:0] pp_hl = mul_a_hi * mul_b_lo;
    wire signed [33:0] pp_hh = mul_a_hi * mul_b_hi;

    // Stage 1: Saturating 32-bit signed add/sub
    wire signed [32:0] qadd_ext = $signed({rs1[31], rs1}) + $signed({rs2[31], rs2});
    wire        [31:0] qadd_res = (qadd_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                  (qadd_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                  qadd_ext[31:0];

    wire signed [32:0] qsub_ext = $signed({rs1[31], rs1}) - $signed({rs2[31], rs2});
    wire        [31:0] qsub_res = (qsub_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                  (qsub_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                  qsub_ext[31:0];

    // Stage 1: DOT4S8 4x 8x8 signed products
    wire signed [15:0] d0_s1 = $signed(rs1[7:0])   * $signed(rs2[7:0]);
    wire signed [15:0] d1_s1 = $signed(rs1[15:8])  * $signed(rs2[15:8]);
    wire signed [15:0] d2_s1 = $signed(rs1[23:16]) * $signed(rs2[23:16]);
    wire signed [15:0] d3_s1 = $signed(rs1[31:24]) * $signed(rs2[31:24]);

    // -------------------------------------------------------------------------
    // Stage 1 (FADD_S / FSUB_S): Special-Case Detect + Magnitude Order & Swap
    // (Isolates Pro's EX/MEM bypass MUX from the barrel shifter & 28-bit adder)
    // -------------------------------------------------------------------------
    reg        fa_s1_special;
    reg [31:0] fa_s1_special_res;
    reg [4:0]  fa_s1_special_flags;
    reg        fa_s1_big_sign;
    reg        fa_s1_sml_sign;
    reg [7:0]  fa_s1_big_exp;
    reg [7:0]  fa_s1_ediff;
    reg [26:0] fa_s1_big_sig;
    reg [26:0] fa_s1_sml_sig;

    always @(*) begin
        fa_s1_special       = 1'b0;
        fa_s1_special_res   = 32'd0;
        fa_s1_special_flags = 5'd0;
        fa_s1_big_sign      = 1'b0;
        fa_s1_sml_sign      = 1'b0;
        fa_s1_big_exp       = 8'd0;
        fa_s1_ediff         = 8'd0;
        fa_s1_big_sig       = 27'd0;
        fa_s1_sml_sig       = 27'd0;

        if (fa_nan_a || fa_nan_b) begin
            fa_s1_special       = 1'b1;
            fa_s1_special_res   = QNAN_F32;
            fa_s1_special_flags = {(fa_snan_a || fa_snan_b), 4'b0000};
        end else if (fa_inf_a && fa_inf_b) begin
            fa_s1_special = 1'b1;
            if (fa_sign_a != fa_sign_b) begin
                fa_s1_special_res   = QNAN_F32;
                fa_s1_special_flags = 5'b10000; // NV: Inf - Inf
            end else begin
                fa_s1_special_res   = {fa_sign_a, 8'hFF, 23'd0};
            end
        end else if (fa_inf_a) begin
            fa_s1_special     = 1'b1;
            fa_s1_special_res = {fa_sign_a, 8'hFF, 23'd0};
        end else if (fa_inf_b) begin
            fa_s1_special     = 1'b1;
            fa_s1_special_res = {fa_sign_b, 8'hFF, 23'd0};
        end else if (fa_zero_a && fa_zero_b) begin
            fa_s1_special     = 1'b1;
            fa_s1_special_res = {(fa_sign_a && fa_sign_b), 31'd0};
        end else if (fa_zero_a) begin
            fa_s1_special     = 1'b1;
            fa_s1_special_res = {fa_sign_b, fa_exp_b, fa_frac_b};
        end else if (fa_zero_b) begin
            fa_s1_special     = 1'b1;
            fa_s1_special_res = {fa_sign_a, fa_exp_a, fa_frac_a};
        end else begin
            if ((fa_exp_a > fa_exp_b) || ((fa_exp_a == fa_exp_b) && (fa_frac_a >= fa_frac_b))) begin
                fa_s1_big_sign = fa_sign_a;
                fa_s1_big_exp  = fa_exp_a;
                fa_s1_big_sig  = {1'b1, fa_frac_a, 3'b000};
                fa_s1_sml_sign = fa_sign_b;
                fa_s1_sml_sig  = {1'b1, fa_frac_b, 3'b000};
                fa_s1_ediff    = fa_exp_a - fa_exp_b;
            end else begin
                fa_s1_big_sign = fa_sign_b;
                fa_s1_big_exp  = fa_exp_b;
                fa_s1_big_sig  = {1'b1, fa_frac_b, 3'b000};
                fa_s1_sml_sign = fa_sign_a;
                fa_s1_sml_sig  = {1'b1, fa_frac_a, 3'b000};
                fa_s1_ediff    = fa_exp_b - fa_exp_a;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1: IEEE-754 binary32 FMUL_S (Special cases & Exponent)
    // -------------------------------------------------------------------------
    wire fm_sign_s1 = rs1[31] ^ rs2[31];
    wire signed [9:0] fm_exp_s1 = $signed({2'b00, fa_exp_a}) + $signed({2'b00, fa_exp_b}) - 10'sd127;

    reg        fm_s1_special;
    reg [31:0] fm_s1_special_res;
    reg [4:0]  fm_s1_special_flags;

    always @(*) begin
        fm_s1_special       = 1'b0;
        fm_s1_special_res   = 32'd0;
        fm_s1_special_flags = 5'd0;

        if (fa_nan_a || fa_nan_b) begin
            fm_s1_special       = 1'b1;
            fm_s1_special_res   = QNAN_F32;
            fm_s1_special_flags = {(fa_snan_a || fa_snan_b), 4'b0000};
        end else if ((fa_inf_a && fa_zero_b) || (fa_zero_a && fa_inf_b)) begin
            fm_s1_special       = 1'b1;
            fm_s1_special_res   = QNAN_F32;
            fm_s1_special_flags = 5'b10000; // NV: 0 * Inf
        end else if (fa_inf_a || fa_inf_b) begin
            fm_s1_special     = 1'b1;
            fm_s1_special_res = {fm_sign_s1, 8'hFF, 23'd0};
        end else if (fa_zero_a || fa_zero_b) begin
            fm_s1_special     = 1'b1;
            fm_s1_special_res = {fm_sign_s1, 31'd0};
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1 Pipeline Registers
    // -------------------------------------------------------------------------
    reg               s1_valid_q;
    reg [3:0]         s1_op_q;
    reg [31:0]        s1_acc_q;
    reg               s1_q31_min_edge_q;
    reg signed [33:0] s1_pp_ll_q;
    reg signed [33:0] s1_pp_lh_q;
    reg signed [33:0] s1_pp_hl_q;
    reg signed [33:0] s1_pp_hh_q;
    reg [31:0]        s1_qres_q;
    reg signed [15:0] s1_d0_q, s1_d1_q, s1_d2_q, s1_d3_q;

    reg               s1_fa_special_q;
    reg [31:0]        s1_fa_special_res_q;
    reg [4:0]         s1_fa_special_flags_q;
    reg               s1_fa_big_sign_q;
    reg               s1_fa_sml_sign_q;
    reg [7:0]         s1_fa_big_exp_q;
    reg [7:0]         s1_fa_ediff_q;
    reg [26:0]        s1_fa_big_sig_q;
    reg [26:0]        s1_fa_sml_sig_q;

    reg               s1_fm_special_q;
    reg [31:0]        s1_fm_special_res_q;
    reg [4:0]         s1_fm_special_flags_q;
    reg               s1_fm_sign_q;
    reg signed [9:0]  s1_fm_exp_q;

    // -------------------------------------------------------------------------
    // Stage 1B (FADD_S / FSUB_S only): Align Right-Shift + Sticky + 28-bit Add/Sub
    // -------------------------------------------------------------------------
    reg [26:0] fa_s1b_sml_aligned;
    reg        fa_s1b_sticky_shift;
    reg [26:0] fa_s1b_shifted_out_mask;
    reg [27:0] fa_s1b_raw_sum;

    always @(*) begin
        fa_s1b_sml_aligned      = 27'd0;
        fa_s1b_sticky_shift     = 1'b0;
        fa_s1b_shifted_out_mask = 27'd0;
        fa_s1b_raw_sum          = 28'd0;

        if (!s1_fa_special_q) begin
            if (s1_fa_ediff_q >= 8'd27) begin
                fa_s1b_sml_aligned  = 27'd1;
                fa_s1b_sticky_shift = 1'b1;
            end else if (s1_fa_ediff_q == 8'd0) begin
                fa_s1b_sml_aligned  = s1_fa_sml_sig_q;
                fa_s1b_sticky_shift = 1'b0;
            end else begin
                fa_s1b_shifted_out_mask = (27'd1 << s1_fa_ediff_q) - 27'd1;
                fa_s1b_sticky_shift     = |(s1_fa_sml_sig_q & fa_s1b_shifted_out_mask);
                fa_s1b_sml_aligned      = (s1_fa_sml_sig_q >> s1_fa_ediff_q) | {26'd0, fa_s1b_sticky_shift};
            end

            if (s1_fa_big_sign_q == s1_fa_sml_sign_q) begin
                fa_s1b_raw_sum = {1'b0, s1_fa_big_sig_q} + {1'b0, fa_s1b_sml_aligned};
            end else begin
                fa_s1b_raw_sum = {1'b0, s1_fa_big_sig_q} - {1'b0, fa_s1b_sml_aligned};
            end
        end
    end

    reg        s1b_valid_q;
    reg        s1b_fa_special_q;
    reg [31:0] s1b_fa_special_res_q;
    reg [4:0]  s1b_fa_special_flags_q;
    reg        s1b_fa_big_sign_q;
    reg [7:0]  s1b_fa_big_exp_q;
    reg [27:0] s1b_fa_raw_sum_q;

    // -------------------------------------------------------------------------
    // Stage 2A: Recombine 64-bit Partial-Product Sum & DOT4S8 Reduction
    // (Splits critical path s1_pp_lh_q -> resp_data_q across two pipeline stages)
    // -------------------------------------------------------------------------
    wire [63:0] s2_mul64 = {{30{s1_pp_ll_q[33]}}, s1_pp_ll_q}
                         + {{14{s1_pp_lh_q[33]}}, s1_pp_lh_q, 16'd0}
                         + {{14{s1_pp_hl_q[33]}}, s1_pp_hl_q, 16'd0}
                         + {s1_pp_hh_q[31:0], 32'd0};

    wire signed [31:0] s2_dot4_sum = $signed(s1_acc_q)
                                   + {{16{s1_d0_q[15]}}, s1_d0_q}
                                   + {{16{s1_d1_q[15]}}, s1_d1_q}
                                   + {{16{s1_d2_q[15]}}, s1_d2_q}
                                   + {{16{s1_d3_q[15]}}, s1_d3_q};

    // Stage 2A Pipeline Registers (MUL/DSP/FMUL_S)
    reg               s2a_valid_q;
    reg [3:0]         s2a_op_q;
    reg [63:0]        s2a_mul64_q;
    reg [31:0]        s2a_acc_q;
    reg               s2a_q31_min_edge_q;
    reg [31:0]        s2a_qres_q;
    reg signed [31:0] s2a_dot4_sum_q;
    reg               s2a_fm_special_q;
    reg [31:0]        s2a_fm_special_res_q;
    reg [4:0]         s2a_fm_special_flags_q;
    reg               s2a_fm_sign_q;
    reg signed [9:0]  s2a_fm_exp_q;

    // -------------------------------------------------------------------------
    // Stage 2B: Saturating MACQ31, Final Select, FMUL_S & FADD/FSUB Norm+RNE
    // -------------------------------------------------------------------------
    wire [31:0]        s2_q31_prod = s2a_q31_min_edge_q ? 32'h7FFF_FFFF : s2a_mul64_q[62:31];
    wire signed [32:0] s2_macq_ext = $signed({s2a_acc_q[31], s2a_acc_q}) + $signed({s2_q31_prod[31], s2_q31_prod});
    wire [31:0]        s2_macq_res = (s2_macq_ext > 33'sh0_7FFF_FFFF) ? 32'h7FFF_FFFF :
                                     (s2_macq_ext < -33'sh0_8000_0000) ? 32'h8000_0000 :
                                     s2_macq_ext[31:0];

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

    // Stage 2 (FADD_S / FSUB_S): Normalize + RNE Round + Pack (reads s1b_*_q)
    reg [31:0] s2_fadd_res;
    reg [4:0]  s2_fadd_flags;

    reg [27:0] fa_norm_sig;
    reg [4:0]  fa_lz;
    reg signed [9:0] fa_exp_adj;
    reg [23:0] fa_mant_pre;
    reg [24:0] fa_mant_rnd;
    reg        fa_g, fa_r, fa_s, fa_lsb, fa_rup, fa_inexact;

    always @(*) begin
        s2_fadd_res   = 32'd0;
        s2_fadd_flags = 5'd0;
        fa_norm_sig   = 28'd0;
        fa_lz         = 5'd0;
        fa_exp_adj    = 10'sd0;
        fa_mant_pre   = 24'd0;
        fa_mant_rnd   = 25'd0;
        fa_g          = 1'b0;
        fa_r          = 1'b0;
        fa_s          = 1'b0;
        fa_lsb        = 1'b0;
        fa_rup        = 1'b0;
        fa_inexact    = 1'b0;

        if (s1b_fa_special_q) begin
            s2_fadd_res   = s1b_fa_special_res_q;
            s2_fadd_flags = s1b_fa_special_flags_q;
        end else if (s1b_fa_raw_sum_q == 28'd0) begin
            s2_fadd_res   = 32'd0; // Exact cancellation in RNE -> +0.0
            s2_fadd_flags = 5'd0;
        end else begin
            if (s1b_fa_raw_sum_q[27]) begin
                fa_norm_sig = {1'b0, s1b_fa_raw_sum_q[27:2], (s1b_fa_raw_sum_q[1] | s1b_fa_raw_sum_q[0])};
                fa_exp_adj  = $signed({2'b00, s1b_fa_big_exp_q}) + 10'sd1;
            end else begin
                fa_lz = lzc28(s1b_fa_raw_sum_q);
                if (fa_lz == 5'd1) begin
                    fa_norm_sig = s1b_fa_raw_sum_q;
                    fa_exp_adj  = $signed({2'b00, s1b_fa_big_exp_q});
                end else begin
                    fa_norm_sig = s1b_fa_raw_sum_q << (fa_lz - 5'd1);
                    fa_exp_adj  = $signed({2'b00, s1b_fa_big_exp_q}) - $signed({5'd0, (fa_lz - 5'd1)});
                end
            end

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
                s2_fadd_res   = {s1b_fa_big_sign_q, 8'hFF, 23'd0};
                s2_fadd_flags = 5'b00101; // OF | NX
            end else if (fa_exp_adj <= 10'sd0) begin
                s2_fadd_res   = {s1b_fa_big_sign_q, 31'd0};
                s2_fadd_flags = {3'b000, fa_inexact, fa_inexact};
            end else begin
                s2_fadd_res   = {s1b_fa_big_sign_q, fa_exp_adj[7:0], fa_mant_rnd[22:0]};
                s2_fadd_flags = {4'b0000, fa_inexact};
            end
        end
    end

    // Stage 2B: FMUL_S Normalize + RNE Round + Pack (reads s2a_mul64_q[47:0])
    reg [31:0] s2_fmul_res;
    reg [4:0]  s2_fmul_flags;

    wire [47:0] fm_prod = s2a_mul64_q[47:0];
    reg [23:0] fm_mant_pre;
    reg [24:0] fm_mant_rnd;
    reg signed [9:0] fm_exp_adj;
    reg        fm_g, fm_r, fm_s, fm_lsb, fm_rup, fm_inexact;

    always @(*) begin
        s2_fmul_res   = 32'd0;
        s2_fmul_flags = 5'd0;
        fm_mant_pre   = 24'd0;
        fm_mant_rnd   = 25'd0;
        fm_exp_adj    = s2a_fm_exp_q;
        fm_g          = 1'b0;
        fm_r          = 1'b0;
        fm_s          = 1'b0;
        fm_lsb        = 1'b0;
        fm_rup        = 1'b0;
        fm_inexact    = 1'b0;

        if (s2a_fm_special_q) begin
            s2_fmul_res   = s2a_fm_special_res_q;
            s2_fmul_flags = s2a_fm_special_flags_q;
        end else begin
            if (fm_prod[47]) begin
                fm_mant_pre = fm_prod[47:24];
                fm_g        = fm_prod[23];
                fm_r        = fm_prod[22];
                fm_s        = |fm_prod[21:0];
                fm_exp_adj  = s2a_fm_exp_q + 10'sd1;
            end else begin
                fm_mant_pre = fm_prod[46:23];
                fm_g        = fm_prod[22];
                fm_r        = fm_prod[21];
                fm_s        = |fm_prod[20:0];
                fm_exp_adj  = s2a_fm_exp_q;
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
                s2_fmul_res   = {s2a_fm_sign_q, 8'hFF, 23'd0};
                s2_fmul_flags = 5'b00101; // OF | NX
            end else if (fm_exp_adj <= 10'sd0) begin
                s2_fmul_res   = {s2a_fm_sign_q, 31'd0};
                s2_fmul_flags = {3'b000, fm_inexact, fm_inexact};
            end else begin
                s2_fmul_res   = {s2a_fm_sign_q, fm_exp_adj[7:0], fm_mant_rnd[22:0]};
                s2_fmul_flags = {4'b0000, fm_inexact};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Sequential Control: 3-cycle MUL/DSP/FMUL & FADD/FSUB, 32-cycle DIV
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

    wire is_div_op     = (op_sel == OP_DIV) || (op_sel == OP_DIVU) ||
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

    assign busy       = busy_q || s1_valid_q || s1b_valid_q || s2a_valid_q;
    assign resp_valid = resp_valid_q;
    assign resp_data  = resp_data_q;
    assign fflags     = fflags_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_q                 <= 1'b0;
            s1_valid_q             <= 1'b0;
            s1_op_q                <= 4'd0;
            s1_acc_q               <= 32'd0;
            s1_q31_min_edge_q      <= 1'b0;
            s1_pp_ll_q             <= 34'sd0;
            s1_pp_lh_q             <= 34'sd0;
            s1_pp_hl_q             <= 34'sd0;
            s1_pp_hh_q             <= 34'sd0;
            s1_qres_q              <= 32'd0;
            s1_d0_q                <= 16'sd0;
            s1_d1_q                <= 16'sd0;
            s1_d2_q                <= 16'sd0;
            s1_d3_q                <= 16'sd0;
            s1_fa_special_q        <= 1'b0;
            s1_fa_special_res_q    <= 32'd0;
            s1_fa_special_flags_q  <= 5'd0;
            s1_fa_big_sign_q       <= 1'b0;
            s1_fa_sml_sign_q       <= 1'b0;
            s1_fa_big_exp_q        <= 8'd0;
            s1_fa_ediff_q          <= 8'd0;
            s1_fa_big_sig_q        <= 27'd0;
            s1_fa_sml_sig_q        <= 27'd0;
            s1_fm_special_q        <= 1'b0;
            s1_fm_special_res_q    <= 32'd0;
            s1_fm_special_flags_q  <= 5'd0;
            s1_fm_sign_q           <= 1'b0;
            s1_fm_exp_q            <= 10'sd0;
            s1b_valid_q            <= 1'b0;
            s1b_fa_special_q       <= 1'b0;
            s1b_fa_special_res_q   <= 32'd0;
            s1b_fa_special_flags_q <= 5'd0;
            s1b_fa_big_sign_q      <= 1'b0;
            s1b_fa_big_exp_q       <= 8'd0;
            s1b_fa_raw_sum_q       <= 28'd0;
            s2a_valid_q            <= 1'b0;
            s2a_op_q               <= 4'd0;
            s2a_mul64_q            <= 64'd0;
            s2a_acc_q              <= 32'd0;
            s2a_q31_min_edge_q     <= 1'b0;
            s2a_qres_q             <= 32'd0;
            s2a_dot4_sum_q         <= 32'sd0;
            s2a_fm_special_q       <= 1'b0;
            s2a_fm_special_res_q   <= 32'd0;
            s2a_fm_special_flags_q <= 5'd0;
            s2a_fm_sign_q          <= 1'b0;
            s2a_fm_exp_q           <= 10'sd0;
            resp_valid_q           <= 1'b0;
            resp_data_q            <= 32'd0;
            fflags_q               <= 5'd0;
            div_cnt_q              <= 6'd0;
            div_op_q               <= 4'd0;
            div_q_neg_q            <= 1'b0;
            div_r_neg_q            <= 1'b0;
            div_dividend_q         <= 32'd0;
            div_divisor_q          <= 32'd0;
            div_rem_q              <= 32'd0;
            div_quot_q             <= 32'd0;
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
            end else if (s1b_valid_q) begin
                // Stage 3 completion for FADD_S / FSUB_S
                s1b_valid_q  <= 1'b0;
                resp_valid_q <= 1'b1;
                resp_data_q  <= s2_fadd_res;
                fflags_q     <= s2_fadd_flags;
            end else if (s2a_valid_q) begin
                // Stage 2B completion for MUL/DSP/FMUL_S
                s2a_valid_q  <= 1'b0;
                resp_valid_q <= 1'b1;
                case (s2a_op_q)
                    OP_MUL: begin
                        resp_data_q <= s2a_mul64_q[31:0];
                        fflags_q    <= 5'd0;
                    end
                    OP_MULH, OP_MULHU: begin
                        resp_data_q <= s2a_mul64_q[63:32];
                        fflags_q    <= 5'd0;
                    end
                    OP_MACQ31: begin
                        resp_data_q <= s2_macq_res;
                        fflags_q    <= 5'd0;
                    end
                    OP_QADD32, OP_QSUB32: begin
                        resp_data_q <= s2a_qres_q;
                        fflags_q    <= 5'd0;
                    end
                    OP_DOT4S8: begin
                        resp_data_q <= s2a_dot4_sum_q;
                        fflags_q    <= 5'd0;
                    end
                    OP_FMUL_S: begin
                        resp_data_q <= s2_fmul_res;
                        fflags_q    <= s2_fmul_flags;
                    end
                    default: begin
                        resp_data_q <= 32'd0;
                        fflags_q    <= 5'd0;
                    end
                endcase
            end else if (s1_valid_q) begin
                s1_valid_q <= 1'b0;
                if (s1_op_q == OP_FADD_S || s1_op_q == OP_FSUB_S) begin
                    // Advance FADD/FSUB to Stage 1B (Align + Add/Sub)
                    s1b_valid_q            <= 1'b1;
                    s1b_fa_special_q       <= s1_fa_special_q;
                    s1b_fa_special_res_q   <= s1_fa_special_res_q;
                    s1b_fa_special_flags_q <= s1_fa_special_flags_q;
                    s1b_fa_big_sign_q      <= s1_fa_big_sign_q;
                    s1b_fa_big_exp_q       <= s1_fa_big_exp_q;
                    s1b_fa_raw_sum_q       <= fa_s1b_raw_sum;
                end else begin
                    // Advance MUL/DSP/FMUL_S to Stage 2A (64b partial-product sum)
                    s2a_valid_q            <= 1'b1;
                    s2a_op_q               <= s1_op_q;
                    s2a_mul64_q            <= s2_mul64;
                    s2a_acc_q              <= s1_acc_q;
                    s2a_q31_min_edge_q     <= s1_q31_min_edge_q;
                    s2a_qres_q             <= s1_qres_q;
                    s2a_dot4_sum_q         <= s2_dot4_sum;
                    s2a_fm_special_q       <= s1_fm_special_q;
                    s2a_fm_special_res_q   <= s1_fm_special_res_q;
                    s2a_fm_special_flags_q <= s1_fm_special_flags_q;
                    s2a_fm_sign_q          <= s1_fm_sign_q;
                    s2a_fm_exp_q           <= s1_fm_exp_q;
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
                    // Stage 1 latch
                    s1_valid_q            <= 1'b1;
                    s1_op_q               <= op_sel;
                    s1_acc_q              <= acc_in;
                    s1_q31_min_edge_q     <= (rs1 == 32'h8000_0000) && (rs2 == 32'h8000_0000);
                    s1_pp_ll_q            <= pp_ll;
                    s1_pp_lh_q            <= pp_lh;
                    s1_pp_hl_q            <= pp_hl;
                    s1_pp_hh_q            <= pp_hh;
                    s1_qres_q             <= (op_sel == OP_QADD32) ? qadd_res : qsub_res;
                    s1_d0_q               <= d0_s1;
                    s1_d1_q               <= d1_s1;
                    s1_d2_q               <= d2_s1;
                    s1_d3_q               <= d3_s1;
                    s1_fa_special_q       <= fa_s1_special;
                    s1_fa_special_res_q   <= fa_s1_special_res;
                    s1_fa_special_flags_q <= fa_s1_special_flags;
                    s1_fa_big_sign_q      <= fa_s1_big_sign;
                    s1_fa_sml_sign_q      <= fa_s1_sml_sign;
                    s1_fa_big_exp_q       <= fa_s1_big_exp;
                    s1_fa_ediff_q         <= fa_s1_ediff;
                    s1_fa_big_sig_q       <= fa_s1_big_sig;
                    s1_fa_sml_sig_q       <= fa_s1_sml_sig;
                    s1_fm_special_q       <= fm_s1_special;
                    s1_fm_special_res_q   <= fm_s1_special_res;
                    s1_fm_special_flags_q <= fm_s1_special_flags;
                    s1_fm_sign_q          <= fm_sign_s1;
                    s1_fm_exp_q           <= fm_exp_s1;
                end
            end
        end
    end

endmodule
