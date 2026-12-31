// Unified Single-ISA FMX-DF Processor Family (28nm Sweet-Spot + Mature-Node 65nm/90nm/130nm Compatible)
// Tiers (all sharing 100% identical Fermix-DF ISA + Arena/MVS hardware contract):
//   1. fmx_nano  : 8-slot, 2-wide ALU+ROL, S1 Early AGU + Bounds Check, 4-entry WG, NVIC-lite
//   2. fmx_pro   : + Balanced 4-cyc MUL/MAC (8x16 partial products), 32-cyc Non-Blocking DIV, Balanced 4-cyc FP32 FPU
//   3. fmx_ultra : 16-slot + 64B (16-word) Burst L1 + Next-Line Prefetch + Async DMA Ping-Pong + 16-entry 2-bit BHT
// Synthesizable Verilog-2005 RTL

module fmx_df_family #(
    parameter WIN_SLOTS       = 8,
    parameter ENABLE_DSP_FPU  = 0,
    parameter ENABLE_L1_DMA   = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    // Dual-issue Fetch Interface
    input  wire        fetch_valid0,
    input  wire [31:0] fetch_inst0,
    input  wire        fetch_pred0,
    input  wire        fetch_valid1,
    input  wire [31:0] fetch_inst1,
    output wire        fetch_ready,
    output reg         branch_flush,
    output reg  [31:0] mispred_cnt,
    // Arena Bounds CSR
    input  wire [15:0] arena_limit,
    // 8-Channel NVIC-lite
    input  wire [7:0]  irq_lines,
    input  wire [7:0]  irq_mask,
    output reg         irq_ack,
    output reg  [31:0] irq_serviced_cnt,
    // Async DMA Control (used when ENABLE_L1_DMA=1)
    input  wire        dma_start,
    input  wire [15:0] dma_src_base,
    input  wire [5:0]  dma_words,
    output reg         dma_busy,
    output reg         dma_done,
    // Unified Load/Burst Bus Interface
    output reg         bus_req_valid,
    input  wire        bus_req_ready,
    output reg  [15:0] bus_req_addr,     // Word addr (Nano/Pro) or 16-word aligned base (Ultra)
    output reg         bus_req_is_dma,
    output reg  [4:0]  bus_req_rd,
    output reg  [3:0]  bus_req_woff,
    input  wire        bus_resp_valid,
    input  wire        bus_resp_is_dma,
    input  wire [15:0] bus_resp_base,
    input  wire [3:0]  bus_resp_woff,
    input  wire [4:0]  bus_resp_rd,
    input  wire [31:0] bus_resp_w0,  input wire [31:0] bus_resp_w1,
    input  wire [31:0] bus_resp_w2,  input wire [31:0] bus_resp_w3,
    input  wire [31:0] bus_resp_w4,  input wire [31:0] bus_resp_w5,
    input  wire [31:0] bus_resp_w6,  input wire [31:0] bus_resp_w7,
    input  wire [31:0] bus_resp_w8,  input wire [31:0] bus_resp_w9,
    input  wire [31:0] bus_resp_w10, input wire [31:0] bus_resp_w11,
    input  wire [31:0] bus_resp_w12, input wire [31:0] bus_resp_w13,
    input  wire [31:0] bus_resp_w14, input wire [31:0] bus_resp_w15,
    // Store Port
    output reg         bus_st_valid,
    input  wire        bus_st_ready,
    output reg  [15:0] bus_st_addr,
    output reg  [31:0] bus_st_wdata,
    // Status & Counters
    output reg         trap_oob,
    output reg  [31:0] retired_cnt,
    output reg  [31:0] cycle_cnt
);
    localparam OP_NOP   = 4'd0;
    localparam OP_ADD   = 4'd1;
    localparam OP_XOR   = 4'd2;
    localparam OP_ROL   = 4'd3;
    localparam OP_LOAD  = 4'd4;
    localparam OP_STORE = 4'd5;
    localparam OP_ADDI  = 4'd6;
    localparam OP_MUL   = 4'd7;
    localparam OP_MAC   = 4'd8;
    localparam OP_DIV   = 4'd9;
    localparam OP_FADD  = 4'd10;
    localparam OP_FMUL  = 4'd11;
    localparam OP_BNE     = 4'd12;
    localparam OP_ALU_EXT = 4'd13;
    localparam OP_LUI     = 4'd14;
    localparam OP_BITI    = 4'd15;

    // 6-way branch sub-opcodes carried in unused rd[2:0] field of OP_BNE (rd=0 stays BNE)
    localparam BR_BNE     = 3'd0;
    localparam BR_BEQ     = 3'd1;
    localparam BR_BLT     = 3'd2;
    localparam BR_BGE     = 3'd3;
    localparam BR_BLTU    = 3'd4;
    localparam BR_BGEU    = 3'd5;

    // Tier-differentiated pipeline depth:
    //   0 = Nano/Pro (4-stage zero-interlock, balanced 2-level fwd_val with EX bypass)
    //   1 = Ultra    (5-stage registered EX->WB bypass + pre-decoded wakeup + S1B ST->LD fwd)
    localparam DEEP_ULTRA_PIPE = (ENABLE_L1_DMA != 0);

    // Architectural State
    reg [31:0] rf [0:31];
    reg [31:0] reg_ready;

    reg        slot_valid     [0:WIN_SLOTS-1];
    reg [31:0] slot_inst      [0:WIN_SLOTS-1];
    reg        slot_pred      [0:WIN_SLOTS-1];
    // Pre-decoded 1-bit per-slot static wakeup flags (registered at fetch-write time)
    reg        slot_need_rs1  [0:WIN_SLOTS-1];
    reg        slot_need_rs2  [0:WIN_SLOTS-1];
    reg        slot_writes_rd [0:WIN_SLOTS-1];
    reg        slot_is_load   [0:WIN_SLOTS-1];
    reg        slot_is_div    [0:WIN_SLOTS-1];
    reg        slot_is_mac    [0:WIN_SLOTS-1];
    reg        slot_need2_1   [0:WIN_SLOTS-1];
    reg        slot_is_alu1   [0:WIN_SLOTS-1];

    reg        wg_valid [0:3];
    reg [15:0] wg_addr  [0:3];
    reg [31:0] wg_data  [0:3];

    // NVIC-lite
    reg [7:0]  irq_pending;
    reg [2:0]  irq_service_rem;
    wire [7:0] irq_masked = (irq_pending | irq_lines) & irq_mask;
    wire       irq_any    = |irq_masked;
    wire       irq_stall  = (irq_service_rem != 3'd0);

    // Optional Ultra: 16-entry 2-bit BHT + 64B Burst L1 (4 lines x 16 words) + Async DMA
    reg [1:0]  bht [0:15];
    reg [3:0]  br_idx_cnt;
    reg        l1_valid [0:3];
    reg [11:0] l1_tag   [0:3];
    reg [31:0] l1_data  [0:63];
    reg [1:0]  l1_repl_ptr;
    reg [11:0] pf_last_line;
    reg        pf_pending;
    reg [11:0] pf_target_line;
    reg [15:0] dma_cur_base;
    reg [5:0]  dma_rem_words;

    // Main 4-Stage Pipeline Registers
    reg        s2_v0, s2_v1, s2_pred0;
    reg [3:0]  s2_op0, s2_op1;
    reg [4:0]  s2_rd0, s2_rd1, s2_rs1_0, s2_rs2_0, s2_rs1_1, s2_rs2_1;
    reg [12:0] s2_imm0, s2_imm1;
    reg        s2_inf0, s2_is_div0;

    reg        s3_v0, s3_v1, s3_pred0;
    reg [3:0]  s3_op0, s3_op1;
    reg [4:0]  s3_rd0, s3_rd1;
    reg [31:0] s3_a0, s3_b0, s3_a1, s3_b1, s3_acc0;
    reg [12:0] s3_imm0, s3_imm1;
    // Pre-decoded 1-bit Stage-3 control flags (breaks s3_op0 decode off critical path)
    reg        s3_inf0, s3_w0_r, s3_w1_r;
    reg        s3_is_div0, s3_is_bne0, s3_is_store0, s3_to_s4_0;
    reg        s3_is_mul0, s3_is_mac0, s3_is_fpu0, s3_is_fmul0;

    reg        s4_v0, s4_v1;
    reg [3:0]  s4_op0, s4_op1;
    reg [4:0]  s4_rd0, s4_rd1;
    reg [31:0] s4_res0, s4_res1, s4_wdata0;
    reg [15:0] s4_addr0;
    reg        s4_oob0;
    reg        s4_inf0, s4_w0_r, s4_w1_r;
    // Registered 32-bit in-flight masks (eliminates 5-bit comparators off critical path)
    reg [31:0] s2_inf_mask, s3_inf_mask, s4_inf_mask;

    // Stage 1A -> 1B Registered AGU (Ultra) and Stage 1B -> 1C L1 Tag-Lookup Pipeline Register (Ultra)
    reg        l1a_v, l1a_agu_done;
    reg [4:0]  l1a_rs1, l1a_rd;
    reg [12:0] l1a_imm;
    reg [15:0] l1a_addr_q;
    reg        l1a_oob_q;

    reg        l1q_v;
    reg [15:0] l1q_addr;
    reg [4:0]  l1q_rd;
    reg        l1q_oob;

    // =========================================================================
    // Mature-Node-Friendly Balanced 4-Cycle MUL/MAC (Split 8-bit Partial Products!)
    // Keeps combinational cone super shallow for 28nm GHz AND 90nm/130nm compatibility!
    // =========================================================================
    reg        mul_s1_v, mul_s2_v, mul_s3_v;
    reg        mul_s1_mac, mul_s2_mac;
    reg [4:0]  mul_s1_rd, mul_s2_rd, mul_s3_rd;
    reg [31:0] mul_p0, mul_p1, mul_p2, mul_p3, mul_s1_acc;
    reg [31:0] mul_sum_lo, mul_sum_hi, mul_s2_acc;
    reg [31:0] mul_s3_res;

    // 32-Cycle Non-Blocking Radix-2 DIV
    reg        div_busy, div_done_v;
    reg [4:0]  div_rd, div_done_rd;
    reg [5:0]  div_cnt;
    reg [31:0] div_quot, div_rem, div_divisor, div_dividend, div_done_res;

    // =========================================================================
    // Mature-Node-Friendly Balanced 4-Cycle FP32 FPU (8x24 Partial Products!)
    // =========================================================================
    reg        fpu_s1_v, fpu_s2_v, fpu_s3_v;
    reg        fpu_s1_ismul, fpu_s2_ismul;
    reg        fpu_s1_sign,  fpu_s2_sign;
    reg [4:0]  fpu_s1_rd, fpu_s2_rd, fpu_s3_rd;
    reg [8:0]  fpu_s1_exp, fpu_s2_exp;
    reg [24:0] fpu_s1_mant_sum, fpu_s2_mant_sum;
    reg [31:0] fpu_s1_p0, fpu_s1_p1, fpu_s1_p2; // 24x8 partial products (tiny comb depth!)
    reg [47:0] fpu_s2_prod;
    reg [31:0] fpu_s3_res;

    wire        fa_sa = s3_a0[31];
    wire [7:0]  fa_ea = s3_a0[30:23];
    wire [23:0] fa_ma = (fa_ea == 8'd0) ? {1'b0, s3_a0[22:0]} : {1'b1, s3_a0[22:0]};
    wire        fa_sb = s3_b0[31];
    wire [7:0]  fa_eb = s3_b0[30:23];
    wire [23:0] fa_mb = (fa_eb == 8'd0) ? {1'b0, s3_b0[22:0]} : {1'b1, s3_b0[22:0]};
    wire        fa_agtb = (fa_ea > fa_eb) || ((fa_ea == fa_eb) && (fa_ma >= fa_mb));
    wire [7:0]  fa_emax = fa_agtb ? fa_ea : fa_eb;
    wire [7:0]  fa_ediff = fa_agtb ? (fa_ea - fa_eb) : (fa_eb - fa_ea);
    wire [23:0] fa_mbig = fa_agtb ? fa_ma : fa_mb;
    wire [23:0] fa_msml = fa_agtb ? fa_mb : fa_ma;
    wire [23:0] fa_maln = (fa_ediff >= 8'd24) ? 24'd0 : (fa_msml >> fa_ediff[4:0]);
    wire        fa_res_sign = fa_agtb ? fa_sa : fa_sb;
    wire [24:0] fa_res_mant = (fa_sa == fa_sb) ? ({1'b0, fa_mbig} + {1'b0, fa_maln})
                                               : ({1'b0, fa_mbig} - {1'b0, fa_maln});

    reg [31:0] fpu_norm_out;
    always @(*) begin
        if (fpu_s2_ismul) begin
            if (fpu_s2_prod == 48'd0) fpu_norm_out = 32'd0;
            else if (fpu_s2_prod[47]) fpu_norm_out = {fpu_s2_sign, fpu_s2_exp[7:0] + 8'd1, fpu_s2_prod[46:24]};
            else                      fpu_norm_out = {fpu_s2_sign, fpu_s2_exp[7:0],        fpu_s2_prod[45:23]};
        end else begin
            if (fpu_s2_mant_sum == 25'd0) fpu_norm_out = 32'd0;
            else if (fpu_s2_mant_sum[24]) fpu_norm_out = {fpu_s2_sign, fpu_s2_exp[7:0] + 8'd1, fpu_s2_mant_sum[23:1]};
            else if (fpu_s2_mant_sum[23]) fpu_norm_out = {fpu_s2_sign, fpu_s2_exp[7:0],        fpu_s2_mant_sum[22:0]};
            else                          fpu_norm_out = {fpu_s2_sign, fpu_s2_exp[7:0] - 8'd1, fpu_s2_mant_sum[21:0], 1'b0};
        end
    end

    // In-flight ALU register mask (for Early AGU base-reg hazard) from registered 1-hot bitmasks
    wire [31:0] alu_inflight = s2_inf_mask | s3_inf_mask | s4_inf_mask;

    // =========================================================================
    // STAGE 1: Ready/Stall-Bit Arbitration + Early AGU
    // =========================================================================
    wire div_inflight = (ENABLE_DSP_FPU != 0) && (div_busy || s2_is_div0 || s3_is_div0);
    wire br_is_s3        = (ENABLE_L1_DMA != 0) && s3_is_bne0;
    reg  br_actual_taken;
    always @(*) begin
        case (s3_rd0[2:0])
            BR_BNE:  br_actual_taken = (s3_a0 != s3_b0);
            BR_BEQ:  br_actual_taken = (s3_a0 == s3_b0);
            BR_BLT:  br_actual_taken = ($signed(s3_a0) < $signed(s3_b0));
            BR_BGE:  br_actual_taken = ($signed(s3_a0) >= $signed(s3_b0));
            BR_BLTU: br_actual_taken = (s3_a0 < s3_b0);
            BR_BGEU: br_actual_taken = (s3_a0 >= s3_b0);
            default: br_actual_taken = (s3_a0 != s3_b0);
        endcase
    end
    wire br_mispred      = br_is_s3 && (br_actual_taken != s3_pred0);

    wire bus_can_issue   = !bus_req_valid || bus_req_ready;
    wire issue_global_ok = !irq_stall;

    wire [WIN_SLOTS-1:0] slot_ready;
    genvar g;
    generate
        for (g = 0; g < WIN_SLOTS; g = g + 1) begin : gen_rdy
            wire [4:0] rd_g  = slot_inst[g][27:23];
            wire [4:0] rs1_g = slot_inst[g][22:18];
            wire [4:0] rs2_g = slot_inst[g][17:13];
            wire base_ok   = !slot_is_load[g] || !alu_inflight[rs1_g];
            wire unit_ok   = !slot_is_div[g]  || !div_inflight;
            wire bus_ok    = !slot_is_load[g] || (DEEP_ULTRA_PIPE ? (!l1a_v || !l1q_v) : bus_can_issue);
            // Ultra (5-stage): 1-cycle interlock on s2_inf_mask so fwd_val reads 100% registered sources
            wire ex_haz    = DEEP_ULTRA_PIPE && (
                                 (slot_need_rs1[g] && s2_inf_mask[rs1_g]) ||
                                 (slot_need_rs2[g] && s2_inf_mask[rs2_g]) ||
                                 (slot_is_mac[g]   && s2_inf_mask[rd_g])
                             );
            assign slot_ready[g] = slot_valid[g] && issue_global_ok
                && (!slot_need_rs1[g]  || reg_ready[rs1_g])
                && (!slot_need_rs2[g]  || reg_ready[rs2_g])
                && (!slot_writes_rd[g] || reg_ready[rd_g])
                && base_ok && unit_ok && bus_ok && !ex_haz;
        end
    endgenerate

    // Bank-0 (slots 0..7) 3-level parallel binary tree (used by Nano/Pro and Ultra Bank 0)
    wire       t0_p0_en = slot_ready[0] | slot_ready[1];
    wire [2:0] t0_p0_id = slot_ready[0] ? 3'd0 : 3'd1;
    wire       t0_p1_en = slot_ready[2] | slot_ready[3];
    wire [2:0] t0_p1_id = slot_ready[2] ? 3'd2 : 3'd3;
    wire       t0_p2_en = slot_ready[4] | slot_ready[5];
    wire [2:0] t0_p2_id = slot_ready[4] ? 3'd4 : 3'd5;
    wire       t0_p3_en = slot_ready[6] | slot_ready[7];
    wire [2:0] t0_p3_id = slot_ready[6] ? 3'd6 : 3'd7;

    wire       t0_q0_en = t0_p0_en | t0_p1_en;
    wire [2:0] t0_q0_id = t0_p0_en ? t0_p0_id : t0_p1_id;
    wire       t0_q1_en = t0_p2_en | t0_p3_en;
    wire [2:0] t0_q1_id = t0_p2_en ? t0_p2_id : t0_p3_id;

    wire       t0_en    = t0_q0_en | t0_q1_en;
    wire [2:0] t0_id    = t0_q0_en ? t0_q0_id : t0_q1_id;

    // Parallel 6-bit mux for primary slot's (w0, rd0) - avoids 32-bit mux on pairing critical path
    wire       t0_w0    = slot_writes_rd[t0_id];
    wire [4:0] t0_rd0   = slot_inst[t0_id][27:23];

    wire       iss0_en, iss1_en;
    wire [3:0] iss0_idx, iss1_idx;
    wire       f0_ok, f1_ok;
    wire [3:0] f0_idx, f1_idx;

    // Free-slot mask for Bank 0 (slots 0..7)
    wire [7:0] fr_m;
    genvar fg;
    generate
        for (fg = 0; fg < 8; fg = fg + 1) begin : gen_fr
            assign fr_m[fg] = !slot_valid[fg];
        end
    endgenerate
    wire       f0_p0_en = fr_m[0] | fr_m[1];
    wire [2:0] f0_p0_id = fr_m[0] ? 3'd0 : 3'd1;
    wire       f0_p1_en = fr_m[2] | fr_m[3];
    wire [2:0] f0_p1_id = fr_m[2] ? 3'd2 : 3'd3;
    wire       f0_p2_en = fr_m[4] | fr_m[5];
    wire [2:0] f0_p2_id = fr_m[4] ? 3'd4 : 3'd5;
    wire       f0_p3_en = fr_m[6] | fr_m[7];
    wire [2:0] f0_p3_id = fr_m[6] ? 3'd6 : 3'd7;
    wire       f0_q0_en = f0_p0_en | f0_p1_en;
    wire [2:0] f0_q0_id = f0_p0_en ? f0_p0_id : f0_p1_id;
    wire       f0_q1_en = f0_p2_en | f0_p3_en;
    wire [2:0] f0_q1_id = f0_p2_en ? f0_p2_id : f0_p3_id;
    wire       f0_t_en  = f0_q0_en | f0_q1_en;
    wire [2:0] f0_t_id  = f0_q0_en ? f0_q0_id : f0_q1_id;

    genvar pg;
    generate
        if (WIN_SLOTS == 16) begin : gen_arb_u16
            // Bank-1 (slots 8..15) 3-level parallel binary tree for b1_en / b1_idx
            wire       b1_p0_en = slot_ready[8]  | slot_ready[9];
            wire [2:0] b1_p0_id = slot_ready[8]  ? 3'd0 : 3'd1;
            wire       b1_p1_en = slot_ready[10] | slot_ready[11];
            wire [2:0] b1_p1_id = slot_ready[10] ? 3'd2 : 3'd3;
            wire       b1_p2_en = slot_ready[12] | slot_ready[13];
            wire [2:0] b1_p2_id = slot_ready[12] ? 3'd4 : 3'd5;
            wire       b1_p3_en = slot_ready[14] | slot_ready[15];
            wire [2:0] b1_p3_id = slot_ready[14] ? 3'd6 : 3'd7;
            wire       b1_q0_en = b1_p0_en | b1_p1_en;
            wire [2:0] b1_q0_id = b1_p0_en ? b1_p0_id : b1_p1_id;
            wire       b1_q1_en = b1_p2_en | b1_p3_en;
            wire [2:0] b1_q1_id = b1_p2_en ? b1_p2_id : b1_p3_id;
            wire       b1_t_en  = b1_q0_en | b1_q1_en;
            wire [2:0] b1_t_id  = b1_q0_en ? b1_q0_id : b1_q1_id;

            // Parallel pair-eligibility vector for Bank-1 slots (8..15) against Bank-0 winner t0_id
            wire [7:0] u1_cand;
            for (pg = 0; pg < 8; pg = pg + 1) begin : gen_u1_cand
                wire [4:0] rd1_p   = slot_inst[pg + 8][27:23];
                wire [4:0] rs1_1_p = slot_inst[pg + 8][22:18];
                wire [4:0] rs2_1_p = slot_inst[pg + 8][17:13];
                assign u1_cand[pg] = slot_ready[pg + 8] && slot_is_alu1[pg + 8] &&
                                     (!t0_w0 || ((rd1_p != t0_rd0) && (rs1_1_p != t0_rd0) &&
                                                 (!slot_need2_1[pg + 8] || (rs2_1_p != t0_rd0))));
            end
            wire       u1_p0_en = u1_cand[0] | u1_cand[1];
            wire [2:0] u1_p0_id = u1_cand[0] ? 3'd0 : 3'd1;
            wire       u1_p1_en = u1_cand[2] | u1_cand[3];
            wire [2:0] u1_p1_id = u1_cand[2] ? 3'd2 : 3'd3;
            wire       u1_p2_en = u1_cand[4] | u1_cand[5];
            wire [2:0] u1_p2_id = u1_cand[4] ? 3'd4 : 3'd5;
            wire       u1_p3_en = u1_cand[6] | u1_cand[7];
            wire [2:0] u1_p3_id = u1_cand[6] ? 3'd6 : 3'd7;
            wire       u1_q0_en = u1_p0_en | u1_p1_en;
            wire [2:0] u1_q0_id = u1_p0_en ? u1_p0_id : u1_p1_id;
            wire       u1_q1_en = u1_p2_en | u1_p3_en;
            wire [2:0] u1_q1_id = u1_p2_en ? u1_p2_id : u1_p3_id;
            wire       u1_t_en  = u1_q0_en | u1_q1_en;
            wire [2:0] u1_t_id  = u1_q0_en ? u1_q0_id : u1_q1_id;

            assign iss0_en  = t0_en | b1_t_en;
            assign iss0_idx = t0_en ? {1'b0, t0_id} : {1'b1, b1_t_id};
            assign iss1_en  = t0_en && u1_t_en;
            assign iss1_idx = {1'b1, u1_t_id};

            // Free-slot 3-level parallel binary tree for Bank 1 (slots 8..15)
            wire [7:0] fr_b1;
            for (fg = 0; fg < 8; fg = fg + 1) begin : gen_fr_b1
                assign fr_b1[fg] = !slot_valid[fg + 8];
            end
            wire       uf1_p0_en = fr_b1[0] | fr_b1[1];
            wire [2:0] uf1_p0_id = fr_b1[0] ? 3'd0 : 3'd1;
            wire       uf1_p1_en = fr_b1[2] | fr_b1[3];
            wire [2:0] uf1_p1_id = fr_b1[2] ? 3'd2 : 3'd3;
            wire       uf1_p2_en = fr_b1[4] | fr_b1[5];
            wire [2:0] uf1_p2_id = fr_b1[4] ? 3'd4 : 3'd5;
            wire       uf1_p3_en = fr_b1[6] | fr_b1[7];
            wire [2:0] uf1_p3_id = fr_b1[6] ? 3'd6 : 3'd7;
            wire       uf1_q0_en = uf1_p0_en | uf1_p1_en;
            wire [2:0] uf1_q0_id = uf1_p0_en ? uf1_p0_id : uf1_p1_id;
            wire       uf1_q1_en = uf1_p2_en | uf1_p3_en;
            wire [2:0] uf1_q1_id = uf1_p2_en ? uf1_p2_id : uf1_p3_id;
            assign f0_ok  = f0_t_en;
            assign f0_idx = {1'b0, f0_t_id};
            assign f1_ok  = uf1_q0_en | uf1_q1_en;
            assign f1_idx = {1'b1, (uf1_q0_en ? uf1_q0_id : uf1_q1_id)};
        end else begin : gen_arb_8
            // Parallel pair-eligibility vector for all 8 slots against iss0
            wire [7:0] t1_cand;
            for (pg = 0; pg < 8; pg = pg + 1) begin : gen_pair_cand
                wire [4:0] rd1_p   = slot_inst[pg][27:23];
                wire [4:0] rs1_1_p = slot_inst[pg][22:18];
                wire [4:0] rs2_1_p = slot_inst[pg][17:13];
                assign t1_cand[pg] = slot_ready[pg] && (pg[2:0] != t0_id) && slot_is_alu1[pg] &&
                                     (!t0_w0 || ((rd1_p != t0_rd0) && (rs1_1_p != t0_rd0) &&
                                                 (!slot_need2_1[pg] || (rs2_1_p != t0_rd0))));
            end
            wire       t1_p0_en = t1_cand[0] | t1_cand[1];
            wire [2:0] t1_p0_id = t1_cand[0] ? 3'd0 : 3'd1;
            wire       t1_p1_en = t1_cand[2] | t1_cand[3];
            wire [2:0] t1_p1_id = t1_cand[2] ? 3'd2 : 3'd3;
            wire       t1_p2_en = t1_cand[4] | t1_cand[5];
            wire [2:0] t1_p2_id = t1_cand[4] ? 3'd4 : 3'd5;
            wire       t1_p3_en = t1_cand[6] | t1_cand[7];
            wire [2:0] t1_p3_id = t1_cand[6] ? 3'd6 : 3'd7;
            wire       t1_q0_en = t1_p0_en | t1_p1_en;
            wire [2:0] t1_q0_id = t1_p0_en ? t1_p0_id : t1_p1_id;
            wire       t1_q1_en = t1_p2_en | t1_p3_en;
            wire [2:0] t1_q1_id = t1_p2_en ? t1_p2_id : t1_p3_id;
            wire       t1_en    = t0_en && (t1_q0_en | t1_q1_en);
            wire [2:0] t1_id    = t1_q0_en ? t1_q0_id : t1_q1_id;

            assign iss0_en  = t0_en;
            assign iss0_idx = {1'b0, t0_id};
            assign iss1_en  = t1_en;
            assign iss1_idx = {1'b0, t1_id};

            // Second free-slot 3-level parallel binary tree (WIN_SLOTS == 8)
            wire [7:0] fr_m2;
            for (fg = 0; fg < 8; fg = fg + 1) begin : gen_fr2
                assign fr_m2[fg] = fr_m[fg] && (fg[2:0] != f0_t_id);
            end
            wire       f1_p0_en = fr_m2[0] | fr_m2[1];
            wire [2:0] f1_p0_id = fr_m2[0] ? 3'd0 : 3'd1;
            wire       f1_p1_en = fr_m2[2] | fr_m2[3];
            wire [2:0] f1_p1_id = fr_m2[2] ? 3'd2 : 3'd3;
            wire       f1_p2_en = fr_m2[4] | fr_m2[5];
            wire [2:0] f1_p2_id = fr_m2[4] ? 3'd4 : 3'd5;
            wire       f1_p3_en = fr_m2[6] | fr_m2[7];
            wire [2:0] f1_p3_id = fr_m2[6] ? 3'd6 : 3'd7;
            wire       f1_q0_en = f1_p0_en | f1_p1_en;
            wire [2:0] f1_q0_id = f1_p0_en ? f1_p0_id : f1_p1_id;
            wire       f1_q1_en = f1_p2_en | f1_p3_en;
            wire [2:0] f1_q1_id = f1_p2_en ? f1_p2_id : f1_p3_id;
            assign f0_ok  = f0_t_en;
            assign f0_idx = {1'b0, f0_t_id};
            assign f1_ok  = f0_t_en && (f1_q0_en | f1_q1_en);
            assign f1_idx = {1'b0, (f1_q0_en ? f1_q0_id : f1_q1_id)};
        end
    endgenerate

    wire [31:0] iss0_inst  = slot_inst[iss0_idx];
    wire [3:0]  iss0_op    = iss0_inst[31:28];
    wire        iss0_is_ld = iss0_en && (iss0_op == OP_LOAD);
    wire        iss0_is_long = (ENABLE_DSP_FPU != 0) && iss0_en &&
                               (iss0_op == OP_MUL || iss0_op == OP_MAC ||
                                iss0_op == OP_DIV || iss0_op == OP_FADD || iss0_op == OP_FMUL);
    wire [31:0] iss0_inf_bit = (!iss0_is_ld && iss0_en && (iss0_op != OP_STORE) && (iss0_op != OP_BNE))
                               ? (32'd1 << iss0_inst[27:23]) : 32'd0;
    wire [31:0] iss1_inf_bit = iss1_en ? (32'd1 << slot_inst[iss1_idx][27:23]) : 32'd0;
    // Nano/Pro Stage 1A Early AGU (constant-folded off on Ultra where AGU moves to Stage 1B)
    wire [15:0] early_addr = (!DEEP_ULTRA_PIPE) ? (rf[iss0_inst[22:18]][15:0] + {3'd0, iss0_inst[12:0]}) : 16'd0;
    wire        early_oob  = (!DEEP_ULTRA_PIPE) && iss0_is_ld && (early_addr >= arena_limit);

    // Ultra Stage 1B Registered AGU (decoupled from Stage 1A arbiter)
    wire [15:0] l1a_addr_comb = DEEP_ULTRA_PIPE ? (rf[l1a_rs1][15:0] + {3'd0, l1a_imm}) : 16'd0;
    wire        l1a_oob_comb  = DEEP_ULTRA_PIPE && (l1a_addr_comb >= arena_limit);

    // Optional Ultra 4-Line 64B Burst L1 Hit Check (Stage 1C: registered l1q_addr)
    // Parallel 4x16:1 per-way word pre-mux driven directly by registered l1q_addr[3:0],
    // keeping 12-bit tag comparators strictly off the word-mux path.
    wire [3:0]  l1_way_hit;
    assign l1_way_hit[0] = (ENABLE_L1_DMA != 0) && l1_valid[0] && (l1_tag[0] == l1q_addr[15:4]);
    assign l1_way_hit[1] = (ENABLE_L1_DMA != 0) && l1_valid[1] && (l1_tag[1] == l1q_addr[15:4]);
    assign l1_way_hit[2] = (ENABLE_L1_DMA != 0) && l1_valid[2] && (l1_tag[2] == l1q_addr[15:4]);
    assign l1_way_hit[3] = (ENABLE_L1_DMA != 0) && l1_valid[3] && (l1_tag[3] == l1q_addr[15:4]);
    wire        l1_hit = |l1_way_hit;

    wire [31:0] l1_way_word0 = (ENABLE_L1_DMA != 0) ? l1_data[{2'd0, l1q_addr[3:0]}] : 32'd0;
    wire [31:0] l1_way_word1 = (ENABLE_L1_DMA != 0) ? l1_data[{2'd1, l1q_addr[3:0]}] : 32'd0;
    wire [31:0] l1_way_word2 = (ENABLE_L1_DMA != 0) ? l1_data[{2'd2, l1q_addr[3:0]}] : 32'd0;
    wire [31:0] l1_way_word3 = (ENABLE_L1_DMA != 0) ? l1_data[{2'd3, l1q_addr[3:0]}] : 32'd0;

    // Stage 1C (Ultra): Registered Store-to-Load Forwarding from S4 store + Write-Gate (newest-first)
    wire s4_st_v     = s4_v0 && !s4_oob0 && (s4_op0 == OP_STORE);
    wire wg_draining = wg_valid[0] && bus_st_ready;
    reg        wg_l1q_fwd_hit;
    reg [31:0] wg_l1q_fwd_data;
    always @(*) begin
        wg_l1q_fwd_hit  = 1'b0;
        wg_l1q_fwd_data = 32'd0;
        if (ENABLE_L1_DMA != 0) begin
            if      (s4_st_v     && (s4_addr0   == l1q_addr)) begin wg_l1q_fwd_hit = 1'b1; wg_l1q_fwd_data = s4_wdata0; end
            else if (wg_valid[3] && (wg_addr[3] == l1q_addr)) begin wg_l1q_fwd_hit = 1'b1; wg_l1q_fwd_data = wg_data[3]; end
            else if (wg_valid[2] && (wg_addr[2] == l1q_addr)) begin wg_l1q_fwd_hit = 1'b1; wg_l1q_fwd_data = wg_data[2]; end
            else if (wg_valid[1] && (wg_addr[1] == l1q_addr)) begin wg_l1q_fwd_hit = 1'b1; wg_l1q_fwd_data = wg_data[1]; end
            else if (wg_valid[0] && (wg_addr[0] == l1q_addr)) begin wg_l1q_fwd_hit = 1'b1; wg_l1q_fwd_data = wg_data[0]; end
        end
    end

    // Single 4:1 root mux (highest-way priority matches original loop semantics)
    wire [31:0] l1_hit_data  = l1_way_hit[3] ? l1_way_word3 :
                               l1_way_hit[2] ? l1_way_word2 :
                               l1_way_hit[1] ? l1_way_word1 :
                               l1_way_hit[0] ? l1_way_word0 : 32'd0;
    wire        l1q_miss_req = (ENABLE_L1_DMA != 0) && l1q_v && !l1q_oob && !wg_l1q_fwd_hit && !l1_hit;
    wire        l1q_stall    = l1q_miss_req && !bus_can_issue;

    assign fetch_ready = f0_ok && f1_ok && !trap_oob && issue_global_ok && !br_mispred;

    // =========================================================================
    // STAGE 3: Dual ALU + 1-Cycle ROL + Store Bounds Check
    // =========================================================================
    function [31:0] alu32;
        input [3:0]  op;
        input [31:0] a;
        input [31:0] b;
        input [12:0] imm;
        reg [4:0] sh;
        reg [4:0] bsh;
        begin
            sh  = imm[4:0];
            bsh = b[4:0];
            case (op)
                OP_ADD:  alu32 = a + b;
                OP_XOR:  alu32 = a ^ b;
                OP_ROL:  alu32 = (a << sh) | (a >> (6'd32 - {1'b0, sh}));
                OP_ADDI: alu32 = a + {{19{imm[12]}}, imm};
                OP_ALU_EXT: begin
                    case (imm[3:0])
                        4'd0:    alu32 = a - b;                                            // SUB
                        4'd1:    alu32 = a & b;                                            // AND
                        4'd2:    alu32 = a | b;                                            // OR
                        4'd3:    alu32 = a << bsh;                                         // SLL
                        4'd4:    alu32 = a >> bsh;                                         // SRL
                        4'd5:    alu32 = $signed(a) >>> bsh;                               // SRA
                        4'd6:    alu32 = ($signed(a) < $signed(b)) ? 32'd1 : 32'd0;        // SLT
                        4'd7:    alu32 = (a < b) ? 32'd1 : 32'd0;                          // SLTU
                        4'd8:    alu32 = (a >> bsh) | (a << (6'd32 - {1'b0, bsh}));        // ROR
                        4'd9:    alu32 = (b == 32'd0) ? 32'd0 : a;                         // CZERO.EQZ
                        4'd10:   alu32 = (b != 32'd0) ? 32'd0 : a;                         // CZERO.NEZ
                        4'd11:   alu32 = (a < b) ? a : b;                                  // MINU
                        4'd12:   alu32 = (a > b) ? a : b;                                  // MAXU
                        default: alu32 = 32'd0;
                    endcase
                end
                OP_LUI:  alu32 = {imm[12:0], 19'd0};
                OP_BITI: begin
                    case (imm[12:11])
                        2'b00:   alu32 = a & {21'd0, imm[10:0]};                           // ANDI
                        2'b01:   alu32 = a | {21'd0, imm[10:0]};                           // ORI
                        2'b10:   alu32 = a ^ {21'd0, imm[10:0]};                           // XORI
                        2'b11:   alu32 = (a >> sh) | (a << (6'd32 - {1'b0, sh}));          // RORI
                        default: alu32 = a;
                    endcase
                end
                default: alu32 = a;
            endcase
        end
    endfunction

    wire [31:0] ex_res0  = alu32(s3_op0, s3_a0, s3_b0, s3_imm0);
    wire [31:0] ex_res1  = alu32(s3_op1, s3_a1, s3_b1, s3_imm1);
    wire [15:0] ex_addr0 = s3_a0[15:0] + {3'd0, s3_imm0};
    wire        ex_oob0  = s3_is_store0 && (ex_addr0 >= arena_limit);

    // =========================================================================
    // STAGE 2: Full Bypass Network (pre-decoded 1-bit write-enable flags)
    // =========================================================================
    wire s3_w0 = s3_w0_r;
    wire s3_w1 = s3_w1_r;
    wire s4_w0 = s4_w0_r;
    wire s4_w1 = s4_w1_r;
    wire ld_core_resp = bus_resp_valid && !bus_resp_is_dma;

    reg [31:0] burst_sel_word;
    always @(*) begin
        if (ENABLE_L1_DMA == 0) burst_sel_word = bus_resp_w0;
        else case (bus_resp_woff)
            4'd0:  burst_sel_word = bus_resp_w0;  4'd1:  burst_sel_word = bus_resp_w1;
            4'd2:  burst_sel_word = bus_resp_w2;  4'd3:  burst_sel_word = bus_resp_w3;
            4'd4:  burst_sel_word = bus_resp_w4;  4'd5:  burst_sel_word = bus_resp_w5;
            4'd6:  burst_sel_word = bus_resp_w6;  4'd7:  burst_sel_word = bus_resp_w7;
            4'd8:  burst_sel_word = bus_resp_w8;  4'd9:  burst_sel_word = bus_resp_w9;
            4'd10: burst_sel_word = bus_resp_w10; 4'd11: burst_sel_word = bus_resp_w11;
            4'd12: burst_sel_word = bus_resp_w12; 4'd13: burst_sel_word = bus_resp_w13;
            4'd14: burst_sel_word = bus_resp_w14; default: burst_sel_word = bus_resp_w15;
        endcase
    end

    // Balanced 2-level forwarding mux:
    //   Nano/Pro (DEEP_ULTRA_PIPE == 0): includes combinational EX bypass (ex_res0/ex_res1) for 0-interlock 1.835 IPC.
    //   Ultra    (DEEP_ULTRA_PIPE != 0): 100% registered bypass sources (s4_res*, mul/fpu/div, load resp, rf).
    function [31:0] fwd_val;
        input [4:0]  r;
        input [31:0] rf_v;
        reg        hit_ex, hit_s4, hit_long;
        reg [31:0] val_ex, val_s4, val_long;
        begin
            // Level-1 Group A: EX bypass (Nano/Pro only)
            if (!DEEP_ULTRA_PIPE && s3_w1 && s3_rd1 == r) begin
                hit_ex = 1'b1; val_ex = ex_res1;
            end else if (!DEEP_ULTRA_PIPE && s3_w0 && s3_rd0 == r) begin
                hit_ex = 1'b1; val_ex = ex_res0;
            end else begin
                hit_ex = 1'b0; val_ex = 32'd0;
            end

            // Level-1 Group B: Registered S4 bypass
            if (s4_w1 && s4_rd1 == r) begin
                hit_s4 = 1'b1; val_s4 = s4_res1;
            end else if (s4_w0 && s4_rd0 == r) begin
                hit_s4 = 1'b1; val_s4 = s4_res0;
            end else begin
                hit_s4 = 1'b0; val_s4 = 32'd0;
            end

            // Level-1 Group C: Long-latency / load response bypass
            if ((ENABLE_DSP_FPU != 0) && mul_s3_v && mul_s3_rd == r) begin
                hit_long = 1'b1; val_long = mul_s3_res;
            end else if ((ENABLE_DSP_FPU != 0) && fpu_s3_v && fpu_s3_rd == r) begin
                hit_long = 1'b1; val_long = fpu_s3_res;
            end else if ((ENABLE_DSP_FPU != 0) && div_done_v && div_done_rd == r) begin
                hit_long = 1'b1; val_long = div_done_res;
            end else if (ld_core_resp && bus_resp_rd == r) begin
                hit_long = 1'b1; val_long = burst_sel_word;
            end else begin
                hit_long = 1'b0; val_long = 32'd0;
            end

            // Level-2 balanced merge (priority: EX > S4 > long/load > RF)
            if      (hit_ex)   fwd_val = val_ex;
            else if (hit_s4)   fwd_val = val_s4;
            else if (hit_long) fwd_val = val_long;
            else               fwd_val = rf_v;
        end
    endfunction

    // Balanced parallel retirement increment (keeps late-arriving l1_hit and ld_core_resp at root)
    wire       ret_br      = br_is_s3;
    wire       ret_s4_0    = s4_v0 && !s4_oob0 && (s4_op0 != OP_NOP);
    wire       ret_s4_1    = s4_v1 && (s4_op1 != OP_NOP);
    wire       ret_mul     = (ENABLE_DSP_FPU != 0) && mul_s3_v;
    wire       ret_fpu     = (ENABLE_DSP_FPU != 0) && fpu_s3_v;
    wire       ret_div     = (ENABLE_DSP_FPU != 0) && div_done_v;
    wire       ret_l1_hit  = (ENABLE_L1_DMA != 0) && l1q_v && !l1q_oob && (wg_l1q_fwd_hit || l1_hit);
    wire       ret_ld_resp = ld_core_resp;
    wire [1:0] ret_grp_a   = {1'b0, ret_br}   + {1'b0, ret_s4_0};
    wire [1:0] ret_grp_b   = {1'b0, ret_s4_1} + {1'b0, ret_mul};
    wire [1:0] ret_grp_c   = {1'b0, ret_fpu}  + {1'b0, ret_div};
    wire [1:0] ret_grp_d   = {1'b0, ret_l1_hit} + {1'b0, ret_ld_resp};
    wire [2:0] ret_sum_e   = {1'b0, ret_grp_a} + {1'b0, ret_grp_b};
    wire [2:0] ret_sum_l   = {1'b0, ret_grp_c} + {1'b0, ret_grp_d};
    wire [3:0] ret_inc_w   = {1'b0, ret_sum_e} + {1'b0, ret_sum_l};

    integer k;
    reg [31:0] next_rem_shift;

    // Async-reset block: control flags, valid bits, counters, and rf[0:31] (TB uses rf[31]==0 base).
    // Pure data-storage arrays (slot_inst, slot_pred, wg_addr, wg_data, l1_tag, l1_data,
    // l1q_addr/rd/oob, dma_cur_base/rem_words, pf_target_line) live in the unreset always @(posedge clk)
    // block below so synthesis emits smaller/faster DFF_X1 cells and slashes rst_n tree fanout.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 32; k = k + 1) rf[k] <= 32'd0;
            reg_ready <= 32'hFFFF_FFFF;
            for (k = 0; k < WIN_SLOTS; k = k + 1) slot_valid[k] <= 1'b0;
            for (k = 0; k < 4; k = k + 1) begin
                wg_valid[k] <= 1'b0;
                l1_valid[k] <= 1'b0;
            end
            for (k = 0; k < 16; k = k + 1) bht[k] <= 2'b10;
            l1_repl_ptr <= 2'd0; pf_last_line <= 12'hFFF; pf_pending <= 1'b0;
            dma_busy <= 1'b0; dma_done <= 1'b0;
            irq_pending <= 8'd0; irq_service_rem <= 3'd0; irq_ack <= 1'b0; irq_serviced_cnt <= 32'd0;
            branch_flush <= 1'b0; mispred_cnt <= 32'd0; br_idx_cnt <= 4'd0;
            s2_v0 <= 0; s2_v1 <= 0; s2_pred0 <= 0; s2_inf0 <= 0; s2_is_div0 <= 0;
            s3_v0 <= 0; s3_v1 <= 0; s3_pred0 <= 0;
            s3_inf0 <= 0; s3_w0_r <= 0; s3_w1_r <= 0;
            s3_is_div0 <= 0; s3_is_bne0 <= 0; s3_is_store0 <= 0; s3_to_s4_0 <= 0;
            s3_is_mul0 <= 0; s3_is_mac0 <= 0; s3_is_fpu0 <= 0; s3_is_fmul0 <= 0;
            s4_v0 <= 0; s4_v1 <= 0; s4_inf0 <= 0; s4_w0_r <= 0; s4_w1_r <= 0;
            s2_inf_mask <= 32'd0; s3_inf_mask <= 32'd0; s4_inf_mask <= 32'd0;
            l1a_v <= 1'b0; l1a_agu_done <= 1'b0;
            l1q_v <= 1'b0;
            mul_s1_v <= 0; mul_s2_v <= 0; mul_s3_v <= 0;
            div_busy <= 0; div_done_v <= 0; div_cnt <= 0;
            fpu_s1_v <= 0; fpu_s2_v <= 0; fpu_s3_v <= 0;
            bus_req_valid <= 0; bus_req_addr <= 0; bus_req_is_dma <= 0; bus_req_rd <= 0; bus_req_woff <= 0;
            bus_st_valid <= 0; bus_st_addr <= 0; bus_st_wdata <= 0;
            trap_oob <= 0; retired_cnt <= 0; cycle_cnt <= 0;
        end else if (!trap_oob) begin
            cycle_cnt      <= cycle_cnt + 32'd1;
            if (bus_req_ready) begin
                bus_req_valid  <= 1'b0;
                bus_req_is_dma <= 1'b0;
            end
            bus_st_valid   <= 1'b0;
            irq_ack        <= 1'b0;
            div_done_v     <= 1'b0;
            branch_flush   <= 1'b0;
            dma_done       <= 1'b0;

            // NVIC-lite
            irq_pending <= irq_pending | irq_lines;
            if (irq_service_rem != 3'd0) irq_service_rem <= irq_service_rem - 3'd1;
            else if (irq_any) begin
                irq_service_rem  <= 3'd4;
                irq_ack          <= 1'b1;
                irq_pending      <= 8'd0;
                irq_serviced_cnt <= irq_serviced_cnt + 32'd1;
            end

            // Async DMA Trigger (Ultra)
            if ((ENABLE_L1_DMA != 0) && dma_start && !dma_busy) begin
                dma_busy <= 1'b1;
            end

            // Branch Resolution (Ultra)
            if (br_is_s3) begin
                br_idx_cnt <= br_idx_cnt + 4'd1;
                if (br_actual_taken && bht[br_idx_cnt] != 2'b11)       bht[br_idx_cnt] <= bht[br_idx_cnt] + 2'd1;
                else if (!br_actual_taken && bht[br_idx_cnt] != 2'b00) bht[br_idx_cnt] <= bht[br_idx_cnt] - 2'd1;
                if (br_mispred) begin
                    branch_flush <= 1'b1;
                    mispred_cnt  <= mispred_cnt + 32'd1;
                end
            end

            // STAGE 1C (Ultra): Registered Store-to-Load Forward / L1 Tag Lookup + Hit Retire / Miss Launch
            if ((ENABLE_L1_DMA != 0) && l1q_v) begin
                if (l1q_oob) begin
                    trap_oob <= 1'b1;
                    l1q_v    <= 1'b0;
                end else if (wg_l1q_fwd_hit) begin
                    rf[l1q_rd]        <= wg_l1q_fwd_data;
                    reg_ready[l1q_rd] <= 1'b1;
                    l1q_v             <= 1'b0;
                end else if (l1_hit) begin
                    rf[l1q_rd]        <= l1_hit_data;
                    reg_ready[l1q_rd] <= 1'b1;
                    l1q_v             <= 1'b0;
                    if (l1q_addr[3:0] >= 4'd8 && l1q_addr[15:4] != pf_last_line) begin
                        pf_last_line <= l1q_addr[15:4];
                        pf_pending   <= 1'b1;
                    end
                end else if (bus_can_issue) begin
                    bus_req_valid  <= 1'b1;
                    bus_req_addr   <= {l1q_addr[15:4], 4'd0};
                    bus_req_is_dma <= 1'b0;
                    bus_req_rd     <= l1q_rd;
                    bus_req_woff   <= l1q_addr[3:0];
                    pf_last_line   <= l1q_addr[15:4];
                    pf_pending     <= 1'b1;
                    l1q_v          <= 1'b0;
                end
            end

            // STAGE 1B (Ultra): Registered AGU advance into Stage 1C (runs even during br_mispred).
            // Unconditionally captures AGU result when l1q_stall is high so rf[l1a_rs1] is always read at T+1 (WAR-free).
            if (DEEP_ULTRA_PIPE && l1a_v) begin
                if (!l1q_stall) begin
                    l1q_v        <= 1'b1;
                    l1a_v        <= 1'b0;
                    l1a_agu_done <= 1'b0;
                end else if (!l1a_agu_done) begin
                    l1a_agu_done <= 1'b1;
                end
            end

            // STAGE 1A: Early AGU + Dispatch (Ultra splits Load into 1A Issue -> 1B AGU -> 1C Tag/Fwd/L1 Hit)
            if (!br_mispred) begin
                if (iss0_is_ld) begin
                    s2_v0 <= 1'b0; s2_inf0 <= 1'b0; s2_is_div0 <= 1'b0;
                    if (DEEP_ULTRA_PIPE) begin
                        // slot_ready guarantees !l1a_v on Ultra (zero dependency on l1q_stall / bus_req_ready)
                        slot_valid[iss0_idx]        <= 1'b0;
                        reg_ready[iss0_inst[27:23]] <= 1'b0;
                        l1a_v                       <= 1'b1;
                        l1a_agu_done                <= 1'b0;
                    end else if (!l1q_stall) begin
                        slot_valid[iss0_idx]        <= 1'b0;
                        reg_ready[iss0_inst[27:23]] <= 1'b0;
                        if (early_oob) begin
                            trap_oob <= 1'b1;
                        end else begin
                            bus_req_valid  <= 1'b1;
                            bus_req_addr   <= early_addr;
                            bus_req_is_dma <= 1'b0;
                            bus_req_rd     <= iss0_inst[27:23];
                            bus_req_woff   <= early_addr[3:0];
                        end
                    end
                end else begin
                    if ((ENABLE_L1_DMA != 0) && !l1q_miss_req) begin
                        if (dma_busy && bus_can_issue) begin
                            bus_req_valid  <= 1'b1;
                            bus_req_addr   <= {dma_cur_base[15:4], 4'd0};
                            bus_req_is_dma <= 1'b1;
                            if (dma_rem_words <= 6'd16) begin
                                dma_busy <= 1'b0; dma_done <= 1'b1;
                            end
                        end else if (pf_pending && bus_can_issue && ({pf_target_line, 4'd0} < arena_limit)) begin
                            bus_req_valid  <= 1'b1;
                            bus_req_addr   <= {pf_target_line, 4'd0};
                            bus_req_is_dma <= 1'b1;
                            pf_pending     <= 1'b0;
                        end
                    end

                    s2_v0      <= iss0_en;
                    s2_inf0    <= iss0_en && (iss0_op != OP_STORE) && (iss0_op != OP_BNE);
                    s2_is_div0 <= iss0_en && (iss0_op == OP_DIV);
                    if (iss0_en) begin
                        slot_valid[iss0_idx] <= 1'b0;
                        s2_op0   <= iss0_op;
                        s2_rd0   <= iss0_inst[27:23];
                        s2_rs1_0 <= iss0_inst[22:18];
                        s2_rs2_0 <= iss0_inst[17:13];
                        s2_imm0  <= iss0_inst[12:0];
                        s2_pred0 <= slot_pred[iss0_idx];
                        if (iss0_is_long) reg_ready[iss0_inst[27:23]] <= 1'b0;
                    end
                end

                s2_v1 <= iss1_en;
                s2_inf_mask <= iss0_inf_bit | iss1_inf_bit;
                if (iss1_en) begin
                    slot_valid[iss1_idx] <= 1'b0;
                    s2_op1   <= slot_inst[iss1_idx][31:28];
                    s2_rd1   <= slot_inst[iss1_idx][27:23];
                    s2_rs1_1 <= slot_inst[iss1_idx][22:18];
                    s2_rs2_1 <= slot_inst[iss1_idx][17:13];
                    s2_imm1  <= slot_inst[iss1_idx][12:0];
                end

                if (fetch_ready) begin
                    if (fetch_valid0 && f0_ok) slot_valid[f0_idx] <= 1'b1;
                    if (fetch_valid1 && f1_ok) slot_valid[f1_idx] <= 1'b1;
                end
            end else begin
                s2_v0       <= 1'b0;
                s2_v1       <= 1'b0;
                s2_inf0     <= 1'b0;
                s2_is_div0  <= 1'b0;
                s2_inf_mask <= 32'd0;
            end

            // STAGE 2 -> STAGE 3 (pre-decode s2_op0/s2_op1 into 1-bit registered flags)
            s3_v0 <= s2_v0; s3_op0 <= s2_op0; s3_rd0 <= s2_rd0; s3_imm0 <= s2_imm0; s3_pred0 <= s2_pred0;
            s3_inf_mask  <= s2_inf_mask;
            s3_inf0      <= s2_v0 && (s2_op0 != OP_STORE) && (s2_op0 != OP_BNE);
            s3_w0_r      <= s2_v0 && (s2_op0 == OP_ADD || s2_op0 == OP_XOR || s2_op0 == OP_ROL || s2_op0 == OP_ADDI ||
                                      s2_op0 == OP_ALU_EXT || s2_op0 == OP_LUI || s2_op0 == OP_BITI);
            s3_is_div0   <= s2_v0 && (s2_op0 == OP_DIV);
            s3_is_bne0   <= s2_v0 && (s2_op0 == OP_BNE);
            s3_is_store0 <= s2_v0 && (s2_op0 == OP_STORE);
            s3_to_s4_0   <= s2_v0 && ((s2_op0 <= OP_ADDI) || (s2_op0 >= OP_ALU_EXT));
            s3_is_mul0   <= s2_v0 && (s2_op0 == OP_MUL || s2_op0 == OP_MAC);
            s3_is_mac0   <= (s2_op0 == OP_MAC);
            s3_is_fpu0   <= s2_v0 && (s2_op0 == OP_FADD || s2_op0 == OP_FMUL);
            s3_is_fmul0  <= (s2_op0 == OP_FMUL);
            s3_a0 <= fwd_val(s2_rs1_0, rf[s2_rs1_0]);
            s3_b0 <= fwd_val(s2_rs2_0, rf[s2_rs2_0]);
            s3_acc0 <= fwd_val(s2_rd0, rf[s2_rd0]);

            s3_v1 <= s2_v1; s3_op1 <= s2_op1; s3_rd1 <= s2_rd1; s3_imm1 <= s2_imm1;
            s3_w1_r <= s2_v1 && (s2_op1 == OP_ADD || s2_op1 == OP_XOR || s2_op1 == OP_ROL || s2_op1 == OP_ADDI ||
                                 s2_op1 == OP_ALU_EXT || s2_op1 == OP_LUI || s2_op1 == OP_BITI);
            s3_a1 <= fwd_val(s2_rs1_1, rf[s2_rs1_1]);
            s3_b1 <= fwd_val(s2_rs2_1, rf[s2_rs2_1]);

            // STAGE 3 -> STAGE 4 (ALU/Store)
            s4_inf_mask <= ((s3_to_s4_0 && s3_inf0) ? (32'd1 << s3_rd0) : 32'd0) |
                           (s3_v1 ? (32'd1 << s3_rd1) : 32'd0);
            if (s3_to_s4_0) begin
                s4_v0 <= 1'b1; s4_op0 <= s3_op0; s4_rd0 <= s3_rd0;
                s4_inf0 <= s3_inf0; s4_w0_r <= s3_w0_r;
                s4_res0 <= ex_res0; s4_addr0 <= ex_addr0; s4_wdata0 <= s3_b0; s4_oob0 <= ex_oob0;
            end else begin
                s4_v0 <= 1'b0; s4_inf0 <= 1'b0; s4_w0_r <= 1'b0;
            end

            s4_v1 <= s3_v1; s4_w1_r <= s3_w1_r; s4_op1 <= s3_op1; s4_rd1 <= s3_rd1; s4_res1 <= ex_res1;

            // Optional Pro/Ultra: Balanced 4-Cyc MUL/MAC + 4-Cyc FP32 FPU + 32-Cyc DIV
            if (ENABLE_DSP_FPU != 0) begin
                // MUL/MAC Stage 1: 8-bit x 32-bit tiny partial products
                mul_s1_v <= s3_is_mul0;
                if (s3_is_mul0) begin
                    mul_s1_mac <= s3_is_mac0; mul_s1_rd <= s3_rd0; mul_s1_acc <= s3_acc0;
                    mul_p0 <= s3_a0 * s3_b0[7:0];
                    mul_p1 <= (s3_a0[23:0] * s3_b0[15:8])  << 8;
                    mul_p2 <= (s3_a0[15:0] * s3_b0[23:16]) << 16;
                    mul_p3 <= (s3_a0[7:0]  * s3_b0[31:24]) << 24;
                end
                // MUL/MAC Stage 2: pairwise sum
                mul_s2_v <= mul_s1_v;
                if (mul_s1_v) begin
                    mul_s2_mac <= mul_s1_mac; mul_s2_rd <= mul_s1_rd; mul_s2_acc <= mul_s1_acc;
                    mul_sum_lo <= mul_p0 + mul_p1;
                    mul_sum_hi <= mul_p2 + mul_p3;
                end
                // MUL/MAC Stage 3: final sum + MAC
                mul_s3_v <= mul_s2_v;
                if (mul_s2_v) begin
                    mul_s3_rd  <= mul_s2_rd;
                    mul_s3_res <= (mul_sum_lo + mul_sum_hi) + (mul_s2_mac ? mul_s2_acc : 32'd0);
                end

                // FP32 FPU Stage 1: 24x8 tiny partial products OR align+add
                fpu_s1_v <= s3_is_fpu0;
                if (s3_is_fpu0) begin
                    fpu_s1_rd <= s3_rd0; fpu_s1_ismul <= s3_is_fmul0;
                    if (s3_is_fmul0) begin
                        fpu_s1_sign <= fa_sa ^ fa_sb;
                        fpu_s1_exp  <= {1'b0, fa_ea} + {1'b0, fa_eb} - 9'd127;
                        fpu_s1_p0   <= fa_ma * fa_mb[7:0];
                        fpu_s1_p1   <= fa_ma * fa_mb[15:8];
                        fpu_s1_p2   <= fa_ma * fa_mb[23:16];
                    end else begin
                        fpu_s1_sign <= fa_res_sign; fpu_s1_exp <= {1'b0, fa_emax}; fpu_s1_mant_sum <= fa_res_mant;
                    end
                end
                // FP32 Stage 2: sum partial products
                fpu_s2_v <= fpu_s1_v;
                if (fpu_s1_v) begin
                    fpu_s2_rd <= fpu_s1_rd; fpu_s2_ismul <= fpu_s1_ismul;
                    fpu_s2_sign <= fpu_s1_sign; fpu_s2_exp <= fpu_s1_exp;
                    fpu_s2_mant_sum <= fpu_s1_mant_sum;
                    fpu_s2_prod <= {16'd0, fpu_s1_p0} + {8'd0, fpu_s1_p1, 8'd0} + {fpu_s1_p2, 16'd0};
                end
                // FP32 Stage 3: normalize
                fpu_s3_v <= fpu_s2_v;
                if (fpu_s2_v) begin fpu_s3_rd <= fpu_s2_rd; fpu_s3_res <= fpu_norm_out; end

                // 32-Cyc Non-Blocking DIV
                if (s3_is_div0 && !div_busy) begin
                    div_busy <= 1'b1; div_rd <= s3_rd0; div_cnt <= 6'd32;
                    div_dividend <= s3_a0; div_divisor <= (s3_b0 == 32'd0) ? 32'd1 : s3_b0;
                    div_rem <= 32'd0; div_quot <= 32'd0;
                end else if (div_busy) begin
                    next_rem_shift = {div_rem[30:0], div_dividend[31]};
                    div_dividend   <= {div_dividend[30:0], 1'b0};
                    if (next_rem_shift >= div_divisor) begin
                        div_rem <= next_rem_shift - div_divisor; div_quot <= {div_quot[30:0], 1'b1};
                    end else begin
                        div_rem <= next_rem_shift; div_quot <= {div_quot[30:0], 1'b0};
                    end
                    if (div_cnt == 6'd1) begin
                        div_busy <= 1'b0; div_done_v <= 1'b1; div_done_rd <= div_rd;
                        div_done_res <= (next_rem_shift >= div_divisor) ? {div_quot[30:0], 1'b1} : {div_quot[30:0], 1'b0};
                    end else div_cnt <= div_cnt - 6'd1;
                end
            end

            // STAGE 4: Writeback & Store Write-Commit Gate (control/rf/valid only; data arrays below)
            // Unified drain+enqueue handles simultaneous wg_draining && s4_st_v with zero bubbles or drops.
            if (wg_draining) begin
                bus_st_valid <= 1'b1; bus_st_addr <= wg_addr[0]; bus_st_wdata <= wg_data[0];
            end
            if (wg_draining && s4_st_v) begin
                wg_valid[0] <= 1'b1;
                wg_valid[1] <= wg_valid[1];
                wg_valid[2] <= wg_valid[2];
                wg_valid[3] <= wg_valid[3];
            end else if (wg_draining) begin
                wg_valid[0] <= wg_valid[1];
                wg_valid[1] <= wg_valid[2];
                wg_valid[2] <= wg_valid[3];
                wg_valid[3] <= 1'b0;
            end else if (s4_st_v) begin
                if (!wg_valid[0])      wg_valid[0] <= 1'b1;
                else if (!wg_valid[1]) wg_valid[1] <= 1'b1;
                else if (!wg_valid[2]) wg_valid[2] <= 1'b1;
                else                   wg_valid[3] <= 1'b1;
            end

            if (s4_v0) begin
                if (s4_oob0) trap_oob <= 1'b1;
                else if (s4_op0 != OP_STORE && s4_op0 != OP_NOP) begin
                    rf[s4_rd0] <= s4_res0;
                end
            end

            if (s4_v1 && s4_op1 != OP_NOP) rf[s4_rd1] <= s4_res1;
            if ((ENABLE_DSP_FPU != 0) && mul_s3_v)   begin rf[mul_s3_rd]   <= mul_s3_res;   reg_ready[mul_s3_rd]   <= 1'b1; end
            if ((ENABLE_DSP_FPU != 0) && fpu_s3_v)   begin rf[fpu_s3_rd]   <= fpu_s3_res;   reg_ready[fpu_s3_rd]   <= 1'b1; end
            if ((ENABLE_DSP_FPU != 0) && div_done_v) begin rf[div_done_rd] <= div_done_res; reg_ready[div_done_rd] <= 1'b1; end

            // Load / Burst Fill Response (control/rf/valid only; l1_tag/l1_data below)
            if (bus_resp_valid) begin
                if (ENABLE_L1_DMA != 0) begin
                    l1_valid[l1_repl_ptr] <= 1'b1;
                    l1_repl_ptr           <= l1_repl_ptr + 2'd1;
                end
                if (!bus_resp_is_dma) begin
                    rf[bus_resp_rd]        <= burst_sel_word;
                    reg_ready[bus_resp_rd] <= 1'b1;
                end
            end

            retired_cnt <= retired_cnt + {28'd0, ret_inc_w};
        end
    end

    // Unreset data-storage arrays (no rst_n load -> smaller/faster DFF_X1 cells on ASIC PnR).
    // Every element is strictly qualified by its async-reset valid flag above.
    wire [3:0] f0_op = fetch_inst0[31:28];
    wire [3:0] f1_op = fetch_inst1[31:28];
    integer kd;
    reg [1:0] fill_way_d;
    always @(posedge clk) begin
        if (!trap_oob) begin
            // Async DMA payload descriptors (guarded by dma_busy)
            if ((ENABLE_L1_DMA != 0) && dma_start && !dma_busy) begin
                dma_cur_base  <= dma_src_base;
                dma_rem_words <= dma_words;
            end

            // Prefetch target line (guarded by pf_pending; suppressed on ST->LD forward)
            if ((ENABLE_L1_DMA != 0) && l1q_v && !l1q_oob && !wg_l1q_fwd_hit) begin
                if (l1_hit) begin
                    if (l1q_addr[3:0] >= 4'd8 && l1q_addr[15:4] != pf_last_line)
                        pf_target_line <= l1q_addr[15:4] + 12'd1;
                end else if (bus_can_issue) begin
                    pf_target_line <= l1q_addr[15:4] + 12'd1;
                end
            end

            // Stage 1B (Ultra) AGU data capture/advance (unreset; guarded by l1a_v / l1a_agu_done / l1q_v)
            if (DEEP_ULTRA_PIPE && l1a_v) begin
                if (!l1q_stall) begin
                    l1q_addr <= l1a_agu_done ? l1a_addr_q : l1a_addr_comb;
                    l1q_oob  <= l1a_agu_done ? l1a_oob_q  : l1a_oob_comb;
                    l1q_rd   <= l1a_rd;
                end else if (!l1a_agu_done) begin
                    l1a_addr_q <= l1a_addr_comb;
                    l1a_oob_q  <= l1a_oob_comb;
                end
            end

            if (!br_mispred) begin
                if (iss0_is_ld) begin
                    if (DEEP_ULTRA_PIPE) begin
                        l1a_rs1 <= iss0_inst[22:18];
                        l1a_imm <= iss0_inst[12:0];
                        l1a_rd  <= iss0_inst[27:23];
                    end
                end else if ((ENABLE_L1_DMA != 0) && !l1q_miss_req && dma_busy && bus_can_issue) begin
                    if (dma_rem_words <= 6'd16) begin
                        dma_rem_words <= 6'd0;
                    end else begin
                        dma_cur_base  <= dma_cur_base + 16'd16;
                        dma_rem_words <= dma_rem_words - 6'd16;
                    end
                end

                // Dispatch window instruction payloads & pre-decoded wakeup flags (guarded by slot_valid)
                if (fetch_ready) begin
                    if (fetch_valid0 && f0_ok) begin
                        slot_inst[f0_idx]      <= fetch_inst0;
                        slot_pred[f0_idx]      <= fetch_pred0;
                        slot_need_rs1[f0_idx]  <= (f0_op != OP_NOP) && (f0_op != OP_LUI);
                        slot_need_rs2[f0_idx]  <= (f0_op == OP_ADD) || (f0_op == OP_XOR) || (f0_op == OP_STORE) ||
                                                  (f0_op == OP_MUL) || (f0_op == OP_MAC) || (f0_op == OP_DIV) ||
                                                  (f0_op == OP_FADD) || (f0_op == OP_FMUL) || (f0_op == OP_BNE) ||
                                                  (f0_op == OP_ALU_EXT);
                        slot_writes_rd[f0_idx] <= (f0_op != OP_NOP) && (f0_op != OP_STORE) && (f0_op != OP_BNE);
                        slot_is_load[f0_idx]   <= (f0_op == OP_LOAD);
                        slot_is_div[f0_idx]    <= (f0_op == OP_DIV);
                        slot_is_mac[f0_idx]    <= (f0_op == OP_MAC);
                        slot_need2_1[f0_idx]   <= (f0_op == OP_ADD) || (f0_op == OP_XOR) || (f0_op == OP_ALU_EXT);
                        slot_is_alu1[f0_idx]   <= (f0_op == OP_ADD) || (f0_op == OP_XOR) || (f0_op == OP_ROL) ||
                                                  (f0_op == OP_ADDI) || (f0_op == OP_NOP) ||
                                                  (f0_op == OP_ALU_EXT) || (f0_op == OP_LUI) || (f0_op == OP_BITI);
                    end
                    if (fetch_valid1 && f1_ok) begin
                        slot_inst[f1_idx]      <= fetch_inst1;
                        slot_pred[f1_idx]      <= 1'b0;
                        slot_need_rs1[f1_idx]  <= (f1_op != OP_NOP) && (f1_op != OP_LUI);
                        slot_need_rs2[f1_idx]  <= (f1_op == OP_ADD) || (f1_op == OP_XOR) || (f1_op == OP_STORE) ||
                                                  (f1_op == OP_MUL) || (f1_op == OP_MAC) || (f1_op == OP_DIV) ||
                                                  (f1_op == OP_FADD) || (f1_op == OP_FMUL) || (f1_op == OP_BNE) ||
                                                  (f1_op == OP_ALU_EXT);
                        slot_writes_rd[f1_idx] <= (f1_op != OP_NOP) && (f1_op != OP_STORE) && (f1_op != OP_BNE);
                        slot_is_load[f1_idx]   <= (f1_op == OP_LOAD);
                        slot_is_div[f1_idx]    <= (f1_op == OP_DIV);
                        slot_is_mac[f1_idx]    <= (f1_op == OP_MAC);
                        slot_need2_1[f1_idx]   <= (f1_op == OP_ADD) || (f1_op == OP_XOR) || (f1_op == OP_ALU_EXT);
                        slot_is_alu1[f1_idx]   <= (f1_op == OP_ADD) || (f1_op == OP_XOR) || (f1_op == OP_ROL) ||
                                                  (f1_op == OP_ADDI) || (f1_op == OP_NOP) ||
                                                  (f1_op == OP_ALU_EXT) || (f1_op == OP_LUI) || (f1_op == OP_BITI);
                    end
                end
            end

            // Store Write-Commit Gate payload shift/push (guarded by wg_valid; race-free simultaneous drain+enqueue)
            if (wg_draining && s4_st_v) begin
                if (!wg_valid[1]) begin
                    wg_addr[0] <= s4_addr0; wg_data[0] <= s4_wdata0;
                end else if (!wg_valid[2]) begin
                    wg_addr[0] <= wg_addr[1]; wg_data[0] <= wg_data[1];
                    wg_addr[1] <= s4_addr0;   wg_data[1] <= s4_wdata0;
                end else if (!wg_valid[3]) begin
                    wg_addr[0] <= wg_addr[1]; wg_data[0] <= wg_data[1];
                    wg_addr[1] <= wg_addr[2]; wg_data[1] <= wg_data[2];
                    wg_addr[2] <= s4_addr0;   wg_data[2] <= s4_wdata0;
                end else begin
                    wg_addr[0] <= wg_addr[1]; wg_data[0] <= wg_data[1];
                    wg_addr[1] <= wg_addr[2]; wg_data[1] <= wg_data[2];
                    wg_addr[2] <= wg_addr[3]; wg_data[2] <= wg_data[3];
                    wg_addr[3] <= s4_addr0;   wg_data[3] <= s4_wdata0;
                end
            end else if (wg_draining) begin
                wg_addr[0] <= wg_addr[1]; wg_data[0] <= wg_data[1];
                wg_addr[1] <= wg_addr[2]; wg_data[1] <= wg_data[2];
                wg_addr[2] <= wg_addr[3]; wg_data[2] <= wg_data[3];
            end else if (s4_st_v) begin
                if (!wg_valid[0])      begin wg_addr[0] <= s4_addr0; wg_data[0] <= s4_wdata0; end
                else if (!wg_valid[1]) begin wg_addr[1] <= s4_addr0; wg_data[1] <= s4_wdata0; end
                else if (!wg_valid[2]) begin wg_addr[2] <= s4_addr0; wg_data[2] <= s4_wdata0; end
                else                   begin wg_addr[3] <= s4_addr0; wg_data[3] <= s4_wdata0; end
            end
            if (s4_st_v && (ENABLE_L1_DMA != 0)) begin
                for (kd = 0; kd < 4; kd = kd + 1)
                    if (l1_valid[kd] && l1_tag[kd] == s4_addr0[15:4])
                        l1_data[{kd[1:0], s4_addr0[3:0]}] <= s4_wdata0;
            end

            // L1 Cache tag & 64B burst line fill (guarded by l1_valid)
            if ((ENABLE_L1_DMA != 0) && bus_resp_valid) begin
                fill_way_d = l1_repl_ptr;
                l1_tag[fill_way_d]             <= bus_resp_base[15:4];
                l1_data[{fill_way_d, 4'd0}]    <= bus_resp_w0;  l1_data[{fill_way_d, 4'd1}]  <= bus_resp_w1;
                l1_data[{fill_way_d, 4'd2}]    <= bus_resp_w2;  l1_data[{fill_way_d, 4'd3}]  <= bus_resp_w3;
                l1_data[{fill_way_d, 4'd4}]    <= bus_resp_w4;  l1_data[{fill_way_d, 4'd5}]  <= bus_resp_w5;
                l1_data[{fill_way_d, 4'd6}]    <= bus_resp_w6;  l1_data[{fill_way_d, 4'd7}]  <= bus_resp_w7;
                l1_data[{fill_way_d, 4'd8}]    <= bus_resp_w8;  l1_data[{fill_way_d, 4'd9}]  <= bus_resp_w9;
                l1_data[{fill_way_d, 4'd10}]   <= bus_resp_w10; l1_data[{fill_way_d, 4'd11}] <= bus_resp_w11;
                l1_data[{fill_way_d, 4'd12}]   <= bus_resp_w12; l1_data[{fill_way_d, 4'd13}] <= bus_resp_w13;
                l1_data[{fill_way_d, 4'd14}]   <= bus_resp_w14; l1_data[{fill_way_d, 4'd15}] <= bus_resp_w15;
            end
        end
    end
endmodule

// 3 Clean Product-Tier Wrappers (100% Same Single ISA!)
module fmx_nano (
    input wire clk, input wire rst_n,
    input wire fetch_valid0, input wire [31:0] fetch_inst0,
    input wire fetch_valid1, input wire [31:0] fetch_inst1,
    output wire fetch_ready, input wire [15:0] arena_limit,
    input wire [7:0] irq_lines, input wire [7:0] irq_mask, output wire irq_ack,
    output wire bus_req_valid, input wire bus_req_ready, output wire [15:0] bus_req_addr, output wire [4:0] bus_req_rd,
    input wire bus_resp_valid, input wire [4:0] bus_resp_rd, input wire [31:0] bus_resp_rdata,
    output wire bus_st_valid, input wire bus_st_ready, output wire [15:0] bus_st_addr, output wire [31:0] bus_st_wdata,
    output wire trap_oob, output wire [31:0] retired_cnt, output wire [31:0] cycle_cnt
);
    fmx_df_family #(.WIN_SLOTS(8), .ENABLE_DSP_FPU(0), .ENABLE_L1_DMA(0)) u_core (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(1'b0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1), .fetch_ready(fetch_ready),
        .branch_flush(), .mispred_cnt(), .arena_limit(arena_limit),
        .irq_lines(irq_lines), .irq_mask(irq_mask), .irq_ack(irq_ack), .irq_serviced_cnt(),
        .dma_start(1'b0), .dma_src_base(16'd0), .dma_words(6'd0), .dma_busy(), .dma_done(),
        .bus_req_valid(bus_req_valid), .bus_req_ready(bus_req_ready), .bus_req_addr(bus_req_addr),
        .bus_req_is_dma(), .bus_req_rd(bus_req_rd), .bus_req_woff(),
        .bus_resp_valid(bus_resp_valid), .bus_resp_is_dma(1'b0), .bus_resp_base(16'd0), .bus_resp_woff(4'd0),
        .bus_resp_rd(bus_resp_rd), .bus_resp_w0(bus_resp_rdata),
        .bus_resp_w1(32'd0), .bus_resp_w2(32'd0), .bus_resp_w3(32'd0), .bus_resp_w4(32'd0), .bus_resp_w5(32'd0),
        .bus_resp_w6(32'd0), .bus_resp_w7(32'd0), .bus_resp_w8(32'd0), .bus_resp_w9(32'd0), .bus_resp_w10(32'd0),
        .bus_resp_w11(32'd0), .bus_resp_w12(32'd0), .bus_resp_w13(32'd0), .bus_resp_w14(32'd0), .bus_resp_w15(32'd0),
        .bus_st_valid(bus_st_valid), .bus_st_ready(bus_st_ready), .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );
endmodule

module fmx_pro (
    input wire clk, input wire rst_n,
    input wire fetch_valid0, input wire [31:0] fetch_inst0,
    input wire fetch_valid1, input wire [31:0] fetch_inst1,
    output wire fetch_ready, input wire [15:0] arena_limit,
    input wire [7:0] irq_lines, input wire [7:0] irq_mask, output wire irq_ack, output wire [31:0] irq_serviced_cnt,
    output wire bus_req_valid, input wire bus_req_ready, output wire [15:0] bus_req_addr, output wire [4:0] bus_req_rd,
    input wire bus_resp_valid, input wire [4:0] bus_resp_rd, input wire [31:0] bus_resp_rdata,
    output wire bus_st_valid, input wire bus_st_ready, output wire [15:0] bus_st_addr, output wire [31:0] bus_st_wdata,
    output wire trap_oob, output wire [31:0] retired_cnt, output wire [31:0] cycle_cnt
);
    fmx_df_family #(.WIN_SLOTS(8), .ENABLE_DSP_FPU(1), .ENABLE_L1_DMA(0)) u_core (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(1'b0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1), .fetch_ready(fetch_ready),
        .branch_flush(), .mispred_cnt(), .arena_limit(arena_limit),
        .irq_lines(irq_lines), .irq_mask(irq_mask), .irq_ack(irq_ack), .irq_serviced_cnt(irq_serviced_cnt),
        .dma_start(1'b0), .dma_src_base(16'd0), .dma_words(6'd0), .dma_busy(), .dma_done(),
        .bus_req_valid(bus_req_valid), .bus_req_ready(bus_req_ready), .bus_req_addr(bus_req_addr),
        .bus_req_is_dma(), .bus_req_rd(bus_req_rd), .bus_req_woff(),
        .bus_resp_valid(bus_resp_valid), .bus_resp_is_dma(1'b0), .bus_resp_base(16'd0), .bus_resp_woff(4'd0),
        .bus_resp_rd(bus_resp_rd), .bus_resp_w0(bus_resp_rdata),
        .bus_resp_w1(32'd0), .bus_resp_w2(32'd0), .bus_resp_w3(32'd0), .bus_resp_w4(32'd0), .bus_resp_w5(32'd0),
        .bus_resp_w6(32'd0), .bus_resp_w7(32'd0), .bus_resp_w8(32'd0), .bus_resp_w9(32'd0), .bus_resp_w10(32'd0),
        .bus_resp_w11(32'd0), .bus_resp_w12(32'd0), .bus_resp_w13(32'd0), .bus_resp_w14(32'd0), .bus_resp_w15(32'd0),
        .bus_st_valid(bus_st_valid), .bus_st_ready(bus_st_ready), .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );
endmodule

module fmx_ultra (
    input wire clk, input wire rst_n,
    input wire fetch_valid0, input wire [31:0] fetch_inst0, input wire fetch_pred0,
    input wire fetch_valid1, input wire [31:0] fetch_inst1,
    output wire fetch_ready, output wire branch_flush, output wire [31:0] mispred_cnt,
    input wire [15:0] arena_limit,
    input wire [7:0] irq_lines, input wire [7:0] irq_mask, output wire irq_ack,
    input wire dma_start, input wire [15:0] dma_src_base, input wire [5:0] dma_words,
    output wire dma_busy, output wire dma_done,
    output wire bus_req_valid, input wire bus_req_ready, output wire [15:0] bus_req_addr,
    output wire bus_req_is_dma, output wire [4:0] bus_req_rd, output wire [3:0] bus_req_woff,
    input wire bus_resp_valid, input wire bus_resp_is_dma, input wire [15:0] bus_resp_base,
    input wire [3:0] bus_resp_woff, input wire [4:0] bus_resp_rd,
    input wire [31:0] bus_resp_w0,  input wire [31:0] bus_resp_w1,  input wire [31:0] bus_resp_w2,  input wire [31:0] bus_resp_w3,
    input wire [31:0] bus_resp_w4,  input wire [31:0] bus_resp_w5,  input wire [31:0] bus_resp_w6,  input wire [31:0] bus_resp_w7,
    input wire [31:0] bus_resp_w8,  input wire [31:0] bus_resp_w9,  input wire [31:0] bus_resp_w10, input wire [31:0] bus_resp_w11,
    input wire [31:0] bus_resp_w12, input wire [31:0] bus_resp_w13, input wire [31:0] bus_resp_w14, input wire [31:0] bus_resp_w15,
    output wire bus_st_valid, input wire bus_st_ready, output wire [15:0] bus_st_addr, output wire [31:0] bus_st_wdata,
    output wire trap_oob, output wire [31:0] retired_cnt, output wire [31:0] cycle_cnt
);
    fmx_df_family #(.WIN_SLOTS(16), .ENABLE_DSP_FPU(1), .ENABLE_L1_DMA(1)) u_core (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1), .fetch_ready(fetch_ready),
        .branch_flush(branch_flush), .mispred_cnt(mispred_cnt), .arena_limit(arena_limit),
        .irq_lines(irq_lines), .irq_mask(irq_mask), .irq_ack(irq_ack), .irq_serviced_cnt(),
        .dma_start(dma_start), .dma_src_base(dma_src_base), .dma_words(dma_words), .dma_busy(dma_busy), .dma_done(dma_done),
        .bus_req_valid(bus_req_valid), .bus_req_ready(bus_req_ready), .bus_req_addr(bus_req_addr),
        .bus_req_is_dma(bus_req_is_dma), .bus_req_rd(bus_req_rd), .bus_req_woff(bus_req_woff),
        .bus_resp_valid(bus_resp_valid), .bus_resp_is_dma(bus_resp_is_dma), .bus_resp_base(bus_resp_base),
        .bus_resp_woff(bus_resp_woff), .bus_resp_rd(bus_resp_rd),
        .bus_resp_w0(bus_resp_w0),   .bus_resp_w1(bus_resp_w1),   .bus_resp_w2(bus_resp_w2),   .bus_resp_w3(bus_resp_w3),
        .bus_resp_w4(bus_resp_w4),   .bus_resp_w5(bus_resp_w5),   .bus_resp_w6(bus_resp_w6),   .bus_resp_w7(bus_resp_w7),
        .bus_resp_w8(bus_resp_w8),   .bus_resp_w9(bus_resp_w9),   .bus_resp_w10(bus_resp_w10), .bus_resp_w11(bus_resp_w11),
        .bus_resp_w12(bus_resp_w12), .bus_resp_w13(bus_resp_w13), .bus_resp_w14(bus_resp_w14), .bus_resp_w15(bus_resp_w15),
        .bus_st_valid(bus_st_valid), .bus_st_ready(bus_st_ready), .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );
endmodule
