// =============================================================================
// FMX-Ultra v2 Thin 6-Stage Asymmetric Dual-Issue In-Order CPU Core Top-Level
// Strict Verilog-2005 (zero SystemVerilog constructs, zero inferred latches)
// Pipeline: IF1 -> IF2 -> ID/ISSUE -> EX1 -> EX2/MEM -> WB
// ISA: RV32IMCB + F + Zcmp + custom-0/1 (FMX.BCHK*, FMX.EPREV, DSP)
// =============================================================================
`timescale 1ns/1ps

module fmx_ultra_top #(
    parameter integer L1_KB        = 8,
    parameter [31:0]  RESET_VECTOR = 32'h0000_0000,
    parameter integer BTB_ENTRIES  = 128,
    parameter integer PHT_ENTRIES  = 512,
    parameter integer RAS_DEPTH    = 8
) (
    input  wire        clk,
    input  wire        rst_n,

    // 64-bit Cap-NoC Master Interface (zero 512-bit flat pins)
    output wire        noc_req_valid,
    input  wire        noc_req_ready,
    output wire        noc_req_we,
    output wire [31:0] noc_req_addr,
    output wire [63:0] noc_req_wdata,
    output wire [7:0]  noc_req_wstrb,
    output wire [15:0] noc_req_epoch,
    output wire [3:0]  noc_req_cap_id,
    output wire [1:0]  noc_req_len,    // 0: 1 beat (64b), 3: 4 beats (32B line)
    output wire [1:0]  noc_req_id,

    input  wire        noc_resp_valid,
    output wire        noc_resp_ready,
    input  wire [63:0] noc_resp_rdata,
    input  wire [1:0]  noc_resp_id,
    input  wire [1:0]  noc_resp_beat,
    input  wire        noc_resp_last,
    input  wire        noc_resp_err,
    input  wire        noc_resp_epoch_err,

    // External interrupt (optional, active high)
    input  wire        ext_irq,

    // Observability / verification outputs
    output reg  [63:0] retired_cnt,
    output reg  [31:0] dual_issue_cnt,
    output reg  [31:0] mshr_coalesce_cnt,
    output reg  [31:0] bpred_mispred_cnt,
    output wire        trap_pulse,
    output wire [31:0] trap_cause_out,
    output wire [15:0] active_epoch_out,
    output wire        eprev_stall_out
);

    // -------------------------------------------------------------------------
    // Local Parameters (L1 cache geometry, opcodes, ALU ops, trap causes)
    // -------------------------------------------------------------------------
    localparam integer LINE_BYTES   = 32;
    localparam integer LINE_BITS    = 256;
    localparam integer L1_BYTES     = L1_KB * 1024;
    localparam integer L1_LINES     = L1_BYTES / LINE_BYTES; // 256 for 8KB, 512 for 16KB
    localparam integer IDX_BITS     = (L1_KB == 16) ? 9 : (L1_KB == 8) ? 8 : (L1_KB == 4) ? 7 : (L1_KB == 2) ? 6 : 5;
    localparam integer TAG_BITS     = 32 - IDX_BITS - 5;

    // Trap causes (per shared contract)
    localparam [31:0] CAUSE_ILLEGAL       = 32'h0000_0002;
    localparam [31:0] CAUSE_BOUNDS        = 32'h0000_0018;
    localparam [31:0] CAUSE_EPOCH_MISMATCH= 32'h0000_0019;
    localparam [31:0] CAUSE_EPOCH_REVOKED = 32'h0000_001A;
    localparam [31:0] CAUSE_ZCMP_FAULT    = 32'h0000_001B;

    // Major RV32 opcodes
    localparam [6:0] OPC_LOAD     = 7'b0000011;
    localparam [6:0] OPC_LOAD_FP  = 7'b0000111;
    localparam [6:0] OPC_CUSTOM0  = 7'b0001011; // FMX.BCHK, FMX.BCHKR, FMX.BCHK_SPAN, FMX.EPREV
    localparam [6:0] OPC_OP_IMM   = 7'b0010011;
    localparam [6:0] OPC_AUIPC    = 7'b0010111;
    localparam [6:0] OPC_STORE    = 7'b0100011;
    localparam [6:0] OPC_STORE_FP = 7'b0100111;
    localparam [6:0] OPC_CUSTOM1  = 7'b0101011; // FMX.MACQ31/QADD32/QSUB32/DOT4S8
    localparam [11:0] CSR_MCAP_ID = 12'h7C2;
    localparam [6:0] OPC_OP       = 7'b0110011;
    localparam [6:0] OPC_LUI      = 7'b0110111;
    localparam [6:0] OPC_OP_FP    = 7'b1010011; // FADD.S, FSUB.S, FMUL.S
    localparam [6:0] OPC_BRANCH   = 7'b1100011;
    localparam [6:0] OPC_JALR     = 7'b1100111;
    localparam [6:0] OPC_JAL      = 7'b1101111;
    localparam [6:0] OPC_SYSTEM   = 7'b1110011;

    // ALU ops matching fmx_v2_alu_bchk
    localparam [4:0] ALU_ADD       = 5'd0;
    localparam [4:0] ALU_SUB       = 5'd1;
    localparam [4:0] ALU_SLL       = 5'd2;
    localparam [4:0] ALU_SLT       = 5'd3;
    localparam [4:0] ALU_SLTU      = 5'd4;
    localparam [4:0] ALU_XOR       = 5'd5;
    localparam [4:0] ALU_SRL       = 5'd6;
    localparam [4:0] ALU_SRA       = 5'd7;
    localparam [4:0] ALU_OR        = 5'd8;
    localparam [4:0] ALU_AND       = 5'd9;
    localparam [4:0] ALU_SH1ADD    = 5'd10;
    localparam [4:0] ALU_SH2ADD    = 5'd11;
    localparam [4:0] ALU_SH3ADD    = 5'd12;
    localparam [4:0] ALU_ANDN      = 5'd13;
    localparam [4:0] ALU_ORN       = 5'd14;
    localparam [4:0] ALU_XNOR      = 5'd15;
    localparam [4:0] ALU_MIN       = 5'd16;
    localparam [4:0] ALU_MAX       = 5'd17;
    localparam [4:0] ALU_MINU      = 5'd18;
    localparam [4:0] ALU_MAXU      = 5'd19;
    localparam [4:0] ALU_BSET      = 5'd20;
    localparam [4:0] ALU_BCLR      = 5'd21;
    localparam [4:0] ALU_BINV      = 5'd22;
    localparam [4:0] ALU_BEXT      = 5'd23;
    localparam [4:0] ALU_BCHK      = 5'd24;
    localparam [4:0] ALU_BCHKR     = 5'd25;
    localparam [4:0] ALU_BCHK_SPAN = 5'd26;

    // -------------------------------------------------------------------------
    // Register Files: 32x32b 4R2W GPR (x0=0) + 32x32b FPR
    // -------------------------------------------------------------------------
    reg [31:0] gpr [0:31];
    reg [31:0] fpr [0:31];

    // -------------------------------------------------------------------------
    // L1 I-Cache & D-Cache (parameterized L1_KB = 8 or 16, 32B lines)
    // -------------------------------------------------------------------------
    reg [LINE_BITS-1:0] ic_data  [0:L1_LINES-1];
    reg [TAG_BITS-1:0]  ic_tag   [0:L1_LINES-1];
    reg                 ic_valid [0:L1_LINES-1];

    reg [LINE_BITS-1:0] dc_data  [0:L1_LINES-1];
    reg [TAG_BITS-1:0]  dc_tag   [0:L1_LINES-1];
    reg                 dc_valid [0:L1_LINES-1];

    // -------------------------------------------------------------------------
    // Branch Predictor: 128-entry BTB + 512-entry 2-bit GShare PHT + 8-entry RAS
    // -------------------------------------------------------------------------
    reg        btb_valid  [0:BTB_ENTRIES-1];
    reg [23:0] btb_tag    [0:BTB_ENTRIES-1];
    reg [31:0] btb_target [0:BTB_ENTRIES-1];
    reg        btb_is_ret [0:BTB_ENTRIES-1];
    reg        btb_is_call[0:BTB_ENTRIES-1];

    reg [1:0]  pht [0:PHT_ENTRIES-1];
    reg        bp_upd_valid_q;
    reg [6:0]  bp_upd_btb_idx_q;
    reg [23:0] bp_upd_btb_tag_q;
    reg [31:0] bp_upd_target_q;
    reg        bp_upd_is_call_q;
    reg        bp_upd_is_ret_q;
    reg [8:0]  bp_upd_pht_idx_q;
    reg        bp_upd_taken_q;
    reg [8:0]  ghr;

    reg [31:0] ras_stack [0:RAS_DEPTH-1];
    reg [2:0]  ras_sp;

    // -------------------------------------------------------------------------
    // 2-Entry Coalescing MSHR (shared across I$ & D$ misses to 32B lines)
    // -------------------------------------------------------------------------
    reg        mshr_valid     [0:1];
    reg        mshr_issued    [0:1];
    reg        mshr_is_icache [0:1];
    reg        mshr_is_store  [0:1];
    reg [26:0] mshr_line_addr [0:1]; // addr[31:5]
    reg [15:0] mshr_epoch     [0:1];
    reg [LINE_BITS-1:0] mshr_fill_buf [0:1];
    // Primary waiter metadata
    reg [2:0]  mshr_pri_word  [0:1];
    reg [4:0]  mshr_pri_rd    [0:1];
    reg [31:0] mshr_pri_wdata [0:1];
    reg [3:0]  mshr_pri_wstrb [0:1];
    // Secondary coalesced waiter metadata (same 32B line!)
    reg        mshr_sec_valid [0:1];
    reg        mshr_sec_store [0:1];
    reg [2:0]  mshr_sec_word  [0:1];
    reg [4:0]  mshr_sec_rd    [0:1];
    reg [31:0] mshr_sec_wdata [0:1];
    reg [3:0]  mshr_sec_wstrb [0:1];

    // Pending single-beat uncached/write-through Cap-NoC store queue
    reg        stq_valid;
    reg [31:0] stq_addr;
    reg [31:0] stq_wdata;
    reg [3:0]  stq_wstrb;
    reg [15:0] stq_epoch;

    // Active bus transaction tracker
    reg        noc_active;
    reg [1:0]  noc_active_id; // 0: MSHR0, 1: MSHR1, 2: STQ

    // -------------------------------------------------------------------------
    // Pipeline Registers: IF1 -> IF2 -> ID/ISSUE -> EX1 -> EX2/MEM -> WB
    // -------------------------------------------------------------------------
    reg [31:0] pc_q;
    reg        if1_in_straddle;

    // IF1 -> IF2 registered fetch line + 4x is_32b predecode bits
    reg        if2_valid;
    reg [31:0] if2_pc;
    reg [63:0] if2_line64;
    reg [3:0]  if2_is32b;      // Predecode bits registered in IF1!
    reg        if2_pred_taken;
    reg [31:0] if2_pred_target;
    reg        if2_straddle_valid;
    reg [15:0] if2_straddle_half;
    reg [31:0] if2_straddle_pc;

    // Straddle buffer across 64-bit fetch boundaries
    reg        straddle_valid;
    reg [15:0] straddle_half;
    reg [31:0] straddle_pc;

    // IF2 -> ID/ISSUE (2 pre-aligned parcels, flat 2-way mux)
    reg        id_s0_valid;
    reg [31:0] id_s0_pc;
    reg [31:0] id_s0_inst_raw;
    reg        id_s0_is32b;
    reg        id_s0_pred_taken;
    reg [31:0] id_s0_pred_target;

    reg        id_s1_valid;
    reg [31:0] id_s1_pc;
    reg [31:0] id_s1_inst_raw;
    reg        id_s1_is32b;

    // ID/ISSUE -> EX1
    reg        ex1_s0_valid;
    reg [31:0] ex1_s0_pc;
    reg [31:0] ex1_s0_inst;
    reg        ex1_s0_is32b;
    reg        ex1_s0_is_zcmp;
    reg        ex1_s0_illegal;
    reg [4:0]  ex1_s0_rd;
    reg [4:0]  ex1_s0_rs1;
    reg [4:0]  ex1_s0_rs2;
    reg [31:0] ex1_s0_op_a;
    reg [31:0] ex1_s0_op_b;
    reg [31:0] ex1_s0_op_c;
    reg [31:0] ex1_s0_imm;
    reg [4:0]  ex1_s0_alu_op;
    reg        ex1_s0_use_imm;
    reg        ex1_s0_wr_gpr;
    reg        ex1_s0_wr_fpr;
    reg        ex1_s0_is_load;
    reg        ex1_s0_is_store;
    reg        ex1_s0_is_branch;
    reg        ex1_s0_is_jal;
    reg        ex1_s0_is_jalr;
    reg        ex1_s0_is_csr;
    reg        ex1_s0_is_mret;
    reg        ex1_s0_is_eprev;
    reg        ex1_s0_is_dsp_fpu;
    reg [3:0]  ex1_s0_dsp_sel;
    reg        ex1_s0_pred_taken;
    reg [31:0] ex1_s0_pred_target;
    reg [8:0]  ex1_s0_ghr_snap;

    reg        ex1_s1_valid;
    reg [31:0] ex1_s1_pc;
    reg [31:0] ex1_s1_inst;
    reg        ex1_s1_is32b;
    reg [4:0]  ex1_s1_rd;
    reg [4:0]  ex1_s1_rs1;
    reg [4:0]  ex1_s1_rs2;
    reg [31:0] ex1_s1_op_a;
    reg [31:0] ex1_s1_op_b;
    reg [31:0] ex1_s1_op_c;
    reg [31:0] ex1_s1_imm;
    reg [4:0]  ex1_s1_alu_op;
    reg        ex1_s1_use_imm;
    reg        ex1_s1_wr_gpr;
    reg        ex1_s1_is_load;
    reg        ex1_s1_is_store;

    // EX1 -> EX2/MEM
    reg        ex2_s0_valid;
    reg [31:0] ex2_s0_pc;
    reg [31:0] ex2_s0_res;
    reg [31:0] ex2_s0_store_data;
    reg [31:0] ex2_s0_mem_addr;
    reg [4:0]  ex2_s0_rd;
    reg        ex2_s0_wr_gpr;
    reg        ex2_s0_wr_fpr;
    reg        ex2_s0_is_load;
    reg        ex2_s0_is_store;
    reg [2:0]  ex2_s0_mem_f3;
    reg        ex2_s0_is_csr;
    reg [11:0] ex2_s0_csr_addr;
    reg [31:0] ex2_s0_csr_wdata;
    reg        ex2_s0_is_mret;
    reg        ex2_s0_is_eprev;
    reg [15:0] ex2_s0_eprev_next;
    reg        ex2_s0_trap;
    reg [31:0] ex2_s0_trap_cause;
    reg [31:0] ex2_s0_trap_val;
    reg        ex2_s0_is_dsp_fpu;

    reg        ex2_s1_valid;
    reg [31:0] ex2_s1_pc;
    reg [31:0] ex2_s1_res;
    reg [31:0] ex2_s1_store_data;
    reg [31:0] ex2_s1_mem_addr;
    reg [4:0]  ex2_s1_rd;
    reg        ex2_s1_wr_gpr;
    reg        ex2_s1_is_load;
    reg        ex2_s1_is_store;
    reg [2:0]  ex2_s1_mem_f3;
    reg        ex2_s1_trap;
    reg [31:0] ex2_s1_trap_cause;

    // EX2/MEM -> WB
    reg        wb_s0_valid;
    reg [31:0] wb_s0_pc;
    reg [31:0] wb_s0_data;
    reg [4:0]  wb_s0_rd;
    reg        wb_s0_wr_gpr;
    reg        wb_s0_wr_fpr;
    reg        wb_s0_is_csr;
    reg [11:0] wb_s0_csr_addr;
    reg [31:0] wb_s0_csr_wdata;
    reg        wb_s0_is_mret;
    reg        wb_s0_trap;
    reg [31:0] wb_s0_trap_cause;
    reg [31:0] wb_s0_trap_val;

    reg        wb_s1_valid;
    reg [31:0] wb_s1_pc;
    reg [31:0] wb_s1_data;
    reg [4:0]  wb_s1_rd;
    reg        wb_s1_wr_gpr;

    // -------------------------------------------------------------------------
    // Shared Leaf Module Wires & Instances (100% verbatim contract)
    // -------------------------------------------------------------------------
    wire        s0_rvc_is32b;
    wire        s0_rvc_is_zcmp;
    wire        s0_rvc_illegal;
    wire [31:0] s0_rvc_exp_inst;

    wire        s1_rvc_is32b;
    wire        s1_rvc_is_zcmp;
    wire        s1_rvc_illegal;
    wire [31:0] s1_rvc_exp_inst;

    fmx_v2_rvc_dec u_rvc_s0 (
        .c_inst    (id_s0_inst_raw[15:0]),
        .is_32b    (s0_rvc_is32b),
        .is_zcmp   (s0_rvc_is_zcmp),
        .illegal_c (s0_rvc_illegal),
        .exp_inst  (s0_rvc_exp_inst)
    );

    fmx_v2_rvc_dec u_rvc_s1 (
        .c_inst    (id_s1_inst_raw[15:0]),
        .is_32b    (s1_rvc_is32b),
        .is_zcmp   (s1_rvc_is_zcmp),
        .illegal_c (s1_rvc_illegal),
        .exp_inst  (s1_rvc_exp_inst)
    );

    // Slot 0 & Slot 1 ALU/BCHK instances
    wire [31:0] ex1_s0_alu_b_in;
    wire [31:0] ex1_s0_alu_res;
    wire        ex1_s0_bchk_fault;

    wire [31:0] ex1_s1_alu_b_in;
    wire [31:0] ex1_s1_alu_res;
    wire        ex1_s1_bchk_fault;

    assign ex1_s0_alu_b_in = ex1_s0_use_imm ? ex1_s0_imm : ex1_s0_op_b;
    assign ex1_s1_alu_b_in = ex1_s1_use_imm ? ex1_s1_imm : ex1_s1_op_b;

    fmx_v2_alu_bchk u_alu_s0 (
        .alu_op     (ex1_s0_alu_op),
        .op_a       (ex1_s0_op_a),
        .op_b       (ex1_s0_alu_b_in),
        .op_c       (ex1_s0_op_c),
        .alu_res    (ex1_s0_alu_res),
        .bchk_fault (ex1_s0_bchk_fault)
    );

    fmx_v2_alu_bchk u_alu_s1 (
        .alu_op     (ex1_s1_alu_op),
        .op_a       (ex1_s1_op_a),
        .op_b       (ex1_s1_alu_b_in),
        .op_c       (ex1_s1_op_c),
        .alu_res    (ex1_s1_alu_res),
        .bchk_fault (ex1_s1_bchk_fault)
    );

    // DSP/FPU unit on Slot 0
    wire        dsp_req_valid;
    wire        dsp_busy;
    wire        dsp_resp_valid;
    wire [31:0] dsp_resp_data;
    wire [4:0]  dsp_fflags;

    // dsp_req_valid and ex2_dsp_stall assigned below after eprev_stall declaration

    fmx_v2_dsp_fpu u_dsp_fpu (
        .clk        (clk),
        .rst_n      (rst_n),
        .req_valid  (dsp_req_valid),
        .op_sel     (ex1_s0_dsp_sel),
        .rs1        (ex1_s0_op_a),
        .rs2        (ex1_s0_op_b),
        .acc_in     (ex1_s0_op_c),
        .busy       (dsp_busy),
        .resp_valid (dsp_resp_valid),
        .resp_data  (dsp_resp_data),
        .fflags     (dsp_fflags)
    );

    // Zcmp micro-op FSM on Slot 0
    wire        zcmp_start_valid;
    wire        zcmp_active;
    wire        zcmp_uop_mem_en;
    wire        zcmp_uop_mem_we;
    wire [31:0] zcmp_uop_mem_addr;
    wire [4:0]  zcmp_uop_reg_idx;
    wire        zcmp_sp_commit_en;
    wire [31:0] zcmp_sp_commit_val;
    wire        zcmp_a0_zero_en;
    wire        zcmp_ras_pop_ok;
    wire        zcmp_done;
    wire        zcmp_fault_or_irq;

    assign zcmp_fault_or_irq = (wb_s0_valid && wb_s0_trap) || ext_irq;

    fmx_v2_zcmp_fsm u_zcmp_fsm (
        .clk           (clk),
        .rst_n         (rst_n),
        .start_valid   (zcmp_start_valid),
        .zcmp_inst     (id_s0_inst_raw[15:0]),
        .zcmp_pc       (id_s0_pc),
        .sp_in         (gpr[2]),
        .mem_ack       (zcmp_uop_mem_en),
        .fault_or_irq  (zcmp_fault_or_irq),
        .active        (zcmp_active),
        .uop_mem_en    (zcmp_uop_mem_en),
        .uop_mem_we    (zcmp_uop_mem_we),
        .uop_mem_addr  (zcmp_uop_mem_addr),
        .uop_reg_idx   (zcmp_uop_reg_idx),
        .sp_commit_en  (zcmp_sp_commit_en),
        .sp_commit_val (zcmp_sp_commit_val),
        .a0_zero_en    (zcmp_a0_zero_en),
        .ras_pop_ok    (zcmp_ras_pop_ok),
        .done          (zcmp_done)
    );

    // CSR & Epoch Unit
    wire        csr_trap_taken;
    wire [31:0] csr_trap_pc;
    wire [31:0] csr_trap_cause;
    wire [31:0] csr_trap_val;
    wire        csr_mret_taken;
    wire        csr_inst_retired;
    wire        csr_wr_en;
    wire [11:0] csr_addr;
    wire [31:0] csr_wdata;
    wire [31:0] csr_rdata;
    wire        eprev_req;
    wire [15:0] eprev_next;
    wire        in_flight_mem;
    wire        eprev_stall;
    wire        eprev_done;
    wire [15:0] active_epoch;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire        mie_out;

    // Strict Commit-Order Trap Squash Gate:
    // Any synchronous trap on Slot 0 unconditionally suppresses Slot 1 commit & side effects
    wire        commit_s0_trap;
    wire        commit_s0_ok;
    wire        commit_s1_ok;

    assign commit_s0_trap = wb_s0_valid && wb_s0_trap;
    assign commit_s0_ok   = wb_s0_valid && !wb_s0_trap;
    assign commit_s1_ok   = wb_s1_valid && !commit_s0_trap;

    assign csr_trap_taken   = commit_s0_trap;
    assign csr_trap_pc      = wb_s0_pc;
    assign csr_trap_cause   = wb_s0_trap_cause;
    assign csr_trap_val     = wb_s0_trap_val;
    assign csr_mret_taken   = commit_s0_ok && wb_s0_is_mret;
    assign csr_inst_retired = commit_s0_ok;
    assign csr_wr_en        = commit_s0_ok && wb_s0_is_csr;
    assign csr_addr         = wb_s0_csr_addr;
    assign csr_wdata        = wb_s0_csr_wdata;

    assign in_flight_mem = mshr_valid[0] || mshr_valid[1] || stq_valid || noc_active;
    assign eprev_req     = ex2_s0_valid && ex2_s0_is_eprev && !ex2_s0_trap && !commit_s0_trap;
    assign eprev_next    = ex2_s0_eprev_next;

    wire [31:0] csr_rdata_epoch;
    reg  [3:0]  mcap_id_q;
    wire        csr_wr_en_epoch = csr_wr_en && (csr_addr != CSR_MCAP_ID);
    assign      csr_rdata       = (ex2_s0_csr_addr == CSR_MCAP_ID) ? {28'd0, mcap_id_q} : csr_rdata_epoch;

    fmx_v2_csr_epoch u_csr_epoch (
        .clk           (clk),
        .rst_n         (rst_n),
        .trap_taken    (csr_trap_taken),
        .trap_pc       (csr_trap_pc),
        .trap_cause    (csr_trap_cause),
        .trap_val      (csr_trap_val),
        .mret_taken    (csr_mret_taken),
        .inst_retired  (csr_inst_retired),
        .csr_wr_en     (csr_wr_en_epoch),
        .csr_addr      (csr_addr),
        .csr_wdata     (csr_wdata),
        .csr_rdata     (csr_rdata_epoch),
        .eprev_req     (eprev_req),
        .eprev_next    (eprev_next),
        .in_flight_mem (in_flight_mem),
        .eprev_stall   (eprev_stall),
        .eprev_done    (eprev_done),
        .active_epoch  (active_epoch),
        .mtvec_out     (mtvec_out),
        .mepc_out      (mepc_out),
        .mie_out       (mie_out)
    );

    assign trap_pulse       = csr_trap_taken;
    assign trap_cause_out   = csr_trap_cause;
    assign active_epoch_out = active_epoch;
    assign eprev_stall_out  = eprev_stall;
    wire ex2_dsp_stall      = ex2_s0_valid && ex2_s0_is_dsp_fpu && !dsp_resp_valid && !ex2_s0_trap;
    assign dsp_req_valid    = ex1_s0_valid && ex1_s0_is_dsp_fpu && !dsp_busy && !ex2_dsp_stall && !eprev_stall;

    // -------------------------------------------------------------------------
    // Helper Functions (Verilog-2005 pure combinational)
    // -------------------------------------------------------------------------
    function [31:0] imm_i;
        input [31:0] inst;
        begin
            imm_i = {{20{inst[31]}}, inst[31:20]};
        end
    endfunction

    function [31:0] imm_s;
        input [31:0] inst;
        begin
            imm_s = {{20{inst[31]}}, inst[31:25], inst[11:7]};
        end
    endfunction

    function [31:0] imm_b;
        input [31:0] inst;
        begin
            imm_b = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
        end
    endfunction

    function [31:0] imm_u;
        input [31:0] inst;
        begin
            imm_u = {inst[31:12], 12'd0};
        end
    endfunction

    function [31:0] imm_j;
        input [31:0] inst;
        begin
            imm_j = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};
        end
    endfunction

    // -------------------------------------------------------------------------
    // IF1 Stage: I$ Lookup + BTB/GShare/RAS Prediction + Predecode 4x is_32b
    // -------------------------------------------------------------------------
    wire [IDX_BITS-1:0] if1_idx;
    wire [TAG_BITS-1:0] if1_tag;
    wire                if1_ic_hit;
    wire [63:0]         if1_line64;
    wire [3:0]          if1_predec_is32b;

    assign if1_idx    = pc_q[IDX_BITS+4:5];
    assign if1_tag    = pc_q[31:IDX_BITS+5];
    assign if1_ic_hit = ic_valid[if1_idx] && (ic_tag[if1_idx] == if1_tag);

    reg [63:0] if1_line64_r;
    always @(*) begin
        if1_line64_r = 64'd0;
        case (pc_q[4:3])
            2'b00: if1_line64_r = ic_data[if1_idx][63:0];
            2'b01: if1_line64_r = ic_data[if1_idx][127:64];
            2'b10: if1_line64_r = ic_data[if1_idx][191:128];
            2'b11: if1_line64_r = ic_data[if1_idx][255:192];
        endcase
    end
    assign if1_line64 = if1_line64_r;

    // 4x parallel predecode bits computed and registered in IF1
    assign if1_predec_is32b[0] = (if1_line64[1:0]   == 2'b11);
    assign if1_predec_is32b[1] = (if1_line64[17:16] == 2'b11);
    assign if1_predec_is32b[2] = (if1_line64[33:32] == 2'b11);
    assign if1_predec_is32b[3] = (if1_line64[49:48] == 2'b11);

    // Exact byte advance for IF1 -> next fetch PC (never skips 16-bit RVC parcels)
    reg [31:0] if1_step_bytes;
    always @(*) begin
        if1_step_bytes = 32'd8;
        case (pc_q[2:1])
            2'b00: begin
                if (if1_predec_is32b[0])
                    if1_step_bytes = if1_predec_is32b[2] ? 32'd8 : 32'd6;
                else
                    if1_step_bytes = if1_predec_is32b[1] ? 32'd6 : 32'd4;
            end
            2'b01: begin
                if (if1_predec_is32b[1])
                    if1_step_bytes = if1_predec_is32b[3] ? 32'd4 : 32'd6;
                else
                    if1_step_bytes = if1_predec_is32b[2] ? 32'd6 : 32'd4;
            end
            2'b10: begin
                if (if1_predec_is32b[2])
                    if1_step_bytes = 32'd4;
                else
                    if1_step_bytes = if1_predec_is32b[3] ? 32'd2 : 32'd4;
            end
            2'b11: begin
                if1_step_bytes = 32'd2;
            end
        endcase
    end

    // Branch Predictor READ in IF1: 128-entry BTB + 512-entry GShare PHT + RAS
    wire [6:0]  btb_rd_idx;
    wire [23:0] btb_rd_tag;
    wire [8:0]  pht_rd_idx;
    wire        btb_hit;
    wire        pht_taken;
    wire        if1_pred_taken;
    wire [31:0] if1_pred_target;

    assign btb_rd_idx = pc_q[7:1];
    assign btb_rd_tag = pc_q[31:8];
    assign pht_rd_idx = ghr ^ pc_q[9:1];

    assign btb_hit         = btb_valid[btb_rd_idx] && (btb_tag[btb_rd_idx] == btb_rd_tag);
    assign pht_taken       = pht[pht_rd_idx][1];
    assign if1_pred_taken  = if1_ic_hit && !if1_in_straddle && !((pc_q[2:1] == 2'b11) && if1_predec_is32b[3]) && btb_hit && (pht_taken || btb_is_ret[btb_rd_idx]);
    assign if1_pred_target = (btb_is_ret[btb_rd_idx] && (ras_sp != 3'd0))
                             ? ras_stack[ras_sp - 3'd1]
                             : btb_target[btb_rd_idx];

    // -------------------------------------------------------------------------
    // IF2 Stage: Flat 2-Way Mux Parcel Aligner using registered if2_is32b
    // -------------------------------------------------------------------------
    reg        al_s0_valid;
    reg [31:0] al_s0_pc;
    reg [31:0] al_s0_inst;
    reg        al_s0_is32b;
    reg        al_s1_valid;
    reg [31:0] al_s1_pc;
    reg [31:0] al_s1_inst;
    reg        al_s1_is32b;
    reg        al_next_straddle_valid;
    reg [15:0] al_next_straddle_half;
    reg [31:0] al_next_straddle_pc;

    always @(*) begin
        al_s0_valid            = 1'b0;
        al_s0_pc               = if2_pc;
        al_s0_inst             = 32'd0;
        al_s0_is32b            = 1'b1;
        al_s1_valid            = 1'b0;
        al_s1_pc               = if2_pc + 32'd4;
        al_s1_inst             = 32'd0;
        al_s1_is32b            = 1'b1;
        al_next_straddle_valid = 1'b0;
        al_next_straddle_half  = 16'd0;
        al_next_straddle_pc    = 32'd0;

        if (if2_valid) begin
            if (if2_straddle_valid) begin
                // Trailing 16-bit half from previous 64b fetch completes a 32-bit inst
                al_s0_valid = 1'b1;
                al_s0_pc    = if2_straddle_pc;
                al_s0_inst  = {if2_line64[15:0], if2_straddle_half};
                al_s0_is32b = 1'b1;

                // Flat 2-way mux on registered is32b[1] for Slot 1
                if (if2_is32b[1]) begin
                    al_s1_valid = 1'b1;
                    al_s1_pc    = {if2_pc[31:3], 3'b010};
                    al_s1_inst  = if2_line64[47:16];
                    al_s1_is32b = 1'b1;
                end else begin
                    al_s1_valid = 1'b1;
                    al_s1_pc    = {if2_pc[31:3], 3'b010};
                    al_s1_inst  = {16'd0, if2_line64[31:16]};
                    al_s1_is32b = 1'b0;
                end
            end else begin
                // Aligned start at halfword offset if2_pc[2:1]
                case (if2_pc[2:1])
                    2'b00: begin
                        // Slot 0 at parcel 0
                        al_s0_valid = 1'b1;
                        al_s0_pc    = if2_pc;
                        if (if2_is32b[0]) begin
                            al_s0_inst  = if2_line64[31:0];
                            al_s0_is32b = 1'b1;
                            // Slot 1 at parcel 2 (flat 2-way mux on is32b[2])
                            al_s1_pc    = if2_pc + 32'd4;
                            if (if2_is32b[2]) begin
                                al_s1_valid = 1'b1;
                                al_s1_inst  = if2_line64[63:32];
                                al_s1_is32b = 1'b1;
                            end else begin
                                al_s1_valid = 1'b1;
                                al_s1_inst  = {16'd0, if2_line64[47:32]};
                                al_s1_is32b = 1'b0;
                            end
                        end else begin
                            al_s0_inst  = {16'd0, if2_line64[15:0]};
                            al_s0_is32b = 1'b0;
                            // Slot 1 at parcel 1 (flat 2-way mux on is32b[1])
                            al_s1_pc    = if2_pc + 32'd2;
                            if (if2_is32b[1]) begin
                                al_s1_valid = 1'b1;
                                al_s1_inst  = if2_line64[47:16];
                                al_s1_is32b = 1'b1;
                            end else begin
                                al_s1_valid = 1'b1;
                                al_s1_inst  = {16'd0, if2_line64[31:16]};
                                al_s1_is32b = 1'b0;
                            end
                        end
                    end
                    2'b01: begin
                        al_s0_valid = 1'b1;
                        al_s0_pc    = if2_pc;
                        if (if2_is32b[1]) begin
                            al_s0_inst  = if2_line64[47:16];
                            al_s0_is32b = 1'b1;
                            if (!if2_is32b[3]) begin
                                al_s1_valid = 1'b1;
                                al_s1_pc    = if2_pc + 32'd4;
                                al_s1_inst  = {16'd0, if2_line64[63:48]};
                                al_s1_is32b = 1'b0;
                            end
                        end else begin
                            al_s0_inst  = {16'd0, if2_line64[31:16]};
                            al_s0_is32b = 1'b0;
                            al_s1_valid = 1'b1;
                            al_s1_pc    = if2_pc + 32'd2;
                            if (if2_is32b[2]) begin
                                al_s1_inst  = if2_line64[63:32];
                                al_s1_is32b = 1'b1;
                            end else begin
                                al_s1_inst  = {16'd0, if2_line64[47:32]};
                                al_s1_is32b = 1'b0;
                            end
                        end
                    end
                    2'b10: begin
                        al_s0_valid = 1'b1;
                        al_s0_pc    = if2_pc;
                        if (if2_is32b[2]) begin
                            al_s0_inst  = if2_line64[63:32];
                            al_s0_is32b = 1'b1;
                        end else begin
                            al_s0_inst  = {16'd0, if2_line64[47:32]};
                            al_s0_is32b = 1'b0;
                            if (!if2_is32b[3]) begin
                                al_s1_valid = 1'b1;
                                al_s1_pc    = if2_pc + 32'd2;
                                al_s1_inst  = {16'd0, if2_line64[63:48]};
                                al_s1_is32b = 1'b0;
                            end
                        end
                    end
                    2'b11: begin
                        if (if2_is32b[3]) begin
                            al_next_straddle_valid = 1'b1;
                            al_next_straddle_half  = if2_line64[63:48];
                            al_next_straddle_pc    = if2_pc;
                        end else begin
                            al_s0_valid = 1'b1;
                            al_s0_pc    = if2_pc;
                            al_s0_inst  = {16'd0, if2_line64[63:48]};
                            al_s0_is32b = 1'b0;
                        end
                    end
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // ID/ISSUE Stage: Decode Slot 0 (Full) & Slot 1 (Lean), Forwarding, Hazards
    // -------------------------------------------------------------------------
    wire [31:0] id_s0_inst;
    wire [31:0] id_s1_inst;

    assign id_s0_inst = id_s0_is32b ? id_s0_inst_raw : s0_rvc_exp_inst;
    assign id_s1_inst = id_s1_is32b ? id_s1_inst_raw : s1_rvc_exp_inst;

    assign zcmp_start_valid = id_s0_valid && !id_s0_is32b && s0_rvc_is_zcmp && !zcmp_active;

    // Decode Slot 0
    wire [6:0] s0_opc = id_s0_inst[6:0];
    wire [2:0] s0_f3  = id_s0_inst[14:12];
    wire [6:0] s0_f7  = id_s0_inst[31:25];
    wire [4:0] s0_rd  = id_s0_inst[11:7];
    wire [4:0] s0_rs1 = id_s0_inst[19:15];
    wire [4:0] s0_rs2 = id_s0_inst[24:20];

    reg [4:0]  d0_alu_op;
    reg        d0_use_imm;
    reg [31:0] d0_imm;
    reg        d0_wr_gpr;
    reg        d0_wr_fpr;
    reg        d0_is_load;
    reg        d0_is_store;
    reg        d0_is_branch;
    reg        d0_is_jal;
    reg        d0_is_jalr;
    reg        d0_is_csr;
    reg        d0_is_mret;
    reg        d0_is_eprev;
    reg        d0_is_dsp_fpu;
    reg [3:0]  d0_dsp_sel;
    reg        d0_illegal;
    reg        d0_serial;

    always @(*) begin
        d0_alu_op     = ALU_ADD;
        d0_use_imm    = 1'b0;
        d0_imm        = 32'd0;
        d0_wr_gpr     = 1'b0;
        d0_wr_fpr     = 1'b0;
        d0_is_load    = 1'b0;
        d0_is_store   = 1'b0;
        d0_is_branch  = 1'b0;
        d0_is_jal     = 1'b0;
        d0_is_jalr    = 1'b0;
        d0_is_csr     = 1'b0;
        d0_is_mret    = 1'b0;
        d0_is_eprev   = 1'b0;
        d0_is_dsp_fpu = 1'b0;
        d0_dsp_sel    = 4'd0;
        d0_illegal    = (!id_s0_is32b && s0_rvc_illegal);
        d0_serial     = (!id_s0_is32b && s0_rvc_is_zcmp);

        case (s0_opc)
            OPC_LUI: begin
                d0_use_imm = 1'b1;
                d0_imm     = imm_u(id_s0_inst);
                d0_wr_gpr  = 1'b1;
            end
            OPC_AUIPC: begin
                d0_use_imm = 1'b1;
                d0_imm     = imm_u(id_s0_inst);
                d0_wr_gpr  = 1'b1;
            end
            OPC_OP_IMM: begin
                d0_use_imm = 1'b1;
                d0_imm     = imm_i(id_s0_inst);
                d0_wr_gpr  = 1'b1;
                case (s0_f3)
                    3'b000: d0_alu_op = ALU_ADD;
                    3'b001: d0_alu_op = ALU_SLL;
                    3'b010: d0_alu_op = ALU_SLT;
                    3'b011: d0_alu_op = ALU_SLTU;
                    3'b100: d0_alu_op = ALU_XOR;
                    3'b101: d0_alu_op = s0_f7[5] ? ALU_SRA : ALU_SRL;
                    3'b110: d0_alu_op = ALU_OR;
                    3'b111: d0_alu_op = ALU_AND;
                endcase
            end
            OPC_OP: begin
                d0_wr_gpr = 1'b1;
                if (s0_f7 == 7'b0000001) begin
                    // M extension
                    d0_is_dsp_fpu = 1'b1;
                    d0_serial     = 1'b1;
                    case (s0_f3)
                        3'b000: d0_dsp_sel = 4'd0; // MUL
                        3'b001: d0_dsp_sel = 4'd1; // MULH
                        3'b011: d0_dsp_sel = 4'd2; // MULHU
                        3'b100: d0_dsp_sel = 4'd3; // DIV
                        3'b101: d0_dsp_sel = 4'd4; // DIVU
                        3'b110: d0_dsp_sel = 4'd5; // REM
                        3'b111: d0_dsp_sel = 4'd6; // REMU
                        default: d0_dsp_sel = 4'd0;
                    endcase
                end else if (s0_f7 == 7'b0010000) begin
                    case (s0_f3)
                        3'b010: d0_alu_op = ALU_SH1ADD;
                        3'b100: d0_alu_op = ALU_SH2ADD;
                        3'b110: d0_alu_op = ALU_SH3ADD;
                        default: d0_alu_op = ALU_ADD;
                    endcase
                end else begin
                    case (s0_f3)
                        3'b000: d0_alu_op = s0_f7[5] ? ALU_SUB : ALU_ADD;
                        3'b001: d0_alu_op = ALU_SLL;
                        3'b010: d0_alu_op = ALU_SLT;
                        3'b011: d0_alu_op = ALU_SLTU;
                        3'b100: d0_alu_op = s0_f7[5] ? ALU_XNOR : ALU_XOR;
                        3'b101: d0_alu_op = s0_f7[5] ? ALU_SRA : ALU_SRL;
                        3'b110: d0_alu_op = s0_f7[5] ? ALU_ORN  : ALU_OR;
                        3'b111: d0_alu_op = s0_f7[5] ? ALU_ANDN : ALU_AND;
                    endcase
                end
            end
            OPC_LOAD: begin
                d0_use_imm = 1'b1;
                d0_imm     = imm_i(id_s0_inst);
                d0_wr_gpr  = 1'b1;
                d0_is_load = 1'b1;
            end
            OPC_STORE: begin
                d0_use_imm  = 1'b1;
                d0_imm      = imm_s(id_s0_inst);
                d0_is_store = 1'b1;
            end
            OPC_BRANCH: begin
                d0_imm       = imm_b(id_s0_inst);
                d0_is_branch = 1'b1;
                d0_serial    = 1'b1;
            end
            OPC_JAL: begin
                d0_imm    = imm_j(id_s0_inst);
                d0_is_jal = 1'b1;
                d0_wr_gpr = 1'b1;
                d0_serial = 1'b1;
            end
            OPC_JALR: begin
                d0_imm     = imm_i(id_s0_inst);
                d0_is_jalr = 1'b1;
                d0_wr_gpr  = 1'b1;
                d0_serial  = 1'b1;
            end
            OPC_CUSTOM0: begin
                // FMX.BCHK (f3=0), FMX.BCHKR (f3=1), FMX.BCHK_SPAN (f3=2), FMX.EPREV (f3=3)
                case (s0_f3)
                    3'b000: begin d0_alu_op = ALU_BCHK;      d0_wr_gpr = 1'b1; end
                    3'b001: begin d0_alu_op = ALU_BCHKR;     d0_wr_gpr = 1'b1; end
                    3'b010: begin d0_alu_op = ALU_BCHK_SPAN; d0_wr_gpr = 1'b1; end
                    3'b011: begin d0_is_eprev = 1'b1;        d0_serial = 1'b1; end
                    default: d0_illegal = 1'b1;
                endcase
            end
            OPC_CUSTOM1: begin
                // DSP: MACQ31(0), QADD32(1), QSUB32(2), DOT4S8(3)
                d0_serial = 1'b1;
                case (s0_f3)
                    3'b000: begin d0_is_dsp_fpu = 1'b1; d0_dsp_sel = 4'd7;  d0_wr_gpr = 1'b1; end
                    3'b001: begin d0_is_dsp_fpu = 1'b1; d0_dsp_sel = 4'd8;  d0_wr_gpr = 1'b1; end
                    3'b010: begin d0_is_dsp_fpu = 1'b1; d0_dsp_sel = 4'd9;  d0_wr_gpr = 1'b1; end
                    3'b011: begin d0_is_dsp_fpu = 1'b1; d0_dsp_sel = 4'd10; d0_wr_gpr = 1'b1; end
                    default: d0_illegal = 1'b1;
                endcase
            end
            OPC_OP_FP: begin
                d0_is_dsp_fpu = 1'b1;
                d0_wr_fpr     = 1'b1;
                d0_serial     = 1'b1;
                case (s0_f7[6:2])
                    5'b00000: d0_dsp_sel = 4'd11; // FADD.S
                    5'b00001: d0_dsp_sel = 4'd12; // FSUB.S
                    5'b00010: d0_dsp_sel = 4'd13; // FMUL.S
                    default:  d0_illegal = 1'b1;
                endcase
            end
            OPC_SYSTEM: begin
                d0_serial = 1'b1;
                if (s0_f3 == 3'b000 && id_s0_inst[31:20] == 12'h302) begin
                    d0_is_mret = 1'b1;
                end else if (s0_f3 != 3'b000) begin
                    d0_is_csr = 1'b1;
                    d0_wr_gpr = 1'b1;
                end
            end
            default: begin
                if (id_s0_valid && !(!id_s0_is32b && s0_rvc_is_zcmp))
                    d0_illegal = 1'b1;
            end
        endcase
    end

    // Decode Slot 1 (Lean: ALU / LSU / custom-0 ONLY)
    wire [6:0] s1_opc = id_s1_inst[6:0];
    wire [2:0] s1_f3  = id_s1_inst[14:12];
    wire [6:0] s1_f7  = id_s1_inst[31:25];
    wire [4:0] s1_rd  = id_s1_inst[11:7];
    wire [4:0] s1_rs1 = id_s1_inst[19:15];
    wire [4:0] s1_rs2 = id_s1_inst[24:20];

    reg        d1_eligible;
    reg [4:0]  d1_alu_op;
    reg        d1_use_imm;
    reg [31:0] d1_imm;
    reg        d1_wr_gpr;
    reg        d1_is_load;
    reg        d1_is_store;

    always @(*) begin
        d1_eligible = 1'b0;
        d1_alu_op   = ALU_ADD;
        d1_use_imm  = 1'b0;
        d1_imm      = 32'd0;
        d1_wr_gpr   = 1'b0;
        d1_is_load  = 1'b0;
        d1_is_store = 1'b0;

        if (!(!id_s1_is32b && (s1_rvc_is_zcmp || s1_rvc_illegal))) begin
            case (s1_opc)
                OPC_OP_IMM: begin
                    d1_eligible = 1'b1;
                    d1_use_imm  = 1'b1;
                    d1_imm      = imm_i(id_s1_inst);
                    d1_wr_gpr   = 1'b1;
                    case (s1_f3)
                        3'b000: d1_alu_op = ALU_ADD;
                        3'b001: d1_alu_op = ALU_SLL;
                        3'b010: d1_alu_op = ALU_SLT;
                        3'b011: d1_alu_op = ALU_SLTU;
                        3'b100: d1_alu_op = ALU_XOR;
                        3'b101: d1_alu_op = s1_f7[5] ? ALU_SRA : ALU_SRL;
                        3'b110: d1_alu_op = ALU_OR;
                        3'b111: d1_alu_op = ALU_AND;
                    endcase
                end
                OPC_OP: begin
                    if (s1_f7 != 7'b0000001) begin // Exclude M-ext on Slot 1
                        d1_eligible = 1'b1;
                        d1_wr_gpr   = 1'b1;
                        case (s1_f3)
                            3'b000: d1_alu_op = s1_f7[5] ? ALU_SUB : ALU_ADD;
                            3'b001: d1_alu_op = ALU_SLL;
                            3'b010: d1_alu_op = ALU_SLT;
                            3'b011: d1_alu_op = ALU_SLTU;
                            3'b100: d1_alu_op = ALU_XOR;
                            3'b101: d1_alu_op = s1_f7[5] ? ALU_SRA : ALU_SRL;
                            3'b110: d1_alu_op = ALU_OR;
                            3'b111: d1_alu_op = ALU_AND;
                        endcase
                    end
                end
                OPC_LOAD: begin
                    d1_eligible = 1'b1;
                    d1_use_imm  = 1'b1;
                    d1_imm      = imm_i(id_s1_inst);
                    d1_wr_gpr   = 1'b1;
                    d1_is_load  = 1'b1;
                end
                OPC_STORE: begin
                    d1_eligible = 1'b1;
                    d1_use_imm  = 1'b1;
                    d1_imm      = imm_s(id_s1_inst);
                    d1_is_store = 1'b1;
                end
                OPC_CUSTOM0: begin
                    d1_eligible = 1'b1;
                    d1_wr_gpr   = 1'b1;
                    case (s1_f3)
                        3'b000: d1_alu_op = ALU_BCHK;
                        3'b001: d1_alu_op = ALU_BCHKR;
                        3'b010: d1_alu_op = ALU_BCHK_SPAN;
                        default: d1_eligible = 1'b0;
                    endcase
                end
                default: d1_eligible = 1'b0;
            endcase
        end
    end

    // RAW/WAW hazard check + Slot-0-only serialization
    wire s0_writes_rd  = d0_wr_gpr && (s0_rd != 5'd0);
    wire s1_writes_rd  = d1_wr_gpr && (s1_rd != 5'd0);
    wire raw_s1_vs_s0  = s0_writes_rd && ((s1_rs1 == s0_rd) || ((!d1_use_imm || d1_is_store) && (s1_rs2 == s0_rd)));
    wire waw_s1_vs_s0  = s0_writes_rd && s1_writes_rd && (s1_rd == s0_rd);
    wire lsu_conflict  = (d0_is_load || d0_is_store) && (d1_is_load || d1_is_store);

    // Load-use hazard detection against EX1 loads (result ready in EX2)
    wire [4:0] ex1_s0_ld_rd = (ex1_s0_valid && (ex1_s0_is_load || ex1_s0_is_dsp_fpu || ex1_s0_is_csr) && ex1_s0_wr_gpr && (ex1_s0_rd != 5'd0)) ? ex1_s0_rd : 5'd0;
    wire [4:0] ex1_s1_ld_rd = (ex1_s1_valid && ex1_s1_is_load && ex1_s1_wr_gpr && (ex1_s1_rd != 5'd0)) ? ex1_s1_rd : 5'd0;
    wire s0_uses_rs1 = id_s0_valid && (s0_opc != OPC_LUI) && (s0_opc != OPC_AUIPC) && (s0_opc != OPC_JAL);
    wire s0_uses_rs2 = id_s0_valid && ((s0_opc == OPC_OP) || (s0_opc == OPC_STORE) || (s0_opc == OPC_BRANCH) ||
                                       (s0_opc == OPC_CUSTOM0) || (s0_opc == OPC_CUSTOM1));
    wire s0_load_use = ((ex1_s0_ld_rd != 5'd0) && ((s0_uses_rs1 && (s0_rs1 == ex1_s0_ld_rd)) || (s0_uses_rs2 && (s0_rs2 == ex1_s0_ld_rd)))) ||
                       ((ex1_s1_ld_rd != 5'd0) && ((s0_uses_rs1 && (s0_rs1 == ex1_s1_ld_rd)) || (s0_uses_rs2 && (s0_rs2 == ex1_s1_ld_rd))));
    wire s1_uses_rs2 = id_s1_valid && (!d1_use_imm || d1_is_store);
    wire s1_load_use = ((ex1_s0_ld_rd != 5'd0) && ((s1_rs1 == ex1_s0_ld_rd) || (s1_uses_rs2 && (s1_rs2 == ex1_s0_ld_rd)))) ||
                       ((ex1_s1_ld_rd != 5'd0) && ((s1_rs1 == ex1_s1_ld_rd) || (s1_uses_rs2 && (s1_rs2 == ex1_s1_ld_rd))));

    wire can_dual_issue = id_s0_valid && id_s1_valid && d1_eligible &&
                          !d0_serial && !zcmp_active && !d0_illegal &&
                          !raw_s1_vs_s0 && !waw_s1_vs_s0 && !lsu_conflict && !s1_load_use;
    wire s1_replay = id_s0_valid && id_s1_valid && !can_dual_issue && !id_s0_pred_taken && !s0_load_use;

    reg [31:0] dc_load_final;

    // 4R2W GPR read with full bypass from EX1/EX2 (including EX2 loads)/WB
    // Pure always @(*) (no module-scope reads inside Verilog-2005 functions -> 100% Icarus/Verilator equivalent)
    wire        fwd_ex1_s1_en  = ex1_s1_valid && ex1_s1_wr_gpr && !ex1_s1_is_load;
    wire        fwd_ex1_s0_en  = ex1_s0_valid && ex1_s0_wr_gpr && !ex1_s0_is_load && !ex1_s0_is_dsp_fpu && !ex1_s0_is_csr;
    wire [31:0] fwd_ex1_s0_val = (ex1_s0_is_jal || ex1_s0_is_jalr) ? (ex1_s0_pc + (ex1_s0_is32b ? 32'd4 : 32'd2)) : ex1_s0_alu_res;
    wire        fwd_ex2_s1_en  = ex2_s1_valid && ex2_s1_wr_gpr;
    wire [31:0] fwd_ex2_s1_val = ex2_s1_is_load ? dc_load_final : ex2_s1_res;
    wire        fwd_ex2_s0_en  = ex2_s0_valid && ex2_s0_wr_gpr;
    wire [31:0] fwd_ex2_s0_val = ex2_s0_is_load ? dc_load_final : (ex2_s0_is_csr ? csr_rdata : (ex2_s0_is_dsp_fpu ? dsp_resp_data : ex2_s0_res));
    wire        fwd_wb_s1_en   = commit_s1_ok && wb_s1_wr_gpr;
    wire        fwd_wb_s0_en   = commit_s0_ok && wb_s0_wr_gpr;

    reg [31:0] s0_rs1_fwd, s0_rs2_fwd, s0_rd_fwd;
    reg [31:0] s1_op_a_val, s1_op_b_val, s1_op_c_val;

    always @(*) begin
        if (s0_rs1 == 5'd0)                                s0_rs1_fwd = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s0_rs1))   s0_rs1_fwd = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s0_rs1))   s0_rs1_fwd = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s0_rs1))   s0_rs1_fwd = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s0_rs1))   s0_rs1_fwd = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s0_rs1))   s0_rs1_fwd = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s0_rs1))   s0_rs1_fwd = wb_s0_data;
        else                                               s0_rs1_fwd = gpr[s0_rs1];

        if (s0_rs2 == 5'd0)                                s0_rs2_fwd = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s0_rs2))   s0_rs2_fwd = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s0_rs2))   s0_rs2_fwd = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s0_rs2))   s0_rs2_fwd = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s0_rs2))   s0_rs2_fwd = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s0_rs2))   s0_rs2_fwd = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s0_rs2))   s0_rs2_fwd = wb_s0_data;
        else                                               s0_rs2_fwd = gpr[s0_rs2];

        if (s0_rd == 5'd0)                                 s0_rd_fwd  = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s0_rd))    s0_rd_fwd  = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s0_rd))    s0_rd_fwd  = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s0_rd))    s0_rd_fwd  = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s0_rd))    s0_rd_fwd  = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s0_rd))    s0_rd_fwd  = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s0_rd))    s0_rd_fwd  = wb_s0_data;
        else                                               s0_rd_fwd  = gpr[s0_rd];

        if (s1_rs1 == 5'd0)                                s1_op_a_val = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s1_rs1))   s1_op_a_val = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s1_rs1))   s1_op_a_val = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s1_rs1))   s1_op_a_val = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s1_rs1))   s1_op_a_val = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s1_rs1))   s1_op_a_val = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s1_rs1))   s1_op_a_val = wb_s0_data;
        else                                               s1_op_a_val = gpr[s1_rs1];

        if (s1_rs2 == 5'd0)                                s1_op_b_val = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s1_rs2))   s1_op_b_val = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s1_rs2))   s1_op_b_val = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s1_rs2))   s1_op_b_val = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s1_rs2))   s1_op_b_val = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s1_rs2))   s1_op_b_val = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s1_rs2))   s1_op_b_val = wb_s0_data;
        else                                               s1_op_b_val = gpr[s1_rs2];

        if (s1_rd == 5'd0)                                 s1_op_c_val = 32'd0;
        else if (fwd_ex1_s1_en && (ex1_s1_rd == s1_rd))    s1_op_c_val = ex1_s1_alu_res;
        else if (fwd_ex1_s0_en && (ex1_s0_rd == s1_rd))    s1_op_c_val = fwd_ex1_s0_val;
        else if (fwd_ex2_s1_en && (ex2_s1_rd == s1_rd))    s1_op_c_val = fwd_ex2_s1_val;
        else if (fwd_ex2_s0_en && (ex2_s0_rd == s1_rd))    s1_op_c_val = fwd_ex2_s0_val;
        else if (fwd_wb_s1_en  && (wb_s1_rd  == s1_rd))    s1_op_c_val = wb_s1_data;
        else if (fwd_wb_s0_en  && (wb_s0_rd  == s1_rd))    s1_op_c_val = wb_s0_data;
        else                                               s1_op_c_val = gpr[s1_rd];
    end

    wire [31:0] s0_op_a_val = (s0_opc == OPC_AUIPC) ? id_s0_pc :
                              (s0_opc == OPC_LUI)   ? 32'd0    :
                              (s0_opc == OPC_OP_FP) ? fpr[s0_rs1] :
                              s0_rs1_fwd;
    wire [31:0] s0_op_b_val = (s0_opc == OPC_OP_FP) ? fpr[s0_rs2] :
                              s0_rs2_fwd;
    wire [31:0] s0_op_c_val = s0_rd_fwd; // Used for MACQ31/DOT4S8/BCHK_SPAN

    // -------------------------------------------------------------------------
    // EX1 Stage: Branch Resolution, Mispredict Flush, Trap Detection
    // -------------------------------------------------------------------------
    reg        br_actual_taken;
    reg [31:0] br_actual_target;
    wire       br_is_ctrl;

    assign br_is_ctrl = ex1_s0_valid && (ex1_s0_is_branch || ex1_s0_is_jal || ex1_s0_is_jalr);

    always @(*) begin
        br_actual_taken  = 1'b0;
        br_actual_target = ex1_s0_pc + (ex1_s0_is32b ? 32'd4 : 32'd2);
        if (ex1_s0_valid) begin
            if (ex1_s0_is_jal) begin
                br_actual_taken  = 1'b1;
                br_actual_target = ex1_s0_pc + ex1_s0_imm;
            end else if (ex1_s0_is_jalr) begin
                br_actual_taken  = 1'b1;
                br_actual_target = (ex1_s0_op_a + ex1_s0_imm) & 32'hFFFF_FFFE;
            end else if (ex1_s0_is_branch) begin
                case (ex1_s0_inst[14:12])
                    3'b000: br_actual_taken = (ex1_s0_op_a == ex1_s0_op_b);
                    3'b001: br_actual_taken = (ex1_s0_op_a != ex1_s0_op_b);
                    3'b100: br_actual_taken = ($signed(ex1_s0_op_a) < $signed(ex1_s0_op_b));
                    3'b101: br_actual_taken = ($signed(ex1_s0_op_a) >= $signed(ex1_s0_op_b));
                    3'b110: br_actual_taken = (ex1_s0_op_a < ex1_s0_op_b);
                    3'b111: br_actual_taken = (ex1_s0_op_a >= ex1_s0_op_b);
                    default: br_actual_taken = 1'b0;
                endcase
                if (br_actual_taken)
                    br_actual_target = ex1_s0_pc + ex1_s0_imm;
            end
        end
    end

    wire branch_flush = br_is_ctrl &&
                        ((br_actual_taken != ex1_s0_pred_taken) ||
                         (br_actual_taken && (br_actual_target != ex1_s0_pred_target)));

    wire ex1_s0_trap = ex1_s0_valid && (ex1_s0_illegal || ex1_s0_bchk_fault);
    wire ex1_s1_trap = ex1_s1_valid && ex1_s1_bchk_fault;

    // -------------------------------------------------------------------------
    // EX2/MEM Stage: D$ Access, Strict Trap Squash Gate, 2-Entry Coalescing MSHR
    // -------------------------------------------------------------------------
    // Only allocate MSHR or perform store if Slot 0 is NOT trapping!
    wire mem_s0_req = ex2_s0_valid && (ex2_s0_is_load || ex2_s0_is_store) && !ex2_s0_trap && !commit_s0_trap;
    wire mem_s1_req = ex2_s1_valid && (ex2_s1_is_load || ex2_s1_is_store) && !ex2_s0_trap && !ex2_s1_trap && !commit_s0_trap;

    wire        mem_req_valid = mem_s0_req || mem_s1_req;
    wire        mem_req_is_we = mem_s0_req ? ex2_s0_is_store   : ex2_s1_is_store;
    wire [31:0] mem_req_addr  = mem_s0_req ? ex2_s0_mem_addr   : ex2_s1_mem_addr;
    wire [31:0] mem_req_wdata = mem_s0_req ? ex2_s0_store_data : ex2_s1_store_data;
    wire [4:0]  mem_req_rd    = mem_s0_req ? ex2_s0_rd         : ex2_s1_rd;
    wire [2:0]  mem_req_f3    = mem_s0_req ? ex2_s0_mem_f3     : ex2_s1_mem_f3;

    wire [IDX_BITS-1:0] dc_idx = mem_req_addr[IDX_BITS+4:5];
    wire [TAG_BITS-1:0] dc_tag_in = mem_req_addr[31:IDX_BITS+5];
    wire                dc_hit = dc_valid[dc_idx] && (dc_tag[dc_idx] == dc_tag_in);

    // Stall EX2 on D$ load miss (wait for MSHR refill) or store-queue full
    wire ex2_mem_stall = (mem_req_valid && !mem_req_is_we && !dc_hit) ||
                         (mem_req_valid &&  mem_req_is_we && stq_valid);
    wire ex2_stall     = ex2_dsp_stall || ex2_mem_stall;
    wire global_stall  = eprev_stall || dsp_busy || ex2_stall || zcmp_active;
    wire trap_flush    = commit_s0_trap || (commit_s0_ok && wb_s0_is_mret);

    reg [31:0] dc_load_word;
    always @(*) begin
        dc_load_word = 32'd0;
        case (mem_req_addr[4:2])
            3'd0: dc_load_word = dc_data[dc_idx][31:0];
            3'd1: dc_load_word = dc_data[dc_idx][63:32];
            3'd2: dc_load_word = dc_data[dc_idx][95:64];
            3'd3: dc_load_word = dc_data[dc_idx][127:96];
            3'd4: dc_load_word = dc_data[dc_idx][159:128];
            3'd5: dc_load_word = dc_data[dc_idx][191:160];
            3'd6: dc_load_word = dc_data[dc_idx][223:192];
            3'd7: dc_load_word = dc_data[dc_idx][255:224];
        endcase
    end

    // Sub-word load extraction (LB/LH/LW/LBU/LHU)
    reg [7:0]  dc_load_byte;
    reg [15:0] dc_load_half;
    always @(*) begin
        case (mem_req_addr[1:0])
            2'b00: dc_load_byte = dc_load_word[7:0];
            2'b01: dc_load_byte = dc_load_word[15:8];
            2'b10: dc_load_byte = dc_load_word[23:16];
            2'b11: dc_load_byte = dc_load_word[31:24];
        endcase
        dc_load_half = mem_req_addr[1] ? dc_load_word[31:16] : dc_load_word[15:0];
        case (mem_req_f3)
            3'b000: dc_load_final = {{24{dc_load_byte[7]}}, dc_load_byte};
            3'b001: dc_load_final = {{16{dc_load_half[15]}}, dc_load_half};
            3'b100: dc_load_final = {24'd0, dc_load_byte};
            3'b101: dc_load_final = {16'd0, dc_load_half};
            default: dc_load_final = dc_load_word;
        endcase
    end

    // Sub-word store lane alignment & byte enables (SB/SH/SW)
    reg [3:0]  mem_wstrb_aligned;
    reg [31:0] mem_wdata_aligned;
    always @(*) begin
        case (mem_req_f3[1:0])
            2'b00: begin
                mem_wstrb_aligned = 4'b0001 << mem_req_addr[1:0];
                mem_wdata_aligned = {4{mem_req_wdata[7:0]}};
            end
            2'b01: begin
                mem_wstrb_aligned = mem_req_addr[1] ? 4'b1100 : 4'b0011;
                mem_wdata_aligned = {2{mem_req_wdata[15:0]}};
            end
            default: begin
                mem_wstrb_aligned = 4'b1111;
                mem_wdata_aligned = mem_req_wdata;
            end
        endcase
    end

    wire [31:0] dc_wr_merged = {
        mem_wstrb_aligned[3] ? mem_wdata_aligned[31:24] : dc_load_word[31:24],
        mem_wstrb_aligned[2] ? mem_wdata_aligned[23:16] : dc_load_word[23:16],
        mem_wstrb_aligned[1] ? mem_wdata_aligned[15:8]  : dc_load_word[15:8],
        mem_wstrb_aligned[0] ? mem_wdata_aligned[7:0]   : dc_load_word[7:0]
    };

    // Cap-NoC Master Outputs (carrying active_epoch[15:0] atomically!)
    reg        noc_req_valid_r;
    reg        noc_req_we_r;
    reg [31:0] noc_req_addr_r;
    reg [63:0] noc_req_wdata_r;
    reg [7:0]  noc_req_wstrb_r;
    reg [15:0] noc_req_epoch_r;
    reg [1:0]  noc_req_len_r;
    reg [1:0]  noc_req_id_r;

    always @(*) begin
        noc_req_valid_r = 1'b0;
        noc_req_we_r    = 1'b0;
        noc_req_addr_r  = 32'd0;
        noc_req_wdata_r = 64'd0;
        noc_req_wstrb_r = 8'd0;
        noc_req_epoch_r = active_epoch;
        noc_req_len_r   = 2'd0;
        noc_req_id_r    = 2'd0;

        if (!noc_active) begin
            // Drain older write-through store BEFORE any younger I$/D$ refill (preserves store-to-load ordering!)
            if (stq_valid) begin
                noc_req_valid_r = 1'b1;
                noc_req_we_r    = 1'b1;
                noc_req_addr_r  = stq_addr;
                noc_req_wdata_r = stq_addr[2] ? {stq_wdata, 32'd0} : {32'd0, stq_wdata};
                noc_req_wstrb_r = stq_addr[2] ? {stq_wstrb, 4'd0}  : {4'd0, stq_wstrb};
                noc_req_epoch_r = stq_epoch;
                noc_req_len_r   = 2'd0;
                noc_req_id_r    = 2'd2;
            end else if (mshr_valid[0] && !mshr_issued[0]) begin
                noc_req_valid_r = 1'b1;
                noc_req_we_r    = 1'b0;
                noc_req_addr_r  = {mshr_line_addr[0], 5'd0};
                noc_req_epoch_r = mshr_epoch[0];
                noc_req_len_r   = 2'd3; // 4 beats x 64b = 32B cache line fill
                noc_req_id_r    = 2'd0;
            end else if (mshr_valid[1] && !mshr_issued[1]) begin
                noc_req_valid_r = 1'b1;
                noc_req_we_r    = 1'b0;
                noc_req_addr_r  = {mshr_line_addr[1], 5'd0};
                noc_req_epoch_r = mshr_epoch[1];
                noc_req_len_r   = 2'd3;
                noc_req_id_r    = 2'd1;
            end
        end
    end

    assign noc_req_valid  = noc_req_valid_r;
    assign noc_req_we     = noc_req_we_r;
    assign noc_req_addr   = noc_req_addr_r;
    assign noc_req_wdata  = noc_req_wdata_r;
    assign noc_req_wstrb  = noc_req_wstrb_r;
    assign noc_req_epoch  = noc_req_epoch_r;
    assign noc_req_cap_id = mcap_id_q;
    assign noc_req_len    = noc_req_len_r;
    assign noc_req_id     = noc_req_id_r;
    assign noc_resp_ready = 1'b1;

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    integer i;
    wire [8:0] pht_upd_idx = ex1_s0_ghr_snap ^ ex1_s0_pc[9:1];
    wire [6:0] btb_upd_idx = ex1_s0_pc[7:1];
    wire [23:0] btb_upd_tag = ex1_s0_pc[31:8];
    wire [26:0] req_line_addr = mem_req_addr[31:5];
    wire [26:0] if1_line_addr = pc_q[31:5];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc_q              <= RESET_VECTOR;
            if1_in_straddle   <= 1'b0;
            bp_upd_valid_q    <= 1'b0;
            bp_upd_btb_idx_q  <= 7'd0;
            bp_upd_btb_tag_q  <= 24'd0;
            bp_upd_target_q   <= 32'd0;
            bp_upd_is_call_q  <= 1'b0;
            bp_upd_is_ret_q   <= 1'b0;
            bp_upd_pht_idx_q  <= 9'd0;
            bp_upd_taken_q    <= 1'b0;
            if2_valid         <= 1'b0;
            if2_pc            <= RESET_VECTOR;
            if2_line64        <= 64'd0;
            if2_is32b         <= 4'd0;
            if2_pred_taken    <= 1'b0;
            if2_pred_target   <= 32'd0;
            if2_straddle_valid<= 1'b0;
            if2_straddle_half <= 16'd0;
            if2_straddle_pc   <= 32'd0;
            straddle_valid    <= 1'b0;
            straddle_half     <= 16'd0;
            straddle_pc       <= 32'd0;

            id_s0_valid       <= 1'b0;
            id_s0_pc          <= 32'd0;
            id_s0_inst_raw    <= 32'd0;
            id_s0_is32b       <= 1'b1;
            id_s0_pred_taken  <= 1'b0;
            id_s0_pred_target <= 32'd0;
            id_s1_valid       <= 1'b0;
            id_s1_pc          <= 32'd0;
            id_s1_inst_raw    <= 32'd0;
            id_s1_is32b       <= 1'b1;

            ex1_s0_valid      <= 1'b0;
            ex1_s1_valid      <= 1'b0;
            ex2_s0_valid      <= 1'b0;
            ex2_s1_valid      <= 1'b0;
            wb_s0_valid       <= 1'b0;
            wb_s1_valid       <= 1'b0;

            ghr               <= 9'd0;
            ras_sp            <= 3'd0;
            stq_valid         <= 1'b0;
            noc_active        <= 1'b0;
            noc_active_id     <= 2'd0;

            retired_cnt       <= 64'd0;
            dual_issue_cnt    <= 32'd0;
            mshr_coalesce_cnt <= 32'd0;
            bpred_mispred_cnt <= 32'd0;
            mcap_id_q         <= 4'd0;

            for (i = 0; i < 32; i = i + 1) begin
                gpr[i] <= 32'd0;
                fpr[i] <= 32'd0;
            end
            for (i = 0; i < L1_LINES; i = i + 1) begin
                ic_valid[i] <= 1'b0;
                ic_tag[i]   <= {TAG_BITS{1'b0}};
                dc_valid[i] <= 1'b0;
                dc_tag[i]   <= {TAG_BITS{1'b0}};
            end
            for (i = 0; i < BTB_ENTRIES; i = i + 1) begin
                btb_valid[i]   <= 1'b0;
                btb_tag[i]     <= 24'd0;
                btb_target[i]  <= 32'd0;
                btb_is_ret[i]  <= 1'b0;
                btb_is_call[i] <= 1'b0;
            end
            for (i = 0; i < PHT_ENTRIES; i = i + 1) begin
                pht[i] <= 2'b01; // Weakly not-taken
            end
            for (i = 0; i < RAS_DEPTH; i = i + 1) begin
                ras_stack[i] <= 32'd0;
            end
            for (i = 0; i < 2; i = i + 1) begin
                mshr_valid[i]     <= 1'b0;
                mshr_issued[i]    <= 1'b0;
                mshr_is_icache[i] <= 1'b0;
                mshr_is_store[i]  <= 1'b0;
                mshr_line_addr[i] <= 27'd0;
                mshr_epoch[i]     <= 16'd0;
                mshr_fill_buf[i]  <= {LINE_BITS{1'b0}};
                mshr_sec_valid[i] <= 1'b0;
            end
        end else begin
            // -----------------------------------------------------------------
            // 1. Cap-NoC Request Handshake & Response Fill
            // -----------------------------------------------------------------
            if (noc_req_valid && noc_req_ready) begin
                noc_active    <= 1'b1;
                noc_active_id <= noc_req_id;
                if (noc_req_id == 2'd0) mshr_issued[0] <= 1'b1;
                if (noc_req_id == 2'd1) mshr_issued[1] <= 1'b1;
            end

            if (noc_resp_valid && noc_resp_ready) begin
                if (noc_resp_id == 2'd2) begin
                    stq_valid  <= 1'b0;
                    noc_active <= 1'b0;
                end else begin
                    case (noc_resp_beat)
                        2'd0: mshr_fill_buf[noc_resp_id[0]][63:0]    <= noc_resp_rdata;
                        2'd1: mshr_fill_buf[noc_resp_id[0]][127:64]  <= noc_resp_rdata;
                        2'd2: mshr_fill_buf[noc_resp_id[0]][191:128] <= noc_resp_rdata;
                        2'd3: mshr_fill_buf[noc_resp_id[0]][255:192] <= noc_resp_rdata;
                    endcase
                    if (noc_resp_last) begin
                        noc_active <= 1'b0;
                        mshr_valid[noc_resp_id[0]]     <= 1'b0;
                        mshr_issued[noc_resp_id[0]]    <= 1'b0;
                        mshr_sec_valid[noc_resp_id[0]] <= 1'b0;
                        if (mshr_is_icache[noc_resp_id[0]]) begin
                            ic_valid[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]] <= 1'b1;
                            ic_tag[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]]   <= mshr_line_addr[noc_resp_id[0]][26:IDX_BITS];
                            ic_data[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]]  <= {noc_resp_rdata, mshr_fill_buf[noc_resp_id[0]][191:0]};
                        end else begin
                            dc_valid[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]] <= 1'b1;
                            dc_tag[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]]   <= mshr_line_addr[noc_resp_id[0]][26:IDX_BITS];
                            dc_data[mshr_line_addr[noc_resp_id[0]][IDX_BITS-1:0]]  <= {noc_resp_rdata, mshr_fill_buf[noc_resp_id[0]][191:0]};
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // 2. WB Stage: Commit-Order Register Writeback & Trap Squash Gate
            // -----------------------------------------------------------------
            if (commit_s0_trap) begin
                // Strict trap squash: NO Slot 0 or Slot 1 GPR/FPR write!
            end else begin
                if (commit_s0_ok) begin
                    if (wb_s0_wr_gpr && (wb_s0_rd != 5'd0))
                        gpr[wb_s0_rd] <= wb_s0_data;
                    if (wb_s0_wr_fpr)
                        fpr[wb_s0_rd] <= wb_s0_data;
                    if (wb_s0_is_csr && (wb_s0_csr_addr == CSR_MCAP_ID))
                        mcap_id_q <= wb_s0_csr_wdata[3:0];
                end
                if (commit_s1_ok && wb_s1_wr_gpr && (wb_s1_rd != 5'd0)) begin
                    gpr[wb_s1_rd] <= wb_s1_data;
                end
            end

            // Zcmp terminal commits (only when !fault_or_irq)
            if (zcmp_sp_commit_en && !zcmp_fault_or_irq)
                gpr[2] <= zcmp_sp_commit_val;
            if (zcmp_a0_zero_en && !zcmp_fault_or_irq)
                gpr[10] <= 32'd0;
            // Deferred RAS pop ONLY on ras_pop_ok
            if (zcmp_ras_pop_ok && (ras_sp != 3'd0))
                ras_sp <= ras_sp - 3'd1;

            // Retired counter (+2 on dual-issue commit, +1 on Slot 0 only)
            if (commit_s0_ok && commit_s1_ok) begin
                retired_cnt    <= retired_cnt + 64'd2;
                dual_issue_cnt <= dual_issue_cnt + 32'd1;
            end else if (commit_s0_ok) begin
                retired_cnt <= retired_cnt + 64'd1;
            end

            // -----------------------------------------------------------------
            // 3. EX2/MEM -> WB & D$ / 2-Entry Coalescing MSHR Allocation
            // -----------------------------------------------------------------
            if (ex2_stall) begin
                wb_s0_valid <= 1'b0;
                wb_s1_valid <= 1'b0;
            end else begin
                wb_s0_valid      <= ex2_s0_valid && !commit_s0_trap;
                wb_s0_pc         <= ex2_s0_pc;
                wb_s0_data       <= ex2_s0_is_csr  ? csr_rdata :
                                    ex2_s0_is_load ? dc_load_final :
                                    ex2_s0_is_dsp_fpu ? dsp_resp_data :
                                    ex2_s0_res;
                wb_s0_rd         <= ex2_s0_rd;
                wb_s0_wr_gpr     <= ex2_s0_wr_gpr;
                wb_s0_wr_fpr     <= ex2_s0_wr_fpr;
                wb_s0_is_csr     <= ex2_s0_is_csr;
                wb_s0_csr_addr   <= ex2_s0_csr_addr;
                wb_s0_csr_wdata  <= ex2_s0_csr_wdata;
                wb_s0_is_mret    <= ex2_s0_is_mret;
                wb_s0_trap       <= ex2_s0_trap;
                wb_s0_trap_cause <= ex2_s0_trap_cause;
                wb_s0_trap_val   <= ex2_s0_trap_val;

                // Unconditionally squash Slot 1 WB if Slot 0 traps!
                wb_s1_valid  <= ex2_s1_valid && !ex2_s0_trap && !commit_s0_trap;
                wb_s1_pc     <= ex2_s1_pc;
                wb_s1_data   <= ex2_s1_is_load ? dc_load_final : ex2_s1_res;
                wb_s1_rd     <= ex2_s1_rd;
                wb_s1_wr_gpr <= ex2_s1_wr_gpr;
            end

            if (mem_req_valid && !ex2_dsp_stall) begin
                if (mem_req_is_we && !stq_valid) begin
                    // Write-through to Cap-NoC STQ (never fires if Slot 0 trapped or STQ full!)
                    stq_valid <= 1'b1;
                    stq_addr  <= mem_req_addr;
                    stq_wdata <= mem_wdata_aligned;
                    stq_wstrb <= mem_wstrb_aligned;
                    stq_epoch <= active_epoch;
                    if (dc_hit) begin
                        case (mem_req_addr[4:2])
                            3'd0: dc_data[dc_idx][31:0]    <= dc_wr_merged;
                            3'd1: dc_data[dc_idx][63:32]   <= dc_wr_merged;
                            3'd2: dc_data[dc_idx][95:64]   <= dc_wr_merged;
                            3'd3: dc_data[dc_idx][127:96]  <= dc_wr_merged;
                            3'd4: dc_data[dc_idx][159:128] <= dc_wr_merged;
                            3'd5: dc_data[dc_idx][191:160] <= dc_wr_merged;
                            3'd6: dc_data[dc_idx][223:192] <= dc_wr_merged;
                            3'd7: dc_data[dc_idx][255:224] <= dc_wr_merged;
                        endcase
                    end
                end else if (!mem_req_is_we && !dc_hit) begin
                    // D$ load miss ONLY (never allocate fill MSHR on a stalled store!) -> check 2-entry MSHR
                    if (mshr_valid[0] && (mshr_line_addr[0] == req_line_addr)) begin
                        mshr_sec_valid[0] <= 1'b1;
                        mshr_sec_store[0] <= 1'b0;
                        mshr_sec_word[0]  <= mem_req_addr[4:2];
                        mshr_sec_rd[0]    <= mem_req_rd;
                        mshr_coalesce_cnt <= mshr_coalesce_cnt + 32'd1;
                    end else if (mshr_valid[1] && (mshr_line_addr[1] == req_line_addr)) begin
                        mshr_sec_valid[1] <= 1'b1;
                        mshr_sec_store[1] <= 1'b0;
                        mshr_sec_word[1]  <= mem_req_addr[4:2];
                        mshr_sec_rd[1]    <= mem_req_rd;
                        mshr_coalesce_cnt <= mshr_coalesce_cnt + 32'd1;
                    end else if (!mshr_valid[0]) begin
                        mshr_valid[0]     <= 1'b1;
                        mshr_issued[0]    <= 1'b0;
                        mshr_is_icache[0] <= 1'b0;
                        mshr_is_store[0]  <= 1'b0;
                        mshr_line_addr[0] <= req_line_addr;
                        mshr_epoch[0]     <= active_epoch;
                        mshr_pri_word[0]  <= mem_req_addr[4:2];
                        mshr_pri_rd[0]    <= mem_req_rd;
                        mshr_sec_valid[0] <= 1'b0;
                    end else if (!mshr_valid[1]) begin
                        mshr_valid[1]     <= 1'b1;
                        mshr_issued[1]    <= 1'b0;
                        mshr_is_icache[1] <= 1'b0;
                        mshr_is_store[1]  <= 1'b0;
                        mshr_line_addr[1] <= req_line_addr;
                        mshr_epoch[1]     <= active_epoch;
                        mshr_pri_word[1]  <= mem_req_addr[4:2];
                        mshr_pri_rd[1]    <= mem_req_rd;
                        mshr_sec_valid[1] <= 1'b0;
                    end
                end
            end

            // -----------------------------------------------------------------
            // 4. EX1 -> EX2/MEM + Branch Predictor Update (BTB/GShare/RAS)
            // -----------------------------------------------------------------
            if (trap_flush) begin
                ex2_s0_valid <= 1'b0;
                ex2_s1_valid <= 1'b0;
            end else if (!eprev_stall && !ex2_stall) begin
                ex2_s0_valid      <= ex1_s0_valid;
                ex2_s0_pc         <= ex1_s0_pc;
                ex2_s0_res        <= (ex1_s0_is_jal || ex1_s0_is_jalr) ?
                                     (ex1_s0_pc + (ex1_s0_is32b ? 32'd4 : 32'd2)) :
                                     ex1_s0_alu_res;
                ex2_s0_store_data <= ex1_s0_op_b;
                ex2_s0_mem_addr   <= ex1_s0_op_a + ex1_s0_imm;
                ex2_s0_rd         <= ex1_s0_rd;
                ex2_s0_wr_gpr     <= ex1_s0_wr_gpr;
                ex2_s0_wr_fpr     <= ex1_s0_wr_fpr;
                ex2_s0_is_load    <= ex1_s0_is_load;
                ex2_s0_is_store   <= ex1_s0_is_store;
                ex2_s0_mem_f3     <= ex1_s0_inst[14:12];
                ex2_s0_is_csr     <= ex1_s0_is_csr;
                ex2_s0_csr_addr   <= ex1_s0_inst[31:20];
                ex2_s0_csr_wdata  <= ex1_s0_op_a;
                ex2_s0_is_mret    <= ex1_s0_is_mret;
                ex2_s0_is_eprev   <= ex1_s0_is_eprev;
                ex2_s0_eprev_next <= ex1_s0_op_a[15:0];
                ex2_s0_is_dsp_fpu <= ex1_s0_is_dsp_fpu;
                ex2_s0_trap       <= ex1_s0_trap;
                ex2_s0_trap_cause <= ex1_s0_bchk_fault ? CAUSE_BOUNDS : CAUSE_ILLEGAL;
                ex2_s0_trap_val   <= ex1_s0_bchk_fault ? ex1_s0_op_a  : ex1_s0_inst;

                // Slot 1 suppressed immediately if Slot 0 faults in EX1
                ex2_s1_valid      <= ex1_s1_valid && !ex1_s0_trap;
                ex2_s1_pc         <= ex1_s1_pc;
                ex2_s1_res        <= ex1_s1_alu_res;
                ex2_s1_store_data <= ex1_s1_op_b;
                ex2_s1_mem_addr   <= ex1_s1_op_a + ex1_s1_imm;
                ex2_s1_rd         <= ex1_s1_rd;
                ex2_s1_wr_gpr     <= ex1_s1_wr_gpr;
                ex2_s1_is_load    <= ex1_s1_is_load;
                ex2_s1_is_store   <= ex1_s1_is_store;
                ex2_s1_mem_f3     <= ex1_s1_inst[14:12];
                ex2_s1_trap       <= ex1_s1_trap;
                ex2_s1_trap_cause <= CAUSE_BOUNDS;
            end

            // Deferred 1-cycle BTB/PHT array writeback (breaks EX1->PHT critical path)
            if (bp_upd_valid_q) begin
                btb_valid[bp_upd_btb_idx_q]   <= 1'b1;
                btb_tag[bp_upd_btb_idx_q]     <= bp_upd_btb_tag_q;
                btb_target[bp_upd_btb_idx_q]  <= bp_upd_target_q;
                btb_is_call[bp_upd_btb_idx_q] <= bp_upd_is_call_q;
                btb_is_ret[bp_upd_btb_idx_q]  <= bp_upd_is_ret_q;

                if (bp_upd_taken_q) begin
                    if (pht[bp_upd_pht_idx_q] != 2'b11)
                        pht[bp_upd_pht_idx_q] <= pht[bp_upd_pht_idx_q] + 2'd1;
                end else begin
                    if (pht[bp_upd_pht_idx_q] != 2'b00)
                        pht[bp_upd_pht_idx_q] <= pht[bp_upd_pht_idx_q] - 2'd1;
                end
            end

            // Latch branch predictor update payload in EX1 (only when EX1 advances)
            bp_upd_valid_q <= br_is_ctrl && !trap_flush && !eprev_stall && !ex2_stall;
            if (br_is_ctrl && !trap_flush && !eprev_stall && !ex2_stall) begin
                bp_upd_btb_idx_q <= btb_upd_idx;
                bp_upd_btb_tag_q <= btb_upd_tag;
                bp_upd_target_q  <= br_actual_target;
                bp_upd_is_call_q <= ex1_s0_is_jal && (ex1_s0_rd == 5'd1);
                bp_upd_is_ret_q  <= ex1_s0_is_jalr && (ex1_s0_rs1 == 5'd1) && (ex1_s0_rd == 5'd0);
                bp_upd_pht_idx_q <= pht_upd_idx;
                bp_upd_taken_q   <= br_actual_taken;
                ghr <= {ghr[7:0], br_actual_taken};

                if (ex1_s0_is_jal && (ex1_s0_rd == 5'd1)) begin
                    ras_stack[ras_sp] <= ex1_s0_pc + (ex1_s0_is32b ? 32'd4 : 32'd2);
                    ras_sp <= ras_sp + 3'd1;
                end else if (ex1_s0_is_jalr && (ex1_s0_rs1 == 5'd1) && (ex1_s0_rd == 5'd0) && (ras_sp != 3'd0)) begin
                    ras_sp <= ras_sp - 3'd1;
                end

                if (branch_flush)
                    bpred_mispred_cnt <= bpred_mispred_cnt + 32'd1;
            end

            // -----------------------------------------------------------------
            // 5. ID/ISSUE -> EX1 (with exact branch_flush / trap_flush squash)
            // -----------------------------------------------------------------
            if (trap_flush || branch_flush) begin
                ex1_s0_valid <= 1'b0;
                ex1_s1_valid <= 1'b0;
            end else if (!global_stall && s0_load_use) begin
                ex1_s0_valid <= 1'b0;
                ex1_s1_valid <= 1'b0;
            end else if (!global_stall) begin
                ex1_s0_valid       <= id_s0_valid;
                ex1_s0_pc          <= id_s0_pc;
                ex1_s0_inst        <= id_s0_inst;
                ex1_s0_is32b       <= id_s0_is32b;
                ex1_s0_is_zcmp     <= (!id_s0_is32b && s0_rvc_is_zcmp);
                ex1_s0_illegal     <= d0_illegal;
                ex1_s0_rd          <= s0_rd;
                ex1_s0_rs1         <= s0_rs1;
                ex1_s0_rs2         <= s0_rs2;
                ex1_s0_op_a        <= s0_op_a_val;
                ex1_s0_op_b        <= s0_op_b_val;
                ex1_s0_op_c        <= s0_op_c_val;
                ex1_s0_imm         <= d0_imm;
                ex1_s0_alu_op      <= d0_alu_op;
                ex1_s0_use_imm     <= d0_use_imm;
                ex1_s0_wr_gpr      <= d0_wr_gpr;
                ex1_s0_wr_fpr      <= d0_wr_fpr;
                ex1_s0_is_load     <= d0_is_load;
                ex1_s0_is_store    <= d0_is_store;
                ex1_s0_is_branch   <= d0_is_branch;
                ex1_s0_is_jal      <= d0_is_jal;
                ex1_s0_is_jalr     <= d0_is_jalr;
                ex1_s0_is_csr      <= d0_is_csr;
                ex1_s0_is_mret     <= d0_is_mret;
                ex1_s0_is_eprev    <= d0_is_eprev;
                ex1_s0_is_dsp_fpu  <= d0_is_dsp_fpu;
                ex1_s0_dsp_sel     <= d0_dsp_sel;
                ex1_s0_pred_taken  <= id_s0_pred_taken;
                ex1_s0_pred_target <= id_s0_pred_target;
                ex1_s0_ghr_snap    <= ghr;

                ex1_s1_valid   <= can_dual_issue;
                ex1_s1_pc      <= id_s1_pc;
                ex1_s1_inst    <= id_s1_inst;
                ex1_s1_is32b   <= id_s1_is32b;
                ex1_s1_rd      <= s1_rd;
                ex1_s1_rs1     <= s1_rs1;
                ex1_s1_rs2     <= s1_rs2;
                ex1_s1_op_a    <= s1_op_a_val;
                ex1_s1_op_b    <= s1_op_b_val;
                ex1_s1_op_c    <= s1_op_c_val;
                ex1_s1_imm     <= d1_imm;
                ex1_s1_alu_op  <= d1_alu_op;
                ex1_s1_use_imm <= d1_use_imm;
                ex1_s1_wr_gpr  <= d1_wr_gpr;
                ex1_s1_is_load <= d1_is_load;
                ex1_s1_is_store<= d1_is_store;
            end

            // -----------------------------------------------------------------
            // 6. IF2 -> ID/ISSUE (Flat 2-way mux outputs)
            // -----------------------------------------------------------------
            if (trap_flush || branch_flush) begin
                id_s0_valid    <= 1'b0;
                id_s1_valid    <= 1'b0;
                straddle_valid <= 1'b0;
            end else if (!global_stall && !s0_load_use) begin
                if (s1_replay) begin
                    // Replay unissued Slot 1 into Slot 0 (never drop Slot 1!)
                    id_s0_valid       <= 1'b1;
                    id_s0_pc          <= id_s1_pc;
                    id_s0_inst_raw    <= id_s1_inst_raw;
                    id_s0_is32b       <= id_s1_is32b;
                    id_s0_pred_taken  <= 1'b0;
                    id_s0_pred_target <= 32'd0;
                    id_s1_valid       <= 1'b0;
                end else begin
                    id_s0_valid       <= al_s0_valid;
                    id_s0_pc          <= al_s0_pc;
                    id_s0_inst_raw    <= al_s0_inst;
                    id_s0_is32b       <= al_s0_is32b;
                    id_s0_pred_taken  <= if2_pred_taken;
                    id_s0_pred_target <= if2_pred_target;

                    id_s1_valid       <= al_s1_valid;
                    id_s1_pc          <= al_s1_pc;
                    id_s1_inst_raw    <= al_s1_inst;
                    id_s1_is32b       <= al_s1_is32b;

                    if (if1_ic_hit) begin
                        straddle_valid <= 1'b0;
                    end else if (al_next_straddle_valid) begin
                        straddle_valid <= 1'b1;
                        straddle_half  <= al_next_straddle_half;
                        straddle_pc    <= al_next_straddle_pc;
                    end
                end
            end

            // -----------------------------------------------------------------
            // 7. IF1 -> IF2 & PC Update
            // -----------------------------------------------------------------
            if (commit_s0_trap) begin
                pc_q            <= mtvec_out;
                if2_valid       <= 1'b0;
                if1_in_straddle <= 1'b0;
            end else if (commit_s0_ok && wb_s0_is_mret) begin
                pc_q            <= mepc_out;
                if2_valid       <= 1'b0;
                if1_in_straddle <= 1'b0;
            end else if (branch_flush) begin
                pc_q            <= br_actual_target;
                if2_valid       <= 1'b0;
                if1_in_straddle <= 1'b0;
            end else if (!global_stall && !s0_load_use && !s1_replay) begin
                if (if1_ic_hit) begin
                    if2_valid          <= 1'b1;
                    if2_pc             <= pc_q;
                    if2_line64         <= if1_line64;
                    if2_is32b          <= if1_predec_is32b;
                    if2_pred_taken     <= if1_pred_taken;
                    if2_pred_target    <= if1_pred_target;
                    if2_straddle_valid <= al_next_straddle_valid ? 1'b1 : straddle_valid;
                    if2_straddle_half  <= al_next_straddle_valid ? al_next_straddle_half : straddle_half;
                    if2_straddle_pc    <= al_next_straddle_valid ? al_next_straddle_pc   : straddle_pc;
                    if (if1_in_straddle) begin
                        if1_in_straddle <= 1'b0;
                        pc_q            <= if1_pred_taken ? if1_pred_target
                                                          : ({pc_q[31:3], 3'b000} + (if1_predec_is32b[1] ? 32'd6 : 32'd4));
                    end else if ((pc_q[2:1] == 2'b11) && if1_predec_is32b[3]) begin
                        if1_in_straddle <= 1'b1;
                        pc_q            <= {pc_q[31:3], 3'b000} + 32'd8;
                    end else begin
                        if1_in_straddle <= 1'b0;
                        pc_q            <= if1_pred_taken ? if1_pred_target : (pc_q + if1_step_bytes);
                    end
                end else begin
                    if2_valid <= 1'b0;
                    // I$ miss allocates into 2-entry MSHR (coalesces if line matches)
                    if (mshr_valid[0] && (mshr_line_addr[0] == if1_line_addr)) begin
                        mshr_coalesce_cnt <= mshr_coalesce_cnt + 32'd1;
                    end else if (mshr_valid[1] && (mshr_line_addr[1] == if1_line_addr)) begin
                        mshr_coalesce_cnt <= mshr_coalesce_cnt + 32'd1;
                    end else if (!mshr_valid[0]) begin
                        mshr_valid[0]     <= 1'b1;
                        mshr_issued[0]    <= 1'b0;
                        mshr_is_icache[0] <= 1'b1;
                        mshr_is_store[0]  <= 1'b0;
                        mshr_line_addr[0] <= if1_line_addr;
                        mshr_epoch[0]     <= active_epoch;
                        mshr_sec_valid[0] <= 1'b0;
                    end else if (!mshr_valid[1]) begin
                        mshr_valid[1]     <= 1'b1;
                        mshr_issued[1]    <= 1'b0;
                        mshr_is_icache[1] <= 1'b1;
                        mshr_is_store[1]  <= 1'b0;
                        mshr_line_addr[1] <= if1_line_addr;
                        mshr_epoch[1]     <= active_epoch;
                        mshr_sec_valid[1] <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
