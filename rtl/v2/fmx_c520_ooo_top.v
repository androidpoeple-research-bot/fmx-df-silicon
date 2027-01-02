`timescale 1ns/1ps
// FMX-DF CPU Family v2 — FMX-C520 True Out-of-Order (OoO) Superscalar Core
// - 2-wide Fetch & Decode (RV32I + Zba/Zbb/Zbs + custom-0 FMX.BCHK/BCHKR/BCHK_SPAN/EPREV + M-mode CSRs/MRET)
// - Register Renaming: 32 arch -> 64 phys regs (p0 hardwired 0), Spec RAT + Arch RAT + 64-entry circular Freelist
// - Intra-pair RAW bypass during 2-wide rename/dispatch
// - 16-entry Reorder Buffer (ROB) with up to 2-wide in-order commit and zero-leak flush recovery
// - 8-entry Out-of-Order Issue Queue (IQ) with CDB CAM wakeup & age-ordered select to 3 parallel pipes:
//     Pipe 0: ALU0 + FMX.BCHK (instantiates fmx_v2_alu_bchk)
//     Pipe 1: ALU1 + Branch Resolve (instantiates fmx_v2_alu_bchk)
//     Pipe 2: AGU / LSU with ROB-head-only Store Commit Buffer carrying atomic active_epoch[15:0] + cap_id[3:0]
// - SRAM-macro-ready 1-cycle synchronous I-SRAM & D-SRAM ports + optional USE_INTERNAL_SRAM
// Strict Verilog-2005 (zero SystemVerilog constructs, zero latches).

module fmx_c520_ooo_top #(
    parameter RESET_PC          = 32'h0000_0000,
    parameter USE_INTERNAL_SRAM = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Instruction SRAM interface (2-wide fetch window: addr and addr+4)
    output wire        imem_req_valid,
    output wire [31:0] imem_req_addr,
    input  wire        imem_req_ready,
    input  wire [31:0] imem_rdata0,
    input  wire [31:0] imem_rdata1,
    input  wire        imem_rvalid,
    input  wire        imem_err,

    // Data SRAM / LSU interface (atomic epoch[15:0] + cap_id[3:0] on EVERY access)
    output wire        dmem_req_valid,
    output wire        dmem_req_we,
    output wire [31:0] dmem_req_addr,
    output wire [31:0] dmem_req_wdata,
    output wire [3:0]  dmem_req_wmask,
    output wire [15:0] dmem_req_epoch,
    output wire [3:0]  dmem_req_cap_id,
    input  wire        dmem_req_ready,
    input  wire [31:0] dmem_rdata,
    input  wire        dmem_rvalid,
    input  wire        dmem_err,

    // Sideband memory / interrupt signals
    input  wire        ext_in_flight_mem,
    input  wire        irq_ext,

    // Status & performance counter outputs
    output wire [31:0] cur_pc,
    output wire [15:0] active_epoch,
    output wire        trap_out,
    output wire [31:0] retired_cnt,
    output wire [31:0] ooo_issue_cnt,
    output wire [31:0] dual_commit_cnt,
    output wire [31:0] mispredict_cnt,
    output wire [31:0] cycle_cnt
);

    `include "fmx_v2_isa_defs.vh"

    // -------------------------------------------------------------------------
    // Local ISA / microarchitecture constants
    // -------------------------------------------------------------------------
    localparam [6:0] OPC_LUI      = 7'b0110111;
    localparam [6:0] OPC_AUIPC    = 7'b0010111;
    localparam [6:0] OPC_JAL      = 7'b1101111;
    localparam [6:0] OPC_JALR     = 7'b1100111;
    localparam [6:0] OPC_BRANCH   = 7'b1100011;
    localparam [6:0] OPC_LOAD     = 7'b0000011;
    localparam [6:0] OPC_STORE    = 7'b0100011;
    localparam [6:0] OPC_OP_IMM   = 7'b0010011;
    localparam [6:0] OPC_OP       = 7'b0110011;
    localparam [6:0] OPC_MISC_MEM = 7'b0001111;
    localparam [6:0] OPC_SYSTEM   = 7'b1110011;

    localparam [31:0] CAUSE_ILLEGAL     = 32'h0000_0002;
    localparam [31:0] CAUSE_BREAKPOINT  = 32'h0000_0003;
    localparam [31:0] CAUSE_LOAD_ACCESS = 32'h0000_0005;
    localparam [31:0] CAUSE_ST_ACCESS   = 32'h0000_0007;
    localparam [31:0] CAUSE_ECALL_M     = 32'h0000_000B;
    localparam [31:0] CAUSE_IRQ_M_EXT   = 32'h8000_000B;

    // IQ pipe routing types
    localparam [1:0] PIPE_ALU0_BCHK = 2'd0;
    localparam [1:0] PIPE_ALU1_BR   = 2'd1;
    localparam [1:0] PIPE_LSU       = 2'd2;
    localparam [1:0] PIPE_ANY_ALU   = 2'd3;

    // -------------------------------------------------------------------------
    // Internal / external SRAM mux
    // -------------------------------------------------------------------------
    wire        sram_imem_rvalid;
    wire [31:0] sram_imem_rdata0;
    wire [31:0] sram_imem_rdata1;
    wire        sram_imem_req_ready;
    wire        sram_dmem_rvalid;
    wire [31:0] sram_dmem_rdata;
    wire        sram_dmem_req_ready;

    wire        core_imem_req_valid;
    wire [31:0] core_imem_req_addr;
    wire        core_dmem_req_valid;
    wire        core_dmem_req_we;
    wire [31:0] core_dmem_req_addr;
    wire [31:0] core_dmem_req_wdata;
    wire [3:0]  core_dmem_req_wmask;

    assign imem_req_valid = (USE_INTERNAL_SRAM != 0) ? 1'b0 : core_imem_req_valid;
    assign imem_req_addr  = (USE_INTERNAL_SRAM != 0) ? 32'd0 : core_imem_req_addr;
    assign dmem_req_valid = (USE_INTERNAL_SRAM != 0) ? 1'b0 : core_dmem_req_valid;
    assign dmem_req_we    = (USE_INTERNAL_SRAM != 0) ? 1'b0 : core_dmem_req_we;
    assign dmem_req_addr  = (USE_INTERNAL_SRAM != 0) ? 32'd0 : core_dmem_req_addr;
    assign dmem_req_wdata = (USE_INTERNAL_SRAM != 0) ? 32'd0 : core_dmem_req_wdata;
    assign dmem_req_wmask = (USE_INTERNAL_SRAM != 0) ? 4'd0  : core_dmem_req_wmask;

    generate
        if (USE_INTERNAL_SRAM != 0) begin : gen_int_sram
            reg imem_rv_q;
            reg dmem_rv_q;
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    imem_rv_q <= 1'b0;
                    dmem_rv_q <= 1'b0;
                end else begin
                    imem_rv_q <= core_imem_req_valid;
                    dmem_rv_q <= core_dmem_req_valid && !core_dmem_req_we;
                end
            end
            fmx_sram_1rw_2048x32 u_imem_b0 (
                .clk   (clk),
                .ce    (core_imem_req_valid),
                .we    (1'b0),
                .wmask (4'b0000),
                .addr  (core_imem_req_addr[12:2]),
                .wdata (32'd0),
                .rdata (sram_imem_rdata0)
            );
            fmx_sram_1rw_2048x32 u_imem_b1 (
                .clk   (clk),
                .ce    (core_imem_req_valid),
                .we    (1'b0),
                .wmask (4'b0000),
                .addr  (core_imem_req_addr[12:2] + 11'd1),
                .wdata (32'd0),
                .rdata (sram_imem_rdata1)
            );
            fmx_sram_1rw_4096x32 u_dmem_sram (
                .clk   (clk),
                .ce    (core_dmem_req_valid),
                .we    (core_dmem_req_we),
                .wmask (core_dmem_req_wmask),
                .addr  (core_dmem_req_addr[13:2]),
                .wdata (core_dmem_req_wdata),
                .rdata (sram_dmem_rdata)
            );
            assign sram_imem_rvalid    = imem_rv_q;
            assign sram_imem_req_ready = 1'b1;
            assign sram_dmem_rvalid    = dmem_rv_q;
            assign sram_dmem_req_ready = 1'b1;
        end else begin : gen_ext_sram
            assign sram_imem_rvalid    = imem_rvalid;
            assign sram_imem_rdata0    = imem_rdata0;
            assign sram_imem_rdata1    = imem_rdata1;
            assign sram_imem_req_ready = imem_req_ready;
            assign sram_dmem_rvalid    = dmem_rvalid;
            assign sram_dmem_rdata     = dmem_rdata;
            assign sram_dmem_req_ready = dmem_req_ready;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Performance counters & capability ID CSR shadow
    // -------------------------------------------------------------------------
    reg [31:0] retired_cnt_q;
    reg [31:0] ooo_issue_cnt_q;
    reg [31:0] dual_commit_cnt_q;
    reg [31:0] mispredict_cnt_q;
    reg [31:0] cycle_cnt_q;
    reg [3:0]  cap_id_q;
    reg        trap_pulse_q;

    assign retired_cnt     = retired_cnt_q;
    assign ooo_issue_cnt   = ooo_issue_cnt_q;
    assign dual_commit_cnt = dual_commit_cnt_q;
    assign mispredict_cnt  = mispredict_cnt_q;
    assign cycle_cnt       = cycle_cnt_q;
    assign trap_out        = trap_pulse_q;
    assign dmem_req_epoch  = active_epoch;
    assign dmem_req_cap_id = cap_id_q;

    // -------------------------------------------------------------------------
    // Architectural & Speculative Rename State (32 arch -> 64 phys, p0 = 0)
    // -------------------------------------------------------------------------
    reg [31:0] prf [0:63];
    reg [63:0] prf_ready_q;
    reg [5:0]  spec_rat [0:31];
    reg [5:0]  arch_rat [0:31];
    reg [5:0]  freelist [0:63];
    reg [5:0]  fl_head_q;
    reg [5:0]  fl_tail_q;
    reg [6:0]  fl_count_q;

    // -------------------------------------------------------------------------
    // 4-entry Fetch Queue (IFQ)
    // -------------------------------------------------------------------------
    reg [31:0] fetch_pc_q;
    reg        if_req_pending_q;
    reg [31:0] if_req_pc_q;
    reg [31:0] ifq_pc [0:3];
    reg [31:0] ifq_inst [0:3];
    reg [3:0]  ifq_err_q;
    reg [1:0]  ifq_head_q;
    reg [1:0]  ifq_tail_q;
    reg [2:0]  ifq_count_q;

    assign cur_pc = (ifq_count_q != 3'd0) ? ifq_pc[ifq_head_q] : fetch_pc_q;

    // -------------------------------------------------------------------------
    // 16-entry Reorder Buffer (ROB)
    // -------------------------------------------------------------------------
    reg [15:0] rob_valid_q;
    reg [15:0] rob_done_q;
    reg [31:0] rob_pc [0:15];
    reg [4:0]  rob_arch_rd [0:15];
    reg [5:0]  rob_new_preg [0:15];
    reg [5:0]  rob_old_preg [0:15];
    reg [5:0]  rob_fl_head_before [0:15];
    reg [5:0]  rob_fl_head_after [0:15];
    reg [15:0] rob_is_store_q;
    reg [31:0] rob_st_addr [0:15];
    reg [31:0] rob_st_data [0:15];
    reg [3:0]  rob_st_mask [0:15];
    reg [15:0] rob_is_branch_q;
    reg [15:0] rob_mispredict_q;
    reg [31:0] rob_branch_target [0:15];
    reg [15:0] rob_trap_req_q;
    reg [31:0] rob_trap_cause [0:15];
    reg [31:0] rob_trap_val [0:15];
    reg [15:0] rob_is_csr_q;
    reg [11:0] rob_csr_addr [0:15];
    reg [2:0]  rob_csr_funct3 [0:15];
    reg [31:0] rob_csr_src [0:15];
    reg [15:0] rob_is_mret_q;
    reg [15:0] rob_is_eprev_q;
    reg [15:0] rob_eprev_next [0:15];
    reg [7:0]  rob_seq [0:15];

    reg [3:0]  rob_head_q;
    reg [3:0]  rob_tail_q;
    reg [4:0]  rob_count_q;
    reg [7:0]  next_seq_q;

    // -------------------------------------------------------------------------
    // 8-entry Out-of-Order Issue Queue (IQ / Reservation Station)
    // -------------------------------------------------------------------------
    reg [7:0]  iq_valid_q;
    reg [3:0]  iq_rob_idx [0:7];
    reg [7:0]  iq_seq [0:7];
    reg [1:0]  iq_pipe_type [0:7];
    reg [4:0]  iq_alu_op [0:7];
    reg [2:0]  iq_funct3 [0:7];
    reg [7:0]  iq_op_a_is_pc_q;
    reg [7:0]  iq_op_b_is_imm_q;
    reg [31:0] iq_imm [0:7];
    reg [31:0] iq_pc [0:7];
    reg [5:0]  iq_ps1 [0:7];
    reg [5:0]  iq_ps2 [0:7];
    reg [7:0]  iq_r1_q;
    reg [7:0]  iq_r2_q;
    reg [5:0]  iq_pd [0:7];
    reg [7:0]  iq_is_branch_q;
    reg [7:0]  iq_is_jal_q;
    reg [7:0]  iq_is_jalr_q;
    reg [7:0]  iq_is_load_q;
    reg [7:0]  iq_is_store_q;
    reg [7:0]  iq_is_bchk_q;
    reg [7:0]  iq_is_bchk_span_q;
    reg [7:0]  iq_is_csr_q;
    reg [11:0] iq_csr_addr [0:7];
    reg [7:0]  iq_is_mret_q;
    reg [7:0]  iq_is_eprev_q;

    // -------------------------------------------------------------------------
    // Pipe 2 LSU state (Load waiting for dmem_rvalid)
    // -------------------------------------------------------------------------
    reg        lsu_load_busy_q;
    reg [3:0]  lsu_load_rob_idx_q;
    reg [5:0]  lsu_load_pd_q;
    reg [2:0]  lsu_load_funct3_q;
    reg [1:0]  lsu_load_byte_off_q;
    reg [31:0] lsu_load_addr_q;

    // Commit-stage store request hold
    reg        st_commit_busy_q;

    // -------------------------------------------------------------------------
    // Helper function: 8-bit wrapping age compare (a older than b)
    // -------------------------------------------------------------------------
    function is_older;
        input [7:0] a;
        input [7:0] b;
        reg [7:0] diff;
        begin
            diff = a - b;
            is_older = diff[7];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Helper function: RV32I/Zba/Zbb/Zbs/custom-0 decoder (pure combinational)
    // Returns packed decode vector for a single 32-bit instruction
    // -------------------------------------------------------------------------
    // Decode outputs for slot 0 and slot 1
    function [4:0] decode_alu_op;
        input [31:0] inst;
        reg [6:0] opc;
        reg [2:0] f3;
        reg [6:0] f7;
        begin
            opc = inst[6:0];
            f3  = inst[14:12];
            f7  = inst[31:25];
            decode_alu_op = ALU_ADD;
            case (opc)
                OPC_OP_IMM: begin
                    case (f3)
                        3'b000: decode_alu_op = ALU_ADD;
                        3'b010: decode_alu_op = ALU_SLT;
                        3'b011: decode_alu_op = ALU_SLTU;
                        3'b100: decode_alu_op = ALU_XOR;
                        3'b110: decode_alu_op = ALU_OR;
                        3'b111: decode_alu_op = ALU_AND;
                        3'b001: begin
                            if (f7 == 7'b0100100)      decode_alu_op = ALU_BCLR;
                            else if (f7 == 7'b0110100) decode_alu_op = ALU_BINV;
                            else if (f7 == 7'b0010100) decode_alu_op = ALU_BSET;
                            else                       decode_alu_op = ALU_SLL;
                        end
                        3'b101: begin
                            if (f7 == 7'b0100000)      decode_alu_op = ALU_SRA;
                            else if (f7 == 7'b0100100) decode_alu_op = ALU_BEXT;
                            else                       decode_alu_op = ALU_SRL;
                        end
                        default: decode_alu_op = ALU_ADD;
                    endcase
                end
                OPC_OP: begin
                    if (f7 == 7'b0100000) begin
                        case (f3)
                            3'b000: decode_alu_op = ALU_SUB;
                            3'b101: decode_alu_op = ALU_SRA;
                            3'b111: decode_alu_op = ALU_ANDN;
                            3'b110: decode_alu_op = ALU_ORN;
                            3'b100: decode_alu_op = ALU_XNOR;
                            default: decode_alu_op = ALU_ADD;
                        endcase
                    end else if (f7 == 7'b0010000) begin
                        case (f3)
                            3'b010: decode_alu_op = ALU_SH1ADD;
                            3'b100: decode_alu_op = ALU_SH2ADD;
                            3'b110: decode_alu_op = ALU_SH3ADD;
                            default: decode_alu_op = ALU_ADD;
                        endcase
                    end else if (f7 == 7'b0000101) begin
                        case (f3)
                            3'b100: decode_alu_op = ALU_MIN;
                            3'b101: decode_alu_op = ALU_MINU;
                            3'b110: decode_alu_op = ALU_MAX;
                            3'b111: decode_alu_op = ALU_MAXU;
                            default: decode_alu_op = ALU_ADD;
                        endcase
                    end else if (f7 == 7'b0100100) begin
                        case (f3)
                            3'b001: decode_alu_op = ALU_BCLR;
                            3'b101: decode_alu_op = ALU_BEXT;
                            default: decode_alu_op = ALU_ADD;
                        endcase
                    end else if (f7 == 7'b0110100) begin
                        decode_alu_op = ALU_BINV;
                    end else if (f7 == 7'b0010100) begin
                        decode_alu_op = ALU_BSET;
                    end else begin
                        case (f3)
                            3'b000: decode_alu_op = ALU_ADD;
                            3'b001: decode_alu_op = ALU_SLL;
                            3'b010: decode_alu_op = ALU_SLT;
                            3'b011: decode_alu_op = ALU_SLTU;
                            3'b100: decode_alu_op = ALU_XOR;
                            3'b101: decode_alu_op = ALU_SRL;
                            3'b110: decode_alu_op = ALU_OR;
                            3'b111: decode_alu_op = ALU_AND;
                            default: decode_alu_op = ALU_ADD;
                        endcase
                    end
                end
                OP_CUSTOM0: begin
                    case (f3)
                        FUNCT3_FMX_BCHK:      decode_alu_op = ALU_BCHK;
                        FUNCT3_FMX_BCHKR:     decode_alu_op = ALU_BCHKR;
                        FUNCT3_FMX_BCHK_SPAN: decode_alu_op = ALU_BCHK_SPAN;
                        default:              decode_alu_op = ALU_ADD;
                    endcase
                end
                default: decode_alu_op = ALU_ADD;
            endcase
        end
    endfunction

    function [31:0] decode_imm;
        input [31:0] inst;
        reg [6:0] opc;
        begin
            opc = inst[6:0];
            case (opc)
                OPC_OP_IMM, OPC_LOAD, OPC_JALR, OP_CUSTOM0, OPC_SYSTEM:
                    decode_imm = {{20{inst[31]}}, inst[31:20]};
                OPC_STORE:
                    decode_imm = {{20{inst[31]}}, inst[31:25], inst[11:7]};
                OPC_BRANCH:
                    decode_imm = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
                OPC_LUI, OPC_AUIPC:
                    decode_imm = {inst[31:12], 12'd0};
                OPC_JAL:
                    decode_imm = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};
                default:
                    decode_imm = 32'd0;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // CSR & Atomic Epoch Controller (fmx_v2_csr_epoch)
    // -------------------------------------------------------------------------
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
    wire        csr_eprev_req;
    wire [15:0] csr_eprev_next;
    wire        in_flight_mem_any;
    wire        eprev_stall;
    wire        eprev_done;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire        mie_out;

    assign in_flight_mem_any = lsu_load_busy_q || st_commit_busy_q || ext_in_flight_mem;

    fmx_v2_csr_epoch u_csr_epoch (
        .clk           (clk),
        .rst_n         (rst_n),
        .trap_taken    (csr_trap_taken),
        .trap_pc       (csr_trap_pc),
        .trap_cause    (csr_trap_cause),
        .trap_val      (csr_trap_val),
        .mret_taken    (csr_mret_taken),
        .inst_retired  (csr_inst_retired),
        .csr_wr_en     (csr_wr_en),
        .csr_addr      (csr_addr),
        .csr_wdata     (csr_wdata),
        .csr_rdata     (csr_rdata),
        .eprev_req     (csr_eprev_req),
        .eprev_next    (csr_eprev_next),
        .in_flight_mem (in_flight_mem_any),
        .eprev_stall   (eprev_stall),
        .eprev_done    (eprev_done),
        .active_epoch  (active_epoch),
        .mtvec_out     (mtvec_out),
        .mepc_out      (mepc_out),
        .mie_out       (mie_out)
    );

    // -------------------------------------------------------------------------
    // Commit-stage control (ROB Head + Head+1 in-order commit, flush logic)
    // -------------------------------------------------------------------------
    wire [3:0] h0 = rob_head_q;
    wire [3:0] h1 = rob_head_q + 4'd1;

    wire h0_ready = rob_valid_q[h0] && rob_done_q[h0];
    wire h0_is_trap     = h0_ready && rob_trap_req_q[h0];
    wire h0_is_mret     = h0_ready && !rob_trap_req_q[h0] && rob_is_mret_q[h0];
    wire h0_is_eprev    = h0_ready && !rob_trap_req_q[h0] && rob_is_eprev_q[h0];
    wire h0_is_csr      = h0_ready && !rob_trap_req_q[h0] && rob_is_csr_q[h0];
    wire h0_is_store    = h0_ready && !rob_trap_req_q[h0] && rob_is_store_q[h0];
    wire h0_is_misp     = h0_ready && !rob_trap_req_q[h0] && rob_is_branch_q[h0] && rob_mispredict_q[h0];
    wire h0_irq_fire    = h0_ready && !rob_trap_req_q[h0] && !rob_is_mret_q[h0] && !rob_is_eprev_q[h0] &&
                          !rob_is_store_q[h0] && !rob_is_csr_q[h0] && irq_ext && mie_out;

    // Store at ROB head fires synchronously to dmem_* when ready
    wire h0_store_fire  = h0_is_store && sram_dmem_req_ready && !lsu_load_busy_q;
    wire h0_store_stall = h0_is_store && (!sram_dmem_req_ready || lsu_load_busy_q);

    // FMX.EPREV stalls until all in-flight memory (including store buffer) drains
    assign csr_eprev_req  = h0_is_eprev;
    assign csr_eprev_next = rob_eprev_next[h0];

    wire h0_eprev_stall = h0_is_eprev && eprev_stall;

    wire commit0_en = h0_ready && !h0_store_stall && !h0_eprev_stall && !h0_is_trap && !h0_irq_fire;
    wire flush_en   = h0_is_trap || h0_irq_fire || (commit0_en && (h0_is_misp || h0_is_mret));

    wire [31:0] flush_pc = (h0_is_trap || h0_irq_fire) ? mtvec_out :
                           h0_is_mret                  ? mepc_out  :
                                                         rob_branch_target[h0];

    // Second commit slot (dual commit when h0 is ordinary non-serializing, non-flush, non-store)
    wire h1_ready = rob_valid_q[h1] && rob_done_q[h1];
    wire h1_safe  = !rob_trap_req_q[h1] && !rob_is_mret_q[h1] && !rob_is_eprev_q[h1] &&
                    !rob_is_csr_q[h1] && !rob_is_store_q[h1] &&
                    !(rob_is_branch_q[h1] && rob_mispredict_q[h1]);
    wire commit1_en = commit0_en && !flush_en && !h0_is_store && !h0_is_csr && !h0_is_eprev &&
                      (rob_count_q >= 5'd2) && h1_ready && h1_safe;

    // CSR commit wiring
    assign csr_trap_taken   = h0_is_trap || h0_irq_fire;
    assign csr_trap_pc      = rob_pc[h0];
    assign csr_trap_cause   = h0_is_trap ? rob_trap_cause[h0] : CAUSE_IRQ_M_EXT;
    assign csr_trap_val     = h0_is_trap ? rob_trap_val[h0]   : 32'd0;
    assign csr_mret_taken   = commit0_en && h0_is_mret;
    assign csr_inst_retired = commit0_en;

    reg        csr_wr_en_r;
    reg [31:0] csr_wdata_r;
    always @(*) begin
        csr_wr_en_r = 1'b0;
        csr_wdata_r = 32'd0;
        if (commit0_en && h0_is_csr) begin
            case (rob_csr_funct3[h0])
                3'b001, 3'b101: begin // CSRRW / CSRRWI
                    csr_wr_en_r = 1'b1;
                    csr_wdata_r = rob_csr_src[h0];
                end
                3'b010, 3'b110: begin // CSRRS / CSRRSI
                    csr_wr_en_r = (rob_csr_src[h0] != 32'd0);
                    csr_wdata_r = csr_rdata | rob_csr_src[h0];
                end
                3'b011, 3'b111: begin // CSRRC / CSRRCI
                    csr_wr_en_r = (rob_csr_src[h0] != 32'd0);
                    csr_wdata_r = csr_rdata & (~rob_csr_src[h0]);
                end
                default: begin
                    csr_wr_en_r = 1'b0;
                    csr_wdata_r = 32'd0;
                end
            endcase
        end
    end
    assign csr_wr_en = csr_wr_en_r;
    assign csr_addr  = rob_csr_addr[h0];
    assign csr_wdata = csr_wdata_r;

    // -------------------------------------------------------------------------
    // Out-of-Order Age-Ordered Issue Queue Select (3 parallel pipes)
    // -------------------------------------------------------------------------
    reg        iss0_valid;
    reg [2:0]  iss0_idx;
    reg        iss1_valid;
    reg [2:0]  iss1_idx;
    reg        iss2_valid;
    reg [2:0]  iss2_idx;

    integer q_i;
    reg [7:0] best0_seq, best1_seq, best2_seq;

    // Pipe 0, 1, 2 selection (age-ordered, out-of-order across IQ)
    integer k_st;
    reg     older_st_hit;
    always @(*) begin
        iss0_valid   = 1'b0;
        iss0_idx     = 3'd0;
        best0_seq    = 8'd0;

        iss1_valid   = 1'b0;
        iss1_idx     = 3'd0;
        best1_seq    = 8'd0;

        iss2_valid   = 1'b0;
        iss2_idx     = 3'd0;
        best2_seq    = 8'd0;
        older_st_hit = 1'b0;

        // Pipe 0: ALU0 + FMX.BCHK
        for (q_i = 0; q_i < 8; q_i = q_i + 1) begin
            if (iq_valid_q[q_i] && iq_r1_q[q_i] && iq_r2_q[q_i] &&
                (iq_pipe_type[q_i] == PIPE_ALU0_BCHK || iq_pipe_type[q_i] == PIPE_ANY_ALU)) begin
                if (!iss0_valid || is_older(iq_seq[q_i], best0_seq)) begin
                    iss0_valid = 1'b1;
                    iss0_idx   = q_i[2:0];
                    best0_seq  = iq_seq[q_i];
                end
            end
        end

        // Pipe 1: ALU1 + Branch Resolve (different entry from Pipe 0)
        for (q_i = 0; q_i < 8; q_i = q_i + 1) begin
            if (iq_valid_q[q_i] && iq_r1_q[q_i] && iq_r2_q[q_i] &&
                (iq_pipe_type[q_i] == PIPE_ALU1_BR || iq_pipe_type[q_i] == PIPE_ANY_ALU) &&
                (!iss0_valid || (q_i[2:0] != iss0_idx))) begin
                if (!iss1_valid || is_older(iq_seq[q_i], best1_seq)) begin
                    iss1_valid = 1'b1;
                    iss1_idx   = q_i[2:0];
                    best1_seq  = iq_seq[q_i];
                end
            end
        end

        // Pipe 2: AGU / LSU (idle when no load waiting AND no ROB-head store firing this cycle)
        if (!lsu_load_busy_q && !h0_store_fire) begin
            for (q_i = 0; q_i < 8; q_i = q_i + 1) begin
                if (iq_valid_q[q_i] && iq_r1_q[q_i] && iq_r2_q[q_i] &&
                    (iq_pipe_type[q_i] == PIPE_LSU)) begin
                    // Loads wait if an older store is still uncommitted in ROB (conservative safe ordering)
                    older_st_hit = 1'b0;
                    for (k_st = 0; k_st < 16; k_st = k_st + 1) begin
                        if (rob_valid_q[k_st] && rob_is_store_q[k_st] && (k_st[3:0] != iq_rob_idx[q_i]) &&
                            is_older(rob_seq[k_st], iq_seq[q_i])) begin
                            older_st_hit = 1'b1;
                        end
                    end
                    if (!iq_is_load_q[q_i] || !older_st_hit) begin
                        if (!iss2_valid || is_older(iq_seq[q_i], best2_seq)) begin
                            iss2_valid = 1'b1;
                            iss2_idx   = q_i[2:0];
                            best2_seq  = iq_seq[q_i];
                        end
                    end
                end
            end
        end
    end

    // Suppress issuing on flush cycle
    wire fire0 = iss0_valid && !flush_en;
    wire fire1 = iss1_valid && !flush_en;
    wire fire2 = iss2_valid && !flush_en;

    // -------------------------------------------------------------------------
    // Pipe 0 Execution: ALU0 + FMX.BCHK (instantiates fmx_v2_alu_bchk)
    // -------------------------------------------------------------------------
    wire [31:0] p0_rs1_val = (iq_ps1[iss0_idx] == 6'd0) ? 32'd0 : prf[iq_ps1[iss0_idx]];
    wire [31:0] p0_rs2_val = (iq_ps2[iss0_idx] == 6'd0) ? 32'd0 : prf[iq_ps2[iss0_idx]];
    wire [31:0] p0_op_a    = iq_op_a_is_pc_q[iss0_idx] ? iq_pc[iss0_idx] : p0_rs1_val;
    wire [31:0] p0_op_b    = iq_is_bchk_span_q[iss0_idx] ? {16'd0, iq_imm[iss0_idx][15:0]} :
                             iq_op_b_is_imm_q[iss0_idx]  ? iq_imm[iss0_idx] : p0_rs2_val;
    wire [31:0] p0_op_c    = iq_is_bchk_span_q[iss0_idx] ? p0_rs2_val : 32'd0;

    wire [31:0] p0_alu_res;
    wire        p0_bchk_fault;

    fmx_v2_alu_bchk u_alu0 (
        .alu_op     (iq_alu_op[iss0_idx]),
        .op_a       (p0_op_a),
        .op_b       (p0_op_b),
        .op_c       (p0_op_c),
        .alu_res    (p0_alu_res),
        .bchk_fault (p0_bchk_fault)
    );

    wire        p0_wb_valid = fire0;
    wire [5:0]  p0_wb_pd    = iq_pd[iss0_idx];
    wire [31:0] p0_wb_data  = iq_is_eprev_q[iss0_idx] ? {16'd0, active_epoch} : p0_alu_res;
    wire        p0_trap_hit = fire0 && iq_is_bchk_q[iss0_idx] && p0_bchk_fault;

    // -------------------------------------------------------------------------
    // Pipe 1 Execution: ALU1 + Branch Resolve (instantiates fmx_v2_alu_bchk)
    // -------------------------------------------------------------------------
    wire [31:0] p1_rs1_val = (iq_ps1[iss1_idx] == 6'd0) ? 32'd0 : prf[iq_ps1[iss1_idx]];
    wire [31:0] p1_rs2_val = (iq_ps2[iss1_idx] == 6'd0) ? 32'd0 : prf[iq_ps2[iss1_idx]];
    wire [31:0] p1_op_a    = iq_op_a_is_pc_q[iss1_idx] ? iq_pc[iss1_idx] : p1_rs1_val;
    wire [31:0] p1_op_b    = iq_op_b_is_imm_q[iss1_idx] ? iq_imm[iss1_idx] : p1_rs2_val;

    wire [31:0] p1_alu_res;
    wire        p1_bchk_fault;

    fmx_v2_alu_bchk u_alu1 (
        .alu_op     (iq_alu_op[iss1_idx]),
        .op_a       (p1_op_a),
        .op_b       (p1_op_b),
        .op_c       (32'd0),
        .alu_res    (p1_alu_res),
        .bchk_fault (p1_bchk_fault)
    );

    reg p1_br_taken;
    always @(*) begin
        p1_br_taken = 1'b0;
        if (iq_is_jal_q[iss1_idx] || iq_is_jalr_q[iss1_idx]) begin
            p1_br_taken = 1'b1;
        end else if (iq_is_branch_q[iss1_idx]) begin
            case (iq_funct3[iss1_idx])
                3'b000: p1_br_taken = (p1_rs1_val == p1_rs2_val);
                3'b001: p1_br_taken = (p1_rs1_val != p1_rs2_val);
                3'b100: p1_br_taken = ($signed(p1_rs1_val) < $signed(p1_rs2_val));
                3'b101: p1_br_taken = ($signed(p1_rs1_val) >= $signed(p1_rs2_val));
                3'b110: p1_br_taken = (p1_rs1_val < p1_rs2_val);
                3'b111: p1_br_taken = (p1_rs1_val >= p1_rs2_val);
                default: p1_br_taken = 1'b0;
            endcase
        end
    end

    wire [31:0] p1_br_target = iq_is_jalr_q[iss1_idx] ? ((p1_rs1_val + iq_imm[iss1_idx]) & 32'hFFFF_FFFE) :
                                                        (iq_pc[iss1_idx] + iq_imm[iss1_idx]);
    // Static predict-not-taken: JAL, JALR, and taken branches are mispredicts -> redirect at commit
    wire        p1_mispredict = (iq_is_branch_q[iss1_idx] || iq_is_jal_q[iss1_idx] || iq_is_jalr_q[iss1_idx]) && p1_br_taken;

    wire        p1_wb_valid = fire1;
    wire [5:0]  p1_wb_pd    = iq_pd[iss1_idx];
    wire [31:0] p1_wb_data  = (iq_is_jal_q[iss1_idx] || iq_is_jalr_q[iss1_idx]) ? (iq_pc[iss1_idx] + 32'd4) : p1_alu_res;

    // -------------------------------------------------------------------------
    // Pipe 2 Execution: AGU / LSU (Loads issue to dmem; Stores buffer in ROB until commit)
    // -------------------------------------------------------------------------
    wire [31:0] p2_rs1_val = (iq_ps1[iss2_idx] == 6'd0) ? 32'd0 : prf[iq_ps1[iss2_idx]];
    wire [31:0] p2_rs2_val = (iq_ps2[iss2_idx] == 6'd0) ? 32'd0 : prf[iq_ps2[iss2_idx]];
    wire [31:0] p2_eff_addr = p2_rs1_val + iq_imm[iss2_idx];

    reg [3:0]  p2_st_mask;
    reg [31:0] p2_st_data;
    always @(*) begin
        p2_st_mask = 4'b1111;
        p2_st_data = p2_rs2_val;
        case (iq_funct3[iss2_idx])
            3'b000: begin // SB
                p2_st_mask = 4'b0001 << p2_eff_addr[1:0];
                p2_st_data = {4{p2_rs2_val[7:0]}};
            end
            3'b001: begin // SH
                p2_st_mask = p2_eff_addr[1] ? 4'b1100 : 4'b0011;
                p2_st_data = {2{p2_rs2_val[15:0]}};
            end
            default: begin // SW
                p2_st_mask = 4'b1111;
                p2_st_data = p2_rs2_val;
            end
        endcase
    end

    wire p2_load_issue  = fire2 && iq_is_load_q[iss2_idx] && sram_dmem_req_ready && !h0_store_fire;
    wire p2_store_issue = fire2 && iq_is_store_q[iss2_idx];

    // Load response formatting
    reg [31:0] ld_rdata_fmt;
    always @(*) begin
        case (lsu_load_funct3_q)
            3'b000: begin // LB
                case (lsu_load_byte_off_q)
                    2'd0: ld_rdata_fmt = {{24{sram_dmem_rdata[7]}},  sram_dmem_rdata[7:0]};
                    2'd1: ld_rdata_fmt = {{24{sram_dmem_rdata[15]}}, sram_dmem_rdata[15:8]};
                    2'd2: ld_rdata_fmt = {{24{sram_dmem_rdata[23]}}, sram_dmem_rdata[23:16]};
                    default: ld_rdata_fmt = {{24{sram_dmem_rdata[31]}}, sram_dmem_rdata[31:24]};
                endcase
            end
            3'b001: begin // LH
                ld_rdata_fmt = lsu_load_byte_off_q[1] ? {{16{sram_dmem_rdata[31]}}, sram_dmem_rdata[31:16]}
                                                      : {{16{sram_dmem_rdata[15]}}, sram_dmem_rdata[15:0]};
            end
            3'b100: begin // LBU
                case (lsu_load_byte_off_q)
                    2'd0: ld_rdata_fmt = {24'd0, sram_dmem_rdata[7:0]};
                    2'd1: ld_rdata_fmt = {24'd0, sram_dmem_rdata[15:8]};
                    2'd2: ld_rdata_fmt = {24'd0, sram_dmem_rdata[23:16]};
                    default: ld_rdata_fmt = {24'd0, sram_dmem_rdata[31:24]};
                endcase
            end
            3'b101: begin // LHU
                ld_rdata_fmt = lsu_load_byte_off_q[1] ? {16'd0, sram_dmem_rdata[31:16]}
                                                      : {16'd0, sram_dmem_rdata[15:0]};
            end
            default: ld_rdata_fmt = sram_dmem_rdata; // LW
        endcase
    end

    wire        p2_wb_valid = lsu_load_busy_q && sram_dmem_rvalid;
    wire [5:0]  p2_wb_pd    = lsu_load_pd_q;
    wire [31:0] p2_wb_data  = ld_rdata_fmt;

    // External D-SRAM request mux: ROB-head Store has STRICT priority over speculative Load
    assign core_dmem_req_valid = h0_store_fire || p2_load_issue;
    assign core_dmem_req_we    = h0_store_fire;
    assign core_dmem_req_addr  = h0_store_fire ? rob_st_addr[h0] : p2_eff_addr;
    assign core_dmem_req_wdata = rob_st_data[h0];
    assign core_dmem_req_wmask = h0_store_fire ? rob_st_mask[h0] : 4'b0000;

    // -------------------------------------------------------------------------
    // Fetch Request Generation (2-wide 8-byte window)
    // -------------------------------------------------------------------------
    wire ifq_has_room = (ifq_count_q <= 3'd2);
    assign core_imem_req_valid = !flush_en && !if_req_pending_q && ifq_has_room;
    assign core_imem_req_addr  = fetch_pc_q;

    // -------------------------------------------------------------------------
    // 2-Wide Decode & Rename / Dispatch Logic
    // -------------------------------------------------------------------------
    wire [1:0] ifq_i0 = ifq_head_q;
    wire [1:0] ifq_i1 = ifq_head_q + 2'd1;

    wire [31:0] d0_inst = ifq_inst[ifq_i0];
    wire [31:0] d0_pc   = ifq_pc[ifq_i0];
    wire [31:0] d1_inst = ifq_inst[ifq_i1];
    wire [31:0] d1_pc   = ifq_pc[ifq_i1];

    wire [6:0] d0_opc = d0_inst[6:0];
    wire [6:0] d1_opc = d1_inst[6:0];
    wire [2:0] d0_f3  = d0_inst[14:12];
    wire [2:0] d1_f3  = d1_inst[14:12];
    wire [4:0] d0_rd  = d0_inst[11:7];
    wire [4:0] d1_rd  = d1_inst[11:7];
    wire [4:0] d0_rs1 = d0_inst[19:15];
    wire [4:0] d0_rs2 = d0_inst[24:20];
    wire [4:0] d1_rs1 = d1_inst[19:15];
    wire [4:0] d1_rs2 = d1_inst[24:20];

    wire d0_is_load   = (d0_opc == OPC_LOAD);
    wire d0_is_store  = (d0_opc == OPC_STORE);
    wire d0_is_branch = (d0_opc == OPC_BRANCH);
    wire d0_is_jal    = (d0_opc == OPC_JAL);
    wire d0_is_jalr   = (d0_opc == OPC_JALR);
    wire d0_is_lui    = (d0_opc == OPC_LUI);
    wire d0_is_auipc  = (d0_opc == OPC_AUIPC);
    wire d0_is_opimm  = (d0_opc == OPC_OP_IMM);
    wire d0_is_op     = (d0_opc == OPC_OP);
    wire d0_is_fence  = (d0_opc == OPC_MISC_MEM);
    wire d0_is_cust0  = (d0_opc == OP_CUSTOM0);
    wire d0_is_bchk   = d0_is_cust0 && (d0_f3 == FUNCT3_FMX_BCHK || d0_f3 == FUNCT3_FMX_BCHKR || d0_f3 == FUNCT3_FMX_BCHK_SPAN);
    wire d0_is_bchk_span = d0_is_cust0 && (d0_f3 == FUNCT3_FMX_BCHK_SPAN);
    wire d0_is_eprev  = d0_is_cust0 && (d0_f3 == FUNCT3_FMX_EPREV);
    wire d0_is_sys    = (d0_opc == OPC_SYSTEM);
    wire d0_is_ecall  = d0_is_sys && (d0_f3 == 3'b000) && (d0_inst[31:20] == 12'h000);
    wire d0_is_ebreak = d0_is_sys && (d0_f3 == 3'b000) && (d0_inst[31:20] == 12'h001);
    wire d0_is_mret   = d0_is_sys && (d0_f3 == 3'b000) && (d0_inst[31:20] == 12'h302);
    wire d0_is_csr    = d0_is_sys && (d0_f3 != 3'b000);
    wire d0_is_nop_serial = d0_is_fence || d0_is_ecall || d0_is_ebreak || d0_is_mret || d0_is_csr || d0_is_eprev;
    wire d0_has_rd    = (d0_rd != 5'd0) && !d0_is_store && !d0_is_branch && !d0_is_fence && !d0_is_ecall && !d0_is_ebreak && !d0_is_mret;
    wire d0_uses_rs1  = !d0_is_lui && !d0_is_auipc && !d0_is_jal && !d0_is_fence && !d0_is_mret && !d0_is_ecall && !d0_is_ebreak && !(d0_is_csr && d0_f3[2]);
    wire d0_uses_rs2  = d0_is_op || d0_is_store || d0_is_branch || d0_is_bchk;

    wire d1_is_load   = (d1_opc == OPC_LOAD);
    wire d1_is_store  = (d1_opc == OPC_STORE);
    wire d1_is_branch = (d1_opc == OPC_BRANCH);
    wire d1_is_jal    = (d1_opc == OPC_JAL);
    wire d1_is_jalr   = (d1_opc == OPC_JALR);
    wire d1_is_lui    = (d1_opc == OPC_LUI);
    wire d1_is_auipc  = (d1_opc == OPC_AUIPC);
    wire d1_is_opimm  = (d1_opc == OPC_OP_IMM);
    wire d1_is_op     = (d1_opc == OPC_OP);
    wire d1_is_fence  = (d1_opc == OPC_MISC_MEM);
    wire d1_is_cust0  = (d1_opc == OP_CUSTOM0);
    wire d1_is_bchk   = d1_is_cust0 && (d1_f3 == FUNCT3_FMX_BCHK || d1_f3 == FUNCT3_FMX_BCHKR || d1_f3 == FUNCT3_FMX_BCHK_SPAN);
    wire d1_is_bchk_span = d1_is_cust0 && (d1_f3 == FUNCT3_FMX_BCHK_SPAN);
    wire d1_is_eprev  = d1_is_cust0 && (d1_f3 == FUNCT3_FMX_EPREV);
    wire d1_is_sys    = (d1_opc == OPC_SYSTEM);
    wire d1_is_mret   = d1_is_sys && (d1_f3 == 3'b000) && (d1_inst[31:20] == 12'h302);
    wire d1_is_csr    = d1_is_sys && (d1_f3 != 3'b000);
    wire d1_is_serial = d1_is_fence || d1_is_sys || d1_is_eprev;
    wire d1_has_rd    = (d1_rd != 5'd0) && !d1_is_store && !d1_is_branch && !d1_is_fence && !d1_is_mret;
    wire d1_uses_rs1  = !d1_is_lui && !d1_is_auipc && !d1_is_jal && !d1_is_fence && !d1_is_mret && !(d1_is_csr && d1_f3[2]);
    wire d1_uses_rs2  = d1_is_op || d1_is_store || d1_is_branch || d1_is_bchk;

    // Count free IQ slots (plus freed this cycle by fire0/fire1/fire2)
    reg [3:0] iq_free_cnt;
    reg [2:0] iq_free_idx0, iq_free_idx1;
    reg       found_f0, found_f1;
    integer fi;
    always @(*) begin
        iq_free_cnt  = 4'd0;
        iq_free_idx0 = 3'd0;
        iq_free_idx1 = 3'd0;
        found_f0     = 1'b0;
        found_f1     = 1'b0;
        for (fi = 0; fi < 8; fi = fi + 1) begin
            if (!iq_valid_q[fi]) begin
                iq_free_cnt = iq_free_cnt + 4'd1;
                if (!found_f0) begin
                    iq_free_idx0 = fi[2:0];
                    found_f0     = 1'b1;
                end else if (!found_f1) begin
                    iq_free_idx1 = fi[2:0];
                    found_f1     = 1'b1;
                end
            end
        end
    end

    wire d0_needs_iq = !(d0_is_fence || d0_is_ecall || d0_is_ebreak || d0_is_mret || d0_is_csr);
    wire d1_needs_iq = !(d1_is_fence || d1_is_serial);

    wire can_disp0 = !flush_en && (ifq_count_q >= 3'd1) && (rob_count_q < 5'd16) &&
                     (!d0_needs_iq || (iq_free_cnt >= 4'd1)) &&
                     (!d0_has_rd || (fl_count_q >= 7'd1)) &&
                     // CSR / MRET / EPREV only dispatch when ROB is empty (clean serialization)
                     (!d0_is_nop_serial || (rob_count_q == 5'd0));

    wire can_disp1 = can_disp0 && (ifq_count_q >= 3'd2) && (rob_count_q <= 5'd14) &&
                     !d0_is_nop_serial && !d0_is_branch && !d0_is_jal && !d0_is_jalr &&
                     !d1_is_serial &&
                     (!d1_needs_iq || (iq_free_cnt >= (d0_needs_iq ? 4'd2 : 4'd1))) &&
                     (!d1_has_rd || (fl_count_q >= (d0_has_rd ? 7'd2 : 7'd1)));

    // Intra-pair RAW Rename & Freelist Allocation
    wire [5:0] d0_ps1 = d0_uses_rs1 ? spec_rat[d0_rs1] : 6'd0;
    wire [5:0] d0_ps2 = d0_uses_rs2 ? spec_rat[d0_rs2] : 6'd0;
    wire [5:0] d0_pd  = d0_has_rd   ? freelist[fl_head_q] : 6'd0;
    wire [5:0] d0_old = d0_has_rd   ? spec_rat[d0_rd] : 6'd0;

    wire d1_raw_rs1 = d0_has_rd && d1_uses_rs1 && (d1_rs1 == d0_rd);
    wire d1_raw_rs2 = d0_has_rd && d1_uses_rs2 && (d1_rs2 == d0_rd);
    wire d1_waw_rd  = d0_has_rd && d1_has_rd   && (d1_rd  == d0_rd);

    wire [5:0] d1_fl_idx = fl_head_q + (d0_has_rd ? 6'd1 : 6'd0);
    wire [5:0] d1_ps1 = d1_uses_rs1 ? (d1_raw_rs1 ? d0_pd : spec_rat[d1_rs1]) : 6'd0;
    wire [5:0] d1_ps2 = d1_uses_rs2 ? (d1_raw_rs2 ? d0_pd : spec_rat[d1_rs2]) : 6'd0;
    wire [5:0] d1_pd  = d1_has_rd   ? freelist[d1_fl_idx] : 6'd0;
    wire [5:0] d1_old = d1_has_rd   ? (d1_waw_rd ? d0_pd : spec_rat[d1_rd]) : 6'd0;

    // Commit-stage CSR writeback broadcast for same-cycle dispatch & IQ CAM wakeup
    wire       csr_wb_valid = commit0_en && h0_is_csr && (rob_new_preg[h0] != 6'd0);
    wire [5:0] csr_wb_pd    = rob_new_preg[h0];

    // Ready wakeup check including CDB bypass from Pipe 0 / Pipe 1 / Pipe 2 / CSR commit
    function cdb_ready_chk;
        input [5:0] ps;
        begin
            if (ps == 6'd0) begin
                cdb_ready_chk = 1'b1;
            end else if (prf_ready_q[ps]) begin
                cdb_ready_chk = 1'b1;
            end else if (p0_wb_valid && (p0_wb_pd == ps)) begin
                cdb_ready_chk = 1'b1;
            end else if (p1_wb_valid && (p1_wb_pd == ps)) begin
                cdb_ready_chk = 1'b1;
            end else if (p2_wb_valid && (p2_wb_pd == ps)) begin
                cdb_ready_chk = 1'b1;
            end else if (csr_wb_valid && (csr_wb_pd == ps)) begin
                cdb_ready_chk = 1'b1;
            end else begin
                cdb_ready_chk = 1'b0;
            end
        end
    endfunction

    wire [1:0] d0_pipe_type = d0_is_load || d0_is_store               ? PIPE_LSU       :
                              d0_is_bchk || d0_is_eprev               ? PIPE_ALU0_BCHK :
                              d0_is_branch || d0_is_jal || d0_is_jalr ? PIPE_ALU1_BR   :
                                                                        PIPE_ANY_ALU;
    wire [1:0] d1_pipe_type = d1_is_load || d1_is_store               ? PIPE_LSU       :
                              d1_is_bchk || d1_is_eprev               ? PIPE_ALU0_BCHK :
                              d1_is_branch || d1_is_jal || d1_is_jalr ? PIPE_ALU1_BR   :
                                                                        PIPE_ANY_ALU;

    wire [2:0] iq_dst0 = iq_free_idx0;
    wire [2:0] iq_dst1 = d0_needs_iq ? iq_free_idx1 : iq_free_idx0;

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    integer idx;
    reg [5:0] fl_head_next;
    reg [5:0] fl_tail_next;
    reg [6:0] fl_count_next;
    reg [4:0] rob_count_next;
    reg [2:0] ifq_count_next;
    reg [1:0] ifq_head_next;
    reg [1:0] ifq_tail_next;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            retired_cnt_q      <= 32'd0;
            ooo_issue_cnt_q    <= 32'd0;
            dual_commit_cnt_q  <= 32'd0;
            mispredict_cnt_q   <= 32'd0;
            cycle_cnt_q        <= 32'd0;
            cap_id_q           <= 4'd0;
            trap_pulse_q       <= 1'b0;

            prf_ready_q        <= 64'hFFFF_FFFF_FFFF_FFFF;
            for (idx = 0; idx < 64; idx = idx + 1) begin
                prf[idx]      <= 32'd0;
                freelist[idx] <= (idx < 32) ? (idx[5:0] + 6'd32) : 6'd0;
            end
            for (idx = 0; idx < 32; idx = idx + 1) begin
                spec_rat[idx] <= idx[5:0];
                arch_rat[idx] <= idx[5:0];
            end
            fl_head_q  <= 6'd0;
            fl_tail_q  <= 6'd32;
            fl_count_q <= 7'd32;

            fetch_pc_q       <= RESET_PC;
            if_req_pending_q <= 1'b0;
            if_req_pc_q      <= RESET_PC;
            ifq_head_q       <= 2'd0;
            ifq_tail_q       <= 2'd0;
            ifq_count_q      <= 3'd0;
            ifq_err_q        <= 4'd0;
            for (idx = 0; idx < 4; idx = idx + 1) begin
                ifq_pc[idx]   <= 32'd0;
                ifq_inst[idx] <= 32'd0;
            end

            rob_valid_q      <= 16'd0;
            rob_done_q       <= 16'd0;
            rob_is_store_q   <= 16'd0;
            rob_is_branch_q  <= 16'd0;
            rob_mispredict_q <= 16'd0;
            rob_trap_req_q   <= 16'd0;
            rob_is_csr_q     <= 16'd0;
            rob_is_mret_q    <= 16'd0;
            rob_is_eprev_q   <= 16'd0;
            rob_head_q       <= 4'd0;
            rob_tail_q       <= 4'd0;
            rob_count_q      <= 5'd0;
            next_seq_q       <= 8'd0;

            for (idx = 0; idx < 16; idx = idx + 1) begin
                rob_pc[idx]             <= 32'd0;
                rob_arch_rd[idx]        <= 5'd0;
                rob_new_preg[idx]       <= 6'd0;
                rob_old_preg[idx]       <= 6'd0;
                rob_fl_head_before[idx] <= 6'd0;
                rob_fl_head_after[idx]  <= 6'd0;
                rob_st_addr[idx]        <= 32'd0;
                rob_st_data[idx]        <= 32'd0;
                rob_st_mask[idx]        <= 4'd0;
                rob_branch_target[idx]  <= 32'd0;
                rob_trap_cause[idx]     <= 32'd0;
                rob_trap_val[idx]       <= 32'd0;
                rob_csr_addr[idx]       <= 12'd0;
                rob_csr_funct3[idx]     <= 3'd0;
                rob_csr_src[idx]        <= 32'd0;
                rob_eprev_next[idx]     <= 16'd0;
                rob_seq[idx]            <= 8'd0;
            end

            iq_valid_q        <= 8'd0;
            iq_r1_q           <= 8'd0;
            iq_r2_q           <= 8'd0;
            iq_op_a_is_pc_q   <= 8'd0;
            iq_op_b_is_imm_q  <= 8'd0;
            iq_is_branch_q    <= 8'd0;
            iq_is_jal_q       <= 8'd0;
            iq_is_jalr_q      <= 8'd0;
            iq_is_load_q      <= 8'd0;
            iq_is_store_q     <= 8'd0;
            iq_is_bchk_q      <= 8'd0;
            iq_is_bchk_span_q <= 8'd0;
            iq_is_csr_q       <= 8'd0;
            iq_is_mret_q      <= 8'd0;
            iq_is_eprev_q     <= 8'd0;
            for (idx = 0; idx < 8; idx = idx + 1) begin
                iq_rob_idx[idx]   <= 4'd0;
                iq_seq[idx]       <= 8'd0;
                iq_pipe_type[idx] <= 2'd0;
                iq_alu_op[idx]    <= 5'd0;
                iq_funct3[idx]    <= 3'd0;
                iq_imm[idx]       <= 32'd0;
                iq_pc[idx]        <= 32'd0;
                iq_ps1[idx]       <= 6'd0;
                iq_ps2[idx]       <= 6'd0;
                iq_pd[idx]        <= 6'd0;
                iq_csr_addr[idx]  <= 12'd0;
            end

            lsu_load_busy_q     <= 1'b0;
            lsu_load_rob_idx_q  <= 4'd0;
            lsu_load_pd_q       <= 6'd0;
            lsu_load_funct3_q   <= 3'd0;
            lsu_load_byte_off_q <= 2'd0;
            lsu_load_addr_q     <= 32'd0;
            st_commit_busy_q    <= 1'b0;
        end else begin
            cycle_cnt_q  <= cycle_cnt_q + 32'd1;
            trap_pulse_q <= csr_trap_taken;
            st_commit_busy_q <= h0_store_fire;

            // Default tracking vars
            fl_head_next   = fl_head_q;
            fl_tail_next   = fl_tail_q;
            fl_count_next  = fl_count_q;
            rob_count_next = rob_count_q;
            ifq_head_next  = ifq_head_q;
            ifq_tail_next  = ifq_tail_q;
            ifq_count_next = ifq_count_q;

            // -----------------------------------------------------------------
            // 1. CDB Writebacks (Pipe 0, Pipe 1, Pipe 2) & IQ CAM Wakeup
            // -----------------------------------------------------------------
            if (p0_wb_valid) begin
                if (p0_wb_pd != 6'd0) begin
                    prf[p0_wb_pd]         <= p0_wb_data;
                    prf_ready_q[p0_wb_pd] <= 1'b1;
                end
                iq_valid_q[iss0_idx] <= 1'b0;
                rob_done_q[iq_rob_idx[iss0_idx]] <= 1'b1;
                if (p0_trap_hit) begin
                    rob_trap_req_q[iq_rob_idx[iss0_idx]] <= 1'b1;
                    rob_trap_cause[iq_rob_idx[iss0_idx]] <= CAUSE_FMX_BOUNDS;
                    rob_trap_val[iq_rob_idx[iss0_idx]]   <= p0_op_a;
                end
                if (iq_is_eprev_q[iss0_idx]) begin
                    rob_eprev_next[iq_rob_idx[iss0_idx]] <= p0_rs1_val[15:0];
                end
                if (iq_rob_idx[iss0_idx] != rob_head_q) begin
                    ooo_issue_cnt_q <= ooo_issue_cnt_q + 32'd1;
                end
            end

            if (p1_wb_valid) begin
                if (p1_wb_pd != 6'd0) begin
                    prf[p1_wb_pd]         <= p1_wb_data;
                    prf_ready_q[p1_wb_pd] <= 1'b1;
                end
                iq_valid_q[iss1_idx] <= 1'b0;
                rob_done_q[iq_rob_idx[iss1_idx]] <= 1'b1;
                if (iq_is_branch_q[iss1_idx] || iq_is_jal_q[iss1_idx] || iq_is_jalr_q[iss1_idx]) begin
                    rob_mispredict_q[iq_rob_idx[iss1_idx]]  <= p1_mispredict;
                    rob_branch_target[iq_rob_idx[iss1_idx]] <= p1_br_target;
                end
                if (iq_rob_idx[iss1_idx] != rob_head_q) begin
                    ooo_issue_cnt_q <= ooo_issue_cnt_q + 32'd1;
                end
            end

            if (p2_store_issue) begin
                iq_valid_q[iss2_idx] <= 1'b0;
                rob_done_q[iq_rob_idx[iss2_idx]] <= 1'b1;
                rob_st_addr[iq_rob_idx[iss2_idx]] <= p2_eff_addr;
                rob_st_data[iq_rob_idx[iss2_idx]] <= p2_st_data;
                rob_st_mask[iq_rob_idx[iss2_idx]] <= p2_st_mask;
                if (iq_rob_idx[iss2_idx] != rob_head_q) begin
                    ooo_issue_cnt_q <= ooo_issue_cnt_q + 32'd1;
                end
            end

            if (p2_load_issue) begin
                iq_valid_q[iss2_idx] <= 1'b0;
                lsu_load_busy_q     <= 1'b1;
                lsu_load_rob_idx_q  <= iq_rob_idx[iss2_idx];
                lsu_load_pd_q       <= iq_pd[iss2_idx];
                lsu_load_funct3_q   <= iq_funct3[iss2_idx];
                lsu_load_byte_off_q <= p2_eff_addr[1:0];
                lsu_load_addr_q     <= p2_eff_addr;
                if (iq_rob_idx[iss2_idx] != rob_head_q) begin
                    ooo_issue_cnt_q <= ooo_issue_cnt_q + 32'd1;
                end
            end

            if (p2_wb_valid) begin
                lsu_load_busy_q <= 1'b0;
                if (p2_wb_pd != 6'd0) begin
                    prf[p2_wb_pd]         <= p2_wb_data;
                    prf_ready_q[p2_wb_pd] <= 1'b1;
                end
                rob_done_q[lsu_load_rob_idx_q] <= 1'b1;
                if (dmem_err) begin
                    rob_trap_req_q[lsu_load_rob_idx_q] <= 1'b1;
                    rob_trap_cause[lsu_load_rob_idx_q] <= CAUSE_LOAD_ACCESS;
                    rob_trap_val[lsu_load_rob_idx_q]   <= lsu_load_addr_q;
                end
            end

            // CAM Wakeup across all IQ entries
            for (idx = 0; idx < 8; idx = idx + 1) begin
                if (iq_valid_q[idx]) begin
                    if ((p0_wb_valid && p0_wb_pd != 6'd0 && iq_ps1[idx] == p0_wb_pd) ||
                        (p1_wb_valid && p1_wb_pd != 6'd0 && iq_ps1[idx] == p1_wb_pd) ||
                        (p2_wb_valid && p2_wb_pd != 6'd0 && iq_ps1[idx] == p2_wb_pd) ||
                        (csr_wb_valid && iq_ps1[idx] == csr_wb_pd)) begin
                        iq_r1_q[idx] <= 1'b1;
                    end
                    if ((p0_wb_valid && p0_wb_pd != 6'd0 && iq_ps2[idx] == p0_wb_pd) ||
                        (p1_wb_valid && p1_wb_pd != 6'd0 && iq_ps2[idx] == p1_wb_pd) ||
                        (p2_wb_valid && p2_wb_pd != 6'd0 && iq_ps2[idx] == p2_wb_pd) ||
                        (csr_wb_valid && iq_ps2[idx] == csr_wb_pd)) begin
                        iq_r2_q[idx] <= 1'b1;
                    end
                end
            end

            // -----------------------------------------------------------------
            // 2. Commit (In-Order, up to 2/cycle)
            // -----------------------------------------------------------------
            if (commit0_en) begin
                rob_valid_q[h0] <= 1'b0;
                rob_done_q[h0]  <= 1'b0;
                retired_cnt_q   <= retired_cnt_q + (commit1_en ? 32'd2 : 32'd1);
                if (h0_is_csr) begin
                    if (rob_new_preg[h0] != 6'd0) begin
                        prf[rob_new_preg[h0]]         <= csr_rdata;
                        prf_ready_q[rob_new_preg[h0]] <= 1'b1;
                    end
                    if (csr_wr_en_r && rob_csr_addr[h0] == CSR_MCAP_ID) begin
                        cap_id_q <= csr_wdata_r[3:0];
                    end
                end
                if (rob_arch_rd[h0] != 5'd0) begin
                    arch_rat[rob_arch_rd[h0]] <= rob_new_preg[h0];
                    freelist[fl_tail_next]    <= rob_old_preg[h0];
                    fl_tail_next  = fl_tail_next + 6'd1;
                    fl_count_next = fl_count_next + 7'd1;
                end
                rob_count_next = rob_count_next - 5'd1;
                if (commit1_en) begin
                    rob_valid_q[h1] <= 1'b0;
                    rob_done_q[h1]  <= 1'b0;
                    dual_commit_cnt_q <= dual_commit_cnt_q + 32'd1;
                    if (rob_arch_rd[h1] != 5'd0) begin
                        arch_rat[rob_arch_rd[h1]] <= rob_new_preg[h1];
                        freelist[fl_tail_next]    <= rob_old_preg[h1];
                        fl_tail_next  = fl_tail_next + 6'd1;
                        fl_count_next = fl_count_next + 7'd1;
                    end
                    rob_count_next = rob_count_next - 5'd1;
                    rob_head_q <= rob_head_q + 4'd2;
                end else begin
                    rob_head_q <= rob_head_q + 4'd1;
                end
            end

            // -----------------------------------------------------------------
            // 3. Flush Recovery (Mispredict / Precise Trap / MRET / IRQ)
            //    Restores Spec RAT from Architectural RAT & Freelist head cleanly (zero leaks!)
            // -----------------------------------------------------------------
            if (flush_en) begin
                if (commit0_en && h0_is_misp) begin
                    mispredict_cnt_q <= mispredict_cnt_q + 32'd1;
                end

                // Clear younger ROB & all IQ / IFQ / in-flight speculative load
                rob_valid_q      <= 16'd0;
                rob_done_q       <= 16'd0;
                rob_trap_req_q   <= 16'd0;
                rob_mispredict_q <= 16'd0;
                rob_head_q       <= 4'd0;
                rob_tail_q       <= 4'd0;
                rob_count_next    = 5'd0;

                iq_valid_q       <= 8'd0;
                lsu_load_busy_q  <= 1'b0;

                ifq_head_next    = 2'd0;
                ifq_tail_next    = 2'd0;
                ifq_count_next   = 3'd0;
                if_req_pending_q <= 1'b0;
                fetch_pc_q       <= flush_pc;

                // Restore Speculative RAT from post-commit Architectural RAT
                for (idx = 0; idx < 32; idx = idx + 1) begin
                    if (commit0_en && (rob_arch_rd[h0] != 5'd0) && (idx[4:0] == rob_arch_rd[h0])) begin
                        spec_rat[idx] <= rob_new_preg[h0];
                    end else begin
                        spec_rat[idx] <= arch_rat[idx];
                    end
                end
                // All 64 physical regs are consistent; exactly 32 are free
                prf_ready_q   <= 64'hFFFF_FFFF_FFFF_FFFF;
                fl_head_next   = commit0_en ? rob_fl_head_after[h0] : rob_fl_head_before[h0];
                fl_count_next  = 7'd32;
            end else begin
                // -------------------------------------------------------------
                // 4. Normal Fetch & IFQ Enqueue
                // -------------------------------------------------------------
                if (core_imem_req_valid && sram_imem_req_ready) begin
                    if_req_pending_q <= 1'b1;
                    if_req_pc_q      <= fetch_pc_q;
                    fetch_pc_q       <= fetch_pc_q + 32'd8;
                end

                if (if_req_pending_q && sram_imem_rvalid) begin
                    if_req_pending_q <= 1'b0;
                    ifq_pc[ifq_tail_next]       <= if_req_pc_q;
                    ifq_inst[ifq_tail_next]     <= sram_imem_rdata0;
                    ifq_err_q[ifq_tail_next]    <= imem_err;
                    ifq_pc[ifq_tail_next + 2'd1]   <= if_req_pc_q + 32'd4;
                    ifq_inst[ifq_tail_next + 2'd1] <= sram_imem_rdata1;
                    ifq_err_q[ifq_tail_next + 2'd1]<= imem_err;
                    ifq_tail_next  = ifq_tail_next + 2'd2;
                    ifq_count_next = ifq_count_next + 3'd2;
                end

                // -------------------------------------------------------------
                // 5. 2-Wide Rename & Dispatch into ROB + IQ
                // -------------------------------------------------------------
                if (can_disp0) begin
                    rob_valid_q[rob_tail_q]        <= 1'b1;
                    rob_done_q[rob_tail_q]         <= (d0_is_fence || d0_is_ecall || d0_is_ebreak || d0_is_mret || d0_is_csr);
                    rob_pc[rob_tail_q]             <= d0_pc;
                    rob_arch_rd[rob_tail_q]        <= d0_has_rd ? d0_rd : 5'd0;
                    rob_new_preg[rob_tail_q]       <= d0_pd;
                    rob_old_preg[rob_tail_q]       <= d0_old;
                    rob_fl_head_before[rob_tail_q] <= fl_head_next;
                    rob_fl_head_after[rob_tail_q]  <= fl_head_next + (d0_has_rd ? 6'd1 : 6'd0);
                    rob_is_store_q[rob_tail_q]     <= d0_is_store;
                    rob_is_branch_q[rob_tail_q]    <= d0_is_branch || d0_is_jal || d0_is_jalr;
                    rob_mispredict_q[rob_tail_q]   <= 1'b0;
                    rob_branch_target[rob_tail_q]  <= 32'd0;
                    rob_trap_req_q[rob_tail_q]     <= d0_is_ecall || d0_is_ebreak;
                    rob_trap_cause[rob_tail_q]     <= d0_is_ebreak ? CAUSE_BREAKPOINT : CAUSE_ECALL_M;
                    rob_trap_val[rob_tail_q]       <= 32'd0;
                    rob_is_csr_q[rob_tail_q]       <= d0_is_csr;
                    rob_csr_addr[rob_tail_q]       <= d0_inst[31:20];
                    rob_csr_funct3[rob_tail_q]     <= d0_f3;
                    rob_csr_src[rob_tail_q]        <= d0_f3[2] ? {27'd0, d0_rs1} :
                                                      ((d0_ps1 == 6'd0) ? 32'd0 : prf[d0_ps1]);
                    rob_is_mret_q[rob_tail_q]      <= d0_is_mret;
                    rob_is_eprev_q[rob_tail_q]     <= d0_is_eprev;
                    rob_eprev_next[rob_tail_q]     <= 16'd0;
                    rob_seq[rob_tail_q]            <= next_seq_q;

                    if (d0_has_rd) begin
                        spec_rat[d0_rd]   <= d0_pd;
                        prf_ready_q[d0_pd]<= 1'b0;
                        fl_head_next      = fl_head_next + 6'd1;
                        fl_count_next     = fl_count_next - 7'd1;
                    end

                    if (d0_needs_iq) begin
                        iq_valid_q[iq_dst0]        <= 1'b1;
                        iq_rob_idx[iq_dst0]        <= rob_tail_q;
                        iq_seq[iq_dst0]            <= next_seq_q;
                        iq_pipe_type[iq_dst0]      <= d0_pipe_type;
                        iq_alu_op[iq_dst0]         <= decode_alu_op(d0_inst);
                        iq_funct3[iq_dst0]         <= d0_f3;
                        iq_op_a_is_pc_q[iq_dst0]   <= d0_is_auipc;
                        iq_op_b_is_imm_q[iq_dst0]  <= d0_is_opimm || d0_is_lui || d0_is_auipc || d0_is_load || d0_is_store;
                        iq_imm[iq_dst0]            <= decode_imm(d0_inst);
                        iq_pc[iq_dst0]             <= d0_pc;
                        iq_ps1[iq_dst0]            <= d0_ps1;
                        iq_ps2[iq_dst0]            <= d0_ps2;
                        iq_r1_q[iq_dst0]           <= cdb_ready_chk(d0_ps1);
                        iq_r2_q[iq_dst0]           <= cdb_ready_chk(d0_ps2);
                        iq_pd[iq_dst0]             <= d0_pd;
                        iq_is_branch_q[iq_dst0]    <= d0_is_branch;
                        iq_is_jal_q[iq_dst0]       <= d0_is_jal;
                        iq_is_jalr_q[iq_dst0]      <= d0_is_jalr;
                        iq_is_load_q[iq_dst0]      <= d0_is_load;
                        iq_is_store_q[iq_dst0]     <= d0_is_store;
                        iq_is_bchk_q[iq_dst0]      <= d0_is_bchk;
                        iq_is_bchk_span_q[iq_dst0] <= d0_is_bchk_span;
                        iq_is_csr_q[iq_dst0]       <= d0_is_csr;
                        iq_csr_addr[iq_dst0]       <= d0_inst[31:20];
                        iq_is_mret_q[iq_dst0]      <= d0_is_mret;
                        iq_is_eprev_q[iq_dst0]     <= d0_is_eprev;
                    end

                    rob_count_next = rob_count_next + 5'd1;
                    ifq_head_next  = ifq_head_next + 2'd1;
                    ifq_count_next = ifq_count_next - 3'd1;

                    if (can_disp1) begin
                        rob_valid_q[rob_tail_q + 4'd1]        <= 1'b1;
                        rob_done_q[rob_tail_q + 4'd1]         <= 1'b0;
                        rob_pc[rob_tail_q + 4'd1]             <= d1_pc;
                        rob_arch_rd[rob_tail_q + 4'd1]        <= d1_has_rd ? d1_rd : 5'd0;
                        rob_new_preg[rob_tail_q + 4'd1]       <= d1_pd;
                        rob_old_preg[rob_tail_q + 4'd1]       <= d1_old;
                        rob_fl_head_before[rob_tail_q + 4'd1] <= fl_head_next;
                        rob_fl_head_after[rob_tail_q + 4'd1]  <= fl_head_next + (d1_has_rd ? 6'd1 : 6'd0);
                        rob_is_store_q[rob_tail_q + 4'd1]     <= d1_is_store;
                        rob_is_branch_q[rob_tail_q + 4'd1]    <= d1_is_branch || d1_is_jal || d1_is_jalr;
                        rob_mispredict_q[rob_tail_q + 4'd1]   <= 1'b0;
                        rob_branch_target[rob_tail_q + 4'd1]  <= 32'd0;
                        rob_trap_req_q[rob_tail_q + 4'd1]     <= 1'b0;
                        rob_trap_cause[rob_tail_q + 4'd1]     <= 32'd0;
                        rob_trap_val[rob_tail_q + 4'd1]       <= 32'd0;
                        rob_is_csr_q[rob_tail_q + 4'd1]       <= 1'b0;
                        rob_csr_addr[rob_tail_q + 4'd1]       <= 12'd0;
                        rob_csr_funct3[rob_tail_q + 4'd1]     <= 3'd0;
                        rob_csr_src[rob_tail_q + 4'd1]        <= 32'd0;
                        rob_is_mret_q[rob_tail_q + 4'd1]      <= 1'b0;
                        rob_is_eprev_q[rob_tail_q + 4'd1]     <= 1'b0;
                        rob_eprev_next[rob_tail_q + 4'd1]     <= 16'd0;
                        rob_seq[rob_tail_q + 4'd1]            <= next_seq_q + 8'd1;

                        if (d1_has_rd) begin
                            spec_rat[d1_rd]   <= d1_pd;
                            prf_ready_q[d1_pd]<= 1'b0;
                            fl_head_next      = fl_head_next + 6'd1;
                            fl_count_next     = fl_count_next - 7'd1;
                        end

                        if (d1_needs_iq) begin
                            iq_valid_q[iq_dst1]        <= 1'b1;
                            iq_rob_idx[iq_dst1]        <= rob_tail_q + 4'd1;
                            iq_seq[iq_dst1]            <= next_seq_q + 8'd1;
                            iq_pipe_type[iq_dst1]      <= d1_pipe_type;
                            iq_alu_op[iq_dst1]         <= decode_alu_op(d1_inst);
                            iq_funct3[iq_dst1]         <= d1_f3;
                            iq_op_a_is_pc_q[iq_dst1]   <= d1_is_auipc;
                            iq_op_b_is_imm_q[iq_dst1]  <= d1_is_opimm || d1_is_lui || d1_is_auipc || d1_is_load || d1_is_store;
                            iq_imm[iq_dst1]            <= decode_imm(d1_inst);
                            iq_pc[iq_dst1]             <= d1_pc;
                            iq_ps1[iq_dst1]            <= d1_ps1;
                            iq_ps2[iq_dst1]            <= d1_ps2;
                            iq_r1_q[iq_dst1]           <= d1_raw_rs1 ? 1'b0 : cdb_ready_chk(d1_ps1);
                            iq_r2_q[iq_dst1]           <= d1_raw_rs2 ? 1'b0 : cdb_ready_chk(d1_ps2);
                            iq_pd[iq_dst1]             <= d1_pd;
                            iq_is_branch_q[iq_dst1]    <= d1_is_branch;
                            iq_is_jal_q[iq_dst1]       <= d1_is_jal;
                            iq_is_jalr_q[iq_dst1]      <= d1_is_jalr;
                            iq_is_load_q[iq_dst1]      <= d1_is_load;
                            iq_is_store_q[iq_dst1]     <= d1_is_store;
                            iq_is_bchk_q[iq_dst1]      <= d1_is_bchk;
                            iq_is_bchk_span_q[iq_dst1] <= d1_is_bchk_span;
                            iq_is_csr_q[iq_dst1]       <= 1'b0;
                            iq_csr_addr[iq_dst1]       <= 12'd0;
                            iq_is_mret_q[iq_dst1]      <= 1'b0;
                            iq_is_eprev_q[iq_dst1]     <= 1'b0;
                        end

                        rob_tail_q     <= rob_tail_q + 4'd2;
                        rob_count_next  = rob_count_next + 5'd1;
                        next_seq_q     <= next_seq_q + 8'd2;
                        ifq_head_next   = ifq_head_next + 2'd1;
                        ifq_count_next  = ifq_count_next - 3'd1;
                    end else begin
                        rob_tail_q <= rob_tail_q + 4'd1;
                        next_seq_q <= next_seq_q + 8'd1;
                    end
                end
            end

            fl_head_q   <= fl_head_next;
            fl_tail_q   <= fl_tail_next;
            fl_count_q  <= fl_count_next;
            rob_count_q <= rob_count_next;
            ifq_head_q  <= ifq_head_next;
            ifq_tail_q  <= ifq_tail_next;
            ifq_count_q <= ifq_count_next;
        end
    end

endmodule
