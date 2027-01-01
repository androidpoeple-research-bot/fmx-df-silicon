// FMX-Pro v2 — Thin 4-stage TCM-only Deterministic RT Top-Level
// Strict Verilog-2005 (zero SystemVerilog, zero latches)
// ISA: RV32IMCB + F + Zcmp + custom-0/1
// Pipeline: IF -> ID -> EX -> MEM/WB
// Memory: 0-wait-state split I-TCM & D-TCM + 64-bit Cap-NoC bridge (atomic epoch[15:0])

`timescale 1ns/1ps

module fmx_pro_top #(
    parameter [31:0] RESET_VEC = 32'h0000_0000,
    parameter [31:0] ITCM_BASE = 32'h0000_0000,
    parameter [31:0] ITCM_SIZE = 32'h0001_0000,
    parameter [31:0] DTCM_BASE = 32'h0001_0000,
    parameter [31:0] DTCM_SIZE = 32'h0001_0000
) (
    input  wire        clk,
    input  wire        rst_n,

    // External interrupt input
    input  wire        ext_irq,
    input  wire [31:0] ext_irq_cause,

    // 0-wait-state split I-TCM interface
    output wire        itcm_req,
    output wire [31:0] itcm_addr,
    input  wire [31:0] itcm_rdata,
    input  wire        itcm_fault,

    // 0-wait-state split D-TCM interface (epoch-tagged)
    output wire        dtcm_req,
    output wire        dtcm_we,
    output wire [3:0]  dtcm_be,
    output wire [31:0] dtcm_addr,
    output wire [31:0] dtcm_wdata,
    output wire [15:0] dtcm_epoch,
    input  wire [31:0] dtcm_rdata,
    input  wire        dtcm_fault,

    // 64-bit Cap-NoC bridge (carries active_epoch[15:0] atomically)
    output wire        noc_req_valid,
    output wire        noc_req_we,
    output wire [31:0] noc_req_addr,
    output wire [63:0] noc_req_wdata,
    output wire [7:0]  noc_req_be,
    output wire [15:0] noc_req_epoch,
    output wire [3:0]  noc_req_cap_id,
    input  wire        noc_req_ready,
    input  wire        noc_resp_valid,
    input  wire [63:0] noc_resp_rdata,
    input  wire        noc_resp_err,
    input  wire [15:0] noc_resp_epoch,

    // Debug / verification observability
    output wire [31:0] dbg_pc,
    output wire [15:0] dbg_active_epoch,
    output wire        dbg_trap_taken,
    output wire [31:0] dbg_trap_cause,
    output wire        dbg_inst_retired,
    output wire        dbg_zcmp_active,
    output wire [63:0] dbg_dsp_acc
);

    // =========================================================================
    // Opcodes & Constants
    // =========================================================================
    localparam [6:0] OP_LUI     = 7'b0110111;
    localparam [6:0] OP_AUIPC   = 7'b0010111;
    localparam [6:0] OP_JAL     = 7'b1101111;
    localparam [6:0] OP_JALR    = 7'b1100111;
    localparam [6:0] OP_BRANCH  = 7'b1100011;
    localparam [6:0] OP_LOAD    = 7'b0000011;
    localparam [6:0] OP_STORE   = 7'b0100011;
    localparam [6:0] OP_IMM     = 7'b0010011;
    localparam [6:0] OP_REG     = 7'b0110011;
    localparam [6:0] OP_FENCE   = 7'b0001111;
    localparam [6:0] OP_SYSTEM  = 7'b1110011;
    localparam [6:0] OP_FLW     = 7'b0000111;
    localparam [6:0] OP_FSW     = 7'b0100111;
    localparam [6:0] OP_FP      = 7'b1010011;
    localparam [6:0] OP_CUSTOM0 = 7'b0001011; // FMX.BCHK / BCHKR / BCHK_SPAN / EPREV
    localparam [6:0] OP_CUSTOM1 = 7'b0101011; // FMX.MACQ31 / QADD32 / QSUB32 / DOT4S8

    // ALU op codes (matching fmx_v2_alu_bchk contract)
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

    // Trap causes
    localparam [31:0] CAUSE_ILLEGAL    = 32'h0000_0002;
    localparam [31:0] CAUSE_EBREAK     = 32'h0000_0003;
    localparam [31:0] CAUSE_ECALL      = 32'h0000_000B;
    localparam [31:0] CAUSE_BOUNDS     = 32'h0000_0018;
    localparam [31:0] CAUSE_EPOCH_MM   = 32'h0000_0019;
    localparam [31:0] CAUSE_ZCMP_FAULT = 32'h0000_001B;

    // Local CSR addresses
    localparam [11:0] CSR_FFLAGS    = 12'h001;
    localparam [11:0] CSR_MCAP_ID   = 12'h7C2;
    localparam [11:0] CSR_LP0_START = 12'h7C4;
    localparam [11:0] CSR_LP0_END   = 12'h7C5;
    localparam [11:0] CSR_LP0_CNT   = 12'h7C6;
    localparam [11:0] CSR_LP1_START = 12'h7C7;
    localparam [11:0] CSR_LP1_END   = 12'h7C8;
    localparam [11:0] CSR_LP1_CNT   = 12'h7C9;
    localparam [11:0] CSR_DSP_ACCL  = 12'h7CA;
    localparam [11:0] CSR_DSP_ACCH  = 12'h7CB;

    // =========================================================================
    // Architectural State
    // =========================================================================
    reg [31:0] gpr [0:31];
    reg [31:0] fpr [0:31];
    reg [63:0] dsp_acc;
    reg [4:0]  fflags_csr;
    reg [3:0]  mcap_id_q;

    // 2-entry Hardware Zero-Overhead Loop (HWLP) CSRs
    reg [31:0] lp0_start;
    reg [31:0] lp0_end;
    reg [31:0] lp0_cnt;
    reg [31:0] lp1_start;
    reg [31:0] lp1_end;
    reg [31:0] lp1_cnt;

    // Program Counter
    reg [31:0] pc_reg;

    // Cap-NoC pending state
    reg        noc_pending;
    reg        noc_pending_we;
    reg [31:0] noc_pending_addr;
    reg [63:0] noc_pending_wdata;
    reg [7:0]  noc_pending_be;
    reg        noc_pending_is_fp;
    reg [4:0]  noc_pending_rd;

    // DSP/FPU handshake state
    reg        dsp_inflight;

    // Zcmp anchored PC and last-loaded ra capture
    reg [31:0] zcmp_pc_lat;
    reg [15:0] zcmp_inst_lat;

    integer i;

    // =========================================================================
    // Pipeline Registers: IF/ID, ID/EX, EX/MEM
    // =========================================================================
    // IF/ID
    reg        ifid_valid;
    reg [31:0] ifid_pc;
    reg [31:0] ifid_inst;
    reg [15:0] ifid_c_inst;
    reg        ifid_is_16b;
    reg        ifid_is_zcmp;
    reg        ifid_illegal_c;
    reg        ifid_itcm_fault;

    // ID/EX
    reg        idex_valid;
    reg [31:0] idex_pc;
    reg [31:0] idex_inst;
    reg        idex_is_16b;
    reg        idex_illegal;
    reg [4:0]  idex_rs1;
    reg [4:0]  idex_rs2;
    reg [4:0]  idex_rd;
    reg [31:0] idex_rs1_val;
    reg [31:0] idex_rs2_val;
    reg [31:0] idex_rd_val;
    reg [31:0] idex_imm;
    reg [2:0]  idex_funct3;
    reg [6:0]  idex_opcode;
    reg [4:0]  idex_alu_op;
    reg        idex_alu_src_imm;
    reg        idex_wb_en;
    reg        idex_wb_fp;
    reg        idex_mem_en;
    reg        idex_mem_we;
    reg        idex_mem_fp;
    reg        idex_is_branch;
    reg        idex_is_jal;
    reg        idex_is_jalr;
    reg        idex_is_lui;
    reg        idex_is_auipc;
    reg        idex_is_csr;
    reg        idex_is_mret;
    reg        idex_is_ecall;
    reg        idex_is_ebreak;
    reg        idex_is_eprev;
    reg        idex_is_bchk;
    reg        idex_is_bchkr;
    reg        idex_is_dsp;
    reg        idex_is_fpu;
    reg [3:0]  idex_dsp_op;
    reg        idex_dsp_acc_upd;

    // EX/MEM
    reg        exmem_valid;
    reg [31:0] exmem_pc;
    reg [31:0] exmem_res;
    reg [31:0] exmem_wdata;
    reg [4:0]  exmem_rd;
    reg [2:0]  exmem_funct3;
    reg        exmem_wb_en;
    reg        exmem_wb_fp;
    reg        exmem_mem_en;
    reg        exmem_mem_we;
    reg        exmem_mem_fp;
    reg        exmem_trap;
    reg [31:0] exmem_trap_cause;
    reg [31:0] exmem_trap_val;
    reg        exmem_mret;
    reg        exmem_csr_wr;
    reg [11:0] exmem_csr_addr;
    reg [31:0] exmem_csr_wdata;
    reg        exmem_is_zcmp_uop;

    // =========================================================================
    // Leaf Module Wiring
    // =========================================================================
    // 1. fmx_v2_rvc_dec
    wire [15:0] rvc_c_inst;
    wire        rvc_is_32b;
    wire        rvc_is_zcmp;
    wire        rvc_illegal_c;
    wire [31:0] rvc_exp_inst;

    assign rvc_c_inst = itcm_rdata[15:0];

    fmx_v2_rvc_dec u_rvc_dec (
        .c_inst    (rvc_c_inst),
        .is_32b    (rvc_is_32b),
        .is_zcmp   (rvc_is_zcmp),
        .illegal_c (rvc_illegal_c),
        .exp_inst  (rvc_exp_inst)
    );

    // 2. fmx_v2_alu_bchk
    reg  [4:0]  alu_op_in;
    reg  [31:0] alu_op_a;
    reg  [31:0] alu_op_b;
    reg  [31:0] alu_op_c;
    wire [31:0] alu_res;
    wire        alu_bchk_fault;

    fmx_v2_alu_bchk u_alu_bchk (
        .alu_op     (alu_op_in),
        .op_a       (alu_op_a),
        .op_b       (alu_op_b),
        .op_c       (alu_op_c),
        .alu_res    (alu_res),
        .bchk_fault (alu_bchk_fault)
    );

    // 3. fmx_v2_dsp_fpu
    wire        dsp_busy;
    wire        dsp_resp_valid;
    wire [31:0] dsp_resp_data;
    wire [4:0]  dsp_fflags;
    wire        dsp_req_valid;
    wire [31:0] dsp_rs1_fwd;
    wire [31:0] dsp_rs2_fwd;

    fmx_v2_dsp_fpu u_dsp_fpu (
        .clk        (clk),
        .rst_n      (rst_n),
        .req_valid  (dsp_req_valid),
        .op_sel     (idex_dsp_op),
        .rs1        (dsp_rs1_fwd),
        .rs2        (dsp_rs2_fwd),
        .acc_in     ((exmem_valid && !trap_taken && exmem_csr_wr && (exmem_csr_addr == CSR_DSP_ACCL)) ? exmem_csr_wdata : dsp_acc[31:0]),
        .busy       (dsp_busy),
        .resp_valid (dsp_resp_valid),
        .resp_data  (dsp_resp_data),
        .fflags     (dsp_fflags)
    );

    // 4. fmx_v2_zcmp_fsm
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
    wire        zcmp_mem_ack;
    wire        zcmp_fault_or_irq;

    wire zcmp_addr_in_dtcm = (zcmp_uop_mem_addr >= DTCM_BASE) &&
                             (zcmp_uop_mem_addr < (DTCM_BASE + DTCM_SIZE));

    wire zcmp_wait_drain = ifid_valid && ifid_is_zcmp && !zcmp_active &&
                           (idex_valid || exmem_valid || noc_pending);

    assign zcmp_start_valid = ifid_valid && ifid_is_zcmp && !zcmp_active &&
                              !idex_valid && !exmem_valid && !noc_pending &&
                              !trap_taken;

    assign zcmp_fault_or_irq = zcmp_active && (
                                   (ext_irq && mie_out) ||
                                   (zcmp_addr_in_dtcm && dtcm_fault) ||
                                   (noc_resp_valid && (noc_resp_err || (noc_resp_epoch != active_epoch)))
                               );

    assign zcmp_mem_ack = zcmp_active && !zcmp_fault_or_irq && zcmp_uop_mem_en &&
                          (zcmp_addr_in_dtcm ? !dtcm_fault : (noc_resp_valid && !noc_resp_err && (noc_resp_epoch == active_epoch)));

    fmx_v2_zcmp_fsm u_zcmp_fsm (
        .clk           (clk),
        .rst_n         (rst_n),
        .start_valid   (zcmp_start_valid),
        .zcmp_inst     (ifid_c_inst),
        .zcmp_pc       (ifid_pc),
        .sp_in         (gpr[2]),
        .mem_ack       (zcmp_mem_ack),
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

    // 5. fmx_v2_csr_epoch
    wire        trap_taken;
    wire [31:0] trap_pc;
    wire [31:0] trap_cause;
    wire [31:0] trap_val;
    wire        mret_taken;
    wire        inst_retired;
    wire        csr_wr_en_core;
    wire [11:0] csr_addr_bus;
    wire [31:0] csr_wdata_bus;
    wire [31:0] csr_rdata_core;
    wire        eprev_req;
    wire [15:0] eprev_next;
    wire        in_flight_mem;
    wire        eprev_stall;
    wire        eprev_done;
    wire [15:0] active_epoch;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire        mie_out;

    assign in_flight_mem = noc_pending || (exmem_valid && exmem_mem_en && !exmem_addr_in_dtcm);

    fmx_v2_csr_epoch u_csr_epoch (
        .clk           (clk),
        .rst_n         (rst_n),
        .trap_taken    (trap_taken),
        .trap_pc       (trap_pc),
        .trap_cause    (trap_cause),
        .trap_val      (trap_val),
        .mret_taken    (mret_taken),
        .inst_retired  (inst_retired),
        .csr_wr_en     (csr_wr_en_core),
        .csr_addr      (csr_addr_bus),
        .csr_wdata     (csr_wdata_bus),
        .csr_rdata     (csr_rdata_core),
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

    // =========================================================================
    // Forwarding & Hazard Detection
    // =========================================================================
    reg [31:0] fwd_rs1;
    reg [31:0] fwd_rs2;
    reg [31:0] fwd_rd;

    wire exmem_addr_in_dtcm = (exmem_res >= DTCM_BASE) && (exmem_res < (DTCM_BASE + DTCM_SIZE));
    wire exmem_is_load      = exmem_valid && exmem_mem_en && !exmem_mem_we;

    // Load data formatting
    reg [31:0] mem_load_data;
    reg [31:0] raw_load_word;
    reg [31:0] aligned_load_word;

    always @(*) begin
        raw_load_word = exmem_addr_in_dtcm ? dtcm_rdata :
                        (exmem_res[2] ? noc_resp_rdata[63:32] : noc_resp_rdata[31:0]);
        case (exmem_res[1:0])
            2'b00: aligned_load_word = raw_load_word;
            2'b01: aligned_load_word = {8'd0,  raw_load_word[31:8]};
            2'b10: aligned_load_word = {16'd0, raw_load_word[31:16]};
            2'b11: aligned_load_word = {24'd0, raw_load_word[31:24]};
        endcase
        case (exmem_funct3)
            3'b000: mem_load_data = {{24{aligned_load_word[7]}},  aligned_load_word[7:0]};   // LB
            3'b001: mem_load_data = {{16{aligned_load_word[15]}}, aligned_load_word[15:0]};  // LH
            3'b010: mem_load_data = raw_load_word;                                           // LW / FLW
            3'b100: mem_load_data = {24'd0, aligned_load_word[7:0]};                         // LBU
            3'b101: mem_load_data = {16'd0, aligned_load_word[15:0]};                        // LHU
            default: mem_load_data = raw_load_word;
        endcase
    end

    wire [31:0] exmem_fwd_val = exmem_is_load ? mem_load_data : exmem_res;

    always @(*) begin
        // Default: latched ID/EX operand values
        fwd_rs1 = idex_rs1_val;
        fwd_rs2 = idex_rs2_val;
        fwd_rd  = idex_rd_val;

        if (exmem_valid && exmem_wb_en && !exmem_trap) begin
            if (!idex_is_fpu) begin
                if (!exmem_wb_fp && (idex_rs1 != 5'd0) && (exmem_rd == idex_rs1))
                    fwd_rs1 = exmem_fwd_val;
                if (!exmem_wb_fp && (idex_rs2 != 5'd0) && (exmem_rd == idex_rs2))
                    fwd_rs2 = exmem_fwd_val;
                if (!exmem_wb_fp && (idex_rd != 5'd0) && (exmem_rd == idex_rd))
                    fwd_rd = exmem_fwd_val;
            end else begin
                if (exmem_wb_fp && (exmem_rd == idex_rs1))
                    fwd_rs1 = exmem_fwd_val;
                if (exmem_wb_fp && (exmem_rd == idex_rs2))
                    fwd_rs2 = exmem_fwd_val;
            end
        end
    end

    assign dsp_rs1_fwd = fwd_rs1;
    assign dsp_rs2_fwd = fwd_rs2;

    // Stall logic
    wire idex_is_dsp_or_fpu = idex_valid && (idex_is_dsp || idex_is_fpu);
    assign dsp_req_valid    = idex_is_dsp_or_fpu && !dsp_inflight && !dsp_busy && !trap_taken && !zcmp_active;
    wire stall_dsp          = idex_is_dsp_or_fpu && !dsp_resp_valid;

    assign eprev_req        = idex_valid && idex_is_eprev && !trap_taken && !zcmp_active;
    assign eprev_next       = fwd_rs1[15:0];
    wire stall_eprev        = eprev_req && eprev_stall;

    wire stall_noc          = noc_pending && !noc_resp_valid;
    wire stall_zcmp         = zcmp_active || zcmp_start_valid;
    wire ex_stall           = stall_dsp || stall_eprev || stall_noc;

    // =========================================================================
    // EX Stage: ALU / Branch / CSR / Trap Evaluation
    // =========================================================================
    always @(*) begin
        alu_op_in = idex_alu_op;
        alu_op_a  = fwd_rs1;
        alu_op_b  = idex_alu_src_imm ? idex_imm : fwd_rs2;
        alu_op_c  = fwd_rd;
        if (idex_is_lui) begin
            alu_op_in = ALU_ADD;
            alu_op_a  = 32'd0;
            alu_op_b  = idex_imm;
        end else if (idex_is_auipc) begin
            alu_op_in = ALU_ADD;
            alu_op_a  = idex_pc;
            alu_op_b  = idex_imm;
        end
    end

    // Branch comparator
    reg branch_taken;
    always @(*) begin
        branch_taken = 1'b0;
        if (idex_valid && idex_is_branch) begin
            case (idex_funct3)
                3'b000: branch_taken = (fwd_rs1 == fwd_rs2);                               // BEQ
                3'b001: branch_taken = (fwd_rs1 != fwd_rs2);                               // BNE
                3'b100: branch_taken = ($signed(fwd_rs1) < $signed(fwd_rs2));              // BLT
                3'b101: branch_taken = ($signed(fwd_rs1) >= $signed(fwd_rs2));             // BGE
                3'b110: branch_taken = (fwd_rs1 < fwd_rs2);                                // BLTU
                3'b111: branch_taken = (fwd_rs1 >= fwd_rs2);                               // BGEU
                default: branch_taken = 1'b0;
            endcase
        end
    end

    // (ex_redirect defined below after CSR write decode to serialize HWLP CSRs)

    // CSR read mux (local CSRs + fmx_v2_csr_epoch)
    wire [11:0] ex_csr_addr = idex_inst[31:20];
    reg  [31:0] csr_rdata_mux;
    reg         csr_is_local;

    always @(*) begin
        csr_is_local  = 1'b0;
        csr_rdata_mux = csr_rdata_core;
        case (ex_csr_addr)
            CSR_FFLAGS:    begin csr_is_local = 1'b1; csr_rdata_mux = {27'd0, fflags_csr}; end
            CSR_MCAP_ID:   begin csr_is_local = 1'b1; csr_rdata_mux = {28'd0, mcap_id_q}; end
            CSR_LP0_START: begin csr_is_local = 1'b1; csr_rdata_mux = lp0_start; end
            CSR_LP0_END:   begin csr_is_local = 1'b1; csr_rdata_mux = lp0_end; end
            CSR_LP0_CNT:   begin csr_is_local = 1'b1; csr_rdata_mux = lp0_cnt; end
            CSR_LP1_START: begin csr_is_local = 1'b1; csr_rdata_mux = lp1_start; end
            CSR_LP1_END:   begin csr_is_local = 1'b1; csr_rdata_mux = lp1_end; end
            CSR_LP1_CNT:   begin csr_is_local = 1'b1; csr_rdata_mux = lp1_cnt; end
            CSR_DSP_ACCL:  begin csr_is_local = 1'b1; csr_rdata_mux = dsp_acc[31:0]; end
            CSR_DSP_ACCH:  begin csr_is_local = 1'b1; csr_rdata_mux = dsp_acc[63:32]; end
            default:       begin csr_is_local = 1'b0; csr_rdata_mux = csr_rdata_core; end
        endcase
    end

    // CSR write value computation
    wire [31:0] csr_src_val = idex_funct3[2] ? {27'd0, idex_rs1} : fwd_rs1;
    reg  [31:0] ex_csr_wdata;
    reg         ex_csr_wr_en;

    always @(*) begin
        ex_csr_wdata = csr_src_val;
        ex_csr_wr_en = 1'b0;
        if (idex_valid && idex_is_csr && !idex_illegal) begin
            case (idex_funct3[1:0])
                2'b01: begin ex_csr_wdata = csr_src_val;                   ex_csr_wr_en = 1'b1; end // RW
                2'b10: begin ex_csr_wdata = csr_rdata_mux | csr_src_val;   ex_csr_wr_en = (idex_rs1 != 5'd0); end // RS
                2'b11: begin ex_csr_wdata = csr_rdata_mux & ~csr_src_val;  ex_csr_wr_en = (idex_rs1 != 5'd0); end // RC
                default: begin ex_csr_wdata = 32'd0;                       ex_csr_wr_en = 1'b0; end
            endcase
        end
    end

    wire ex_csr_is_hwlp = (ex_csr_addr == CSR_LP0_START) || (ex_csr_addr == CSR_LP0_END) ||
                          (ex_csr_addr == CSR_LP0_CNT)   || (ex_csr_addr == CSR_LP1_START) ||
                          (ex_csr_addr == CSR_LP1_END)   || (ex_csr_addr == CSR_LP1_CNT);
    wire ex_hwlp_csr_wr = idex_valid && !ex_stall && !zcmp_active && ex_csr_wr_en && ex_csr_is_hwlp;

    wire ex_redirect = idex_valid && !ex_stall && !zcmp_active && (
                           branch_taken || idex_is_jal || idex_is_jalr || ex_hwlp_csr_wr
                       );

    wire [31:0] ex_redirect_target = ex_hwlp_csr_wr ? (idex_pc + (idex_is_16b ? 32'd2 : 32'd4)) :
                                     idex_is_jalr   ? ((fwd_rs1 + idex_imm) & 32'hFFFF_FFFE) :
                                                      (idex_pc + idex_imm);

    // Commit-stage trap arbitration (strictly beats csr_wr_en!)
    wire exmem_dtcm_fault = exmem_valid && exmem_mem_en && exmem_addr_in_dtcm && dtcm_fault;
    wire exmem_noc_fault  = noc_pending && noc_resp_valid && (noc_resp_err || (noc_resp_epoch != active_epoch));
    wire ex_ext_irq       = ext_irq && mie_out && !zcmp_active && (exmem_valid || idex_valid);

    assign trap_taken = zcmp_fault_or_irq ||
                        (exmem_valid && exmem_trap) ||
                        exmem_dtcm_fault ||
                        exmem_noc_fault ||
                        ex_ext_irq;

    assign trap_pc    = zcmp_fault_or_irq ? zcmp_pc_lat :
                        (exmem_valid ? exmem_pc : idex_pc);

    assign trap_cause = zcmp_fault_or_irq ? ((ext_irq && mie_out) ? ext_irq_cause : CAUSE_ZCMP_FAULT) :
                        (exmem_valid && exmem_trap) ? exmem_trap_cause :
                        exmem_dtcm_fault ? CAUSE_BOUNDS :
                        exmem_noc_fault  ? ((noc_resp_epoch != active_epoch) ? CAUSE_EPOCH_MM : CAUSE_BOUNDS) :
                        ext_irq_cause;

    assign trap_val   = zcmp_fault_or_irq ? zcmp_uop_mem_addr :
                        (exmem_valid && exmem_trap) ? exmem_trap_val :
                        (exmem_dtcm_fault || exmem_noc_fault) ? exmem_res :
                        32'd0;

    assign mret_taken = exmem_valid && exmem_mret && !trap_taken;

    assign inst_retired = (exmem_valid && !trap_taken && !noc_pending) ||
                          (zcmp_done && !zcmp_fault_or_irq);

    // Gate CSR write to fmx_v2_csr_epoch strictly below trap_taken
    wire exmem_csr_is_local = (exmem_csr_addr == CSR_FFLAGS)    ||
                              (exmem_csr_addr == CSR_MCAP_ID)   ||
                              (exmem_csr_addr == CSR_LP0_START) ||
                              (exmem_csr_addr == CSR_LP0_END)   ||
                              (exmem_csr_addr == CSR_LP0_CNT)   ||
                              (exmem_csr_addr == CSR_LP1_START) ||
                              (exmem_csr_addr == CSR_LP1_END)   ||
                              (exmem_csr_addr == CSR_LP1_CNT)   ||
                              (exmem_csr_addr == CSR_DSP_ACCL)  ||
                              (exmem_csr_addr == CSR_DSP_ACCH);

    assign csr_wr_en_core = exmem_valid && exmem_csr_wr && !exmem_csr_is_local && !trap_taken;
    assign csr_addr_bus   = (exmem_valid && exmem_csr_wr) ? exmem_csr_addr : ex_csr_addr;
    assign csr_wdata_bus  = exmem_csr_wdata;

    // =========================================================================
    // Store Byte-Enable & Data Formatting
    // =========================================================================
    reg [3:0]  exmem_be;
    reg [31:0] exmem_st_wdata;

    always @(*) begin
        case (exmem_funct3[1:0])
            2'b00: begin // SB
                exmem_be       = 4'b0001 << exmem_res[1:0];
                exmem_st_wdata = {4{exmem_wdata[7:0]}};
            end
            2'b01: begin // SH
                exmem_be       = exmem_res[1] ? 4'b1100 : 4'b0011;
                exmem_st_wdata = {2{exmem_wdata[15:0]}};
            end
            default: begin // SW / FSW
                exmem_be       = 4'b1111;
                exmem_st_wdata = exmem_wdata;
            end
        endcase
    end

    // =========================================================================
    // Split 0-Wait-State I-TCM, D-TCM & 64-bit Cap-NoC Outputs
    // =========================================================================
    assign itcm_req  = !zcmp_active;
    assign itcm_addr = pc_reg;

    // D-TCM mux: Zcmp FSM owns port when active, otherwise EX/MEM stage
    wire dtcm_zcmp_req  = zcmp_active && zcmp_addr_in_dtcm && !(ext_irq && mie_out);
    wire dtcm_exmem_req = !zcmp_active && exmem_valid && exmem_mem_en && exmem_addr_in_dtcm && !exmem_trap;

    assign dtcm_req   = dtcm_zcmp_req || dtcm_exmem_req;
    assign dtcm_we    = zcmp_active ? zcmp_uop_mem_we : exmem_mem_we;
    assign dtcm_be    = zcmp_active ? 4'b1111 : exmem_be;
    assign dtcm_addr  = zcmp_active ? zcmp_uop_mem_addr : exmem_res;
    assign dtcm_wdata = zcmp_active ? gpr[zcmp_uop_reg_idx] : exmem_st_wdata;
    assign dtcm_epoch = active_epoch;

    // 64-bit Cap-NoC bridge (active_epoch[15:0] attached atomically)
    wire noc_zcmp_req  = zcmp_active && !zcmp_addr_in_dtcm && !(ext_irq && mie_out) && !noc_pending;
    wire noc_exmem_req = !zcmp_active && exmem_valid && exmem_mem_en && !exmem_addr_in_dtcm && !exmem_trap && !noc_pending;

    assign noc_req_valid = noc_zcmp_req || noc_exmem_req || noc_pending;
    assign noc_req_we    = noc_pending ? noc_pending_we : (zcmp_active ? zcmp_uop_mem_we : exmem_mem_we);
    assign noc_req_addr  = noc_pending ? noc_pending_addr : (zcmp_active ? zcmp_uop_mem_addr : exmem_res);
    assign noc_req_wdata = noc_pending ? noc_pending_wdata :
                           (zcmp_active ? (zcmp_uop_mem_addr[2] ? {gpr[zcmp_uop_reg_idx], 32'd0} : {32'd0, gpr[zcmp_uop_reg_idx]}) :
                                          (exmem_res[2] ? {exmem_st_wdata, 32'd0} : {32'd0, exmem_st_wdata}));
    assign noc_req_be    = noc_pending ? noc_pending_be :
                           (zcmp_active ? (zcmp_uop_mem_addr[2] ? 8'hF0 : 8'h0F) :
                                          (exmem_res[2] ? {exmem_be, 4'b0000} : {4'b0000, exmem_be}));
    assign noc_req_epoch  = active_epoch;
    assign noc_req_cap_id = mcap_id_q;

    // =========================================================================
    // Next PC & HWLP Logic
    // =========================================================================
    wire [31:0] if_step     = rvc_is_32b ? 32'd4 : 32'd2;
    wire [31:0] if_seq_next = pc_reg + if_step;

    wire hwlp1_hit = (lp1_cnt != 32'd0) && (pc_reg == lp1_end);
    wire hwlp0_hit = !hwlp1_hit && (lp0_cnt != 32'd0) && (pc_reg == lp0_end);

    wire [31:0] hwlp_next_pc = (hwlp1_hit && (lp1_cnt > 32'd1)) ? lp1_start :
                               (hwlp0_hit && (lp0_cnt > 32'd1)) ? lp0_start :
                               if_seq_next;

    // Zcmp return address (if terminal micro-op itself loaded ra, use live load data)
    wire [31:0] zcmp_ret_ra = (zcmp_uop_mem_en && !zcmp_uop_mem_we && (zcmp_uop_reg_idx == 5'd1)) ?
                              (zcmp_addr_in_dtcm ? dtcm_rdata :
                               (zcmp_uop_mem_addr[2] ? noc_resp_rdata[63:32] : noc_resp_rdata[31:0])) :
                              gpr[1];

    // =========================================================================
    // ID Decode Combinational Logic (from IF/ID instruction)
    // =========================================================================
    wire [6:0] id_opcode = ifid_inst[6:0];
    wire [4:0] id_rd     = ifid_inst[11:7];
    wire [2:0] id_funct3 = ifid_inst[14:12];
    wire [4:0] id_rs1    = ifid_inst[19:15];
    wire [4:0] id_rs2    = ifid_inst[24:20];
    wire [6:0] id_funct7 = ifid_inst[31:25];

    reg [31:0] dec_imm;
    reg [4:0]  dec_alu_op;
    reg        dec_alu_src_imm;
    reg        dec_wb_en;
    reg        dec_wb_fp;
    reg        dec_mem_en;
    reg        dec_mem_we;
    reg        dec_mem_fp;
    reg        dec_is_branch;
    reg        dec_is_jal;
    reg        dec_is_jalr;
    reg        dec_is_lui;
    reg        dec_is_auipc;
    reg        dec_is_csr;
    reg        dec_is_mret;
    reg        dec_is_ecall;
    reg        dec_is_ebreak;
    reg        dec_is_eprev;
    reg        dec_is_bchk;
    reg        dec_is_bchkr;
    reg        dec_is_dsp;
    reg        dec_is_fpu;
    reg [3:0]  dec_dsp_op;
    reg        dec_dsp_acc_upd;
    reg        dec_illegal;

    always @(*) begin
        dec_imm         = 32'd0;
        dec_alu_op      = ALU_ADD;
        dec_alu_src_imm = 1'b0;
        dec_wb_en       = 1'b0;
        dec_wb_fp       = 1'b0;
        dec_mem_en      = 1'b0;
        dec_mem_we      = 1'b0;
        dec_mem_fp      = 1'b0;
        dec_is_branch   = 1'b0;
        dec_is_jal      = 1'b0;
        dec_is_jalr     = 1'b0;
        dec_is_lui      = 1'b0;
        dec_is_auipc    = 1'b0;
        dec_is_csr      = 1'b0;
        dec_is_mret     = 1'b0;
        dec_is_ecall    = 1'b0;
        dec_is_ebreak   = 1'b0;
        dec_is_eprev    = 1'b0;
        dec_is_bchk     = 1'b0;
        dec_is_bchkr    = 1'b0;
        dec_is_dsp      = 1'b0;
        dec_is_fpu      = 1'b0;
        dec_dsp_op      = 4'd0;
        dec_dsp_acc_upd = 1'b0;
        dec_illegal     = ifid_illegal_c;

        if (!ifid_illegal_c && !ifid_is_zcmp) begin
            case (id_opcode)
                OP_LUI: begin
                    dec_imm         = {ifid_inst[31:12], 12'd0};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    dec_is_lui      = 1'b1;
                end
                OP_AUIPC: begin
                    dec_imm         = {ifid_inst[31:12], 12'd0};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    dec_is_auipc    = 1'b1;
                end
                OP_JAL: begin
                    dec_imm    = {{12{ifid_inst[31]}}, ifid_inst[19:12], ifid_inst[20], ifid_inst[30:21], 1'b0};
                    dec_wb_en  = 1'b1;
                    dec_is_jal = 1'b1;
                end
                OP_JALR: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:20]};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    dec_is_jalr     = 1'b1;
                end
                OP_BRANCH: begin
                    dec_imm       = {{20{ifid_inst[31]}}, ifid_inst[7], ifid_inst[30:25], ifid_inst[11:8], 1'b0};
                    dec_is_branch = 1'b1;
                end
                OP_LOAD: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:20]};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    dec_mem_en      = 1'b1;
                end
                OP_STORE: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:25], ifid_inst[11:7]};
                    dec_alu_src_imm = 1'b1;
                    dec_mem_en      = 1'b1;
                    dec_mem_we      = 1'b1;
                end
                OP_FLW: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:20]};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    dec_wb_fp       = 1'b1;
                    dec_mem_en      = 1'b1;
                    dec_mem_fp      = 1'b1;
                end
                OP_FSW: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:25], ifid_inst[11:7]};
                    dec_alu_src_imm = 1'b1;
                    dec_mem_en      = 1'b1;
                    dec_mem_we      = 1'b1;
                    dec_mem_fp      = 1'b1;
                end
                OP_IMM: begin
                    dec_imm         = {{20{ifid_inst[31]}}, ifid_inst[31:20]};
                    dec_alu_src_imm = 1'b1;
                    dec_wb_en       = 1'b1;
                    case (id_funct3)
                        3'b000: dec_alu_op = ALU_ADD;
                        3'b010: dec_alu_op = ALU_SLT;
                        3'b011: dec_alu_op = ALU_SLTU;
                        3'b100: dec_alu_op = ALU_XOR;
                        3'b110: dec_alu_op = ALU_OR;
                        3'b111: dec_alu_op = ALU_AND;
                        3'b001: begin
                            dec_imm = {27'd0, id_rs2};
                            if (id_funct7 == 7'b0010100)      dec_alu_op = ALU_BSET; // BSETI
                            else if (id_funct7 == 7'b0100100) dec_alu_op = ALU_BCLR; // BCLRI
                            else if (id_funct7 == 7'b0110100) dec_alu_op = ALU_BINV; // BINVI
                            else                              dec_alu_op = ALU_SLL;  // SLLI
                        end
                        3'b101: begin
                            dec_imm = {27'd0, id_rs2};
                            if (id_funct7 == 7'b0100000)      dec_alu_op = ALU_SRA;  // SRAI
                            else if (id_funct7 == 7'b0100100) dec_alu_op = ALU_BEXT; // BEXTI
                            else                              dec_alu_op = ALU_SRL;  // SRLI
                        end
                        default: dec_illegal = 1'b1;
                    endcase
                end
                OP_REG: begin
                    dec_wb_en = 1'b1;
                    if (id_funct7 == 7'b0000001) begin
                        // RV32M -> fmx_v2_dsp_fpu (op_sel 0..6)
                        dec_is_dsp = 1'b1;
                        case (id_funct3)
                            3'b000: dec_dsp_op = 4'd0; // MUL
                            3'b001: dec_dsp_op = 4'd1; // MULH
                            3'b011: dec_dsp_op = 4'd2; // MULHU
                            3'b100: dec_dsp_op = 4'd3; // DIV
                            3'b101: dec_dsp_op = 4'd4; // DIVU
                            3'b110: dec_dsp_op = 4'd5; // REM
                            3'b111: dec_dsp_op = 4'd6; // REMU
                            default: dec_illegal = 1'b1;
                        endcase
                    end else if (id_funct7 == 7'b0010000) begin
                        // Zba
                        case (id_funct3)
                            3'b010: dec_alu_op = ALU_SH1ADD;
                            3'b100: dec_alu_op = ALU_SH2ADD;
                            3'b110: dec_alu_op = ALU_SH3ADD;
                            default: dec_illegal = 1'b1;
                        endcase
                    end else if (id_funct7 == 7'b0000101) begin
                        // Zbb MIN/MAX
                        case (id_funct3)
                            3'b100: dec_alu_op = ALU_MIN;
                            3'b101: dec_alu_op = ALU_MINU;
                            3'b110: dec_alu_op = ALU_MAX;
                            3'b111: dec_alu_op = ALU_MAXU;
                            default: dec_illegal = 1'b1;
                        endcase
                    end else if (id_funct7 == 7'b0010100 && id_funct3 == 3'b001) begin
                        dec_alu_op = ALU_BSET;
                    end else if (id_funct7 == 7'b0100100 && id_funct3 == 3'b001) begin
                        dec_alu_op = ALU_BCLR;
                    end else if (id_funct7 == 7'b0110100 && id_funct3 == 3'b001) begin
                        dec_alu_op = ALU_BINV;
                    end else if (id_funct7 == 7'b0100100 && id_funct3 == 3'b101) begin
                        dec_alu_op = ALU_BEXT;
                    end else begin
                        case (id_funct3)
                            3'b000: dec_alu_op = id_funct7[5] ? ALU_SUB : ALU_ADD;
                            3'b001: dec_alu_op = ALU_SLL;
                            3'b010: dec_alu_op = ALU_SLT;
                            3'b011: dec_alu_op = ALU_SLTU;
                            3'b100: dec_alu_op = id_funct7[5] ? ALU_XNOR : ALU_XOR;
                            3'b101: dec_alu_op = id_funct7[5] ? ALU_SRA  : ALU_SRL;
                            3'b110: dec_alu_op = id_funct7[5] ? ALU_ORN  : ALU_OR;
                            3'b111: dec_alu_op = id_funct7[5] ? ALU_ANDN : ALU_AND;
                            default: dec_illegal = 1'b1;
                        endcase
                    end
                end
                OP_FP: begin
                    dec_wb_en  = 1'b1;
                    dec_wb_fp  = 1'b1;
                    dec_is_fpu = 1'b1;
                    case (id_funct7)
                        7'b0000000: dec_dsp_op = 4'd11; // FADD.S
                        7'b0000100: dec_dsp_op = 4'd12; // FSUB.S
                        7'b0001000: dec_dsp_op = 4'd13; // FMUL.S
                        default:    dec_illegal = 1'b1;
                    endcase
                end
                OP_CUSTOM0: begin
                    case (id_funct3)
                        3'b000: begin // FMX.BCHK
                            dec_alu_op  = ALU_BCHK;
                            dec_is_bchk = 1'b1;
                            dec_wb_en   = 1'b1;
                        end
                        3'b001: begin // FMX.BCHKR
                            dec_alu_op   = ALU_BCHKR;
                            dec_is_bchk  = 1'b1;
                            dec_is_bchkr = 1'b1;
                            dec_wb_en    = 1'b1;
                        end
                        3'b010: begin // FMX.BCHK_SPAN
                            dec_alu_op  = ALU_BCHK_SPAN;
                            dec_is_bchk = 1'b1;
                        end
                        3'b011: begin // FMX.EPREV
                            dec_is_eprev = 1'b1;
                        end
                        default: dec_illegal = 1'b1;
                    endcase
                end
                OP_CUSTOM1: begin
                    dec_is_dsp = 1'b1;
                    dec_wb_en  = 1'b1;
                    case (id_funct3)
                        3'b000: begin dec_dsp_op = 4'd7;  dec_dsp_acc_upd = 1'b1; end // FMX.MACQ31
                        3'b001: begin dec_dsp_op = 4'd8;  end                         // FMX.QADD32
                        3'b010: begin dec_dsp_op = 4'd9;  end                         // FMX.QSUB32
                        3'b011: begin dec_dsp_op = 4'd10; dec_dsp_acc_upd = 1'b1; end // FMX.DOT4S8
                        default: dec_illegal = 1'b1;
                    endcase
                end
                OP_FENCE: begin
                    // NOP / deterministic fence
                end
                OP_SYSTEM: begin
                    if (id_funct3 == 3'b000) begin
                        if (ifid_inst[31:20] == 12'h000)      dec_is_ecall  = 1'b1;
                        else if (ifid_inst[31:20] == 12'h001) dec_is_ebreak = 1'b1;
                        else if (ifid_inst[31:20] == 12'h302) dec_is_mret   = 1'b1;
                        else                                  dec_illegal   = 1'b1;
                    end else begin
                        dec_is_csr = 1'b1;
                        dec_wb_en  = 1'b1;
                    end
                end
                default: dec_illegal = 1'b1;
            endcase
        end
    end

    // Load-use hazard check between ID and EX
    wire load_use_hazard = idex_valid && idex_mem_en && !idex_mem_we && (
                               ((!idex_wb_fp && idex_rd != 5'd0) &&
                                ((id_rs1 == idex_rd) || (id_rs2 == idex_rd))) ||
                               (idex_wb_fp && (id_opcode == OP_FP || id_opcode == OP_FSW) &&
                                ((id_rs1 == idex_rd) || (id_rs2 == idex_rd)))
                           );

    // =========================================================================
    // Sequential Pipeline & State Update
    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc_reg            <= RESET_VEC;
            dsp_acc           <= 64'd0;
            fflags_csr        <= 5'd0;
            mcap_id_q         <= 4'd0;
            lp0_start         <= 32'd0;
            lp0_end           <= 32'd0;
            lp0_cnt           <= 32'd0;
            lp1_start         <= 32'd0;
            lp1_end           <= 32'd0;
            lp1_cnt           <= 32'd0;
            noc_pending       <= 1'b0;
            noc_pending_we    <= 1'b0;
            noc_pending_addr  <= 32'd0;
            noc_pending_wdata <= 64'd0;
            noc_pending_be    <= 8'd0;
            noc_pending_is_fp <= 1'b0;
            noc_pending_rd    <= 5'd0;
            dsp_inflight      <= 1'b0;
            zcmp_pc_lat       <= 32'd0;
            zcmp_inst_lat     <= 16'd0;

            ifid_valid        <= 1'b0;
            ifid_pc           <= 32'd0;
            ifid_inst         <= 32'h0000_0013;
            ifid_c_inst       <= 16'h0001;
            ifid_is_16b       <= 1'b0;
            ifid_is_zcmp      <= 1'b0;
            ifid_illegal_c    <= 1'b0;
            ifid_itcm_fault   <= 1'b0;

            idex_valid        <= 1'b0;
            idex_pc           <= 32'd0;
            idex_inst         <= 32'h0000_0013;
            idex_is_16b       <= 1'b0;
            idex_illegal      <= 1'b0;
            idex_rs1          <= 5'd0;
            idex_rs2          <= 5'd0;
            idex_rd           <= 5'd0;
            idex_rs1_val      <= 32'd0;
            idex_rs2_val      <= 32'd0;
            idex_rd_val       <= 32'd0;
            idex_imm          <= 32'd0;
            idex_funct3       <= 3'd0;
            idex_opcode       <= 7'd0;
            idex_alu_op       <= 5'd0;
            idex_alu_src_imm  <= 1'b0;
            idex_wb_en        <= 1'b0;
            idex_wb_fp        <= 1'b0;
            idex_mem_en       <= 1'b0;
            idex_mem_we       <= 1'b0;
            idex_mem_fp       <= 1'b0;
            idex_is_branch    <= 1'b0;
            idex_is_jal       <= 1'b0;
            idex_is_jalr      <= 1'b0;
            idex_is_lui       <= 1'b0;
            idex_is_auipc     <= 1'b0;
            idex_is_csr       <= 1'b0;
            idex_is_mret      <= 1'b0;
            idex_is_ecall     <= 1'b0;
            idex_is_ebreak    <= 1'b0;
            idex_is_eprev     <= 1'b0;
            idex_is_bchk      <= 1'b0;
            idex_is_bchkr     <= 1'b0;
            idex_is_dsp       <= 1'b0;
            idex_is_fpu       <= 1'b0;
            idex_dsp_op       <= 4'd0;
            idex_dsp_acc_upd  <= 1'b0;

            exmem_valid       <= 1'b0;
            exmem_pc          <= 32'd0;
            exmem_res         <= 32'd0;
            exmem_wdata       <= 32'd0;
            exmem_rd          <= 5'd0;
            exmem_funct3      <= 3'd0;
            exmem_wb_en       <= 1'b0;
            exmem_wb_fp       <= 1'b0;
            exmem_mem_en      <= 1'b0;
            exmem_mem_we      <= 1'b0;
            exmem_mem_fp      <= 1'b0;
            exmem_trap        <= 1'b0;
            exmem_trap_cause  <= 32'd0;
            exmem_trap_val    <= 32'd0;
            exmem_mret        <= 1'b0;
            exmem_csr_wr      <= 1'b0;
            exmem_csr_addr    <= 12'd0;
            exmem_csr_wdata   <= 32'd0;
            exmem_is_zcmp_uop <= 1'b0;

            for (i = 0; i < 32; i = i + 1) begin
                gpr[i] <= 32'd0;
                fpr[i] <= 32'd0;
            end
        end else begin
            // -----------------------------------------------------------------
            // Cap-NoC pending tracker
            // -----------------------------------------------------------------
            if (noc_pending && noc_resp_valid) begin
                noc_pending <= 1'b0;
            end else if (!noc_pending && (noc_zcmp_req || noc_exmem_req) && noc_req_ready) begin
                noc_pending       <= 1'b1;
                noc_pending_we    <= zcmp_active ? zcmp_uop_mem_we : exmem_mem_we;
                noc_pending_addr  <= zcmp_active ? zcmp_uop_mem_addr : exmem_res;
                noc_pending_wdata <= zcmp_active ? (zcmp_uop_mem_addr[2] ? {gpr[zcmp_uop_reg_idx], 32'd0} : {32'd0, gpr[zcmp_uop_reg_idx]}) :
                                                   (exmem_res[2] ? {exmem_st_wdata, 32'd0} : {32'd0, exmem_st_wdata});
                noc_pending_be    <= zcmp_active ? (zcmp_uop_mem_addr[2] ? 8'hF0 : 8'h0F) :
                                                   (exmem_res[2] ? {exmem_be, 4'b0000} : {4'b0000, exmem_be});
                noc_pending_is_fp <= zcmp_active ? 1'b0 : exmem_mem_fp;
                noc_pending_rd    <= zcmp_active ? zcmp_uop_reg_idx : exmem_rd;
            end

            // DSP inflight tracker
            if (dsp_req_valid)
                dsp_inflight <= 1'b1;
            else if (dsp_resp_valid || trap_taken)
                dsp_inflight <= 1'b0;

            // Zcmp start latch
            if (zcmp_start_valid) begin
                zcmp_pc_lat   <= ifid_pc;
                zcmp_inst_lat <= ifid_c_inst;
            end

            // -----------------------------------------------------------------
            // Zcmp FSM Writeback (strictly gated by !zcmp_fault_or_irq)
            // -----------------------------------------------------------------
            if (zcmp_active && !zcmp_fault_or_irq) begin
                if (zcmp_mem_ack && !zcmp_uop_mem_we && (zcmp_uop_reg_idx != 5'd0)) begin
                    gpr[zcmp_uop_reg_idx] <= zcmp_addr_in_dtcm ? dtcm_rdata :
                                             (zcmp_uop_mem_addr[2] ? noc_resp_rdata[63:32] : noc_resp_rdata[31:0]);
                end
                if (zcmp_sp_commit_en) begin
                    gpr[2] <= zcmp_sp_commit_val;
                end
                if (zcmp_a0_zero_en) begin
                    gpr[10] <= 32'd0;
                end
            end

            // -----------------------------------------------------------------
            // MEM/WB Writeback & Local CSR Updates (strictly suppressed on trap)
            // -----------------------------------------------------------------
            if (exmem_valid && !trap_taken && !stall_noc) begin
                if (exmem_wb_en) begin
                    if (exmem_wb_fp) begin
                        fpr[exmem_rd] <= exmem_is_load ? mem_load_data : exmem_res;
                    end else if (exmem_rd != 5'd0) begin
                        gpr[exmem_rd] <= exmem_is_load ? mem_load_data : exmem_res;
                    end
                end
                if (exmem_csr_wr) begin
                    case (exmem_csr_addr)
                        CSR_FFLAGS:    fflags_csr      <= exmem_csr_wdata[4:0];
                        CSR_MCAP_ID:   mcap_id_q       <= exmem_csr_wdata[3:0];
                        CSR_DSP_ACCL:  dsp_acc[31:0]   <= exmem_csr_wdata;
                        CSR_DSP_ACCH:  dsp_acc[63:32]  <= exmem_csr_wdata;
                        default: ;
                    endcase
                end
            end
            if (ex_hwlp_csr_wr && !trap_taken) begin
                case (ex_csr_addr)
                    CSR_LP0_START: lp0_start <= ex_csr_wdata;
                    CSR_LP0_END:   lp0_end   <= ex_csr_wdata;
                    CSR_LP0_CNT:   lp0_cnt   <= ex_csr_wdata;
                    CSR_LP1_START: lp1_start <= ex_csr_wdata;
                    CSR_LP1_END:   lp1_end   <= ex_csr_wdata;
                    CSR_LP1_CNT:   lp1_cnt   <= ex_csr_wdata;
                    default: ;
                endcase
            end

            // Accumulate sticky fflags & 64-bit DSP accumulator on response
            if (idex_valid && idex_is_fpu && dsp_resp_valid && !trap_taken) begin
                fflags_csr <= fflags_csr | dsp_fflags;
            end
            if (idex_valid && idex_is_dsp && idex_dsp_acc_upd && dsp_resp_valid && !trap_taken) begin
                dsp_acc <= {{32{dsp_resp_data[31]}}, dsp_resp_data};
            end

            // -----------------------------------------------------------------
            // Trap / MRET / Zcmp Done / Normal Pipeline Advance
            // -----------------------------------------------------------------
            if (trap_taken) begin
                pc_reg      <= mtvec_out;
                ifid_valid  <= 1'b0;
                idex_valid  <= 1'b0;
                exmem_valid <= 1'b0;
            end else if (mret_taken) begin
                pc_reg      <= mepc_out;
                ifid_valid  <= 1'b0;
                idex_valid  <= 1'b0;
                exmem_valid <= 1'b0;
            end else if (zcmp_done) begin
                ifid_valid  <= 1'b0;
                idex_valid  <= 1'b0;
                exmem_valid <= 1'b0;
                if (zcmp_ras_pop_ok)
                    pc_reg <= zcmp_ret_ra & 32'hFFFF_FFFE;
                else
                    pc_reg <= zcmp_pc_lat + 32'd2;
            end else if (stall_zcmp) begin
                // Hold pipeline while Zcmp owns Slot 0
                if (zcmp_start_valid)
                    ifid_valid <= 1'b0;
                idex_valid  <= 1'b0;
                exmem_valid <= 1'b0;
            end else if (!ex_stall) begin
                // EX -> EX/MEM
                exmem_valid       <= idex_valid;
                exmem_pc          <= idex_pc;
                exmem_rd          <= idex_rd;
                exmem_funct3      <= idex_funct3;
                exmem_wb_en       <= idex_wb_en;
                exmem_wb_fp       <= idex_wb_fp;
                exmem_mem_en      <= idex_mem_en;
                exmem_mem_we      <= idex_mem_we;
                exmem_mem_fp      <= idex_mem_fp;
                exmem_wdata       <= fwd_rs2;
                exmem_mret        <= idex_is_mret;
                exmem_csr_wr      <= ex_csr_wr_en;
                exmem_csr_addr    <= ex_csr_addr;
                exmem_csr_wdata   <= ex_csr_wdata;
                exmem_is_zcmp_uop <= 1'b0;

                if (idex_illegal) begin
                    exmem_trap       <= 1'b1;
                    exmem_trap_cause <= CAUSE_ILLEGAL;
                    exmem_wb_en      <= 1'b0;
                    exmem_mem_en     <= 1'b0;
                end else if (idex_is_ecall) begin
                    exmem_trap       <= 1'b1;
                    exmem_trap_cause <= CAUSE_ECALL;
                end else if (idex_is_ebreak) begin
                    exmem_trap       <= 1'b1;
                    exmem_trap_cause <= CAUSE_EBREAK;
                end else if (idex_is_bchk && alu_bchk_fault) begin
                    exmem_trap       <= 1'b1;
                    exmem_trap_cause <= CAUSE_BOUNDS;
                    exmem_wb_en      <= 1'b0;
                end else begin
                    exmem_trap       <= 1'b0;
                    exmem_trap_cause <= 32'd0;
                end

                // Pre-select trap_val without waiting for late alu_bchk_fault
                // (exmem_trap_val is only consumed when exmem_trap == 1'b1)
                if (idex_illegal)
                    exmem_trap_val <= idex_inst;
                else if (idex_is_ebreak)
                    exmem_trap_val <= idex_pc;
                else if (idex_is_bchk)
                    exmem_trap_val <= fwd_rs1;
                else
                    exmem_trap_val <= 32'd0;

                if (idex_is_jal || idex_is_jalr)
                    exmem_res <= idex_pc + (idex_is_16b ? 32'd2 : 32'd4);
                else if (idex_is_csr)
                    exmem_res <= csr_rdata_mux;
                else if (idex_is_dsp || idex_is_fpu)
                    exmem_res <= dsp_resp_data;
                else
                    exmem_res <= alu_res;

                if (ex_redirect) begin
                    pc_reg     <= ex_redirect_target;
                    ifid_valid <= 1'b0;
                    idex_valid <= 1'b0;
                end else if (load_use_hazard || zcmp_wait_drain) begin
                    // Insert bubble into ID/EX, hold IF/ID and PC while older ops drain
                    idex_valid <= 1'b0;
                end else begin
                    // ID -> ID/EX
                    idex_valid       <= ifid_valid && !ifid_is_zcmp;
                    idex_pc          <= ifid_pc;
                    idex_inst        <= ifid_inst;
                    idex_is_16b      <= ifid_is_16b;
                    idex_illegal     <= dec_illegal || ifid_itcm_fault;
                    idex_rs1         <= id_rs1;
                    idex_rs2         <= id_rs2;
                    idex_rd          <= id_rd;
                    idex_rs1_val     <= (id_opcode == OP_FP) ?
                                            ((exmem_valid && !trap_taken && exmem_wb_en && exmem_wb_fp && (exmem_rd == id_rs1)) ? (exmem_is_load ? mem_load_data : exmem_res) : fpr[id_rs1]) :
                                            ((id_rs1 == 5'd0) ? 32'd0 :
                                             (exmem_valid && !trap_taken && exmem_wb_en && !exmem_wb_fp && (exmem_rd == id_rs1)) ? (exmem_is_load ? mem_load_data : exmem_res) : gpr[id_rs1]);
                    idex_rs2_val     <= (id_opcode == OP_FP || id_opcode == OP_FSW) ?
                                            ((exmem_valid && !trap_taken && exmem_wb_en && exmem_wb_fp && (exmem_rd == id_rs2)) ? (exmem_is_load ? mem_load_data : exmem_res) : fpr[id_rs2]) :
                                            ((id_rs2 == 5'd0) ? 32'd0 :
                                             (exmem_valid && !trap_taken && exmem_wb_en && !exmem_wb_fp && (exmem_rd == id_rs2)) ? (exmem_is_load ? mem_load_data : exmem_res) : gpr[id_rs2]);
                    idex_rd_val      <= (id_rd == 5'd0) ? 32'd0 :
                                            (exmem_valid && !trap_taken && exmem_wb_en && !exmem_wb_fp && (exmem_rd == id_rd)) ? (exmem_is_load ? mem_load_data : exmem_res) : gpr[id_rd];
                    idex_imm         <= dec_imm;
                    idex_funct3      <= id_funct3;
                    idex_opcode      <= id_opcode;
                    idex_alu_op      <= dec_alu_op;
                    idex_alu_src_imm <= dec_alu_src_imm;
                    idex_wb_en       <= dec_wb_en;
                    idex_wb_fp       <= dec_wb_fp;
                    idex_mem_en      <= dec_mem_en;
                    idex_mem_we      <= dec_mem_we;
                    idex_mem_fp      <= dec_mem_fp;
                    idex_is_branch   <= dec_is_branch;
                    idex_is_jal      <= dec_is_jal;
                    idex_is_jalr     <= dec_is_jalr;
                    idex_is_lui      <= dec_is_lui;
                    idex_is_auipc    <= dec_is_auipc;
                    idex_is_csr      <= dec_is_csr;
                    idex_is_mret     <= dec_is_mret;
                    idex_is_ecall    <= dec_is_ecall;
                    idex_is_ebreak   <= dec_is_ebreak;
                    idex_is_eprev    <= dec_is_eprev;
                    idex_is_bchk     <= dec_is_bchk;
                    idex_is_bchkr    <= dec_is_bchkr;
                    idex_is_dsp      <= dec_is_dsp;
                    idex_is_fpu      <= dec_is_fpu;
                    idex_dsp_op      <= dec_dsp_op;
                    idex_dsp_acc_upd <= dec_dsp_acc_upd;

                    // IF -> IF/ID (0-wait-state deterministic TCM fetch)
                    ifid_valid      <= 1'b1;
                    ifid_pc         <= pc_reg;
                    ifid_c_inst     <= rvc_c_inst;
                    ifid_is_16b     <= !rvc_is_32b;
                    ifid_is_zcmp    <= !rvc_is_32b && rvc_is_zcmp;
                    ifid_illegal_c  <= !rvc_is_32b && !rvc_is_zcmp && rvc_illegal_c;
                    ifid_inst       <= rvc_is_32b ? itcm_rdata : rvc_exp_inst;
                    ifid_itcm_fault <= itcm_fault;

                    // Update HWLP counters and advance PC
                    if (hwlp1_hit)
                        lp1_cnt <= lp1_cnt - 32'd1;
                    else if (hwlp0_hit)
                        lp0_cnt <= lp0_cnt - 32'd1;

                    pc_reg <= hwlp_next_pc;
                end
            end

            // Hardwire x0 = 0 defensively
            gpr[0] <= 32'd0;
        end
    end

    // Debug outputs
    assign dbg_pc           = pc_reg;
    assign dbg_active_epoch = active_epoch;
    assign dbg_trap_taken   = trap_taken;
    assign dbg_trap_cause   = trap_cause;
    assign dbg_inst_retired = inst_retired;
    assign dbg_zcmp_active  = zcmp_active;
    assign dbg_dsp_acc      = dsp_acc;

endmodule
