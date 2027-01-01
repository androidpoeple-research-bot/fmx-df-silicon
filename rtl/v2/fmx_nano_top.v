`timescale 1ns/1ps

// FMX-Nano v2: Thin 3-stage in-order RV32IC scalar top-level (IF -> ID/EX -> MEM/WB)
// - 32 x 32b register file with hardwired x0 = 32'd0
// - Zcmp disabled (traps illegal instruction if is_zcmp)
// - Zero 8-slot OoO wakeup
// - Shared leaf modules: fmx_v2_rvc_dec, fmx_v2_alu_bchk, fmx_v2_csr_epoch
// - Atomic epoch[15:0] driven onto EVERY LSU read/write (no FMX.WGST bypass)
// Strict Verilog-2005 (zero SystemVerilog, zero latches).

module fmx_nano_top #(
    parameter RESET_PC = 32'h0000_0000
) (
    input  wire        clk,
    input  wire        rst_n,

    // Instruction memory interface (halfword-aligned 32-bit fetch window)
    output wire        imem_req_valid,
    output wire [31:0] imem_req_addr,
    input  wire        imem_req_ready,
    input  wire [31:0] imem_rdata,
    input  wire        imem_rvalid,
    input  wire        imem_err,

    // Data memory / LSU interface (atomic epoch[15:0] on EVERY access)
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

    // Sideband memory/interrupt/status signals
    input  wire        ext_in_flight_mem,
    input  wire        irq_ext,
    output wire [31:0] cur_pc,
    output wire [15:0] active_epoch_out,
    output wire        trap_out,
    output wire [31:0] retired_cnt_out,
    output wire [31:0] cycle_cnt_out
);

    // -------------------------------------------------------------------------
    // RV32I / custom-0 opcode definitions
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
    localparam [6:0] OPC_CUSTOM0  = 7'b0001011;

    // FMX custom-0 funct3 encodings
    localparam [2:0] F3_FMX_BCHK      = 3'b000;
    localparam [2:0] F3_FMX_BCHKR     = 3'b001;
    localparam [2:0] F3_FMX_BCHK_SPAN = 3'b010;
    localparam [2:0] F3_FMX_EPREV     = 3'b011;

    // ALU opcodes matching fmx_v2_alu_bchk contract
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
    localparam [4:0] ALU_FMX_BCHK      = 5'd24;
    localparam [4:0] ALU_FMX_BCHKR     = 5'd25;
    localparam [4:0] ALU_FMX_BCHK_SPAN = 5'd26;

    // Local CSR for atomic capability ID binding (shadows 12'h7C2)
    localparam [11:0] CSR_MCAP_ID      = 12'h7C2;

    // Trap causes
    localparam [31:0] CAUSE_INST_ACCESS = 32'h0000_0001;
    localparam [31:0] CAUSE_ILLEGAL     = 32'h0000_0002;
    localparam [31:0] CAUSE_BREAKPOINT  = 32'h0000_0003;
    localparam [31:0] CAUSE_LOAD_ACCESS = 32'h0000_0005;
    localparam [31:0] CAUSE_ST_ACCESS   = 32'h0000_0007;
    localparam [31:0] CAUSE_ECALL_M     = 32'h0000_000B;
    localparam [31:0] CAUSE_FMX_BOUNDS  = 32'h0000_0018;
    localparam [31:0] CAUSE_IRQ_M_EXT   = 32'h8000_000B;

    // -------------------------------------------------------------------------
    // Register file (32 x 32b, x0 hardwired to 0)
    // -------------------------------------------------------------------------
    reg [31:0] rf [0:31];
    integer i;

    // -------------------------------------------------------------------------
    // Pipeline state registers
    // -------------------------------------------------------------------------
    // Stage 1: IF
    reg [31:0] if_pc;

    // Stage 2: ID/EX
    reg        id_valid;
    reg [31:0] id_pc;
    reg [31:0] id_raw_inst;
    reg [31:0] id_dec_inst;
    reg        id_rvc_bad;
    reg        id_is_16b;
    reg        id_fetch_err;

    // Stage 3: MEM/WB
    reg        wb_valid;
    reg [31:0] wb_pc;
    reg [31:0] wb_raw_inst;
    reg        wb_rf_we;
    reg [4:0]  wb_rd;
    reg [31:0] wb_alu_res;
    reg        wb_is_load;
    reg        wb_is_store;
    reg [2:0]  wb_mem_f3;
    reg [31:0] wb_mem_addr;
    reg [31:0] wb_mem_wdata;
    reg [3:0]  wb_mem_wmask;
    reg        wb_dmem_sent;
    reg        wb_csr_wr_en;
    reg [11:0] wb_csr_addr;
    reg [31:0] wb_csr_wdata;
    reg        wb_is_csr;
    reg        wb_is_eprev;
    reg [15:0] wb_eprev_next;
    reg        wb_is_mret;
    reg        wb_trap_req;
    reg [31:0] wb_trap_cause;
    reg [31:0] wb_trap_val;

    // Debug/perf counters
    reg [31:0] retired_cnt_q;
    reg [31:0] cycle_cnt_q;

    // -------------------------------------------------------------------------
    // Shared Leaf 1: fmx_v2_rvc_dec (hoisted to IF->ID to shorten ID/EX critical path)
    // -------------------------------------------------------------------------
    wire [15:0] if_c_inst = imem_rdata[15:0];
    wire        rvc_is_32b;
    wire        rvc_is_zcmp;
    wire        rvc_illegal_c;
    wire [31:0] rvc_exp_inst;

    fmx_v2_rvc_dec u_rvc_dec (
        .c_inst    (if_c_inst),
        .is_32b    (rvc_is_32b),
        .is_zcmp   (rvc_is_zcmp),
        .illegal_c (rvc_illegal_c),
        .exp_inst  (rvc_exp_inst)
    );

    wire [31:0] if_dec_inst = rvc_is_32b ? imem_rdata : rvc_exp_inst;
    wire        if_rvc_bad  = !rvc_is_32b && (rvc_is_zcmp || rvc_illegal_c);
    wire [31:0] dec_inst    = id_dec_inst;

    wire [6:0]  dec_opcode = dec_inst[6:0];
    wire [4:0]  dec_rd     = dec_inst[11:7];
    wire [2:0]  dec_f3     = dec_inst[14:12];
    wire [4:0]  dec_rs1    = dec_inst[19:15];
    wire [4:0]  dec_rs2    = dec_inst[24:20];
    wire [6:0]  dec_f7     = dec_inst[31:25];
    wire [11:0] dec_csr    = dec_inst[31:20];

    // Immediates
    wire [31:0] imm_i = {{20{dec_inst[31]}}, dec_inst[31:20]};
    wire [31:0] imm_s = {{20{dec_inst[31]}}, dec_inst[31:25], dec_inst[11:7]};
    wire [31:0] imm_b = {{19{dec_inst[31]}}, dec_inst[31], dec_inst[7], dec_inst[30:25], dec_inst[11:8], 1'b0};
    wire [31:0] imm_u = {dec_inst[31:12], 12'd0};
    wire [31:0] imm_j = {{11{dec_inst[31]}}, dec_inst[31], dec_inst[19:12], dec_inst[20], dec_inst[30:21], 1'b0};
    wire [31:0] id_pc_inc = id_pc + (id_is_16b ? 32'd2 : 32'd4);

    // -------------------------------------------------------------------------
    // Shared Leaf 3: fmx_v2_csr_epoch (commit-stage CSR + atomic epoch)
    // -------------------------------------------------------------------------
    wire        csr_trap_taken;
    wire [31:0] csr_trap_cause;
    wire [31:0] csr_trap_val;
    wire        csr_mret_taken;
    wire        csr_inst_retired;
    wire        csr_wr_en_commit;
    wire [11:0] csr_addr_mux;
    wire [31:0] csr_wdata_commit;
    wire [31:0] csr_rdata;
    wire        eprev_req_commit;
    wire        in_flight_mem_sig;
    wire        eprev_stall;
    wire        eprev_done;
    wire [15:0] active_epoch;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire        mie_out;

    wire [31:0] csr_rdata_epoch;
    reg  [3:0]  mcap_id_q;
    wire        csr_wr_en_epoch = csr_wr_en_commit && (csr_addr_mux != CSR_MCAP_ID);
    assign      csr_rdata       = (csr_addr_mux == CSR_MCAP_ID) ? {28'd0, mcap_id_q} : csr_rdata_epoch;

    fmx_v2_csr_epoch u_csr_epoch (
        .clk           (clk),
        .rst_n         (rst_n),
        .trap_taken    (csr_trap_taken),
        .trap_pc       (wb_pc),
        .trap_cause    (csr_trap_cause),
        .trap_val      (csr_trap_val),
        .mret_taken    (csr_mret_taken),
        .inst_retired  (csr_inst_retired),
        .csr_wr_en     (csr_wr_en_epoch),
        .csr_addr      (csr_addr_mux),
        .csr_wdata     (csr_wdata_commit),
        .csr_rdata     (csr_rdata_epoch),
        .eprev_req     (eprev_req_commit),
        .eprev_next    (wb_eprev_next),
        .in_flight_mem (in_flight_mem_sig),
        .eprev_stall   (eprev_stall),
        .eprev_done    (eprev_done),
        .active_epoch  (active_epoch),
        .mtvec_out     (mtvec_out),
        .mepc_out      (mepc_out),
        .mie_out       (mie_out)
    );

    // -------------------------------------------------------------------------
    // Stage 3: MEM/WB LSU, byte-lane extraction, trap/commit logic
    // -------------------------------------------------------------------------
    wire wb_is_mem = wb_is_load || wb_is_store;

    assign dmem_req_valid  = wb_valid && wb_is_mem && !wb_dmem_sent && !wb_trap_req;
    assign dmem_req_we     = wb_is_store;
    assign dmem_req_addr   = {wb_mem_addr[31:2], 2'b00};
    assign dmem_req_wdata  = wb_mem_wdata;
    assign dmem_req_wmask  = wb_mem_wmask;
    assign dmem_req_epoch  = active_epoch; // Atomic epoch driven on EVERY LSU access
    assign dmem_req_cap_id = mcap_id_q;    // Atomic cap_id driven on EVERY LSU access

    wire wb_mem_wait = wb_valid && wb_is_mem && !(wb_dmem_sent && dmem_rvalid) && !(dmem_req_valid && dmem_req_ready && dmem_rvalid);
    wire wb_mem_err  = wb_valid && wb_is_mem && (wb_dmem_sent || (dmem_req_valid && dmem_req_ready)) && dmem_rvalid && dmem_err;
    wire wb_irq_fire = wb_valid && !wb_mem_wait && !wb_trap_req && !wb_is_mret && !wb_is_eprev && irq_ext && mie_out;

    // Zero combinational loop with eprev_req: only depends on memory pipeline state
    assign in_flight_mem_sig = ext_in_flight_mem || (wb_valid && wb_is_mem && !dmem_rvalid);
    assign eprev_req_commit  = wb_valid && wb_is_eprev && !wb_trap_req;

    wire wb_stall = (wb_valid && wb_is_mem && wb_mem_wait) ||
                    (wb_valid && wb_is_eprev && eprev_stall);

    // Load data byte/halfword lane selection & sign/zero extension
    reg [31:0] load_data_ext;
    reg [7:0]  ld_byte;
    reg [15:0] ld_half;

    always @(*) begin
        case (wb_mem_addr[1:0])
            2'b00:   ld_byte = dmem_rdata[7:0];
            2'b01:   ld_byte = dmem_rdata[15:8];
            2'b10:   ld_byte = dmem_rdata[23:16];
            default: ld_byte = dmem_rdata[31:24];
        endcase
        ld_half = wb_mem_addr[1] ? dmem_rdata[31:16] : dmem_rdata[15:0];
        case (wb_mem_f3)
            3'b000:  load_data_ext = {{24{ld_byte[7]}}, ld_byte};  // LB
            3'b001:  load_data_ext = {{16{ld_half[15]}}, ld_half}; // LH
            3'b010:  load_data_ext = dmem_rdata;                   // LW
            3'b100:  load_data_ext = {24'd0, ld_byte};             // LBU
            3'b101:  load_data_ext = {16'd0, ld_half};             // LHU
            default: load_data_ext = dmem_rdata;
        endcase
    end

    wire [31:0] wb_result = wb_is_load  ? load_data_ext :
                            wb_is_eprev ? {16'd0, active_epoch} :
                                          wb_alu_res;

    assign csr_trap_taken   = wb_valid && !wb_stall && (wb_trap_req || wb_mem_err || wb_irq_fire);
    assign csr_trap_cause   = wb_trap_req ? wb_trap_cause :
                              wb_mem_err  ? (wb_is_store ? CAUSE_ST_ACCESS : CAUSE_LOAD_ACCESS) :
                                            CAUSE_IRQ_M_EXT;
    assign csr_trap_val     = wb_trap_req ? wb_trap_val :
                              wb_mem_err  ? wb_mem_addr :
                                            32'd0;
    assign csr_mret_taken   = wb_valid && !wb_stall && !csr_trap_taken && wb_is_mret;
    assign csr_wr_en_commit = wb_valid && !wb_stall && !csr_trap_taken && wb_csr_wr_en;
    assign csr_wdata_commit = wb_csr_wdata;
    assign csr_inst_retired = wb_valid && !wb_stall && !csr_trap_taken;

    // CSR read address comes from ID/EX when decoding CSR*, else WB address
    assign csr_addr_mux = (wb_valid && wb_is_csr && !wb_stall) ? wb_csr_addr : dec_csr;

    wire wb_rf_commit = wb_valid && !wb_stall && !csr_trap_taken && wb_rf_we && (wb_rd != 5'd0);

    // -------------------------------------------------------------------------
    // Stage 2: ID/EX register read + forwarding from MEM/WB
    // -------------------------------------------------------------------------
    wire [31:0] rf_rs1 = (dec_rs1 == 5'd0) ? 32'd0 : rf[dec_rs1];
    wire [31:0] rf_rs2 = (dec_rs2 == 5'd0) ? 32'd0 : rf[dec_rs2];

    wire fwd_rs1_wb = wb_valid && !wb_stall && !csr_trap_taken && wb_rf_we && (wb_rd != 5'd0) && (wb_rd == dec_rs1);
    wire fwd_rs2_wb = wb_valid && !wb_stall && !csr_trap_taken && wb_rf_we && (wb_rd != 5'd0) && (wb_rd == dec_rs2);

    wire [31:0] op_rs1 = fwd_rs1_wb ? wb_result : rf_rs1;
    wire [31:0] op_rs2 = fwd_rs2_wb ? wb_result : rf_rs2;

    // -------------------------------------------------------------------------
    // Shared Leaf 2: fmx_v2_alu_bchk
    // -------------------------------------------------------------------------
    reg  [4:0]  ex_alu_op;
    reg  [31:0] ex_alu_a;
    reg  [31:0] ex_alu_b;
    wire [31:0] ex_alu_res;
    wire        ex_bchk_fault;

    // Dedicated combinational ALU input mux (separate from result consumer to avoid zero-delay vvp delta loop)
    always @(*) begin
        ex_alu_op = ALU_ADD;
        ex_alu_a  = op_rs1;
        ex_alu_b  = op_rs2;
        if (id_valid) begin
            case (dec_opcode)
                OPC_OP_IMM: begin
                    ex_alu_a = op_rs1;
                    ex_alu_b = imm_i;
                    case (dec_f3)
                        3'b000: ex_alu_op = ALU_ADD;
                        3'b010: ex_alu_op = ALU_SLT;
                        3'b011: ex_alu_op = ALU_SLTU;
                        3'b100: ex_alu_op = ALU_XOR;
                        3'b110: ex_alu_op = ALU_OR;
                        3'b111: ex_alu_op = ALU_AND;
                        3'b001: begin ex_alu_op = ALU_SLL; ex_alu_b = {27'd0, dec_rs2}; end
                        3'b101: begin ex_alu_op = dec_f7[5] ? ALU_SRA : ALU_SRL; ex_alu_b = {27'd0, dec_rs2}; end
                        default: ex_alu_op = ALU_ADD;
                    endcase
                end
                OPC_OP: begin
                    ex_alu_a = op_rs1;
                    ex_alu_b = op_rs2;
                    case (dec_f3)
                        3'b000: ex_alu_op = dec_f7[5] ? ALU_SUB : ALU_ADD;
                        3'b001: ex_alu_op = ALU_SLL;
                        3'b010: ex_alu_op = ALU_SLT;
                        3'b011: ex_alu_op = ALU_SLTU;
                        3'b100: ex_alu_op = ALU_XOR;
                        3'b101: ex_alu_op = dec_f7[5] ? ALU_SRA : ALU_SRL;
                        3'b110: ex_alu_op = ALU_OR;
                        3'b111: ex_alu_op = ALU_AND;
                        default: ex_alu_op = ALU_ADD;
                    endcase
                end
                OPC_CUSTOM0: begin
                    ex_alu_a = op_rs1;
                    ex_alu_b = op_rs2;
                    case (dec_f3)
                        F3_FMX_BCHK:      ex_alu_op = ALU_FMX_BCHK;
                        F3_FMX_BCHKR:     ex_alu_op = ALU_FMX_BCHKR;
                        F3_FMX_BCHK_SPAN: ex_alu_op = ALU_FMX_BCHK_SPAN;
                        default:          ex_alu_op = ALU_FMX_BCHK;
                    endcase
                end
                default: ;
            endcase
        end
    end

    wire [31:0] rf_rd     = (dec_rd == 5'd0) ? 32'd0 : rf[dec_rd];
    wire        fwd_rd_wb = wb_valid && !wb_stall && !csr_trap_taken && wb_rf_we && (wb_rd != 5'd0) && (wb_rd == dec_rd);
    wire [31:0] op_rd     = fwd_rd_wb ? wb_result : rf_rd;

    fmx_v2_alu_bchk u_alu_bchk (
        .alu_op     (ex_alu_op),
        .op_a       (ex_alu_a),
        .op_b       (ex_alu_b),
        .op_c       (op_rd),
        .alu_res    (ex_alu_res),
        .bchk_fault (ex_bchk_fault)
    );

    // -------------------------------------------------------------------------
    // ID/EX Decode & Execute Control (combinational, zero latches)
    // -------------------------------------------------------------------------
    reg        ex_rf_we;
    reg [4:0]  ex_rd;
    reg [31:0] ex_wb_val;
    reg        ex_is_load;
    reg        ex_is_store;
    reg [31:0] ex_mem_addr;
    reg [31:0] ex_mem_wdata;
    reg [3:0]  ex_mem_wmask;
    reg        ex_is_csr;
    reg        ex_csr_wr_en;
    reg [31:0] ex_csr_wdata;
    reg        ex_is_eprev;
    reg [15:0] ex_eprev_next;
    reg        ex_is_mret;
    reg        ex_trap_req;
    reg [31:0] ex_trap_cause;
    reg [31:0] ex_trap_val;
    reg        ex_branch_taken;
    reg [31:0] ex_branch_target;

    wire br_eq  = (op_rs1 == op_rs2);
    wire br_lt  = ($signed(op_rs1) < $signed(op_rs2));
    wire br_ltu = (op_rs1 < op_rs2);

    wire [31:0] eff_addr_load  = op_rs1 + imm_i;
    wire [31:0] eff_addr_store = op_rs1 + imm_s;

    // Wait 1 cycle if reading a CSR that WB is currently writing
    wire csr_hazard = id_valid && (dec_opcode == OPC_SYSTEM) && (dec_f3 != 3'b000) &&
                      wb_valid && wb_csr_wr_en;

    always @(*) begin
        ex_rf_we         = 1'b0;
        ex_rd            = dec_rd;
        ex_wb_val        = 32'd0;
        ex_is_load       = 1'b0;
        ex_is_store      = 1'b0;
        ex_mem_addr      = 32'd0;
        ex_mem_wdata     = 32'd0;
        ex_mem_wmask     = 4'b0000;
        ex_is_csr        = 1'b0;
        ex_csr_wr_en     = 1'b0;
        ex_csr_wdata     = 32'd0;
        ex_is_eprev      = 1'b0;
        ex_eprev_next    = 16'd0;
        ex_is_mret       = 1'b0;
        ex_trap_req      = 1'b0;
        ex_trap_cause    = 32'd0;
        ex_trap_val      = 32'd0;
        ex_branch_taken  = 1'b0;
        ex_branch_target = 32'd0;

        if (id_valid) begin
            if (id_fetch_err) begin
                ex_trap_req   = 1'b1;
                ex_trap_cause = CAUSE_INST_ACCESS;
                ex_trap_val   = id_pc;
            end else if (id_rvc_bad) begin
                // Zcmp is disabled on FMX-Nano v2; trap illegal instruction
                ex_trap_req   = 1'b1;
                ex_trap_cause = CAUSE_ILLEGAL;
                ex_trap_val   = {16'd0, id_raw_inst[15:0]};
            end else begin
                case (dec_opcode)
                    OPC_LUI: begin
                        ex_rf_we  = 1'b1;
                        ex_wb_val = imm_u;
                    end
                    OPC_AUIPC: begin
                        ex_rf_we  = 1'b1;
                        ex_wb_val = id_pc + imm_u;
                    end
                    OPC_JAL: begin
                        ex_rf_we         = 1'b1;
                        ex_wb_val        = id_pc_inc;
                        ex_branch_taken  = 1'b1;
                        ex_branch_target = id_pc + imm_j;
                    end
                    OPC_JALR: begin
                        if (dec_f3 == 3'b000) begin
                            ex_rf_we         = 1'b1;
                            ex_wb_val        = id_pc_inc;
                            ex_branch_taken  = 1'b1;
                            ex_branch_target = (op_rs1 + imm_i) & 32'hFFFF_FFFE;
                        end else begin
                            ex_trap_req   = 1'b1;
                            ex_trap_cause = CAUSE_ILLEGAL;
                            ex_trap_val   = dec_inst;
                        end
                    end
                    OPC_BRANCH: begin
                        ex_branch_target = id_pc + imm_b;
                        case (dec_f3)
                            3'b000: ex_branch_taken = br_eq;   // BEQ
                            3'b001: ex_branch_taken = !br_eq;  // BNE
                            3'b100: ex_branch_taken = br_lt;   // BLT
                            3'b101: ex_branch_taken = !br_lt;  // BGE
                            3'b110: ex_branch_taken = br_ltu;  // BLTU
                            3'b111: ex_branch_taken = !br_ltu; // BGEU
                            default: begin
                                ex_trap_req   = 1'b1;
                                ex_trap_cause = CAUSE_ILLEGAL;
                                ex_trap_val   = dec_inst;
                            end
                        endcase
                    end
                    OPC_LOAD: begin
                        ex_is_load  = 1'b1;
                        ex_rf_we    = 1'b1;
                        ex_mem_addr = eff_addr_load;
                        case (dec_f3)
                            3'b000, 3'b001, 3'b010, 3'b100, 3'b101: begin
                                ex_is_load = 1'b1;
                            end
                            default: begin
                                ex_is_load    = 1'b0;
                                ex_rf_we      = 1'b0;
                                ex_trap_req   = 1'b1;
                                ex_trap_cause = CAUSE_ILLEGAL;
                                ex_trap_val   = dec_inst;
                            end
                        endcase
                    end
                    OPC_STORE: begin
                        ex_is_store = 1'b1;
                        ex_mem_addr = eff_addr_store;
                        case (dec_f3)
                            3'b000: begin // SB
                                ex_mem_wdata = {4{op_rs2[7:0]}};
                                case (eff_addr_store[1:0])
                                    2'b00:   ex_mem_wmask = 4'b0001;
                                    2'b01:   ex_mem_wmask = 4'b0010;
                                    2'b10:   ex_mem_wmask = 4'b0100;
                                    default: ex_mem_wmask = 4'b1000;
                                endcase
                            end
                            3'b001: begin // SH
                                ex_mem_wdata = {2{op_rs2[15:0]}};
                                ex_mem_wmask = eff_addr_store[1] ? 4'b1100 : 4'b0011;
                            end
                            3'b010: begin // SW
                                ex_mem_wdata = op_rs2;
                                ex_mem_wmask = 4'b1111;
                            end
                            default: begin
                                ex_is_store   = 1'b0;
                                ex_trap_req   = 1'b1;
                                ex_trap_cause = CAUSE_ILLEGAL;
                                ex_trap_val   = dec_inst;
                            end
                        endcase
                    end
                    OPC_OP_IMM: begin
                        ex_rf_we = 1'b1;
                        case (dec_f3)
                            3'b000: ;
                            3'b010: ;
                            3'b011: ;
                            3'b100: ;
                            3'b110: ;
                            3'b111: ;
                            3'b001: begin
                            end
                            3'b101: begin
                            end
                        endcase
                        ex_wb_val = ex_alu_res;
                    end
                    OPC_OP: begin
                        ex_rf_we = 1'b1;
                        case (dec_f3)
                            3'b000: ;
                            3'b001: ;
                            3'b010: ;
                            3'b011: ;
                            3'b100: ;
                            3'b101: ;
                            3'b110: ;
                            3'b111: ;
                        endcase
                        ex_wb_val = ex_alu_res;
                    end
                    OPC_MISC_MEM: begin
                        // FENCE / FENCE.I act as NOP on single in-order scalar core
                        ex_rf_we = 1'b0;
                    end
                    OPC_SYSTEM: begin
                        case (dec_f3)
                            3'b000: begin
                                if (dec_inst[31:20] == 12'h000) begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_ECALL_M;
                                    ex_trap_val   = 32'd0;
                                end else if (dec_inst[31:20] == 12'h001) begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_BREAKPOINT;
                                    ex_trap_val   = id_pc;
                                end else if (dec_inst[31:20] == 12'h302) begin
                                    ex_is_mret = 1'b1;
                                end else begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_ILLEGAL;
                                    ex_trap_val   = dec_inst;
                                end
                            end
                            3'b001: begin // CSRRW
                                ex_is_csr    = 1'b1;
                                ex_rf_we     = (dec_rd != 5'd0);
                                ex_wb_val    = csr_rdata;
                                ex_csr_wr_en = 1'b1;
                                ex_csr_wdata = op_rs1;
                            end
                            3'b010: begin // CSRRS
                                ex_is_csr    = 1'b1;
                                ex_rf_we     = (dec_rd != 5'd0);
                                ex_wb_val    = csr_rdata;
                                ex_csr_wr_en = (dec_rs1 != 5'd0);
                                ex_csr_wdata = csr_rdata | op_rs1;
                            end
                            3'b011: begin // CSRRC
                                ex_is_csr    = 1'b1;
                                ex_rf_we     = (dec_rd != 5'd0);
                                ex_wb_val    = csr_rdata;
                                ex_csr_wr_en = (dec_rs1 != 5'd0);
                                ex_csr_wdata = csr_rdata & (~op_rs1);
                            end
                            default: begin
                                ex_trap_req   = 1'b1;
                                ex_trap_cause = CAUSE_ILLEGAL;
                                ex_trap_val   = dec_inst;
                            end
                        endcase
                    end
                    OPC_CUSTOM0: begin
                        case (dec_f3)
                            F3_FMX_BCHK: begin
                                if (ex_bchk_fault) begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_FMX_BOUNDS;
                                    ex_trap_val   = op_rs1;
                                end else begin
                                    ex_rf_we  = (dec_rd != 5'd0);
                                    ex_wb_val = op_rs1;
                                end
                            end
                            F3_FMX_BCHKR: begin
                                if (ex_bchk_fault) begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_FMX_BOUNDS;
                                    ex_trap_val   = op_rs1;
                                end else begin
                                    ex_rf_we  = (dec_rd != 5'd0);
                                    ex_wb_val = ex_alu_res;
                                end
                            end
                            F3_FMX_BCHK_SPAN: begin
                                if (ex_bchk_fault) begin
                                    ex_trap_req   = 1'b1;
                                    ex_trap_cause = CAUSE_FMX_BOUNDS;
                                    ex_trap_val   = op_rs1;
                                end else begin
                                    ex_rf_we  = 1'b0;
                                    ex_wb_val = 32'd0;
                                end
                            end
                            F3_FMX_EPREV: begin
                                ex_is_eprev   = 1'b1;
                                ex_eprev_next = op_rs1[15:0];
                                ex_rf_we      = (dec_rd != 5'd0);
                            end
                            default: begin
                                ex_trap_req   = 1'b1;
                                ex_trap_cause = CAUSE_ILLEGAL;
                                ex_trap_val   = dec_inst;
                            end
                        endcase
                    end
                    default: begin
                        ex_trap_req   = 1'b1;
                        ex_trap_cause = CAUSE_ILLEGAL;
                        ex_trap_val   = dec_inst;
                    end
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1: IF control
    // -------------------------------------------------------------------------
    wire flush_all = csr_trap_taken || csr_mret_taken;
    wire id_stall  = wb_stall || csr_hazard;

    assign imem_req_valid = !flush_all && !id_stall;
    assign imem_req_addr  = {if_pc[31:1], 1'b0};

    wire if_is_16b   = (imem_rdata[1:0] != 2'b11);
    wire if_got_inst = imem_req_valid && imem_req_ready && imem_rvalid;

    // Redirect target precedence: commit trap/mret > ID/EX branch/jump
    wire ex_redirect = id_valid && !id_stall && !flush_all && !ex_trap_req && ex_branch_taken;

    // -------------------------------------------------------------------------
    // Sequential pipeline update
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            if_pc         <= RESET_PC;
            id_valid      <= 1'b0;
            id_pc         <= 32'd0;
            id_raw_inst   <= 32'h0000_0013;
            id_dec_inst   <= 32'h0000_0013;
            id_rvc_bad    <= 1'b0;
            id_is_16b     <= 1'b0;
            id_fetch_err  <= 1'b0;

            wb_valid      <= 1'b0;
            wb_pc         <= 32'd0;
            wb_raw_inst   <= 32'h0000_0013;
            wb_rf_we      <= 1'b0;
            wb_rd         <= 5'd0;
            wb_alu_res    <= 32'd0;
            wb_is_load    <= 1'b0;
            wb_is_store   <= 1'b0;
            wb_mem_f3     <= 3'd0;
            wb_mem_addr   <= 32'd0;
            wb_mem_wdata  <= 32'd0;
            wb_mem_wmask  <= 4'b0000;
            wb_dmem_sent  <= 1'b0;
            wb_csr_wr_en  <= 1'b0;
            wb_csr_addr   <= 12'd0;
            wb_csr_wdata  <= 32'd0;
            wb_is_csr     <= 1'b0;
            wb_is_eprev   <= 1'b0;
            wb_eprev_next <= 16'd0;
            wb_is_mret    <= 1'b0;
            wb_trap_req   <= 1'b0;
            wb_trap_cause <= 32'd0;
            wb_trap_val   <= 32'd0;

            retired_cnt_q <= 32'd0;
            cycle_cnt_q   <= 32'd0;
            mcap_id_q     <= 4'd0;

            for (i = 0; i < 32; i = i + 1) begin
                rf[i] <= 32'd0;
            end
        end else begin
            cycle_cnt_q <= cycle_cnt_q + 32'd1;

            // Local mcap_id CSR write (trap_taken strictly beats csr_wr_en_commit)
            if (csr_wr_en_commit && (csr_addr_mux == CSR_MCAP_ID)) begin
                mcap_id_q <= wb_csr_wdata[3:0];
            end

            // RF writeback (x0 hardwired to 0)
            if (wb_rf_commit) begin
                rf[wb_rd] <= wb_result;
            end
            rf[0] <= 32'd0;

            // Retired instruction counter
            if (csr_inst_retired) begin
                retired_cnt_q <= retired_cnt_q + 32'd1;
            end

            // Track accepted LSU request
            if (wb_valid && wb_stall && dmem_req_valid && dmem_req_ready) begin
                wb_dmem_sent <= 1'b1;
            end

            // Commit redirect (trap / mret) has strictly highest priority
            if (flush_all) begin
                if_pc    <= csr_trap_taken ? mtvec_out : mepc_out;
                id_valid <= 1'b0;
                wb_valid <= 1'b0;
                wb_dmem_sent <= 1'b0;
            end else if (!wb_stall) begin
                // Advance ID/EX -> MEM/WB (insert bubble on csr_hazard)
                if (id_valid && !csr_hazard) begin
                    wb_valid      <= 1'b1;
                    wb_pc         <= id_pc;
                    wb_raw_inst   <= dec_inst;
                    wb_rf_we      <= ex_rf_we;
                    wb_rd         <= ex_rd;
                    wb_alu_res    <= ex_wb_val;
                    wb_is_load    <= ex_is_load;
                    wb_is_store   <= ex_is_store;
                    wb_mem_f3     <= dec_f3;
                    wb_mem_addr   <= ex_mem_addr;
                    wb_mem_wdata  <= ex_mem_wdata;
                    wb_mem_wmask  <= ex_mem_wmask;
                    wb_dmem_sent  <= 1'b0;
                    wb_csr_wr_en  <= ex_csr_wr_en;
                    wb_csr_addr   <= dec_csr;
                    wb_csr_wdata  <= ex_csr_wdata;
                    wb_is_csr     <= ex_is_csr;
                    wb_is_eprev   <= ex_is_eprev;
                    wb_eprev_next <= ex_eprev_next;
                    wb_is_mret    <= ex_is_mret;
                    wb_trap_req   <= ex_trap_req;
                    wb_trap_cause <= ex_trap_cause;
                    wb_trap_val   <= ex_trap_val;
                end else begin
                    wb_valid     <= 1'b0;
                    wb_dmem_sent <= 1'b0;
                    wb_csr_wr_en <= 1'b0;
                    wb_is_eprev  <= 1'b0;
                    wb_is_mret   <= 1'b0;
                    wb_trap_req  <= 1'b0;
                end

                // Advance IF -> ID/EX
                if (!csr_hazard) begin
                    if (ex_redirect) begin
                        if_pc    <= ex_branch_target;
                        id_valid <= 1'b0;
                    end else if (if_got_inst) begin
                        id_valid     <= 1'b1;
                        id_pc        <= if_pc;
                        id_raw_inst  <= if_is_16b ? {16'd0, imem_rdata[15:0]} : imem_rdata;
                        id_dec_inst  <= if_dec_inst;
                        id_rvc_bad   <= if_rvc_bad;
                        id_is_16b    <= if_is_16b;
                        id_fetch_err <= imem_err;
                        if_pc        <= if_pc + (if_is_16b ? 32'd2 : 32'd4);
                    end else begin
                        id_valid <= 1'b0;
                    end
                end
            end
        end
    end

    assign cur_pc           = if_pc;
    assign active_epoch_out = active_epoch;
    assign trap_out         = csr_trap_taken;
    assign retired_cnt_out  = retired_cnt_q;
    assign cycle_cnt_out    = cycle_cnt_q;

endmodule
