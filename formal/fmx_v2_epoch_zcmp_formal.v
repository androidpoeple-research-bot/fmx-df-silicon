// SymbiYosys BMC formal verification harness for FMX-DF v2 shared leaves:
//   - fmx_v2_alu_bchk
//   - fmx_v2_csr_epoch
//   - fmx_v2_zcmp_fsm
// Strict Verilog-2005 (zero SystemVerilog constructs).

module fmx_v2_epoch_zcmp_formal (
    input  wire        clk,

    // Inputs for fmx_v2_alu_bchk
    input  wire [4:0]  alu_op,
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    input  wire [31:0] op_c,

    // Inputs for fmx_v2_csr_epoch
    input  wire        trap_taken,
    input  wire [31:0] trap_pc,
    input  wire [31:0] trap_cause,
    input  wire [31:0] trap_val,
    input  wire        mret_taken,
    input  wire        inst_retired,
    input  wire        csr_wr_en,
    input  wire [11:0] csr_addr,
    input  wire [31:0] csr_wdata,
    input  wire        eprev_req,
    input  wire [15:0] eprev_next,
    input  wire        in_flight_mem,

    // Inputs for fmx_v2_zcmp_fsm
    input  wire        zcmp_start_valid,
    input  wire [15:0] zcmp_inst,
    input  wire [31:0] zcmp_pc,
    input  wire [31:0] sp_in,
    input  wire        mem_ack,
    input  wire        fault_or_irq
);

    // Synchronous reset generator: active-low reset on cycle 0, released thereafter.
    reg f_past_valid;
    reg rst_n_reg;
    initial begin
        f_past_valid = 1'b0;
        rst_n_reg    = 1'b0;
    end
    always @(posedge clk) begin
        f_past_valid <= 1'b1;
        rst_n_reg    <= 1'b1;
    end
    wire rst_n = f_past_valid ? rst_n_reg : 1'b0;

    // -------------------------------------------------------------------------
    // 1. fmx_v2_alu_bchk
    // -------------------------------------------------------------------------
    wire [31:0] alu_res;
    wire        bchk_fault;

    fmx_v2_alu_bchk u_alu_bchk (
        .alu_op     (alu_op),
        .op_a       (op_a),
        .op_b       (op_b),
        .op_c       (op_c),
        .alu_res    (alu_res),
        .bchk_fault (bchk_fault)
    );

    // -------------------------------------------------------------------------
    // 2. fmx_v2_csr_epoch
    // -------------------------------------------------------------------------
    wire [31:0] csr_rdata;
    wire        eprev_stall;
    wire        eprev_done;
    wire [15:0] active_epoch;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire        mie_out;

    fmx_v2_csr_epoch u_csr_epoch (
        .clk           (clk),
        .rst_n         (rst_n),
        .trap_taken    (trap_taken),
        .trap_pc       (trap_pc),
        .trap_cause    (trap_cause),
        .trap_val      (trap_val),
        .mret_taken    (mret_taken),
        .inst_retired  (inst_retired),
        .csr_wr_en     (csr_wr_en),
        .csr_addr      (csr_addr),
        .csr_wdata     (csr_wdata),
        .csr_rdata     (csr_rdata),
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

    // -------------------------------------------------------------------------
    // 3. fmx_v2_zcmp_fsm
    // -------------------------------------------------------------------------
    wire        zcmp_active;
    wire        uop_mem_en;
    wire        uop_mem_we;
    wire [31:0] uop_mem_addr;
    wire [4:0]  uop_reg_idx;
    wire        sp_commit_en;
    wire [31:0] sp_commit_val;
    wire        a0_zero_en;
    wire        ras_pop_ok;
    wire        zcmp_done;

    fmx_v2_zcmp_fsm u_zcmp_fsm (
        .clk           (clk),
        .rst_n         (rst_n),
        .start_valid   (zcmp_start_valid),
        .zcmp_inst     (zcmp_inst),
        .zcmp_pc       (zcmp_pc),
        .sp_in         (sp_in),
        .mem_ack       (mem_ack),
        .fault_or_irq  (fault_or_irq),
        .active        (zcmp_active),
        .uop_mem_en    (uop_mem_en),
        .uop_mem_we    (uop_mem_we),
        .uop_mem_addr  (uop_mem_addr),
        .uop_reg_idx   (uop_reg_idx),
        .sp_commit_en  (sp_commit_en),
        .sp_commit_val (sp_commit_val),
        .a0_zero_en    (a0_zero_en),
        .ras_pop_ok    (ras_pop_ok),
        .done          (zcmp_done)
    );

    // -------------------------------------------------------------------------
    // Formal Safety Assertions
    // -------------------------------------------------------------------------
`ifdef FORMAL
    wire [32:0] span_sum = {1'b0, op_a} + {17'd0, op_b[15:0]};
    wire [32:0] span_lim = {1'b0, op_c};

    always @(posedge clk) begin
        // A. 33-bit carry-safe FMX_BCHK_SPAN (alu_op == 5'd26) never passes
        //    when ({1'b0, op_a} + {17'd0, op_b[15:0]}) > {1'b0, op_c}.
        if (alu_op == 5'd26 && span_sum > span_lim) begin
            assert (bchk_fault == 1'b1);
        end

        // B. fmx_v2_csr_epoch invariants:
        //    1. trap_taken strictly beats csr_wr_en (mepc receives trap_pc, not csr_wdata).
        if (f_past_valid && $past(rst_n) && $past(trap_taken && csr_wr_en && csr_addr == 12'h341)) begin
            assert (mepc_out == $past(trap_pc));
        end
        //    2. eprev_done never fires when in_flight_mem == 1.
        if (rst_n && in_flight_mem) begin
            assert (eprev_done == 1'b0);
        end
        //    3. active_epoch never becomes 16'd0.
        if (rst_n) begin
            assert (active_epoch != 16'd0);
        end

        // C. fmx_v2_zcmp_fsm invariants:
        //    1. sp_commit_en never fires when fault_or_irq == 1.
        if (rst_n && fault_or_irq) begin
            assert (sp_commit_en == 1'b0);
        end
        //    2. ras_pop_ok never fires when fault_or_irq == 1.
        if (rst_n && fault_or_irq) begin
            assert (ras_pop_ok == 1'b0);
        end
    end
`endif

endmodule
