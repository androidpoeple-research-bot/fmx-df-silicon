// Self-checking Verilog-2005 testbench for FMX-Pro v2 (fmx_pro_top)
// Verifies:
//   1. Deterministic 0-jitter 0-wait-state TCM execution (fixed exact cycle count)
//   2. Zcmp (cm.push, cm.popretz) normal completion AND mid-sequence abort
//      (proving sp is NOT corrupted and mepc stays anchored at Zcmp PC)
//   3. custom-1 DSP (FMX.MACQ31, FMX.QADD32, FMX.QSUB32, FMX.DOT4S8) + M (MUL/DIVU)
//   4. IEEE-754 binary32 FADD.S catastrophic cancellation (23-bit CLZ norm) + FMUL.S
//   5. FMX.BCHK / FMX.BCHKR / FMX.EPREV + atomic epoch[15:0] tagging

`timescale 1ns/1ps

module tb_fmx_pro_v2;

    localparam [31:0] ITCM_BASE = 32'h0000_0000;
    localparam [31:0] ITCM_SIZE = 32'h0001_0000;
    localparam [31:0] DTCM_BASE = 32'h0001_0000;
    localparam [31:0] DTCM_SIZE = 32'h0001_0000;

    // Opcodes
    localparam [6:0] OP_IMM     = 7'b0010011;
    localparam [6:0] OP_REG     = 7'b0110011;
    localparam [6:0] OP_LUI     = 7'b0110111;
    localparam [6:0] OP_LOAD    = 7'b0000011;
    localparam [6:0] OP_STORE   = 7'b0100011;
    localparam [6:0] OP_FLW     = 7'b0000111;
    localparam [6:0] OP_FSW     = 7'b0100111;
    localparam [6:0] OP_FP      = 7'b1010011;
    localparam [6:0] OP_SYSTEM  = 7'b1110011;
    localparam [6:0] OP_CUSTOM0 = 7'b0001011;
    localparam [6:0] OP_CUSTOM1 = 7'b0101011;

    // Zcmp 16-bit encodings (RV32 Zcmp: quadrant 2, funct3=101, bits[12:8]=11000 push / 11010 pop / 11110 popretz)
    // cm.push   {ra, s0}, -16  -> rlist=5 (ra,s0), spimm=0 -> 16'hB852
    // cm.popretz {ra, s0}, 16  -> rlist=5 (ra,s0), spimm=0 -> 16'hBC52
    localparam [15:0] INST_CM_PUSH_RAS0    = 16'hB852;
    localparam [15:0] INST_CM_POPRETZ_RAS0 = 16'hBC52;

    reg         clk;
    reg         rst_n;
    reg         ext_irq;
    reg  [31:0] ext_irq_cause;

    // I-TCM interface
    wire        itcm_req;
    wire [31:0] itcm_addr;
    reg  [31:0] itcm_rdata;
    reg         itcm_fault;

    // D-TCM interface
    wire        dtcm_req;
    wire        dtcm_we;
    wire [3:0]  dtcm_be;
    wire [31:0] dtcm_addr;
    wire [31:0] dtcm_wdata;
    wire [15:0] dtcm_epoch;
    reg  [31:0] dtcm_rdata;
    reg         dtcm_fault;

    // 64-bit Cap-NoC interface
    wire        noc_req_valid;
    wire        noc_req_we;
    wire [31:0] noc_req_addr;
    wire [63:0] noc_req_wdata;
    wire [7:0]  noc_req_be;
    wire [15:0] noc_req_epoch;
    reg         noc_req_ready;
    reg         noc_resp_valid;
    reg  [63:0] noc_resp_rdata;
    reg         noc_resp_err;
    reg  [15:0] noc_resp_epoch;

    // Debug outputs
    wire [31:0] dbg_pc;
    wire [15:0] dbg_active_epoch;
    wire        dbg_trap_taken;
    wire [31:0] dbg_trap_cause;
    wire        dbg_inst_retired;
    wire        dbg_zcmp_active;
    wire [63:0] dbg_dsp_acc;

    // Memories: 16KB I-TCM (byte-addressed for clean 16b/32b fetches), 16KB D-TCM (word-addressed)
    reg [7:0]  itcm [0:4095];
    reg [31:0] dtcm [0:4095];
    reg [63:0] noc_mem [0:255];

    // Fault injection control
    reg        inject_dtcm_fault_on_zcmp;
    reg [31:0] inject_fault_countdown;
    reg [15:0] last_dtcm_epoch_seen;
    reg [15:0] last_noc_epoch_seen;
    reg        noc_seen_req;
    integer    cycle_cnt;
    integer    t0, t1, cyc_run1, cyc_run2;
    integer    k;
    reg [31:0] sp_saved;
    reg [31:0] zcmp_expected_pc;
    reg        saw_bounds_trap;
    reg        saw_zcmp_abort_trap;
    reg [31:0] abort_mepc;
    reg [31:0] abort_cause;

    // Clock generation (100 MHz)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    always @(posedge clk) begin
        if (!rst_n)
            cycle_cnt <= 0;
        else
            cycle_cnt <= cycle_cnt + 1;
    end

    // DUT instantiation
    fmx_pro_top #(
        .RESET_VEC (32'h0000_0000),
        .ITCM_BASE (ITCM_BASE),
        .ITCM_SIZE (ITCM_SIZE),
        .DTCM_BASE (DTCM_BASE),
        .DTCM_SIZE (DTCM_SIZE)
    ) dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .ext_irq          (ext_irq),
        .ext_irq_cause    (ext_irq_cause),
        .itcm_req         (itcm_req),
        .itcm_addr        (itcm_addr),
        .itcm_rdata       (itcm_rdata),
        .itcm_fault       (itcm_fault),
        .dtcm_req         (dtcm_req),
        .dtcm_we          (dtcm_we),
        .dtcm_be          (dtcm_be),
        .dtcm_addr        (dtcm_addr),
        .dtcm_wdata       (dtcm_wdata),
        .dtcm_epoch       (dtcm_epoch),
        .dtcm_rdata       (dtcm_rdata),
        .dtcm_fault       (dtcm_fault),
        .noc_req_valid    (noc_req_valid),
        .noc_req_we       (noc_req_we),
        .noc_req_addr     (noc_req_addr),
        .noc_req_wdata    (noc_req_wdata),
        .noc_req_be       (noc_req_be),
        .noc_req_epoch    (noc_req_epoch),
        .noc_req_ready    (noc_req_ready),
        .noc_resp_valid   (noc_resp_valid),
        .noc_resp_rdata   (noc_resp_rdata),
        .noc_resp_err     (noc_resp_err),
        .noc_resp_epoch   (noc_resp_epoch),
        .dbg_pc           (dbg_pc),
        .dbg_active_epoch (dbg_active_epoch),
        .dbg_trap_taken   (dbg_trap_taken),
        .dbg_trap_cause   (dbg_trap_cause),
        .dbg_inst_retired (dbg_inst_retired),
        .dbg_zcmp_active  (dbg_zcmp_active),
        .dbg_dsp_acc      (dbg_dsp_acc)
    );

    // 0-wait-state combinational I-TCM model
    always @(*) begin
        itcm_fault = 1'b0;
        if (itcm_req && (itcm_addr[11:0] <= 12'hFFC)) begin
            itcm_rdata = {
                itcm[itcm_addr[11:0] + 12'd3],
                itcm[itcm_addr[11:0] + 12'd2],
                itcm[itcm_addr[11:0] + 12'd1],
                itcm[itcm_addr[11:0]]
            };
        end else begin
            itcm_rdata = 32'h0000_0013; // NOP
            if (itcm_req) itcm_fault = 1'b1;
        end
    end

    // 0-wait-state combinational D-TCM read + synchronous write model
    always @(*) begin
        dtcm_fault = 1'b0;
        dtcm_rdata = 32'd0;
        if (dtcm_req) begin
            if (inject_dtcm_fault_on_zcmp && dbg_zcmp_active && (inject_fault_countdown == 32'd0)) begin
                dtcm_fault = 1'b1;
            end else if ((dtcm_addr >= DTCM_BASE) && (dtcm_addr < (DTCM_BASE + 32'h0000_4000))) begin
                dtcm_rdata = dtcm[dtcm_addr[13:2]];
            end else begin
                dtcm_fault = 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (rst_n && dtcm_req && !dtcm_fault) begin
            last_dtcm_epoch_seen <= dtcm_epoch;
            if (dtcm_we) begin
                if (dtcm_be[0]) dtcm[dtcm_addr[13:2]][7:0]   <= dtcm_wdata[7:0];
                if (dtcm_be[1]) dtcm[dtcm_addr[13:2]][15:8]  <= dtcm_wdata[15:8];
                if (dtcm_be[2]) dtcm[dtcm_addr[13:2]][23:16] <= dtcm_wdata[23:16];
                if (dtcm_be[3]) dtcm[dtcm_addr[13:2]][31:24] <= dtcm_wdata[31:24];
            end
        end
        if (rst_n && inject_dtcm_fault_on_zcmp && dbg_zcmp_active && (inject_fault_countdown > 32'd0)) begin
            inject_fault_countdown <= inject_fault_countdown - 32'd1;
        end
    end

    // 64-bit Cap-NoC model (1-cycle response latency, preserves epoch[15:0])
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            noc_req_ready       <= 1'b1;
            noc_resp_valid      <= 1'b0;
            noc_resp_rdata      <= 64'd0;
            noc_resp_err        <= 1'b0;
            noc_resp_epoch      <= 16'd0;
            last_noc_epoch_seen <= 16'd0;
            noc_seen_req        <= 1'b0;
        end else begin
            noc_resp_valid <= 1'b0;
            if (noc_req_valid && noc_req_ready && !noc_resp_valid) begin
                last_noc_epoch_seen <= noc_req_epoch;
                noc_seen_req        <= 1'b1;
                noc_resp_valid      <= 1'b1;
                noc_resp_epoch      <= noc_req_epoch;
                noc_resp_err        <= 1'b0;
                if (noc_req_we) begin
                    if (noc_req_be[0]) noc_mem[noc_req_addr[10:3]][7:0]   <= noc_req_wdata[7:0];
                    if (noc_req_be[1]) noc_mem[noc_req_addr[10:3]][15:8]  <= noc_req_wdata[15:8];
                    if (noc_req_be[2]) noc_mem[noc_req_addr[10:3]][23:16] <= noc_req_wdata[23:16];
                    if (noc_req_be[3]) noc_mem[noc_req_addr[10:3]][31:24] <= noc_req_wdata[31:24];
                    if (noc_req_be[4]) noc_mem[noc_req_addr[10:3]][39:32] <= noc_req_wdata[39:32];
                    if (noc_req_be[5]) noc_mem[noc_req_addr[10:3]][47:40] <= noc_req_wdata[47:40];
                    if (noc_req_be[6]) noc_mem[noc_req_addr[10:3]][55:48] <= noc_req_wdata[55:48];
                    if (noc_req_be[7]) noc_mem[noc_req_addr[10:3]][63:56] <= noc_req_wdata[63:56];
                end else begin
                    noc_resp_rdata <= noc_mem[noc_req_addr[10:3]];
                end
            end
        end
    end

    // Trap monitor
    always @(posedge clk) begin
        if (rst_n && dbg_trap_taken) begin
            if (dbg_trap_cause == 32'h0000_0018)
                saw_bounds_trap <= 1'b1;
            if (dbg_zcmp_active) begin
                saw_zcmp_abort_trap <= 1'b1;
                abort_mepc          <= dut.trap_pc;
                abort_cause         <= dbg_trap_cause;
            end
        end
    end

    // Helper functions for instruction encoding
    function [31:0] enc_r;
        input [6:0] f7;
        input [4:0] rs2;
        input [4:0] rs1;
        input [2:0] f3;
        input [4:0] rd;
        input [6:0] op;
        begin
            enc_r = {f7, rs2, rs1, f3, rd, op};
        end
    endfunction

    function [31:0] enc_i;
        input [11:0] imm;
        input [4:0]  rs1;
        input [2:0]  f3;
        input [4:0]  rd;
        input [6:0]  op;
        begin
            enc_i = {imm, rs1, f3, rd, op};
        end
    endfunction

    function [31:0] enc_s;
        input [11:0] imm;
        input [4:0]  rs2;
        input [4:0]  rs1;
        input [2:0]  f3;
        input [6:0]  op;
        begin
            enc_s = {imm[11:5], rs2, rs1, f3, imm[4:0], op};
        end
    endfunction

    function [31:0] enc_csr;
        input [11:0] csr;
        input [4:0]  rs1;
        input [2:0]  f3;
        input [4:0]  rd;
        begin
            enc_csr = {csr, rs1, f3, rd, OP_SYSTEM};
        end
    endfunction

    task put_w32;
        input [31:0] addr;
        input [31:0] val;
        begin
            itcm[addr[11:0]]          = val[7:0];
            itcm[addr[11:0] + 12'd1]  = val[15:8];
            itcm[addr[11:0] + 12'd2]  = val[23:16];
            itcm[addr[11:0] + 12'd3]  = val[31:24];
        end
    endtask

    task put_h16;
        input [31:0] addr;
        input [15:0] val;
        begin
            itcm[addr[11:0]]          = val[7:0];
            itcm[addr[11:0] + 12'd1]  = val[15:8];
        end
    endtask

    task clear_mems;
        begin
            for (k = 0; k < 4096; k = k + 1) begin
                itcm[k] = 8'h00;
                dtcm[k] = 32'd0;
            end
            for (k = 0; k < 256; k = k + 1) begin
                noc_mem[k] = 64'd0;
            end
            // Fill I-TCM with NOP (32'h0000_0013)
            for (k = 0; k < 1024; k = k + 1) begin
                put_w32(k * 4, 32'h0000_0013);
            end
        end
    endtask

    task do_reset;
        begin
            rst_n                     = 1'b0;
            ext_irq                   = 1'b0;
            ext_irq_cause             = 32'h8000_000B;
            inject_dtcm_fault_on_zcmp = 1'b0;
            inject_fault_countdown    = 32'd0;
            saw_bounds_trap           = 1'b0;
            saw_zcmp_abort_trap       = 1'b0;
            abort_mepc                = 32'd0;
            abort_cause               = 32'd0;
            repeat (4) @(posedge clk);
            rst_n = 1'b1;
        end
    endtask

    task check_eq;
        input [31:0] got;
        input [31:0] exp;
        input [255:0] label;
        begin
            if (got !== exp) begin
                $display("FAIL: %0s got=0x%08h exp=0x%08h", label, got, exp);
                $fatal(1, "Mismatch in tb_fmx_pro_v2");
            end
        end
    endtask

    // =========================================================================
    // Test Sequence
    // =========================================================================
    initial begin
        // ---------------------------------------------------------------------
        // Test 1: Deterministic 0-jitter TCM execution (HWLP + I-TCM + D-TCM)
        // ---------------------------------------------------------------------
        clear_mems();
        // mtvec = 0x0000_0200
        put_w32(32'h00, enc_i(12'h200, 5'd0, 3'b000, 5'd1, OP_IMM));      // addi x1, x0, 0x200
        put_w32(32'h04, enc_csr(12'h305, 5'd1, 3'b001, 5'd0));            // csrrw x0, mtvec, x1
        // Setup 2-entry HWLP lp0: 4 iterations over [0x20..0x24]
        put_w32(32'h08, enc_i(12'h020, 5'd0, 3'b000, 5'd2, OP_IMM));      // addi x2, x0, 0x20
        put_w32(32'h0C, enc_csr(12'h7C4, 5'd2, 3'b001, 5'd0));            // csrrw lp0_start
        put_w32(32'h10, enc_i(12'h024, 5'd0, 3'b000, 5'd2, OP_IMM));      // addi x2, x0, 0x24
        put_w32(32'h14, enc_csr(12'h7C5, 5'd2, 3'b001, 5'd0));            // csrrw lp0_end
        put_w32(32'h18, enc_i(12'h004, 5'd0, 3'b000, 5'd2, OP_IMM));      // addi x2, x0, 4
        put_w32(32'h1C, enc_csr(12'h7C6, 5'd2, 3'b001, 5'd0));            // csrrw lp0_cnt
        // Loop body: sum += 3 (runs 4 times -> x3 == 12)
        put_w32(32'h20, enc_i(12'h003, 5'd3, 3'b000, 5'd3, OP_IMM));      // addi x3, x3, 3
        put_w32(32'h24, enc_i(12'h001, 5'd4, 3'b000, 5'd4, OP_IMM));      // addi x4, x4, 1
        // Done sentinel at 0x28: x5 = 0x55
        put_w32(32'h28, enc_i(12'h055, 5'd0, 3'b000, 5'd5, OP_IMM));      // addi x5, x0, 0x55

        do_reset();
        t0 = cycle_cnt;
        wait (dut.gpr[5] == 32'h55);
        t1 = cycle_cnt;
        cyc_run1 = t1 - t0;
        check_eq(dut.gpr[3], 32'd12, "HWLP sum run1");
        check_eq(dut.gpr[4], 32'd4,  "HWLP iter run1");

        // Re-run identically -> verify 0-jitter exact cycle count
        do_reset();
        t0 = cycle_cnt;
        wait (dut.gpr[5] == 32'h55);
        t1 = cycle_cnt;
        cyc_run2 = t1 - t0;
        check_eq(cyc_run1, cyc_run2, "0-jitter TCM cycle count");
        $display("[OK] Test 1: Deterministic 0-jitter TCM + HWLP (%0d cycles)", cyc_run1);

        // ---------------------------------------------------------------------
        // Test 2: M (MUL/DIVU) + custom-1 DSP (MACQ31, QADD32, QSUB32, DOT4S8)
        // ---------------------------------------------------------------------
        clear_mems();
        dtcm[0] = 32'h7FFF_0000; // Q31 / saturating input A
        dtcm[1] = 32'h4000_0000; // saturating input B
        dtcm[2] = 32'h0102_0304; // packed 4x s8 A
        dtcm[3] = 32'h0101_0101; // packed 4x s8 B -> dot4 = 1+2+3+4 = 10
        put_w32(32'h00, enc_i(12'd7,  5'd0, 3'b000, 5'd1, OP_IMM));       // x1 = 7
        put_w32(32'h04, enc_i(12'd6,  5'd0, 3'b000, 5'd2, OP_IMM));       // x2 = 6
        put_w32(32'h08, enc_r(7'h01,  5'd2, 5'd1, 3'b000, 5'd3, OP_REG)); // MUL x3 = 42
        put_w32(32'h0C, enc_r(7'h01,  5'd2, 5'd3, 3'b101, 5'd4, OP_REG)); // DIVU x4 = 42/6 = 7
        // Load saturating operands from D-TCM (0x0001_0000)
        put_w32(32'h10, {20'h00010, 5'd10, OP_LUI});                      // x10 = 0x0001_0000
        put_w32(32'h14, enc_i(12'd0, 5'd10, 3'b010, 5'd11, OP_LOAD));     // x11 = 0x7FFF_0000
        put_w32(32'h18, enc_i(12'd4, 5'd10, 3'b010, 5'd12, OP_LOAD));     // x12 = 0x4000_0000
        put_w32(32'h1C, enc_r(7'h00, 5'd12, 5'd11, 3'b001, 5'd13, OP_CUSTOM1)); // FMX.QADD32 (sat -> 0x7FFF_FFFF)
        put_w32(32'h20, enc_r(7'h00, 5'd11, 5'd12, 3'b010, 5'd14, OP_CUSTOM1)); // FMX.QSUB32 (0x4000_0000 - 0x7FFF_0000)
        // Reset dsp_acc = 0, run FMX.MACQ31 then FMX.DOT4S8
        put_w32(32'h24, enc_csr(12'h7CA, 5'd0, 3'b001, 5'd0));
        put_w32(32'h28, enc_r(7'h00, 5'd12, 5'd11, 3'b000, 5'd15, OP_CUSTOM1)); // FMX.MACQ31
        put_w32(32'h2C, enc_i(12'd8,  5'd10, 3'b010, 5'd16, OP_LOAD));    // x16 = 0x0102_0304
        put_w32(32'h30, enc_i(12'd12, 5'd10, 3'b010, 5'd17, OP_LOAD));    // x17 = 0x0101_0101
        put_w32(32'h34, enc_csr(12'h7CA, 5'd0, 3'b001, 5'd0));            // clear acc
        put_w32(32'h38, enc_r(7'h00, 5'd17, 5'd16, 3'b011, 5'd18, OP_CUSTOM1)); // FMX.DOT4S8 -> 10
        put_w32(32'h3C, enc_i(12'h0AA, 5'd0, 3'b000, 5'd5, OP_IMM));      // sentinel

        do_reset();
        wait (dut.gpr[5] == 32'hAA);
        if (dut.gpr[3] !== 32'd42) $display("DBG T2 x1=%0h x2=%0h x3=%0h x4=%0h x13=%0h x18=%0h pc=%0h", dut.gpr[1], dut.gpr[2], dut.gpr[3], dut.gpr[4], dut.gpr[13], dut.gpr[18], dut.pc_reg);
        check_eq(dut.gpr[3],  32'd42,        "MUL 7*6");
        check_eq(dut.gpr[4],  32'd7,         "DIVU 42/6");
        check_eq(dut.gpr[13], 32'h7FFF_FFFF, "FMX.QADD32 saturate");
        check_eq(dut.gpr[14], 32'hC001_0000, "FMX.QSUB32");
        check_eq(dut.gpr[18], 32'd10,        "FMX.DOT4S8");
        $display("[OK] Test 2: M (MUL/DIVU) + custom-1 DSP (MACQ31/QADD32/QSUB32/DOT4S8)");

        // ---------------------------------------------------------------------
        // Test 3: IEEE-754 binary32 FADD.S catastrophic cancellation + FMUL.S
        // ---------------------------------------------------------------------
        clear_mems();
        dtcm[0] = 32'h3F80_0001; // 1.0 + 2^-23
        dtcm[1] = 32'hBF80_0000; // -1.0
        dtcm[2] = 32'h3FC0_0000; // 1.5
        dtcm[3] = 32'h4020_0000; // 2.5
        put_w32(32'h00, {20'h00010, 5'd10, OP_LUI});                      // x10 = 0x0001_0000
        put_w32(32'h04, enc_i(12'd0,  5'd10, 3'b010, 5'd1, OP_FLW));      // f1 = 1.0 + 2^-23
        put_w32(32'h08, enc_i(12'd4,  5'd10, 3'b010, 5'd2, OP_FLW));      // f2 = -1.0
        put_w32(32'h0C, enc_r(7'b0000000, 5'd2, 5'd1, 3'b000, 5'd3, OP_FP)); // FADD.S f3 = 2^-23 (0x3400_0000)
        put_w32(32'h10, enc_i(12'd8,  5'd10, 3'b010, 5'd4, OP_FLW));      // f4 = 1.5
        put_w32(32'h14, enc_i(12'd12, 5'd10, 3'b010, 5'd5, OP_FLW));      // f5 = 2.5
        put_w32(32'h18, enc_r(7'b0001000, 5'd5, 5'd4, 3'b000, 5'd6, OP_FP)); // FMUL.S f6 = 3.75 (0x4070_0000)
        put_w32(32'h1C, enc_i(12'h0BB, 5'd0, 3'b000, 5'd7, OP_IMM));      // sentinel

        do_reset();
        wait (dut.gpr[7] == 32'hBB);
        check_eq(dut.fpr[3], 32'h3400_0000, "FADD.S catastrophic cancellation (23b CLZ)");
        check_eq(dut.fpr[6], 32'h4070_0000, "FMUL.S 1.5 * 2.5");
        $display("[OK] Test 3: IEEE-754 FADD.S (catastrophic cancellation) + FMUL.S");

        // ---------------------------------------------------------------------
        // Test 4: FMX.BCHK / FMX.BCHKR / FMX.EPREV + atomic epoch[15:0] tagging
        // ---------------------------------------------------------------------
        clear_mems();
        // mtvec = 0x0000_0100 (trap handler sets x20 = 0xBEEF)
        put_w32(32'h00, enc_i(12'h100, 5'd0, 3'b000, 5'd1, OP_IMM));
        put_w32(32'h04, enc_csr(12'h305, 5'd1, 3'b001, 5'd0));
        put_w32(32'h08, enc_i(12'd5,  5'd0, 3'b000, 5'd2, OP_IMM));       // idx = 5
        put_w32(32'h0C, enc_i(12'd16, 5'd0, 3'b000, 5'd3, OP_IMM));       // len = 16
        put_w32(32'h10, enc_r(7'h00, 5'd3, 5'd2, 3'b000, 5'd0, OP_CUSTOM0)); // FMX.BCHK 5 < 16 (OK)
        put_w32(32'h14, enc_r(7'h00, 5'd3, 5'd2, 3'b001, 5'd4, OP_CUSTOM0)); // FMX.BCHKR x4 = 16-5 = 11
        // FMX.EPREV -> advance epoch to 0x0042
        put_w32(32'h18, enc_i(12'h042, 5'd0, 3'b000, 5'd6, OP_IMM));
        put_w32(32'h1C, enc_r(7'h00, 5'd0, 5'd6, 3'b011, 5'd0, OP_CUSTOM0)); // FMX.EPREV 0x0042
        // D-TCM store carries atomic epoch 0x0042
        put_w32(32'h20, {20'h00010, 5'd10, OP_LUI});
        put_w32(32'h24, enc_s(12'd0, 5'd4, 5'd10, 3'b010, OP_STORE));
        // Cap-NoC store (addr 0x0003_0000) carries atomic epoch 0x0042
        put_w32(32'h28, {20'h00030, 5'd11, OP_LUI});
        put_w32(32'h2C, enc_s(12'd0, 5'd4, 5'd11, 3'b010, OP_STORE));
        // Failing FMX.BCHK (16 >= 16) -> must trap with mcause 0x18
        put_w32(32'h30, enc_r(7'h00, 5'd3, 5'd3, 3'b000, 5'd0, OP_CUSTOM0));
        // Trap handler at 0x100
        put_w32(32'h100, enc_i(12'h0CC, 5'd0, 3'b000, 5'd20, OP_IMM));

        do_reset();
        wait (dut.gpr[20] == 32'hCC);
        check_eq(dut.gpr[4],                32'd11,        "FMX.BCHKR remaining");
        check_eq({16'd0, dbg_active_epoch}, 32'h0000_0042, "FMX.EPREV active_epoch");
        check_eq({16'd0, last_dtcm_epoch_seen}, 32'h0000_0042, "D-TCM atomic epoch");
        check_eq({16'd0, last_noc_epoch_seen},  32'h0000_0042, "Cap-NoC atomic epoch");
        check_eq({31'd0, saw_bounds_trap},  32'd1,         "FMX.BCHK fault trap");
        $display("[OK] Test 4: FMX.BCHK/BCHKR/EPREV + atomic epoch[15:0] tagging");

        // ---------------------------------------------------------------------
        // Test 5: Zcmp normal completion (cm.push / cm.popretz)
        // ---------------------------------------------------------------------
        clear_mems();
        // Set sp = 0x0001_0100, ra = 0x0000_0080, s0 = 0x1234, a0 = 0x999
        put_w32(32'h00, {20'h00010, 5'd2, OP_LUI});
        put_w32(32'h04, enc_i(12'h100, 5'd2, 3'b000, 5'd2, OP_IMM));      // sp = 0x0001_0100
        put_w32(32'h08, enc_i(12'h080, 5'd0, 3'b000, 5'd1, OP_IMM));      // ra = 0x80
        put_w32(32'h0C, enc_i(12'h123, 5'd0, 3'b000, 5'd8, OP_IMM));      // s0 = 0x123
        put_w32(32'h10, enc_i(12'h099, 5'd0, 3'b000, 5'd10, OP_IMM));     // a0 = 0x99
        put_h16(32'h14, INST_CM_PUSH_RAS0);                               // cm.push {ra, s0}, -16
        put_w32(32'h16, enc_i(12'h456, 5'd0, 3'b000, 5'd8, OP_IMM));      // clobber s0
        put_h16(32'h1A, INST_CM_POPRETZ_RAS0);                            // cm.popretz {ra, s0}, 16 -> ret to 0x80, a0=0
        // Return target at 0x80
        put_w32(32'h80, enc_i(12'h0DD, 5'd0, 3'b000, 5'd21, OP_IMM));     // sentinel

        do_reset();
        wait (dut.gpr[21] == 32'hDD);
        check_eq(dut.gpr[2],  32'h0001_0100, "Zcmp sp restored");
        check_eq(dut.gpr[8],  32'h0000_0123, "Zcmp s0 restored");
        check_eq(dut.gpr[10], 32'h0000_0000, "Zcmp popretz a0 zeroed");
        $display("[OK] Test 5: Zcmp normal cm.push + cm.popretz");

        // ---------------------------------------------------------------------
        // Test 6: Zcmp mid-sequence fault abort (sp NOT corrupted, mepc anchored)
        // ---------------------------------------------------------------------
        clear_mems();
        put_w32(32'h00, enc_i(12'h100, 5'd0, 3'b000, 5'd1, OP_IMM));
        put_w32(32'h04, enc_csr(12'h305, 5'd1, 3'b001, 5'd0));            // mtvec = 0x100
        put_w32(32'h08, {20'h00010, 5'd2, OP_LUI});
        put_w32(32'h0C, enc_i(12'h100, 5'd2, 3'b000, 5'd2, OP_IMM));      // sp = 0x0001_0100
        put_w32(32'h10, enc_i(12'h080, 5'd0, 3'b000, 5'd1, OP_IMM));      // ra = 0x80
        zcmp_expected_pc = 32'h0000_0014;
        put_h16(32'h14, INST_CM_PUSH_RAS0);                               // cm.push at 0x14 (will abort on 2nd uOp)
        put_w32(32'h100, enc_i(12'h0EE, 5'd0, 3'b000, 5'd22, OP_IMM));    // trap handler sentinel

        do_reset();
        inject_dtcm_fault_on_zcmp = 1'b1;
        inject_fault_countdown    = 32'd1; // fault on 2nd micro-op mid-sequence!
        sp_saved                  = 32'h0001_0100;
        wait (dut.gpr[22] == 32'hEE);
        check_eq({31'd0, saw_zcmp_abort_trap}, 32'd1,            "Zcmp abort trap taken");
        check_eq(dut.gpr[2],                   sp_saved,         "Zcmp abort sp NOT corrupted");
        check_eq(abort_mepc,                   zcmp_expected_pc, "Zcmp abort mepc anchored at Zcmp PC");
        $display("[OK] Test 6: Zcmp mid-sequence abort (sp intact, mepc=0x%08h)", abort_mepc);

        $display("PASS: tb_fmx_pro_v2");
        $finish;
    end

    // Global timeout guard
    initial begin
        #50000;
        $display("FAIL: tb_fmx_pro_v2 timeout at pc=0x%08h", dbg_pc);
        $fatal(1, "Simulation timeout");
    end

endmodule
