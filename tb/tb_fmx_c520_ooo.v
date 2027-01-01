`timescale 1ns/1ps
// Self-checking strict Verilog-2005 testbench for FMX-C520 True Out-of-Order Core
// Covers 5 tests:
//   1. True Out-of-Order Execution (4-cycle stalled LW + younger independent ALU -> ooo_issue_cnt > 0)
//   2. WAR/WAW Hazard Elimination via Register Renaming (back-to-back writes/reads to x5)
//   3. Branch Mispredict Speculative Flush & RAT/Freelist Recovery (40+ instructions, zero leaks)
//   4. Precise FMX.BCHK Exception (mcause=0x18, younger stores squashed, MRET recovery)
//   5. Atomic FMX.EPREV Epoch Tagging (subsequent committed stores carry new active_epoch)

module tb_fmx_c520_ooo;

    reg         clk;
    reg         rst_n;

    wire        imem_req_valid;
    wire [31:0] imem_req_addr;
    reg         imem_req_ready;
    reg  [31:0] imem_rdata0;
    reg  [31:0] imem_rdata1;
    reg         imem_rvalid;
    reg         imem_err;

    wire        dmem_req_valid;
    wire        dmem_req_we;
    wire [31:0] dmem_req_addr;
    wire [31:0] dmem_req_wdata;
    wire [3:0]  dmem_req_wmask;
    wire [15:0] dmem_req_epoch;
    wire [3:0]  dmem_req_cap_id;
    reg         dmem_req_ready;
    reg  [31:0] dmem_rdata;
    reg         dmem_rvalid;
    reg         dmem_err;

    reg         ext_in_flight_mem;
    reg         irq_ext;

    wire [31:0] cur_pc;
    wire [15:0] active_epoch;
    wire        trap_out;
    wire [31:0] retired_cnt;
    wire [31:0] ooo_issue_cnt;
    wire [31:0] dual_commit_cnt;
    wire [31:0] mispredict_cnt;
    wire [31:0] cycle_cnt;

    fmx_c520_ooo_top #(
        .RESET_PC          (32'h0000_0000),
        .USE_INTERNAL_SRAM (0)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .imem_req_valid    (imem_req_valid),
        .imem_req_addr     (imem_req_addr),
        .imem_req_ready    (imem_req_ready),
        .imem_rdata0       (imem_rdata0),
        .imem_rdata1       (imem_rdata1),
        .imem_rvalid       (imem_rvalid),
        .imem_err          (imem_err),
        .dmem_req_valid    (dmem_req_valid),
        .dmem_req_we       (dmem_req_we),
        .dmem_req_addr     (dmem_req_addr),
        .dmem_req_wdata    (dmem_req_wdata),
        .dmem_req_wmask    (dmem_req_wmask),
        .dmem_req_epoch    (dmem_req_epoch),
        .dmem_req_cap_id   (dmem_req_cap_id),
        .dmem_req_ready    (dmem_req_ready),
        .dmem_rdata        (dmem_rdata),
        .dmem_rvalid       (dmem_rvalid),
        .dmem_err          (dmem_err),
        .ext_in_flight_mem (ext_in_flight_mem),
        .irq_ext           (irq_ext),
        .cur_pc            (cur_pc),
        .active_epoch      (active_epoch),
        .trap_out          (trap_out),
        .retired_cnt       (retired_cnt),
        .ooo_issue_cnt     (ooo_issue_cnt),
        .dual_commit_cnt   (dual_commit_cnt),
        .mispredict_cnt    (mispredict_cnt),
        .cycle_cnt         (cycle_cnt)
    );

    // 10ns clock
    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // Instruction & Data Memory models
    reg [31:0] imem [0:511];
    reg [31:0] dmem [0:511];
    reg [15:0] dmem_last_epoch [0:511];
    integer    dmem_stall_cycles;
    reg        ld_pending;
    reg [31:0] ld_pending_addr;
    integer    ld_cnt;
    integer    trap_seen;
    reg [31:0] store_log_addr  [0:31];
    reg [31:0] store_log_data  [0:31];
    reg [15:0] store_log_epoch [0:31];
    integer    store_log_cnt;

    // 1-cycle synchronous I-SRAM model
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            imem_rvalid <= 1'b0;
            imem_rdata0 <= 32'h0000_0013;
            imem_rdata1 <= 32'h0000_0013;
        end else begin
            imem_rvalid <= imem_req_valid && imem_req_ready;
            if (imem_req_valid && imem_req_ready) begin
                imem_rdata0 <= imem[imem_req_addr[10:2]];
                imem_rdata1 <= imem[imem_req_addr[10:2] + 9'd1];
            end
        end
    end

    // Configurable multi-cycle D-SRAM model (for Test 1 load stall)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dmem_rvalid   <= 1'b0;
            dmem_rdata    <= 32'd0;
            ld_pending    <= 1'b0;
            ld_cnt        <= 0;
            store_log_cnt <= 0;
            trap_seen     <= 0;
        end else begin
            dmem_rvalid <= 1'b0;
            if (trap_out) trap_seen <= trap_seen + 1;

            if (dmem_req_valid && dmem_req_ready) begin
                if (dmem_req_we) begin
                    if (dmem_req_wmask[0]) dmem[dmem_req_addr[10:2]][7:0]   <= dmem_req_wdata[7:0];
                    if (dmem_req_wmask[1]) dmem[dmem_req_addr[10:2]][15:8]  <= dmem_req_wdata[15:8];
                    if (dmem_req_wmask[2]) dmem[dmem_req_addr[10:2]][23:16] <= dmem_req_wdata[23:16];
                    if (dmem_req_wmask[3]) dmem[dmem_req_addr[10:2]][31:24] <= dmem_req_wdata[31:24];
                    dmem_last_epoch[dmem_req_addr[10:2]] <= dmem_req_epoch;
                    if (store_log_cnt < 32) begin
                        store_log_addr[store_log_cnt]  <= dmem_req_addr;
                        store_log_data[store_log_cnt]  <= dmem_req_wdata;
                        store_log_epoch[store_log_cnt] <= dmem_req_epoch;
                        store_log_cnt <= store_log_cnt + 1;
                    end
                end else begin
                    if (dmem_stall_cycles == 0) begin
                        dmem_rvalid <= 1'b1;
                        dmem_rdata  <= dmem[dmem_req_addr[10:2]];
                    end else begin
                        ld_pending      <= 1'b1;
                        ld_pending_addr <= dmem_req_addr;
                        ld_cnt          <= dmem_stall_cycles;
                    end
                end
            end

            if (ld_pending) begin
                if (ld_cnt <= 1) begin
                    ld_pending  <= 1'b0;
                    dmem_rvalid <= 1'b1;
                    dmem_rdata  <= dmem[ld_pending_addr[10:2]];
                end else begin
                    ld_cnt <= ld_cnt - 1;
                end
            end
        end
    end

    // RV32I / custom-0 encoder helper functions
    function [31:0] enc_addi;
        input [4:0]  rd;
        input [4:0]  rs1;
        input [11:0] imm;
        begin
            enc_addi = {imm, rs1, 3'b000, rd, 7'b0010011};
        end
    endfunction

    function [31:0] enc_add;
        input [4:0] rd;
        input [4:0] rs1;
        input [4:0] rs2;
        begin
            enc_add = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b0110011};
        end
    endfunction

    function [31:0] enc_lw;
        input [4:0]  rd;
        input [4:0]  rs1;
        input [11:0] imm;
        begin
            enc_lw = {imm, rs1, 3'b010, rd, 7'b0000011};
        end
    endfunction

    function [31:0] enc_sw;
        input [4:0]  rs2;
        input [4:0]  rs1;
        input [11:0] imm;
        begin
            enc_sw = {imm[11:5], rs2, rs1, 3'b010, imm[4:0], 7'b0100011};
        end
    endfunction

    function [31:0] enc_bne;
        input [4:0]  rs1;
        input [4:0]  rs2;
        input [12:0] imm;
        begin
            enc_bne = {imm[12], imm[10:5], rs2, rs1, 3'b001, imm[4:1], imm[11], 7'b1100011};
        end
    endfunction

    function [31:0] enc_bchk;
        input [4:0] rd;
        input [4:0] rs1;
        input [4:0] rs2;
        begin
            enc_bchk = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b0001011};
        end
    endfunction

    function [31:0] enc_eprev;
        input [4:0] rd;
        input [4:0] rs1;
        begin
            enc_eprev = {7'b0000000, 5'd0, rs1, 3'b011, rd, 7'b0001011};
        end
    endfunction

    function [31:0] enc_csrrw;
        input [4:0]  rd;
        input [11:0] csr;
        input [4:0]  rs1;
        begin
            enc_csrrw = {csr, rs1, 3'b001, rd, 7'b1110011};
        end
    endfunction

    function [31:0] enc_mret;
        input dummy;
        begin
            enc_mret = 32'h3020_0073;
        end
    endfunction

    function [31:0] enc_nop;
        input dummy;
        begin
            enc_nop = 32'h0000_0013;
        end
    endfunction

    // Helper: clear memories and reset DUT
    integer k;
    task clear_and_reset;
        begin
            for (k = 0; k < 512; k = k + 1) begin
                imem[k] = 32'h0000_0013;
                dmem[k] = 32'd0;
                dmem_last_epoch[k] = 16'd0;
            end
            imem_req_ready    = 1'b1;
            imem_err          = 1'b0;
            dmem_req_ready    = 1'b1;
            dmem_err          = 1'b0;
            ext_in_flight_mem = 1'b0;
            irq_ext           = 1'b0;
            dmem_stall_cycles = 0;
            rst_n             = 1'b0;
            repeat (4) @(posedge clk);
            rst_n = 1'b1;
        end
    endtask

    task run_cycles;
        input integer n;
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main test sequence
    // -------------------------------------------------------------------------
    integer i;
    initial begin
        // =====================================================================
        // TEST 1: True Out-of-Order Execution (4-cycle stalled LW + younger ALU)
        // =====================================================================
        $display("=== TEST 1: True Out-of-Order Execution ===");
        clear_and_reset();
        dmem_stall_cycles = 4;
        dmem[0] = 32'h0000_00AA; // [0x00] = 0xAA

        // PC=0:  lw   x1, 0(x0)     (4-cycle stalled load -> stays at ROB head)
        // PC=4:  addi x2, x0, 10    (younger independent ALU -> issues OoO!)
        // PC=8:  addi x3, x0, 20    (younger independent ALU -> issues OoO!)
        // PC=12: add  x4, x2, x3    (dependent on x2, x3 -> 30, issues OoO before LW returns!)
        // PC=16: sw   x4, 4(x0)     (store 30 -> [0x04])
        // PC=20: sw   x1, 8(x0)     (store 0xAA -> [0x08])
        imem[0] = enc_lw(5'd1, 5'd0, 12'd0);
        imem[1] = enc_addi(5'd2, 5'd0, 12'd10);
        imem[2] = enc_addi(5'd3, 5'd0, 12'd20);
        imem[3] = enc_add(5'd4, 5'd2, 5'd3);
        imem[4] = enc_sw(5'd4, 5'd0, 12'd4);
        imem[5] = enc_sw(5'd1, 5'd0, 12'd8);

        run_cycles(60);

        if (ooo_issue_cnt == 32'd0) begin
            $display("FAIL: TEST 1 ooo_issue_cnt == 0 (expected > 0 for true OoO execution)");
            $fatal(1);
        end
        if (dmem[1] !== 32'd30 || dmem[2] !== 32'h0000_00AA) begin
            $display("FAIL: TEST 1 memory mismatch dmem[1]=%0d (exp 30) dmem[2]=0x%08x (exp 0xAA)", dmem[1], dmem[2]);
            $fatal(1);
        end
        $display("PASS: TEST 1 (ooo_issue_cnt=%0d, dual_commit_cnt=%0d, retired=%0d)", ooo_issue_cnt, dual_commit_cnt, retired_cnt);

        // =====================================================================
        // TEST 2: WAR / WAW Hazard Elimination via Register Renaming
        // =====================================================================
        $display("=== TEST 2: WAR/WAW Hazard Elimination via Renaming ===");
        clear_and_reset();
        dmem_stall_cycles = 3;
        dmem[0] = 32'h0000_1111; // slow load value

        // PC=0:  lw   x5, 0(x0)     (slow write to x5 = 0x1111)
        // PC=4:  addi x5, x0, 42    (WAW overwrite x5 = 42, faster than LW!)
        // PC=8:  addi x6, x5, 8     (RAW must read 42 -> 50, NOT 0x1111!)
        // PC=12: addi x5, x0, 99    (WAR overwrite x5 = 99 after x6 reads 42)
        // PC=16: sw   x6, 4(x0)     ([0x04] must be 50)
        // PC=20: sw   x5, 8(x0)     ([0x08] must be 99)
        imem[0] = enc_lw(5'd5, 5'd0, 12'd0);
        imem[1] = enc_addi(5'd5, 5'd0, 12'd42);
        imem[2] = enc_addi(5'd6, 5'd5, 12'd8);
        imem[3] = enc_addi(5'd5, 5'd0, 12'd99);
        imem[4] = enc_sw(5'd6, 5'd0, 12'd4);
        imem[5] = enc_sw(5'd5, 5'd0, 12'd8);

        run_cycles(60);

        if (dmem[1] !== 32'd50 || dmem[2] !== 32'd99) begin
            $display("FAIL: TEST 2 hazard error dmem[1]=%0d (exp 50) dmem[2]=%0d (exp 99)", dmem[1], dmem[2]);
            $fatal(1);
        end
        $display("PASS: TEST 2 (dmem[1]=%0d, dmem[2]=%0d)", dmem[1], dmem[2]);

        // =====================================================================
        // TEST 3: Branch Mispredict Flush & RAT/Freelist Recovery (40+ instrs)
        // =====================================================================
        $display("=== TEST 3: Branch Mispredict Flush & 40+ Instr Freelist Stress ===");
        clear_and_reset();

        // PC=0:  addi x1, x0, 1
        // PC=4:  bne  x1, x0, +16   (taken -> target PC=20; predicts not-taken -> mispredict!)
        // PC=8:  addi x7, x0, 777   (speculative - MUST be squashed)
        // PC=12: sw   x7, 4(x0)     (speculative store - MUST NOT commit!)
        // PC=16: addi x7, x0, 888   (speculative - MUST be squashed)
        // PC=20: 44 x addi x10, x10, 1 (stress freelist/PRF recovery across >32 allocs)
        // PC=196: sw x10, 8(x0)     ([0x08] must be 44)
        imem[0] = enc_addi(5'd1, 5'd0, 12'd1);
        imem[1] = enc_bne(5'd1, 5'd0, 13'd16);
        imem[2] = enc_addi(5'd7, 5'd0, 12'd777);
        imem[3] = enc_sw(5'd7, 5'd0, 12'd4);
        imem[4] = enc_addi(5'd7, 5'd0, 12'd888);
        for (i = 0; i < 44; i = i + 1) begin
            imem[5 + i] = enc_addi(5'd10, 5'd10, 12'd1);
        end
        imem[49] = enc_sw(5'd10, 5'd0, 12'd8);

        run_cycles(200);

        if (mispredict_cnt == 32'd0) begin
            $display("FAIL: TEST 3 mispredict_cnt == 0");
            $fatal(1);
        end
        if (dmem[1] !== 32'd0) begin
            $display("FAIL: TEST 3 speculative store leaked! dmem[1]=%0d (exp 0)", dmem[1]);
            $fatal(1);
        end
        if (dmem[2] !== 32'd44) begin
            $display("FAIL: TEST 3 post-flush 44-instr stress failed! dmem[2]=%0d (exp 44)", dmem[2]);
            $fatal(1);
        end
        $display("PASS: TEST 3 (mispredict_cnt=%0d, dmem[2]=%0d, retired=%0d)", mispredict_cnt, dmem[2], retired_cnt);

        // =====================================================================
        // TEST 4: Precise FMX.BCHK Exception (mcause=0x18, squash, MRET)
        // =====================================================================
        $display("=== TEST 4: Precise FMX.BCHK Exception & MRET Recovery ===");
        clear_and_reset();

        // Set mtvec = 0x40 (imem[16])
        // PC=0:  addi x1, x0, 64
        // PC=4:  csrrw x0, mtvec(0x305), x1
        // PC=8:  addi x2, x0, 10    (idx = 10)
        // PC=12: addi x3, x0, 8     (len = 8 -> idx >= len -> FAULT mcause=0x18!)
        // PC=16: fmx.bchk x4, x2, x3
        // PC=20: addi x5, x0, 555   (younger - MUST be squashed!)
        // PC=24: sw   x5, 4(x0)     (younger store - MUST NOT hit memory!)
        // Handler @ PC=64 (imem[16]):
        // PC=64: csrrw x8, mcause(0x342), x0  (Wait: reading mcause via csrrs x8, 0x342, x0!)
        // PC=68: sw    x8, 8(x0)              (store mcause -> [0x08], expect 0x18!)
        // PC=72: addi  x9, x0, 28             (advance mepc to PC=28 past faulting bchk + squashed)
        // PC=76: csrrw x0, mepc(0x341), x9
        // PC=80: mret
        // PC=28: addi  x11, x0, 77            (recovery target!)
        // PC=32: sw    x11, 12(x0)            (store 77 -> [0x0C])
        imem[0]  = enc_addi(5'd1, 5'd0, 12'd64);
        imem[1]  = enc_csrrw(5'd0, 12'h305, 5'd1);
        imem[2]  = enc_addi(5'd2, 5'd0, 12'd10);
        imem[3]  = enc_addi(5'd3, 5'd0, 12'd8);
        imem[4]  = enc_bchk(5'd4, 5'd2, 5'd3);
        imem[5]  = enc_addi(5'd5, 5'd0, 12'd555);
        imem[6]  = enc_sw(5'd5, 5'd0, 12'd4);
        imem[7]  = enc_addi(5'd11, 5'd0, 12'd77);
        imem[8]  = enc_sw(5'd11, 5'd0, 12'd12);

        // Handler at PC=0x40 (word 16): use CSRRS (funct3=010) to read mcause without clearing it
        imem[16] = {12'h342, 5'd0, 3'b010, 5'd8, 7'b1110011}; // csrrs x8, mcause, x0
        imem[17] = enc_sw(5'd8, 5'd0, 12'd8);
        imem[18] = enc_addi(5'd9, 5'd0, 12'd28);
        imem[19] = enc_csrrw(5'd0, 12'h341, 5'd9);
        imem[20] = enc_mret(1'b0);

        run_cycles(140);

        if (trap_seen == 0) begin
            $display("FAIL: TEST 4 trap_out never asserted");
            $fatal(1);
        end
        if (dmem[1] !== 32'd0) begin
            $display("FAIL: TEST 4 younger store after FMX.BCHK leaked! dmem[1]=%0d (exp 0)", dmem[1]);
            $fatal(1);
        end
        if (dmem[2] !== 32'h0000_0018) begin
            $display("FAIL: TEST 4 mcause mismatch! dmem[2]=0x%08x (exp 0x18)", dmem[2]);
            $fatal(1);
        end
        if (dmem[3] !== 32'd77) begin
            $display("FAIL: TEST 4 MRET recovery failed! dmem[3]=%0d (exp 77)", dmem[3]);
            $fatal(1);
        end
        $display("PASS: TEST 4 (trap_seen=%0d, mcause=0x%08x, recovery=%0d)", trap_seen, dmem[2], dmem[3]);

        // =====================================================================
        // TEST 5: Atomic FMX.EPREV Epoch Tagging on Committed Stores
        // =====================================================================
        $display("=== TEST 5: Atomic FMX.EPREV Epoch Tagging ===");
        clear_and_reset();

        // PC=0:  addi x1, x0, 111
        // PC=4:  sw   x1, 0(x0)     (committed with reset epoch = 1)
        // PC=8:  addi x2, x0, 7     (new epoch = 7)
        // PC=12: fmx.eprev x3, x2   (drains & atomically advances epoch -> 7)
        // PC=16: addi x4, x0, 222
        // PC=20: sw   x4, 4(x0)     (MUST be tagged with epoch = 7!)
        imem[0] = enc_addi(5'd1, 5'd0, 12'd111);
        imem[1] = enc_sw(5'd1, 5'd0, 12'd0);
        imem[2] = enc_addi(5'd2, 5'd0, 12'd7);
        imem[3] = enc_eprev(5'd3, 5'd2);
        imem[4] = enc_addi(5'd4, 5'd0, 12'd222);
        imem[5] = enc_sw(5'd4, 5'd0, 12'd4);

        run_cycles(80);

        if (active_epoch !== 16'd7) begin
            $display("FAIL: TEST 5 active_epoch=%0d (exp 7)", active_epoch);
            $fatal(1);
        end
        if (dmem_last_epoch[0] !== 16'd1) begin
            $display("FAIL: TEST 5 pre-EPREV store epoch=%0d (exp 1)", dmem_last_epoch[0]);
            $fatal(1);
        end
        if (dmem_last_epoch[1] !== 16'd7) begin
            $display("FAIL: TEST 5 post-EPREV store epoch=%0d (exp 7)", dmem_last_epoch[1]);
            $fatal(1);
        end
        $display("PASS: TEST 5 (pre_epoch=%0d, post_epoch=%0d, active_epoch=%0d)", dmem_last_epoch[0], dmem_last_epoch[1], active_epoch);

        $display("PASS: tb_fmx_c520_ooo");
        $finish;
    end

endmodule
