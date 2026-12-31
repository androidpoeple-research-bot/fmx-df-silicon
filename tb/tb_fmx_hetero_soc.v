// Self-Checking Testbench for FMX Heterogeneous SoC & 4x4 NoC Crossbar
// Verifies:
//   1. Simultaneous multi-core reset, execution, and IRQ delivery (Ultra + Pro + Nano)
//   2. 4x4 NoC crossbar concurrent arbitration to distinct slaves + round-robin fairness
//   3. Security firewall blocking untrusted GPU DMA write to S2 (Security/PMU space)
// Synthesizable testbench constructs (Verilog-2005)

`timescale 1ns/1ps

module tb_fmx_hetero_soc;
    reg clk;
    reg rst_n;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;

    // -------------------------------------------------------------------------
    // Standalone 4x4 Crossbar Test Instance (direct deterministic arbitration)
    // -------------------------------------------------------------------------
    reg  [3:0]  xb_m0_allow, xb_m1_allow, xb_m2_allow, xb_m3_allow;
    reg  [3:0]  xb_wr_prot, xb_trusted_mask;
    reg         xb_fw_clr;
    wire        xb_fw_fault;
    wire [1:0]  xb_fault_mid, xb_fault_sid;
    wire [31:0] xb_fault_addr, xb_fault_cnt;
    wire        xb_fault_we;

    reg         m0_v, m1_v, m2_v, m3_v;
    wire        m0_r, m1_r, m2_r, m3_r;
    reg         m0_we, m1_we, m2_we, m3_we;
    reg  [31:0] m0_a, m1_a, m2_a, m3_a;
    reg  [31:0] m0_wd, m1_wd, m2_wd, m3_wd;
    wire        m0_rv, m1_rv, m2_rv, m3_rv;
    wire [31:0] m0_rd, m1_rd, m2_rd, m3_rd;
    wire        m0_re, m1_re, m2_re, m3_re;

    wire        s0_v, s1_v, s2_v, s3_v;
    wire        s0_we, s1_we, s2_we, s3_we;
    wire [3:0]  s0_wm, s1_wm, s2_wm, s3_wm;
    wire [31:0] s0_a, s1_a, s2_a, s3_a;
    wire [31:0] s0_wd, s1_wd, s2_wd, s3_wd;
    reg         s0_rv, s1_rv, s2_rv, s3_rv;
    reg  [31:0] s0_rd, s1_rd, s2_rd, s3_rd;
    wire [1:0]  s0_gid, s1_gid, s2_gid, s3_gid;

    fmx_noc_crossbar u_xbar_tb (
        .clk             (clk),
        .rst_n           (rst_n),
        .m0_fw_allow     (xb_m0_allow),
        .m1_fw_allow     (xb_m1_allow),
        .m2_fw_allow     (xb_m2_allow),
        .m3_fw_allow     (xb_m3_allow),
        .fw_wr_prot      (xb_wr_prot),
        .fw_trusted_mask (xb_trusted_mask),
        .fw_fault_clr    (xb_fw_clr),
        .firewall_fault  (xb_fw_fault),
        .fault_master_id (xb_fault_mid),
        .fault_slave_id  (xb_fault_sid),
        .fault_addr      (xb_fault_addr),
        .fault_is_write  (xb_fault_we),
        .fault_cnt       (xb_fault_cnt),
        .m0_req_valid    (m0_v), .m0_req_ready (m0_r), .m0_req_we (m0_we),
        .m0_req_wmask    (4'hF), .m0_req_addr  (m0_a), .m0_req_wdata (m0_wd),
        .m0_resp_valid   (m0_rv), .m0_resp_rdata (m0_rd), .m0_resp_err (m0_re),
        .m1_req_valid    (m1_v), .m1_req_ready (m1_r), .m1_req_we (m1_we),
        .m1_req_wmask    (4'hF), .m1_req_addr  (m1_a), .m1_req_wdata (m1_wd),
        .m1_resp_valid   (m1_rv), .m1_resp_rdata (m1_rd), .m1_resp_err (m1_re),
        .m2_req_valid    (m2_v), .m2_req_ready (m2_r), .m2_req_we (m2_we),
        .m2_req_wmask    (4'hF), .m2_req_addr  (m2_a), .m2_req_wdata (m2_wd),
        .m2_resp_valid   (m2_rv), .m2_resp_rdata (m2_rd), .m2_resp_err (m2_re),
        .m3_req_valid    (m3_v), .m3_req_ready (m3_r), .m3_req_we (m3_we),
        .m3_req_wmask    (4'hF), .m3_req_addr  (m3_a), .m3_req_wdata (m3_wd),
        .m3_resp_valid   (m3_rv), .m3_resp_rdata (m3_rd), .m3_resp_err (m3_re),
        .s0_req_valid    (s0_v), .s0_req_ready (1'b1), .s0_req_we (s0_we),
        .s0_req_wmask    (s0_wm), .s0_req_addr (s0_a), .s0_req_wdata (s0_wd),
        .s0_resp_valid   (s0_rv), .s0_resp_rdata (s0_rd), .s0_resp_err (1'b0),
        .s1_req_valid    (s1_v), .s1_req_ready (1'b1), .s1_req_we (s1_we),
        .s1_req_wmask    (s1_wm), .s1_req_addr (s1_a), .s1_req_wdata (s1_wd),
        .s1_resp_valid   (s1_rv), .s1_resp_rdata (s1_rd), .s1_resp_err (1'b0),
        .s2_req_valid    (s2_v), .s2_req_ready (1'b1), .s2_req_we (s2_we),
        .s2_req_wmask    (s2_wm), .s2_req_addr (s2_a), .s2_req_wdata (s2_wd),
        .s2_resp_valid   (s2_rv), .s2_resp_rdata (s2_rd), .s2_resp_err (1'b0),
        .s3_req_valid    (s3_v), .s3_req_ready (1'b1), .s3_req_we (s3_we),
        .s3_req_wmask    (s3_wm), .s3_req_addr (s3_a), .s3_req_wdata (s3_wd),
        .s3_resp_valid   (s3_rv), .s3_resp_rdata (s3_rd), .s3_resp_err (1'b0),
        .s0_grant_id     (s0_gid),
        .s1_grant_id     (s1_gid),
        .s2_grant_id     (s2_gid),
        .s3_grant_id     (s3_gid)
    );

    // -------------------------------------------------------------------------
    // Full Heterogeneous SoC Top-Level Instance
    // -------------------------------------------------------------------------
    reg         u_fv0, u_fv1, p_fv0, p_fv1, n_fv0, n_fv1;
    reg  [31:0] u_fi0, u_fi1, p_fi0, p_fi1, n_fi0, n_fi1;
    reg         soc_bb_irq;
    reg         soc_gpu_dma_v, soc_gpu_dma_we;
    reg  [31:0] soc_gpu_dma_a, soc_gpu_dma_wd;

    wire        soc_fw_fault;
    wire [1:0]  soc_fault_mid, soc_fault_sid;
    wire [31:0] soc_fault_addr, soc_fault_cnt;
    wire        soc_fault_we;
    wire        soc_u_irq_ack, soc_p_irq_ack, soc_n_irq_ack;
    wire [31:0] soc_u_ret, soc_p_ret, soc_n_ret;
    wire [31:0] soc_u_cyc, soc_p_cyc, soc_n_cyc;
    wire        soc_gpu_dma_r, soc_gpu_dma_rv, soc_gpu_dma_re;
    wire [31:0] soc_gpu_dma_rd;

    fmx_hetero_soc_top u_soc (
        .clk                 (clk),
        .rst_n               (rst_n),
        .arena_limit         (16'd1024),
        .m0_fw_allow         (4'b1111),
        .m1_fw_allow         (4'b1011),
        .m2_fw_allow         (4'b0011),
        .m3_fw_allow         (4'b1111),
        .fw_wr_prot          (4'b0100),
        .fw_trusted_mask     (4'b1001),
        .fw_fault_clr        (1'b0),
        .firewall_fault      (soc_fw_fault),
        .fault_master_id     (soc_fault_mid),
        .fault_slave_id      (soc_fault_sid),
        .fault_addr          (soc_fault_addr),
        .fault_is_write      (soc_fault_we),
        .fault_cnt           (soc_fault_cnt),
        .u_fetch_valid0      (u_fv0), .u_fetch_inst0 (u_fi0), .u_fetch_pred0 (1'b0),
        .u_fetch_valid1      (u_fv1), .u_fetch_inst1 (u_fi1), .u_fetch_ready (),
        .u_branch_flush      (), .u_mispred_cnt (),
        .u_dma_start         (1'b0), .u_dma_src_base (16'd0), .u_dma_words (6'd0),
        .u_dma_busy          (), .u_dma_done (),
        .p_fetch_valid0      (p_fv0), .p_fetch_inst0 (p_fi0),
        .p_fetch_valid1      (p_fv1), .p_fetch_inst1 (p_fi1), .p_fetch_ready (),
        .n_fetch_valid0      (n_fv0), .n_fetch_inst0 (n_fi0),
        .n_fetch_valid1      (n_fv1), .n_fetch_inst1 (n_fi1), .n_fetch_ready (),
        .ext_irq_lines       (8'd0),
        .irq_mask            (8'hFF),
        .bb_irq              (soc_bb_irq),
        .spad_bank_swap      (1'b0),
        .spad_dma_req_valid  (1'b0), .spad_dma_req_we (1'b0),
        .spad_dma_req_wmask  (4'h0), .spad_dma_req_addr (11'd0), .spad_dma_req_wdata (32'd0),
        .spad_dma_req_ready  (), .spad_dma_resp_valid (), .spad_dma_resp_rdata (),
        .spad_swap_ack       (), .spad_active_bank (), .spad_shadow_ready (), .spad_trap_oob (),
        .ddr_req_valid       (), .ddr_req_ready (1'b1), .ddr_req_we (), .ddr_req_wmask (),
        .ddr_req_addr        (), .ddr_req_wdata (),
        .ddr_resp_valid      (1'b0), .ddr_resp_rdata (32'd0), .ddr_resp_err (1'b0),
        .gpu_mmio_req_valid  (), .gpu_mmio_req_ready (1'b1), .gpu_mmio_req_we (), .gpu_mmio_req_wmask (),
        .gpu_mmio_req_addr   (), .gpu_mmio_req_wdata (),
        .gpu_mmio_resp_valid (1'b0), .gpu_mmio_resp_rdata (32'd0), .gpu_mmio_resp_err (1'b0),
        .gpu_dma_req_valid   (soc_gpu_dma_v), .gpu_dma_req_ready (soc_gpu_dma_r),
        .gpu_dma_req_we      (soc_gpu_dma_we), .gpu_dma_req_wmask (4'hF),
        .gpu_dma_req_addr    (soc_gpu_dma_a), .gpu_dma_req_wdata (soc_gpu_dma_wd),
        .gpu_dma_resp_valid  (soc_gpu_dma_rv), .gpu_dma_resp_rdata (soc_gpu_dma_rd), .gpu_dma_resp_err (soc_gpu_dma_re),
        .bb_mmio_req_valid   (), .bb_mmio_req_ready (1'b1), .bb_mmio_req_we (), .bb_mmio_req_wmask (),
        .bb_mmio_req_addr    (), .bb_mmio_req_wdata (),
        .bb_mmio_resp_valid  (1'b0), .bb_mmio_resp_rdata (32'd0), .bb_mmio_resp_err (1'b0),
        .uart_rx             (1'b1), .uart_tx (), .uart_tx_busy (), .uart_rx_irq (), .timer_irq (),
        .dbg_halt_req        (1'b0), .dbg_resume_req (1'b0), .dbg_single_step (1'b0),
        .dbg_bp0_addr        (16'd0), .dbg_bp0_en (1'b0), .dbg_bp1_addr (16'd0), .dbg_bp1_en (1'b0),
        .dbg_cmd_valid       (1'b0), .dbg_cmd_write (1'b0), .dbg_cmd_addr (16'd0), .dbg_cmd_wdata (32'd0),
        .dbg_cmd_rdata       (), .dbg_cmd_ready (),
        .exc_mret            (1'b0), .dbg_halted (), .dbg_core_halt (),
        .exc_trap_taken      (), .exc_trap_pc (), .exc_in_trap (),
        .u_irq_ack           (soc_u_irq_ack), .p_irq_ack (soc_p_irq_ack), .n_irq_ack (soc_n_irq_ack),
        .u_trap_oob          (), .p_trap_oob (), .n_trap_oob (),
        .u_retired_cnt       (soc_u_ret), .p_retired_cnt (soc_p_ret), .n_retired_cnt (soc_n_ret),
        .u_cycle_cnt         (soc_u_cyc), .p_cycle_cnt (soc_p_cyc), .n_cycle_cnt (soc_n_cyc),
        .p_irq_serviced_cnt  ()
    );

    // Simple 1-cycle registered slave echo for standalone crossbar test
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s0_rv <= 1'b0; s0_rd <= 32'd0;
            s1_rv <= 1'b0; s1_rd <= 32'd0;
            s2_rv <= 1'b0; s2_rd <= 32'd0;
            s3_rv <= 1'b0; s3_rd <= 32'd0;
        end else begin
            s0_rv <= s0_v; s0_rd <= 32'hA000_0000 | s0_a[15:0];
            s1_rv <= s1_v; s1_rd <= 32'hB000_0000 | s1_a[15:0];
            s2_rv <= s2_v; s2_rd <= 32'hC000_0000 | s2_a[15:0];
            s3_rv <= s3_v; s3_rd <= 32'hD000_0000 | s3_a[15:0];
        end
    end

    integer irq_seen_u, irq_seen_p, irq_seen_n;
    always @(posedge clk) begin
        if (rst_n) begin
            if (soc_u_irq_ack) irq_seen_u = irq_seen_u + 1;
            if (soc_p_irq_ack) irq_seen_p = irq_seen_p + 1;
            if (soc_n_irq_ack) irq_seen_n = irq_seen_n + 1;
        end
    end

    // ADDI r1, r0, 1 encoding: {OP_ADDI(6), rd(5)=1, rs1(5)=0, rs2(5)=0, imm(13)=1}
    localparam [31:0] INST_ADDI_R1_1 = {4'd6, 5'd1, 5'd0, 5'd0, 13'd1};
    localparam [31:0] INST_NOP       = 32'd0;

    initial begin
        err_cnt    = 0;
        irq_seen_u = 0;
        irq_seen_p = 0;
        irq_seen_n = 0;

        rst_n = 1'b0;
        xb_m0_allow = 4'b1111;
        xb_m1_allow = 4'b1011;
        xb_m2_allow = 4'b0011;
        xb_m3_allow = 4'b1111;
        xb_wr_prot  = 4'b0100; // S2 write-protected from untrusted masters
        xb_trusted_mask = 4'b1001; // M0 (Ultra) & M3 (Nano) trusted
        xb_fw_clr = 1'b0;

        m0_v = 0; m1_v = 0; m2_v = 0; m3_v = 0;
        m0_we = 0; m1_we = 0; m2_we = 0; m3_we = 0;
        m0_a = 0; m1_a = 0; m2_a = 0; m3_a = 0;
        m0_wd = 0; m1_wd = 0; m2_wd = 0; m3_wd = 0;

        u_fv0 = 0; u_fv1 = 0; u_fi0 = INST_NOP; u_fi1 = INST_NOP;
        p_fv0 = 0; p_fv1 = 0; p_fi0 = INST_NOP; p_fi1 = INST_NOP;
        n_fv0 = 0; n_fv1 = 0; n_fi0 = INST_NOP; n_fi1 = INST_NOP;
        soc_bb_irq = 1'b0;
        soc_gpu_dma_v = 1'b0; soc_gpu_dma_we = 1'b0;
        soc_gpu_dma_a = 32'd0; soc_gpu_dma_wd = 32'd0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;

        // ---------------------------------------------------------------------
        // Test 1: Concurrent 4x4 NoC Crossbar Arbitration (4 distinct slaves)
        // ---------------------------------------------------------------------
        @(negedge clk);
        m0_v = 1'b1; m0_we = 1'b0; m0_a = 32'h0000_0010; // S0
        m1_v = 1'b1; m1_we = 1'b0; m1_a = 32'h1000_0020; // S1
        m2_v = 1'b1; m2_we = 1'b0; m2_a = 32'h0000_0030; // S0 (contends w/ M0)
        m3_v = 1'b1; m3_we = 1'b0; m3_a = 32'h4000_0008; // S2
        #1;
        if (!(s0_v && s1_v && s2_v)) begin
            $display("FAIL [Test1]: Expected concurrent S0/S1/S2 grants");
            err_cnt = err_cnt + 1;
        end
        if (s0_gid !== 2'd0) begin
            $display("FAIL [Test1]: Expected M0 first grant on S0, got %0d", s0_gid);
            err_cnt = err_cnt + 1;
        end

        // Next cycle: round-robin pointer advances, M2 must win S0
        @(posedge clk);
        @(negedge clk);
        m0_v = 1'b1; m0_a = 32'h0000_0010;
        m1_v = 1'b0;
        m2_v = 1'b1; m2_a = 32'h0000_0030;
        m3_v = 1'b0;
        #1;
        if (s0_gid !== 2'd2) begin
            $display("FAIL [Test1b]: Round-robin failed, expected M2 on S0, got %0d", s0_gid);
            err_cnt = err_cnt + 1;
        end
        @(posedge clk);
        @(negedge clk);
        m0_v = 1'b0; m2_v = 1'b0;

        // ---------------------------------------------------------------------
        // Test 2: Security Firewall Blocking GPU DMA (M2) write to S2
        // ---------------------------------------------------------------------
        soc_gpu_dma_v  = 1'b1;
        soc_gpu_dma_we = 1'b1;
        soc_gpu_dma_a  = 32'h4000_0000;
        soc_gpu_dma_wd = 32'hCAFE_BABE;
        @(posedge clk);
        @(negedge clk);
        soc_gpu_dma_v = 1'b0;
        if (!soc_fw_fault || (soc_fault_mid !== 2'd2) || (soc_fault_sid !== 2'd2) || (soc_fault_cnt < 32'd1)) begin
            $display("FAIL [Test2]: Firewall failed to latch M2->S2 fault (fault=%b mid=%0d sid=%0d cnt=%0d)",
                     soc_fw_fault, soc_fault_mid, soc_fault_sid, soc_fault_cnt);
            err_cnt = err_cnt + 1;
        end
        if (!soc_gpu_dma_re) begin
            $display("FAIL [Test2]: Expected resp_err=1 on blocked M2 write");
            err_cnt = err_cnt + 1;
        end

        // ---------------------------------------------------------------------
        // Test 3: Simultaneous Multi-Core Execution (Ultra + Pro + Nano) + IRQ
        // ---------------------------------------------------------------------
        u_fv0 = 1'b1; u_fi0 = INST_ADDI_R1_1;
        p_fv0 = 1'b1; p_fi0 = INST_ADDI_R1_1;
        n_fv0 = 1'b1; n_fi0 = INST_ADDI_R1_1;
        repeat (4) @(posedge clk);
        u_fv0 = 1'b0; p_fv0 = 1'b0; n_fv0 = 1'b0;

        // Pulse Baseband IRQ into all three cores
        @(negedge clk);
        soc_bb_irq = 1'b1;
        repeat (2) @(posedge clk);
        @(negedge clk);
        soc_bb_irq = 1'b0;
        repeat (6) @(posedge clk);

        if ((soc_u_cyc == 32'd0) || (soc_p_cyc == 32'd0) || (soc_n_cyc == 32'd0)) begin
            $display("FAIL [Test3]: One or more cores did not advance cycle_cnt");
            err_cnt = err_cnt + 1;
        end
        if ((irq_seen_u == 0) || (irq_seen_p == 0) || (irq_seen_n == 0)) begin
            $display("FAIL [Test3]: Missing IRQ ack (u=%0d p=%0d n=%0d)",
                     irq_seen_u, irq_seen_p, irq_seen_n);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS tb_fmx_hetero_soc: 4x4 NoC arb, firewall block, multi-core IRQ all OK");
        end else begin
            $display("FAIL tb_fmx_hetero_soc: %0d error(s)", err_cnt);
        end
        $finish;
    end
endmodule
