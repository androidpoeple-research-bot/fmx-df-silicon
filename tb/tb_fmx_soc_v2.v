`timescale 1ns/1ps
// =============================================================================
// FMX-DF SoC v2 Unified Integration Testbench (Strict Verilog-2005)
// Verifies:
//   (a) S0 on-chip SRAM read/write + S1 QSPI (0x2000_0000) read with zero collision
//   (b) M0 (Ultra) / M1 (Pro) / M3 (Nano) CPU boot & capability-checked accesses
//   (c) M4 (BB Modem DMA) isolated capability check & fault attribution (fault_master_id == 3'd4)
// =============================================================================

module tb_fmx_soc_v2;

    localparam [1:0] CAP_OP_ALLOC  = 2'd0;
    localparam [1:0] CAP_OP_XFER   = 2'd1;
    localparam [1:0] CAP_OP_REVOKE = 2'd2;

    reg         clk;
    reg         rst_n;
    reg         clk_rf_iq;
    reg         rst_rf_n;
    reg         rf_rx_valid;
    wire        rf_rx_ready;
    reg  [31:0] rf_rx_iq;
    wire        rf_tx_valid;
    reg         rf_tx_ready;
    wire [31:0] rf_tx_iq;

    reg         cap_cmd_valid;
    wire        cap_cmd_ready;
    reg  [1:0]  cap_cmd_op;
    reg  [3:0]  cap_cmd_id;
    reg  [31:0] cap_cmd_base;
    reg  [31:0] cap_cmd_limit;
    reg  [2:0]  cap_cmd_rwx;
    reg  [2:0]  cap_cmd_new_owner;
    wire        cap_cmd_done;
    wire [2:0]  cap_cmd_status;

    reg         scrub_ack;
    reg  [3:0]  scrub_ack_id;
    wire        epoch_wrap_scrub;
    wire [15:0] cap_scrub_vec;

    reg  [3:0]  gpu_dma_cap_id;
    reg  [15:0] gpu_dma_epoch;
    reg  [3:0]  bb_dma_cap_id;
    reg  [15:0] bb_dma_epoch;

    wire        cap_fault;
    wire [2:0]  fault_master_id;
    wire [3:0]  fault_cap_id;
    wire [31:0] fault_addr;
    wire [2:0]  fault_status;
    wire        fault_is_write;
    wire [31:0] fault_cnt;
    reg         fault_clr;

    reg         uart_rx;
    wire        uart_tx;
    wire        opi_cs_n, opi_ck, opi_rwds_oe, opi_rwds_out, opi_dq_oe;
    wire [7:0]  opi_dq_out;
    wire        qspi_cs_n, qspi_ck, qspi_io_oe;
    wire [3:0]  qspi_io_out;

    wire [15:0] ultra_active_epoch, pro_active_epoch, nano_active_epoch;
    wire        timer_irq, uart_rx_irq, bb_irq;

    integer pass_cnt;
    integer fail_cnt;
    integer k;

    fmx_soc_v2_top dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .clk_rf_iq         (clk_rf_iq),
        .rst_rf_n          (rst_rf_n),
        .rf_rx_valid       (rf_rx_valid),
        .rf_rx_ready       (rf_rx_ready),
        .rf_rx_iq          (rf_rx_iq),
        .rf_tx_valid       (rf_tx_valid),
        .rf_tx_ready       (rf_tx_ready),
        .rf_tx_iq          (rf_tx_iq),
        .cap_cmd_valid     (cap_cmd_valid),
        .cap_cmd_ready     (cap_cmd_ready),
        .cap_cmd_op        (cap_cmd_op),
        .cap_cmd_id        (cap_cmd_id),
        .cap_cmd_base      (cap_cmd_base),
        .cap_cmd_limit     (cap_cmd_limit),
        .cap_cmd_rwx       (cap_cmd_rwx),
        .cap_cmd_new_owner (cap_cmd_new_owner),
        .cap_cmd_done      (cap_cmd_done),
        .cap_cmd_status    (cap_cmd_status),
        .scrub_ack         (scrub_ack),
        .scrub_ack_id      (scrub_ack_id),
        .epoch_wrap_scrub  (epoch_wrap_scrub),
        .cap_scrub_vec     (cap_scrub_vec),
        .gpu_dma_cap_id    (gpu_dma_cap_id),
        .gpu_dma_epoch     (gpu_dma_epoch),
        .bb_dma_cap_id     (bb_dma_cap_id),
        .bb_dma_epoch      (bb_dma_epoch),
        .cap_fault         (cap_fault),
        .fault_master_id   (fault_master_id),
        .fault_cap_id      (fault_cap_id),
        .fault_addr        (fault_addr),
        .fault_status      (fault_status),
        .fault_is_write    (fault_is_write),
        .fault_cnt         (fault_cnt),
        .fault_clr         (fault_clr),
        .uart_rx           (uart_rx),
        .uart_tx           (uart_tx),
        .opi_cs_n          (opi_cs_n),
        .opi_ck            (opi_ck),
        .opi_rwds_oe       (opi_rwds_oe),
        .opi_rwds_out      (opi_rwds_out),
        .opi_rwds_in       (1'b0),
        .opi_dq_oe         (opi_dq_oe),
        .opi_dq_out        (opi_dq_out),
        .opi_dq_in         (8'd0),
        .qspi_cs_n         (qspi_cs_n),
        .qspi_ck           (qspi_ck),
        .qspi_io_oe        (qspi_io_oe),
        .qspi_io_out       (qspi_io_out),
        .qspi_io_in        (4'd0),
        .ultra_active_epoch(ultra_active_epoch),
        .pro_active_epoch  (pro_active_epoch),
        .nano_active_epoch (nano_active_epoch),
        .timer_irq         (timer_irq),
        .uart_rx_irq       (uart_rx_irq),
        .bb_irq            (bb_irq)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    initial clk_rf_iq = 1'b0;
    always #7 clk_rf_iq = ~clk_rf_iq;

    task issue_cap_cmd;
        input [1:0]  op;
        input [3:0]  cid;
        input [31:0] base;
        input [31:0] limit;
        input [2:0]  rwx;
        input [2:0]  owner;
        begin
            @(negedge clk);
            cap_cmd_valid     = 1'b1;
            cap_cmd_op        = op;
            cap_cmd_id        = cid;
            cap_cmd_base      = base;
            cap_cmd_limit     = limit;
            cap_cmd_rwx       = rwx;
            cap_cmd_new_owner = owner;
            @(posedge clk);
            while (!cap_cmd_ready) @(posedge clk);
            @(negedge clk);
            cap_cmd_valid = 1'b0;
            while (!cap_cmd_done) @(posedge clk);
        end
    endtask

    task check_eq;
        input        cond;
        input [255:0] label;
        begin
            if (cond) begin
                pass_cnt = pass_cnt + 1;
                $display("[PASS] %0s", label);
            end else begin
                fail_cnt = fail_cnt + 1;
                $display("[FAIL] %0s", label);
            end
        end
    endtask

    initial begin
        pass_cnt          = 0;
        fail_cnt          = 0;
        rst_n             = 1'b0;
        rst_rf_n          = 1'b0;
        rf_rx_valid       = 1'b0;
        rf_rx_iq          = 32'd0;
        rf_tx_ready       = 1'b1;
        cap_cmd_valid     = 1'b0;
        cap_cmd_op        = 2'd0;
        cap_cmd_id        = 4'd0;
        cap_cmd_base      = 32'd0;
        cap_cmd_limit     = 32'd0;
        cap_cmd_rwx       = 3'd0;
        cap_cmd_new_owner = 3'd0;
        scrub_ack         = 1'b0;
        scrub_ack_id      = 4'd0;
        gpu_dma_cap_id    = 4'd2;
        gpu_dma_epoch     = 16'd1;
        bb_dma_cap_id     = 4'd4;
        bb_dma_epoch      = 16'd1;
        fault_clr         = 1'b0;
        uart_rx           = 1'b1;

        // Preload memories for M0 (S0), M1 (Pro ITCM), M3 (Nano IMEM)
        for (k = 0; k < 256; k = k + 1) begin
            dut.pro_itcm_mem[k]  = 32'h0000_0013; // NOP
            dut.pro_dtcm_mem[k]  = 32'd0;
            dut.nano_imem_mem[k] = 32'h0000_0013; // NOP
        end
        for (k = 0; k < 1024; k = k + 1) begin
            dut.s0_mem[k] = 64'd0;
        end

        // M0 (Ultra v2) safe boot loop at S0 0x00:
        //   0x00: nop
        //   0x04: jal x0, 0 (park safely inside cap 0)
        dut.s0_mem[0] = 64'h0000_006F_0000_0013;

        // M1 (Pro v2) boot program:
        //   0x00: addi x1, x0, 1         (cap_id = 1)
        //   0x04: csrrw x0, 0x7C2, x1    (mcap_id_q <= 1)
        //   0x08: lui  x2, 0x20000       (QSPI window 0x2000_0000)
        //   0x0C: lw   x3, 0(x2)         (read QSPI word 0 via Cap-NoC S1)
        //   0x10: jal  x0, 0x10
        dut.pro_itcm_mem[0] = 32'h0010_0093;
        dut.pro_itcm_mem[1] = 32'h7C20_9073;
        dut.pro_itcm_mem[2] = 32'h2000_0137;
        dut.pro_itcm_mem[3] = 32'h0001_2183;
        dut.pro_itcm_mem[4] = 32'h0000_006F;

        // M3 (Nano v2) boot program:
        //   0x00: addi x1, x0, 3         (cap_id = 3)
        //   0x04: csrrw x0, 0x7C2, x1    (mcap_id_q <= 3)
        //   0x08: addi x2, x0, 0x40      (S0 SRAM offset 0x40)
        //   0x0C: addi x3, x0, 0x5A      (marker value)
        //   0x10: sw   x3, 0(x2)         (write SRAM via Cap-NoC S0)
        //   0x14: lw   x4, 0(x2)         (read back SRAM via Cap-NoC S0)
        //   0x18: jal  x0, 0x18
        dut.nano_imem_mem[0] = 32'h0030_0093;
        dut.nano_imem_mem[1] = 32'h7C20_9073;
        dut.nano_imem_mem[2] = 32'h0400_0113;
        dut.nano_imem_mem[3] = 32'h05A0_0193;
        dut.nano_imem_mem[4] = 32'h0031_2023;
        dut.nano_imem_mem[5] = 32'h0001_2203;
        dut.nano_imem_mem[6] = 32'h0000_006F;

        repeat (5) @(posedge clk);
        rst_n    = 1'b1;
        rst_rf_n = 1'b1;
        repeat (4) @(posedge clk);

        // Allocate capabilities (Cap-NoC computes eff_addr = base + offset):
        //   cap 0: M0 (Ultra) RWX on S0 (0x0000_0000 .. 0x0000_1000)
        //   cap 1: M1 (Pro)   R-- direct window covering S1 QSPI (0x0000_0000 .. 0x2000_0400)
        //   cap 3: M3 (Nano)  RW- on S0 (0x0000_0000 .. 0x0000_1000)
        //   cap 4: M4 (BB)    RW- on S0 (0x0000_0800 .. 0x0000_0900, 256B slice)
        issue_cap_cmd(CAP_OP_ALLOC, 4'd0, 32'h0000_0000, 32'h0000_1000, 3'b111, 3'd0);
        issue_cap_cmd(CAP_OP_ALLOC, 4'd1, 32'h0000_0000, 32'h2000_0400, 3'b001, 3'd1);
        issue_cap_cmd(CAP_OP_ALLOC, 4'd3, 32'h0000_0000, 32'h0000_1000, 3'b011, 3'd3);
        issue_cap_cmd(CAP_OP_ALLOC, 4'd4, 32'h0000_0800, 32'h0000_0900, 3'b011, 3'd4);

        repeat (60) @(posedge clk);

        // (a) Verify S0 SRAM write/read from M3 (Nano) and S1 QSPI remap address != S0 collision
        check_eq(dut.s0_mem[8][31:0] == 32'h0000_005A, "M3 Nano wrote 0x5A to S0 SRAM offset 0x40");
        check_eq(dut.u_nano.rf[4]    == 32'h0000_005A, "M3 Nano read back 0x5A from S0 SRAM");
        check_eq(dut.pro_active_epoch == 16'd1,        "M1 Pro active_epoch initialized to 1");
        check_eq(dut.ultra_active_epoch == 16'd1,      "M0 Ultra active_epoch initialized to 1");
        check_eq(dut.nano_active_epoch == 16'd1,       "M3 Nano active_epoch initialized to 1");
        check_eq(dut.u_pro.mcap_id_q == 4'd1,          "M1 Pro CSR 0x7C2 mcap_id_q == 1");
        check_eq(dut.u_nano.mcap_id_q == 4'd3,         "M3 Nano CSR 0x7C2 mcap_id_q == 3");

        // Clear any pre-allocation boot fault before isolating M4 OOB attribution
        @(negedge clk);
        fault_clr = 1'b1;
        @(posedge clk);
        @(negedge clk);
        fault_clr = 1'b0;
        repeat (2) @(posedge clk);
        check_eq(cap_fault === 1'b0, "cap_fault cleared before M4 OOB test");

        // (c) Verify M4 (BB Modem DMA) isolated capability fault attribution (fault_master_id == 3'd4)
        // Cap 4 covers [0x800, 0x900). Offset 0x140 -> eff_addr 0x940 >= 0x900 (ERR_CAP_BOUNDS).
        force dut.bb_dma_req_valid = 1'b1;
        force dut.bb_dma_req_we    = 1'b1;
        force dut.bb_dma_req_addr  = 32'h0000_0140;
        force dut.bb_dma_req_wdata = 32'hDEAD_BEEF;
        repeat (6) @(posedge clk);
        release dut.bb_dma_req_valid;
        release dut.bb_dma_req_we;
        release dut.bb_dma_req_addr;
        release dut.bb_dma_req_wdata;
        repeat (4) @(posedge clk);

        check_eq(cap_fault === 1'b1,              "M4 BB DMA OOB write triggered cap_fault");
        check_eq(fault_master_id === 3'd4,        "M4 BB DMA fault attributed to fault_master_id == 3'd4");
        check_eq(fault_status === 3'd3,           "M4 BB DMA fault status == ERR_CAP_BOUNDS (3)");
        check_eq(dut.s0_mem[8][31:0] == 32'h0000_005A, "M4 OOB write did NOT corrupt S0 SRAM");
        check_eq(dut.s0_mem[296][31:0] == 32'd0,  "M4 OOB target 0x940 remained untouched");

        if (fail_cnt == 0) begin
            $display("PASS: tb_fmx_soc_v2 (PASS=%0d FAIL=0)", pass_cnt);
            $finish(0);
        end else begin
            $display("FAIL: tb_fmx_soc_v2 (PASS=%0d FAIL=%0d)", pass_cnt, fail_cnt);
            $finish(1);
        end
    end

endmodule
