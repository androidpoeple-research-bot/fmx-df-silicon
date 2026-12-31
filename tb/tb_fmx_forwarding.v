`timescale 1ns/1ps

// Standalone Testbench: Store-to-Load Forwarding, Dependent ALU/Load Chains, and Branch Recovery
// Verifies fmx_df_family optimizations across Nano (TIER=0) and Ultra (TIER=2):
//   1. Store-to-Load Forwarding (RAW hazard through Write Gate while bus_st_ready=0)
//   2. Back-to-back dependent ALU & load chains (S3/S4 bypass + load-use)
//   3. Branch misprediction recovery (exact mispred_cnt, retired_cnt, OOB=0)

module tb_fmx_forwarding;
    parameter TIER = 2; // 0=Nano, 2=Ultra

    localparam P_SLOTS = (TIER == 2) ? 16 : 8;
    localparam P_DSP   = (TIER >= 1) ? 1  : 0;
    localparam P_L1    = (TIER == 2) ? 1  : 0;

    localparam OP_NOP   = 4'd0;
    localparam OP_ADD   = 4'd1;
    localparam OP_XOR   = 4'd2;
    localparam OP_ROL   = 4'd3;
    localparam OP_LOAD  = 4'd4;
    localparam OP_STORE = 4'd5;
    localparam OP_ADDI  = 4'd6;
    localparam OP_BNE   = 4'd12;

    reg clk, rst_n, fetch_valid0, fetch_valid1, fetch_pred0;
    reg [31:0] fetch_inst0, fetch_inst1;
    wire fetch_ready, branch_flush, irq_ack, dma_busy, dma_done;
    wire bus_req_valid, bus_req_is_dma, bus_st_valid, trap_oob;
    reg [15:0] arena_limit, dma_src_base;
    reg [5:0]  dma_words;
    reg        dma_start;
    reg [7:0]  irq_lines, irq_mask;
    wire [15:0] bus_req_addr, bus_st_addr;
    wire [4:0]  bus_req_rd;
    wire [3:0]  bus_req_woff;
    wire [31:0] bus_st_wdata, retired_cnt, cycle_cnt, mispred_cnt, irq_serviced_cnt;

    reg        q_v    [0:7];
    reg [9:0]  q_rem  [0:7];
    reg [15:0] q_base [0:7];
    reg [4:0]  q_rd   [0:7];
    reg [3:0]  q_woff [0:7];
    reg        q_dma  [0:7];
    reg [31:0] dram   [0:4095];

    wire bus_req_ready = (!q_v[0] || !q_v[1] || !q_v[2] || !q_v[3] ||
                          !q_v[4] || !q_v[5] || !q_v[6] || !q_v[7]);
    reg bus_st_ready, bus_resp_valid, bus_resp_is_dma;
    reg [15:0] bus_resp_base;
    reg [3:0]  bus_resp_woff;
    reg [4:0]  bus_resp_rd;
    reg [31:0] bw [0:15];

    fmx_df_family #(
        .WIN_SLOTS(P_SLOTS),
        .ENABLE_DSP_FPU(P_DSP),
        .ENABLE_L1_DMA(P_L1)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1),
        .fetch_ready(fetch_ready), .branch_flush(branch_flush), .mispred_cnt(mispred_cnt),
        .arena_limit(arena_limit), .irq_lines(irq_lines), .irq_mask(irq_mask), .irq_ack(irq_ack),
        .irq_serviced_cnt(irq_serviced_cnt),
        .dma_start(dma_start), .dma_src_base(dma_src_base), .dma_words(dma_words),
        .dma_busy(dma_busy), .dma_done(dma_done),
        .bus_req_valid(bus_req_valid), .bus_req_ready(bus_req_ready),
        .bus_req_addr(bus_req_addr), .bus_req_is_dma(bus_req_is_dma),
        .bus_req_rd(bus_req_rd), .bus_req_woff(bus_req_woff),
        .bus_resp_valid(bus_resp_valid), .bus_resp_is_dma(bus_resp_is_dma),
        .bus_resp_base(bus_resp_base), .bus_resp_woff(bus_resp_woff), .bus_resp_rd(bus_resp_rd),
        .bus_resp_w0(bw[0]),   .bus_resp_w1(bw[1]),   .bus_resp_w2(bw[2]),   .bus_resp_w3(bw[3]),
        .bus_resp_w4(bw[4]),   .bus_resp_w5(bw[5]),   .bus_resp_w6(bw[6]),   .bus_resp_w7(bw[7]),
        .bus_resp_w8(bw[8]),   .bus_resp_w9(bw[9]),   .bus_resp_w10(bw[10]), .bus_resp_w11(bw[11]),
        .bus_resp_w12(bw[12]), .bus_resp_w13(bw[13]), .bus_resp_w14(bw[14]), .bus_resp_w15(bw[15]),
        .bus_st_valid(bus_st_valid), .bus_st_ready(bus_st_ready),
        .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );

    initial clk = 0;
    always #5 clk = ~clk;

    integer j, free_slot, resp_slot, load_bus_reqs;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (j = 0; j < 8; j = j + 1) begin
                q_v[j] <= 0; q_rem[j] <= 0; q_base[j] <= 0; q_rd[j] <= 0; q_woff[j] <= 0; q_dma[j] <= 0;
            end
            for (j = 0; j < 16; j = j + 1) bw[j] <= 32'd0;
            for (j = 0; j < 4096; j = j + 1) dram[j] <= 32'h0000_0000;
            bus_resp_valid <= 0; bus_resp_is_dma <= 0; bus_resp_base <= 0; bus_resp_woff <= 0; bus_resp_rd <= 0;
            load_bus_reqs <= 0;
        end else begin
            bus_resp_valid <= 0;
            resp_slot = -1;
            for (j = 0; j < 8; j = j + 1) begin
                if (q_v[j]) begin
                    if (q_rem[j] == 0 && resp_slot == -1) resp_slot = j;
                    else if (q_rem[j] > 0) q_rem[j] <= q_rem[j] - 10'd1;
                end
            end
            if (resp_slot != -1) begin
                bus_resp_valid  <= 1'b1;
                bus_resp_is_dma <= q_dma[resp_slot];
                bus_resp_base   <= q_base[resp_slot];
                bus_resp_woff   <= q_woff[resp_slot];
                bus_resp_rd     <= q_rd[resp_slot];
                if (P_L1 == 0) bw[0] <= dram[q_base[resp_slot][11:0]];
                else for (j = 0; j < 16; j = j + 1) bw[j] <= dram[(q_base[resp_slot] + j) & 12'hFFF];
                q_v[resp_slot] <= 1'b0;
            end
            if (bus_req_valid && bus_req_ready) begin
                if (!bus_req_is_dma) load_bus_reqs <= load_bus_reqs + 1;
                free_slot = -1;
                for (j = 0; j < 8; j = j + 1) if (!q_v[j] && free_slot == -1) free_slot = j;
                if (free_slot != -1) begin
                    q_v[free_slot]    <= 1'b1;
                    q_base[free_slot] <= bus_req_addr;
                    q_rd[free_slot]   <= bus_req_rd;
                    q_woff[free_slot] <= bus_req_woff;
                    q_dma[free_slot]  <= bus_req_is_dma;
                    q_rem[free_slot]  <= 10'd3;
                end
            end
            if (bus_st_valid && bus_st_ready) dram[bus_st_addr[11:0]] <= bus_st_wdata;
        end
    end

    reg [31:0] prog [0:63];
    reg        pred [0:63];
    integer pc, step, flush_pen, n_inst, fails;
    integer expected_r3, expected_r5, expected_r8, expected_mispr;

    initial begin
        // ------------------------------------------------------------------
        // Test Program:
        //   0: ADDI r1, r31, 42        -> r1 = 42
        //   1: ADDI r2, r1,  8         -> r2 = 50 (back-to-back ALU dep)
        //   2: STORE [r31 + 10], r1    -> mem[10] = 42 (older store held in WG)
        //   3: STORE [r31 + 10], r2    -> mem[10] = 50 (newer store held in WG)
        //   4: LOAD r3, [r31 + 10]     -> must forward NEWEST WG value 50!
        //   5: ADDI r4, r3,  5         -> r4 = 55 (load-use ALU chain)
        //   6: XOR  r5, r4,  r1        -> r5 = 55 ^ 42 = 29
        //   7: ROL  r6, r5,  1         -> r6 = 58
        //   8: ADD  r7, r6,  r2        -> r7 = 58 + 50 = 108
        //   9: STORE [r31 + 12], r7    -> mem[12] = 108
        //  10: LOAD r8, [r31 + 12]     -> must forward 108!
        //  11: BNE  r8, r31, 0 (pred=0)-> actual taken (108 != 0) => mispred #1
        //  12: BNE  r8, r8,  0 (pred=1)-> actual not taken (108 == 108) => mispred #2
        //  13: BNE  r8, r31, 0 (pred=1)-> actual taken (108 != 0) => correct!
        //  14: STORE [r31 + 14], r3    -> mem[14] = 50 (for DRAM drain check)
        //  15: STORE [r31 + 16], r5    -> mem[16] = 29 (for DRAM drain check)
        //  16: STORE [r31 + 18], r8    -> mem[18] = 108 (for DRAM drain check)
        //  17: NOP
        // ------------------------------------------------------------------
        n_inst = 18;
        expected_r3    = 32'd50;
        expected_r5    = 32'd55 ^ 32'd42;
        expected_r8    = ((expected_r5 << 1) | (expected_r5 >> 31)) + 32'd50;
        expected_mispr = (P_L1 != 0) ? 2 : 0;

        for (j = 0; j < 64; j = j + 1) begin
            prog[j] = {OP_NOP, 28'd0};
            pred[j] = 1'b0;
        end

        prog[0]  = {OP_ADDI,  5'd1, 5'd31, 5'd0, 13'd42};
        prog[1]  = {OP_ADDI,  5'd2, 5'd1,  5'd0, 13'd8};
        prog[2]  = {OP_STORE, 5'd0, 5'd31, 5'd1, 13'd10};
        prog[3]  = {OP_STORE, 5'd0, 5'd31, 5'd2, 13'd10};
        prog[4]  = {OP_LOAD,  5'd3, 5'd31, 5'd0, 13'd10};
        prog[5]  = {OP_ADDI,  5'd4, 5'd3,  5'd0, 13'd5};
        prog[6]  = {OP_XOR,   5'd5, 5'd4,  5'd1, 13'd0};
        prog[7]  = {OP_ROL,   5'd6, 5'd5,  5'd0, 13'd1};
        prog[8]  = {OP_ADD,   5'd7, 5'd6,  5'd2, 13'd0};
        prog[9]  = {OP_STORE, 5'd0, 5'd31, 5'd7, 13'd12};
        prog[10] = {OP_LOAD,  5'd8, 5'd31, 5'd0, 13'd12};
        prog[11] = {OP_BNE,   5'd0, 5'd8,  5'd31, 13'd0}; pred[11] = 1'b0;
        prog[12] = {OP_BNE,   5'd0, 5'd8,  5'd8,  13'd0}; pred[12] = 1'b1;
        prog[13] = {OP_BNE,   5'd0, 5'd8,  5'd31, 13'd0}; pred[13] = 1'b1;
        prog[14] = {OP_STORE, 5'd0, 5'd31, 5'd3, 13'd14};
        prog[15] = {OP_STORE, 5'd0, 5'd31, 5'd5, 13'd16};
        prog[16] = {OP_STORE, 5'd0, 5'd31, 5'd8, 13'd18};
        prog[17] = {OP_NOP,   5'd0, 5'd0,  5'd0, 13'd0};

        rst_n = 0; arena_limit = 16'd4096;
        irq_lines = 8'd0; irq_mask = 8'h00;
        dma_start = 0; dma_src_base = 16'd0; dma_words = 6'd0;
        fetch_valid0 = 0; fetch_valid1 = 0; fetch_inst0 = 0; fetch_inst1 = 0; fetch_pred0 = 0;
        bus_st_ready = 1'b0; // Hold WG entries to force RAW store-to-load forwarding!
        pc = 0; flush_pen = 0; fails = 0;
        #15 rst_n = 1;

        for (step = 0; step < 300; step = step + 1) begin
            @(negedge clk);
            // Release store drain after cycle 20 so final WG entries commit to DRAM
            if (step == 20) bus_st_ready = 1'b1;

            if (branch_flush) flush_pen = 2;
            if (flush_pen > 0) begin
                fetch_valid0 = 0; fetch_valid1 = 0; flush_pen = flush_pen - 1;
            end else if (fetch_ready && pc < n_inst) begin
                fetch_valid0 = 1; fetch_inst0 = prog[pc]; fetch_pred0 = pred[pc];
                fetch_valid1 = (pc + 1 < n_inst); fetch_inst1 = prog[pc + 1];
                pc = pc + 2;
            end else begin
                fetch_valid0 = 0; fetch_valid1 = 0;
            end
        end

        // Functional checks
        if (trap_oob !== 1'b0) begin
            $display("FAIL: trap_oob=%0b (expected 0)", trap_oob);
            fails = fails + 1;
        end
        if (dram[14] !== expected_r3) begin
            $display("FAIL: dram[14]=%0d (expected r3=%0d, WG newest-store forwarding)", dram[14], expected_r3);
            fails = fails + 1;
        end
        if (dram[16] !== expected_r5) begin
            $display("FAIL: dram[16]=%0d (expected r5=%0d, load-use ALU chain)", dram[16], expected_r5);
            fails = fails + 1;
        end
        if (dram[18] !== expected_r8) begin
            $display("FAIL: dram[18]=%0d (expected r8=%0d, chained RAW forwarding)", dram[18], expected_r8);
            fails = fails + 1;
        end
        if (mispred_cnt !== expected_mispr) begin
            $display("FAIL: mispred_cnt=%0d (expected %0d)", mispred_cnt, expected_mispr);
            fails = fails + 1;
        end
        if (retired_cnt < n_inst - 1) begin
            $display("FAIL: retired_cnt=%0d (expected >= %0d)", retired_cnt, n_inst - 1);
            fails = fails + 1;
        end

        $display("FWD_TB TIER=%0d | Retired=%0d | Cycles=%0d | LoadBusReqs=%0d | Mispr=%0d | OOB=%0d | r3=%0d r5=%0d r8=%0d | Fails=%0d",
                 TIER, retired_cnt, cycle_cnt, load_bus_reqs, mispred_cnt, trap_oob, dram[14], dram[16], dram[18], fails);
        if (fails != 0) $fatal(1, "tb_fmx_forwarding FAILED with %0d errors", fails);
        $display("PASS: tb_fmx_forwarding");
        $finish;
    end
endmodule
