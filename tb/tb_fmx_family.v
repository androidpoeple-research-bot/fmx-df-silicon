`timescale 1ns/1ps

// Unified Testbench for fmx_df_family (Nano / Pro / Ultra) with EXACT $dumpoff VCD energy capture!
//   TIER=0 (Nano)  : SCEN=0 (4-cyc Scratchpad Mixed)
//   TIER=1 (Pro)   : SCEN=0 (4-cyc Scratchpad Mixed), SCEN=1 (DSP+FP32), SCEN=2 (DIV+IRQ torture)
//   TIER=2 (Ultra) : SCEN=0 (180-cyc DRAM Burst), SCEN=1 (180-cyc DRAM DMA Ping-Pong), SCEN=2 (15% Branch Mispred)

module tb_fmx_family;
    parameter TIER = 0;
    parameter SCEN = 0;
    parameter VCD_OUT = "out.vcd";

    localparam P_SLOTS = (TIER == 2) ? 16 : 8;
    localparam P_DSP   = (TIER >= 1) ? 1  : 0;
    localparam P_L1    = (TIER == 2) ? 1  : 0;

    reg clk, rst_n, fetch_valid0, fetch_valid1, fetch_pred0;
    reg [31:0] fetch_inst0, fetch_inst1;
    wire fetch_ready, branch_flush, irq_ack, dma_busy, dma_done, bus_req_valid, bus_req_is_dma, bus_st_valid, trap_oob;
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

    wire bus_req_ready = (!q_v[0] || !q_v[1] || !q_v[2] || !q_v[3] || !q_v[4] || !q_v[5] || !q_v[6] || !q_v[7]);
    reg bus_st_ready, bus_resp_valid, bus_resp_is_dma;
    reg [15:0] bus_resp_base;
    reg [3:0]  bus_resp_woff;
    reg [4:0]  bus_resp_rd;
    reg [31:0] bw [0:15];

    fmx_df_family #(.WIN_SLOTS(P_SLOTS), .ENABLE_DSP_FPU(P_DSP), .ENABLE_L1_DMA(P_L1)) dut (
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

    integer j, free_slot, resp_slot;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (j = 0; j < 8; j = j + 1) begin
                q_v[j] <= 0; q_rem[j] <= 0; q_base[j] <= 0; q_rd[j] <= 0; q_woff[j] <= 0; q_dma[j] <= 0;
            end
            for (j = 0; j < 16; j = j + 1) bw[j] <= 32'd0;
            for (j = 0; j < 4096; j = j + 1) dram[j] <= 32'h3F800000 + j;
            bus_resp_valid <= 0; bus_resp_is_dma <= 0; bus_resp_base <= 0; bus_resp_woff <= 0; bus_resp_rd <= 0;
            bus_st_ready <= 1'b1;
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
                free_slot = -1;
                for (j = 0; j < 8; j = j + 1) if (!q_v[j] && free_slot == -1) free_slot = j;
                if (free_slot != -1) begin
                    q_v[free_slot]    <= 1'b1;
                    q_base[free_slot] <= bus_req_addr;
                    q_rd[free_slot]   <= bus_req_rd;
                    q_woff[free_slot] <= bus_req_woff;
                    q_dma[free_slot]  <= bus_req_is_dma;
                    // Ultra SCEN 0 & 1 use REAL 180-cycle DRAM; all Scratchpad/L1 tests use 4-cycle Scratchpad
                    if (TIER == 2 && (SCEN == 0 || SCEN == 1)) q_rem[free_slot] <= 10'd179;
                    else q_rem[free_slot] <= 10'd3;
                end
            end
            if (bus_st_valid && bus_st_ready) dram[bus_st_addr[11:0]] <= bus_st_wdata;
        end
    end

    reg [31:0] prog [0:255];
    reg        pred [0:255];
    integer pc, done_cyc, step, flush_pen, start_cyc;
    reg [4:0] b, lr0, lr1;
    reg [12:0] a0, a1;

    initial begin
        for (j = 0; j < 20; j = j + 1) begin
            b   = (j % 4) * 6;
            lr0 = 5'd24 + (j % 4);
            lr1 = 5'd28 + (j % 3);
            a0  = j * 2;
            a1  = j * 2 + 1;
            if (SCEN == 0 || (TIER == 2 && SCEN == 1)) begin
                // Standard 200-op Arena Mixed Stream
                prog[j*10 + 0] = {4'd4, lr0,    5'd31, 5'd0, a0};       pred[j*10 + 0] = 0;
                prog[j*10 + 1] = {4'd6, b+5'd0, b+5'd0, 5'd0, 13'd5};   pred[j*10 + 1] = 0;
                prog[j*10 + 2] = {4'd4, lr1,    5'd31, 5'd0, a1};       pred[j*10 + 2] = 0;
                prog[j*10 + 3] = {4'd6, b+5'd1, b+5'd1, 5'd0, 13'd9};   pred[j*10 + 3] = 0;
                prog[j*10 + 4] = {4'd3, b+5'd2, b+5'd0, 5'd0, 13'd7};   pred[j*10 + 4] = 0;
                prog[j*10 + 5] = {4'd3, b+5'd3, b+5'd1, 5'd0, 13'd13};  pred[j*10 + 5] = 0;
                prog[j*10 + 6] = {4'd2, b+5'd4, b+5'd2, b+5'd3, 13'd0}; pred[j*10 + 6] = 0;
                prog[j*10 + 7] = {4'd1, b+5'd5, b+5'd4, lr0, 13'd0};    pred[j*10 + 7] = 0;
                prog[j*10 + 8] = {4'd1, b+5'd0, b+5'd5, lr1, 13'd0};    pred[j*10 + 8] = 0;
                prog[j*10 + 9] = {4'd5, 5'd0,   5'd31, b+5'd0, 13'd60}; pred[j*10 + 9] = 0;
            end else if (TIER == 1 && SCEN == 1) begin
                // Pro DSP + FP32 Mix
                prog[j*10 + 0] = {4'd4,  lr0,    5'd31, 5'd0, a0};       pred[j*10 + 0] = 0;
                prog[j*10 + 1] = {4'd6,  b+5'd0, b+5'd0, 5'd0, 13'd5};   pred[j*10 + 1] = 0;
                prog[j*10 + 2] = {4'd7,  b+5'd2, b+5'd0, lr0,  13'd0};   pred[j*10 + 2] = 0;
                prog[j*10 + 3] = {4'd6,  b+5'd1, b+5'd1, 5'd0, 13'd9};   pred[j*10 + 3] = 0;
                prog[j*10 + 4] = {4'd11, b+5'd3, lr0,    b+5'd1, 13'd0}; pred[j*10 + 4] = 0;
                prog[j*10 + 5] = {4'd3,  b+5'd4, b+5'd1, 5'd0, 13'd7};   pred[j*10 + 5] = 0;
                prog[j*10 + 6] = {4'd8,  b+5'd5, b+5'd2, b+5'd4, 13'd0}; pred[j*10 + 6] = 0;
                prog[j*10 + 7] = {4'd10, b+5'd0, b+5'd3, lr0,    13'd0}; pred[j*10 + 7] = 0;
                prog[j*10 + 8] = {4'd2,  b+5'd1, b+5'd5, b+5'd4, 13'd0}; pred[j*10 + 8] = 0;
                prog[j*10 + 9] = {4'd5,  5'd0,   5'd31,  b+5'd0, 13'd60};pred[j*10 + 9] = 0;
            end else if (TIER == 1 && SCEN == 2) begin
                // Pro DIV + IRQ Torture
                prog[j*10 + 0] = {4'd4,  lr0,    5'd31, 5'd0, a0};       pred[j*10 + 0] = 0;
                prog[j*10 + 1] = {4'd6,  b+5'd0, b+5'd0, 5'd0, 13'd5};   pred[j*10 + 1] = 0;
                prog[j*10 + 2] = ((j % 2) == 0) ? {4'd9, b+5'd2, b+5'd0, lr0, 13'd0} : {4'd7, b+5'd2, b+5'd0, lr0, 13'd0};
                pred[j*10 + 2] = 0;
                prog[j*10 + 3] = {4'd6,  b+5'd1, b+5'd1, 5'd0, 13'd9};   pred[j*10 + 3] = 0;
                prog[j*10 + 4] = {4'd11, b+5'd3, lr0,    b+5'd1, 13'd0}; pred[j*10 + 4] = 0;
                prog[j*10 + 5] = {4'd3,  b+5'd4, b+5'd1, 5'd0, 13'd7};   pred[j*10 + 5] = 0;
                prog[j*10 + 6] = {4'd10, b+5'd5, b+5'd3, lr0,    13'd0}; pred[j*10 + 6] = 0;
                prog[j*10 + 7] = {4'd1,  b+5'd0, b+5'd4, b+5'd1, 13'd0}; pred[j*10 + 7] = 0;
                prog[j*10 + 8] = {4'd2,  b+5'd1, b+5'd5, b+5'd2, 13'd0}; pred[j*10 + 8] = 0;
                prog[j*10 + 9] = {4'd5,  5'd0,   5'd31,  b+5'd1, 13'd60};pred[j*10 + 9] = 0;
            end else begin
                // Ultra 15% Branch Mispredict Control Flow
                prog[j*10 + 0] = {4'd4,  lr0,    5'd31, 5'd0, a0};       pred[j*10 + 0] = 0;
                prog[j*10 + 1] = {4'd6,  b+5'd0, b+5'd0, 5'd0, 13'd5};   pred[j*10 + 1] = 0;
                prog[j*10 + 2] = {4'd12, 5'd0,   lr0,    5'd31, 13'd0};  pred[j*10 + 2] = 1;
                prog[j*10 + 3] = {4'd3,  b+5'd2, b+5'd0, 5'd0, 13'd7};   pred[j*10 + 3] = 0;
                prog[j*10 + 4] = {4'd7,  b+5'd3, b+5'd2, lr0,  13'd0};   pred[j*10 + 4] = 0;
                prog[j*10 + 5] = {4'd6,  b+5'd1, b+5'd1, 5'd0, 13'd9};   pred[j*10 + 5] = 0;
                prog[j*10 + 6] = {4'd12, 5'd0,   lr0,    5'd31, 13'd0};  pred[j*10 + 6] = ((j % 3) == 0) ? 0 : 1;
                prog[j*10 + 7] = {4'd2,  b+5'd4, b+5'd3, b+5'd1, 13'd0}; pred[j*10 + 7] = 0;
                prog[j*10 + 8] = {4'd1,  b+5'd5, b+5'd4, b+5'd2, 13'd0}; pred[j*10 + 8] = 0;
                prog[j*10 + 9] = {4'd5,  5'd0,   5'd31,  b+5'd5, 13'd60};pred[j*10 + 9] = 0;
            end
        end

        rst_n = 0; arena_limit = 16'd4096;
        irq_lines = 8'd0; irq_mask = (TIER == 1 && SCEN == 2) ? 8'hFF : 8'h00;
        dma_start = 0; dma_src_base = 16'd0; dma_words = 6'd48;
        fetch_valid0 = 0; fetch_valid1 = 0; fetch_inst0 = 0; fetch_inst1 = 0; fetch_pred0 = 0;
        pc = 0; done_cyc = 0; flush_pen = 0;
        #15 rst_n = 1;

        if (TIER == 2 && SCEN == 1) begin
            @(negedge clk); dma_start = 1;
            @(negedge clk); dma_start = 0;
            repeat (220) @(negedge clk);
        end

        // Exact Active-Window VCD Capture (ZERO idle contamination!)
        $dumpfile(VCD_OUT);
        $dumpvars(0, dut);
        start_cyc = cycle_cnt;

        for (step = 0; step < 3000; step = step + 1) begin
            @(negedge clk);
            if (TIER == 1 && SCEN == 2 && step > 10 && (step % 35 == 0) && done_cyc == 0)
                irq_lines = 8'b0000_0001 << (step % 4);
            else irq_lines = 8'd0;

            if (branch_flush) flush_pen = 3;
            if (flush_pen > 0) begin
                fetch_valid0 = 0; fetch_valid1 = 0; flush_pen = flush_pen - 1;
            end else if (fetch_ready && pc < 200) begin
                fetch_valid0 = 1; fetch_inst0 = prog[pc]; fetch_pred0 = pred[pc];
                fetch_valid1 = (pc + 1 < 200); fetch_inst1 = prog[pc + 1];
                pc = pc + 2;
            end else begin
                fetch_valid0 = 0; fetch_valid1 = 0;
            end
            if (retired_cnt >= 200 && done_cyc == 0) begin
                done_cyc = cycle_cnt - start_cyc;
                $dumpoff;
                step = 3000;
            end
        end

        $display("TIER=%0d SCEN=%0d | Retired=%0d | Cycles=%0d | IPC=%.3f | IRQs=%0d | Mispr=%0d | OOB=%0d",
                 TIER, SCEN, retired_cnt, done_cyc, 200.0 / (done_cyc > 0 ? done_cyc : 1), irq_serviced_cnt, mispred_cnt, trap_oob);
        $finish;
    end
endmodule
