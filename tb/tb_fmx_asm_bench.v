`timescale 1ns/1ps

// Hex-Loading Assembly Benchmark Testbench for fmx_df_family (Verilog-2005)
// Usage example (Icarus Verilog):
//   iverilog -g2005 -PTIER=2 -PHEX_FILE='"benchmarks/matmul_4x4_dma.hex"' \
//     -PBENCH_NAME='"matmul_4x4_dma"' -o sim_bench.vvp \
//     rtl/fmx_df_family.v tb/tb_fmx_asm_bench.v
//   vvp sim_bench.vvp

module tb_fmx_asm_bench;
    parameter TIER         = 0;
    parameter HEX_FILE     = "benchmarks/crc32_stream.hex";
    parameter BENCH_NAME   = "crc32_stream";
    parameter MAX_CYCLES   = 8000;
    parameter PROG_MAX     = 512;
    parameter ARENA_LIMIT  = 4096;
    parameter DRAM_LATENCY = 4;      // 4-cyc scratchpad default; set 180 for DRAM
    parameter DMA_ENABLE   = 0;      // 1 to trigger initial 48-word DMA preload on Ultra

    localparam P_SLOTS = (TIER == 2) ? 16 : 8;
    localparam P_DSP   = (TIER >= 1) ? 1  : 0;
    localparam P_L1    = (TIER == 2) ? 1  : 0;
    localparam [3:0] OP_BNE = 4'd12;

    reg clk;
    reg rst_n;
    reg fetch_valid0;
    reg fetch_valid1;
    reg fetch_pred0;
    reg [31:0] fetch_inst0;
    reg [31:0] fetch_inst1;

    wire fetch_ready;
    wire branch_flush;
    wire dma_busy;
    wire dma_done;
    wire irq_ack;
    wire bus_req_valid;
    wire bus_req_is_dma;
    wire bus_st_valid;
    wire trap_oob;
    wire [15:0] bus_req_addr;
    wire [15:0] bus_st_addr;
    wire [4:0]  bus_req_rd;
    wire [3:0]  bus_req_woff;
    wire [31:0] bus_st_wdata;
    wire [31:0] retired_cnt;
    wire [31:0] cycle_cnt;
    wire [31:0] mispred_cnt;
    wire [31:0] irq_serviced_cnt;

    reg [15:0] arena_limit;
    reg [15:0] dma_src_base;
    reg [5:0]  dma_words;
    reg        dma_start;
    reg [7:0]  irq_lines;
    reg [7:0]  irq_mask;

    // 8-entry outstanding memory request queue
    reg        q_v    [0:7];
    reg [9:0]  q_rem  [0:7];
    reg [15:0] q_base [0:7];
    reg [4:0]  q_rd   [0:7];
    reg [3:0]  q_woff [0:7];
    reg        q_dma  [0:7];
    reg [31:0] dram   [0:4095];

    wire bus_req_ready = (!q_v[0] || !q_v[1] || !q_v[2] || !q_v[3] ||
                          !q_v[4] || !q_v[5] || !q_v[6] || !q_v[7]);

    reg        bus_st_ready;
    reg        bus_resp_valid;
    reg        bus_resp_is_dma;
    reg [15:0] bus_resp_base;
    reg [3:0]  bus_resp_woff;
    reg [4:0]  bus_resp_rd;
    reg [31:0] bw [0:15];

    fmx_df_family #(
        .WIN_SLOTS(P_SLOTS),
        .ENABLE_DSP_FPU(P_DSP),
        .ENABLE_L1_DMA(P_L1)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .fetch_valid0(fetch_valid0),
        .fetch_inst0(fetch_inst0),
        .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1),
        .fetch_inst1(fetch_inst1),
        .fetch_ready(fetch_ready),
        .branch_flush(branch_flush),
        .mispred_cnt(mispred_cnt),
        .arena_limit(arena_limit),
        .irq_lines(irq_lines),
        .irq_mask(irq_mask),
        .irq_ack(irq_ack),
        .irq_serviced_cnt(irq_serviced_cnt),
        .dma_start(dma_start),
        .dma_src_base(dma_src_base),
        .dma_words(dma_words),
        .dma_busy(dma_busy),
        .dma_done(dma_done),
        .bus_req_valid(bus_req_valid),
        .bus_req_ready(bus_req_ready),
        .bus_req_addr(bus_req_addr),
        .bus_req_is_dma(bus_req_is_dma),
        .bus_req_rd(bus_req_rd),
        .bus_req_woff(bus_req_woff),
        .bus_resp_valid(bus_resp_valid),
        .bus_resp_is_dma(bus_resp_is_dma),
        .bus_resp_base(bus_resp_base),
        .bus_resp_woff(bus_resp_woff),
        .bus_resp_rd(bus_resp_rd),
        .bus_resp_w0(bw[0]),   .bus_resp_w1(bw[1]),   .bus_resp_w2(bw[2]),   .bus_resp_w3(bw[3]),
        .bus_resp_w4(bw[4]),   .bus_resp_w5(bw[5]),   .bus_resp_w6(bw[6]),   .bus_resp_w7(bw[7]),
        .bus_resp_w8(bw[8]),   .bus_resp_w9(bw[9]),   .bus_resp_w10(bw[10]), .bus_resp_w11(bw[11]),
        .bus_resp_w12(bw[12]), .bus_resp_w13(bw[13]), .bus_resp_w14(bw[14]), .bus_resp_w15(bw[15]),
        .bus_st_valid(bus_st_valid),
        .bus_st_ready(bus_st_ready),
        .bus_st_addr(bus_st_addr),
        .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob),
        .retired_cnt(retired_cnt),
        .cycle_cnt(cycle_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Arena memory + burst/single response model
    integer j, free_slot, resp_slot;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (j = 0; j < 8; j = j + 1) begin
                q_v[j]    <= 1'b0;
                q_rem[j]  <= 10'd0;
                q_base[j] <= 16'd0;
                q_rd[j]   <= 5'd0;
                q_woff[j] <= 4'd0;
                q_dma[j]  <= 1'b0;
            end
            for (j = 0; j < 16; j = j + 1) bw[j] <= 32'd0;
            for (j = 0; j < 4096; j = j + 1) dram[j] <= 32'h3F800000 + j;
            bus_resp_valid  <= 1'b0;
            bus_resp_is_dma <= 1'b0;
            bus_resp_base   <= 16'd0;
            bus_resp_woff   <= 4'd0;
            bus_resp_rd     <= 5'd0;
            bus_st_ready    <= 1'b1;
        end else begin
            bus_resp_valid <= 1'b0;
            resp_slot = -1;
            for (j = 0; j < 8; j = j + 1) begin
                if (q_v[j]) begin
                    if (q_rem[j] == 10'd0 && resp_slot == -1) resp_slot = j;
                    else if (q_rem[j] > 10'd0) q_rem[j] <= q_rem[j] - 10'd1;
                end
            end
            if (resp_slot != -1) begin
                bus_resp_valid  <= 1'b1;
                bus_resp_is_dma <= q_dma[resp_slot];
                bus_resp_base   <= q_base[resp_slot];
                bus_resp_woff   <= q_woff[resp_slot];
                bus_resp_rd     <= q_rd[resp_slot];
                if (P_L1 == 0) begin
                    bw[0] <= dram[q_base[resp_slot][11:0]];
                end else begin
                    for (j = 0; j < 16; j = j + 1)
                        bw[j] <= dram[(q_base[resp_slot] + j) & 12'hFFF];
                end
                q_v[resp_slot] <= 1'b0;
            end
            if (bus_req_valid && bus_req_ready) begin
                free_slot = -1;
                for (j = 0; j < 8; j = j + 1)
                    if (!q_v[j] && free_slot == -1) free_slot = j;
                if (free_slot != -1) begin
                    q_v[free_slot]    <= 1'b1;
                    q_base[free_slot] <= bus_req_addr;
                    q_rd[free_slot]   <= bus_req_rd;
                    q_woff[free_slot] <= bus_req_woff;
                    q_dma[free_slot]  <= bus_req_is_dma;
                    if (DRAM_LATENCY > 1) q_rem[free_slot] <= DRAM_LATENCY - 1;
                    else q_rem[free_slot] <= 10'd0;
                end
            end
            if (bus_st_valid && bus_st_ready)
                dram[bus_st_addr[11:0]] <= bus_st_wdata;
        end
    end

    // Program memory + simple fetch-side branch target redirection state
    reg [31:0] prog [0:PROG_MAX-1];
    reg [1:0]  fe_bht [0:15];
    integer    prog_len;
    integer    pc;
    integer    step;
    integer    start_cyc;
    integer    done_cyc;
    integer    flush_pen;
    integer    drain_cnt;
    integer    last_ret;
    integer    last_br_pc;
    integer    last_br_target;
    reg        last_br_pred;
    integer    br_off;
    reg [31:0] inst0_w;
    reg [31:0] inst1_w;
    reg        inst0_is_bne;
    reg        inst1_is_bne;
    reg [3:0]  bht_idx;

    function integer sext13_fn;
        input [12:0] imm;
        begin
            if (imm[12]) sext13_fn = {19'h7FFFF, imm};
            else         sext13_fn = {19'h00000, imm};
        end
    endfunction

    initial begin
        for (j = 0; j < PROG_MAX; j = j + 1) prog[j] = 32'hXXXX_XXXX;
        for (j = 0; j < 16; j = j + 1) fe_bht[j] = 2'b10;

        $readmemh(HEX_FILE, prog);
        prog_len = 0;
        for (j = 0; j < PROG_MAX; j = j + 1) begin
            if (^prog[j] !== 1'bx && j == prog_len)
                prog_len = prog_len + 1;
        end
        if (prog_len == 0) begin
            $display("ERROR: No valid instructions loaded from %0s", HEX_FILE);
            $finish;
        end

        rst_n          = 1'b0;
        arena_limit    = ARENA_LIMIT;
        irq_lines      = 8'd0;
        irq_mask       = 8'd0;
        dma_start      = 1'b0;
        dma_src_base   = 16'd0;
        dma_words      = 6'd48;
        fetch_valid0   = 1'b0;
        fetch_valid1   = 1'b0;
        fetch_inst0    = 32'd0;
        fetch_inst1    = 32'd0;
        fetch_pred0    = 1'b0;
        pc             = 0;
        flush_pen      = 0;
        drain_cnt      = 0;
        last_ret       = 0;
        last_br_pc     = 0;
        last_br_target = 0;
        last_br_pred   = 1'b0;
        done_cyc       = 0;

        #15 rst_n = 1'b1;

        // Optional async DMA preload into Ultra 64B L1 lines before active run
        if (TIER == 2 && DMA_ENABLE != 0) begin
            @(negedge clk); dma_start = 1'b1;
            @(negedge clk); dma_start = 1'b0;
            repeat (220) @(negedge clk);
        end

        start_cyc = cycle_cnt;

        for (step = 0; step < MAX_CYCLES; step = step + 1) begin
            @(negedge clk);

            if (trap_oob) begin
                done_cyc = cycle_cnt - start_cyc;
                step = MAX_CYCLES;
            end else begin
                if (branch_flush) begin
                    flush_pen = 3;
                    bht_idx = last_br_pc[3:0];
                    // Redirect PC to opposite path of the mispredicted branch
                    if (last_br_pred) begin
                        pc = last_br_pc + 1;
                        if (fe_bht[bht_idx] != 2'b00) fe_bht[bht_idx] = fe_bht[bht_idx] - 2'd1;
                    end else begin
                        pc = last_br_target;
                        if (fe_bht[bht_idx] != 2'b11) fe_bht[bht_idx] = fe_bht[bht_idx] + 2'd1;
                    end
                    if (pc < 0) pc = 0;
                    if (pc > prog_len) pc = prog_len;
                end

                if (flush_pen > 0) begin
                    fetch_valid0 = 1'b0;
                    fetch_valid1 = 1'b0;
                    flush_pen = flush_pen - 1;
                end else if (fetch_ready && pc < prog_len) begin
                    inst0_w = prog[pc];
                    inst0_is_bne = (inst0_w[31:28] == OP_BNE);
                    fetch_valid0 = 1'b1;
                    fetch_inst0  = inst0_w;

                    if (inst0_is_bne) begin
                        bht_idx = pc[3:0];
                        br_off = sext13_fn(inst0_w[12:0]);
                        fetch_pred0    = fe_bht[bht_idx][1];
                        last_br_pc     = pc;
                        last_br_target = pc + br_off;
                        last_br_pred   = fetch_pred0;
                        // Stop fetch packet at branch for clean redirection
                        fetch_valid1 = 1'b0;
                        fetch_inst1  = 32'd0;
                        if (fetch_pred0 && (pc + br_off >= 0) && (pc + br_off < prog_len))
                            pc = pc + br_off;
                        else
                            pc = pc + 1;
                    end else begin
                        fetch_pred0 = 1'b0;
                        if (pc + 1 < prog_len) begin
                            inst1_w = prog[pc + 1];
                            inst1_is_bne = (inst1_w[31:28] == OP_BNE);
                            if (inst1_is_bne) begin
                                fetch_valid1 = 1'b0;
                                fetch_inst1  = 32'd0;
                                pc = pc + 1;
                            end else begin
                                fetch_valid1 = 1'b1;
                                fetch_inst1  = inst1_w;
                                pc = pc + 2;
                            end
                        end else begin
                            fetch_valid1 = 1'b0;
                            fetch_inst1  = 32'd0;
                            pc = pc + 1;
                        end
                    end
                    drain_cnt = 0;
                end else begin
                    fetch_valid0 = 1'b0;
                    fetch_valid1 = 1'b0;
                    if (pc >= prog_len) begin
                        if (retired_cnt == last_ret) drain_cnt = drain_cnt + 1;
                        else drain_cnt = 0;
                        if (drain_cnt >= 48) begin
                            done_cyc = cycle_cnt - start_cyc;
                            step = MAX_CYCLES;
                        end
                    end
                end
                last_ret = retired_cnt;
            end
        end

        if (done_cyc == 0) done_cyc = cycle_cnt - start_cyc;

        $display("BENCH=%0s | Retired=%0d | Cycles=%0d | IPC=%.3f | Mispr=%0d | OOB=%0d",
                 BENCH_NAME,
                 retired_cnt,
                 done_cyc,
                 (done_cyc > 0) ? (retired_cnt * 1.0) / done_cyc : 0.0,
                 mispred_cnt,
                 trap_oob);
        $finish;
    end
endmodule
