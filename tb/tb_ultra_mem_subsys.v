`timescale 1ns/1ps

// Standalone Verilog-2005 Testbench for FMX-Ultra Memory Subsystem:
//   Test 1: fmx_icache_16k  - cold miss 4-beat 128-bit refill, dual-fetch hit, branch_flush redirect
//   Test 2: fmx_mshr_4entry - 4 concurrent overlapping MSHR refills with interleaved beat return
//   Test 3: fmx_mshr_4entry - Store-to-Load Forwarding (bypass latest pending store while drain stalled)
//   Test 4: fmx_ultra_soc_top - End-to-end execution over unified 128-bit burst memory model

module tb_ultra_mem_subsys;
    reg clk;
    reg rst_n;
    integer err_cnt;
    integer i, b;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // =========================================================================
    // Test 1: fmx_icache_16k
    // =========================================================================
    reg         ic_rst_n;
    reg  [31:0] ic_boot_pc;
    reg         ic_br_flush;
    reg  [31:0] ic_br_pc;
    reg         ic_fetch_ready;
    wire        ic_fv0, ic_fp0, ic_fv1;
    wire [31:0] ic_fi0, ic_fi1;
    wire        ic_req_v;
    reg         ic_req_r;
    wire [31:0] ic_req_addr;
    reg         ic_resp_v;
    reg [127:0] ic_resp_data;
    reg         ic_resp_last;
    wire [31:0] ic_hit_cnt, ic_miss_cnt;

    fmx_icache_16k u_tb_ic (
        .clk(clk), .rst_n(ic_rst_n),
        .boot_pc(ic_boot_pc), .branch_flush(ic_br_flush), .branch_pc(ic_br_pc),
        .fetch_ready(ic_fetch_ready),
        .fetch_valid0(ic_fv0), .fetch_inst0(ic_fi0), .fetch_pred0(ic_fp0),
        .fetch_valid1(ic_fv1), .fetch_inst1(ic_fi1),
        .imem_req_valid(ic_req_v), .imem_req_ready(ic_req_r), .imem_req_addr(ic_req_addr),
        .imem_resp_valid(ic_resp_v), .imem_resp_data(ic_resp_data), .imem_resp_last(ic_resp_last),
        .icache_hit_cnt(ic_hit_cnt), .icache_miss_cnt(ic_miss_cnt)
    );

    // =========================================================================
    // Test 2 & 3: fmx_mshr_4entry
    // =========================================================================
    reg         m_rst_n;
    reg         m_req_v;
    wire        m_req_r;
    reg  [15:0] m_req_addr;
    reg         m_req_is_dma;
    reg  [4:0]  m_req_rd;
    reg  [3:0]  m_req_woff;
    wire        m_resp_v, m_resp_is_dma;
    wire [15:0] m_resp_base;
    wire [3:0]  m_resp_woff;
    wire [4:0]  m_resp_rd;
    wire [31:0] m_w0, m_w1, m_w2, m_w3, m_w4, m_w5, m_w6, m_w7;
    wire [31:0] m_w8, m_w9, m_w10, m_w11, m_w12, m_w13, m_w14, m_w15;
    reg         m_st_v;
    wire        m_st_r;
    reg  [15:0] m_st_addr;
    reg  [31:0] m_st_wdata;
    wire        m_rd_req_v;
    reg         m_rd_req_r;
    wire [15:0] m_rd_req_addr;
    wire [1:0]  m_rd_req_id;
    reg         m_rd_resp_v;
    reg  [1:0]  m_rd_resp_id;
    reg [127:0] m_rd_resp_data;
    reg         m_rd_resp_last;
    wire        m_wr_req_v;
    reg         m_wr_req_r;
    wire [15:0] m_wr_req_addr;
    wire [127:0] m_wr_req_data;
    wire [15:0] m_wr_req_strb;
    wire [2:0]  m_busy_cnt;
    wire [31:0] m_fwd_hit_cnt, m_stall_cnt;

    fmx_mshr_4entry u_tb_mshr (
        .clk(clk), .rst_n(m_rst_n),
        .core_req_valid(m_req_v), .core_req_ready(m_req_r),
        .core_req_addr(m_req_addr), .core_req_is_dma(m_req_is_dma),
        .core_req_rd(m_req_rd), .core_req_woff(m_req_woff),
        .core_resp_valid(m_resp_v), .core_resp_is_dma(m_resp_is_dma),
        .core_resp_base(m_resp_base), .core_resp_woff(m_resp_woff), .core_resp_rd(m_resp_rd),
        .core_resp_w0(m_w0),   .core_resp_w1(m_w1),   .core_resp_w2(m_w2),   .core_resp_w3(m_w3),
        .core_resp_w4(m_w4),   .core_resp_w5(m_w5),   .core_resp_w6(m_w6),   .core_resp_w7(m_w7),
        .core_resp_w8(m_w8),   .core_resp_w9(m_w9),   .core_resp_w10(m_w10), .core_resp_w11(m_w11),
        .core_resp_w12(m_w12), .core_resp_w13(m_w13), .core_resp_w14(m_w14), .core_resp_w15(m_w15),
        .core_st_valid(m_st_v), .core_st_ready(m_st_r),
        .core_st_addr(m_st_addr), .core_st_wdata(m_st_wdata),
        .dmem_rd_req_valid(m_rd_req_v), .dmem_rd_req_ready(m_rd_req_r),
        .dmem_rd_req_addr(m_rd_req_addr), .dmem_rd_req_id(m_rd_req_id),
        .dmem_rd_resp_valid(m_rd_resp_v), .dmem_rd_resp_id(m_rd_resp_id),
        .dmem_rd_resp_data(m_rd_resp_data), .dmem_rd_resp_last(m_rd_resp_last),
        .dmem_wr_req_valid(m_wr_req_v), .dmem_wr_req_ready(m_wr_req_r),
        .dmem_wr_req_addr(m_wr_req_addr), .dmem_wr_req_data(m_wr_req_data), .dmem_wr_req_strb(m_wr_req_strb),
        .mshr_busy_cnt(m_busy_cnt), .mshr_fwd_hit_cnt(m_fwd_hit_cnt), .mshr_stall_cnt(m_stall_cnt)
    );

    // =========================================================================
    // Test 4: fmx_ultra_soc_top End-to-End
    // =========================================================================
    reg         soc_rst_n;
    reg  [31:0] soc_boot_pc, soc_br_pc;
    reg  [15:0] soc_arena_limit;
    reg  [7:0]  soc_irq_lines, soc_irq_mask;
    wire        soc_irq_ack;
    reg         soc_dma_start;
    reg  [15:0] soc_dma_src_base;
    reg  [5:0]  soc_dma_words;
    wire        soc_dma_busy, soc_dma_done;
    wire        soc_rd_req_v, soc_rd_req_src;
    wire        soc_rd_req_r;
    wire [31:0] soc_rd_req_addr;
    wire [1:0]  soc_rd_req_id;
    reg         soc_rd_resp_v, soc_rd_resp_src, soc_rd_resp_last;
    reg  [1:0]  soc_rd_resp_id;
    reg [127:0] soc_rd_resp_data;
    wire        soc_wr_req_v;
    reg         soc_wr_req_r;
    wire [31:0] soc_wr_req_addr;
    wire [127:0] soc_wr_req_data;
    wire [15:0] soc_wr_req_strb;
    wire        soc_trap_oob, soc_br_flush;
    wire [31:0] soc_mispred_cnt, soc_retired_cnt, soc_cycle_cnt;
    wire [31:0] soc_ic_hit, soc_ic_miss, soc_fwd_hit, soc_mshr_stall;
    wire [2:0]  soc_mshr_busy;

    assign soc_rd_req_r = !soc_mem_active;

    fmx_ultra_soc_top u_soc (
        .clk(clk), .rst_n(soc_rst_n),
        .boot_pc(soc_boot_pc), .branch_pc(soc_br_pc),
        .arena_limit(soc_arena_limit),
        .irq_lines(soc_irq_lines), .irq_mask(soc_irq_mask), .irq_ack(soc_irq_ack),
        .dma_start(soc_dma_start), .dma_src_base(soc_dma_src_base), .dma_words(soc_dma_words),
        .dma_busy(soc_dma_busy), .dma_done(soc_dma_done),
        .mem_rd_req_valid(soc_rd_req_v), .mem_rd_req_ready(soc_rd_req_r),
        .mem_rd_req_addr(soc_rd_req_addr), .mem_rd_req_src(soc_rd_req_src), .mem_rd_req_id(soc_rd_req_id),
        .mem_rd_resp_valid(soc_rd_resp_v), .mem_rd_resp_src(soc_rd_resp_src),
        .mem_rd_resp_id(soc_rd_resp_id), .mem_rd_resp_data(soc_rd_resp_data), .mem_rd_resp_last(soc_rd_resp_last),
        .mem_wr_req_valid(soc_wr_req_v), .mem_wr_req_ready(soc_wr_req_r),
        .mem_wr_req_addr(soc_wr_req_addr), .mem_wr_req_data(soc_wr_req_data), .mem_wr_req_strb(soc_wr_req_strb),
        .trap_oob(soc_trap_oob), .branch_flush(soc_br_flush), .mispred_cnt(soc_mispred_cnt),
        .retired_cnt(soc_retired_cnt), .cycle_cnt(soc_cycle_cnt),
        .icache_hit_cnt(soc_ic_hit), .icache_miss_cnt(soc_ic_miss),
        .mshr_busy_cnt(soc_mshr_busy), .mshr_fwd_hit_cnt(soc_fwd_hit), .mshr_stall_cnt(soc_mshr_stall)
    );

    // Simple 128-bit Burst Memory Model for Test 4
    reg [31:0]  soc_mem [0:1023];
    reg         soc_mem_active;
    reg [31:0]  soc_mem_base;
    reg         soc_mem_src;
    reg [1:0]   soc_mem_id;
    reg [1:0]   soc_mem_beat;
    integer     widx;

    always @(posedge clk or negedge soc_rst_n) begin
        if (!soc_rst_n) begin
            soc_mem_active   <= 1'b0;
            soc_mem_base     <= 32'd0;
            soc_mem_src      <= 1'b0;
            soc_mem_id       <= 2'd0;
            soc_mem_beat     <= 2'd0;
            soc_rd_resp_v    <= 1'b0;
            soc_rd_resp_src  <= 1'b0;
            soc_rd_resp_id   <= 2'd0;
            soc_rd_resp_data <= 128'd0;
            soc_rd_resp_last <= 1'b0;
            soc_wr_req_r     <= 1'b1;
        end else begin
            soc_rd_resp_v    <= 1'b0;
            soc_rd_resp_last <= 1'b0;
            if (!soc_mem_active) begin
                if (soc_rd_req_v && soc_rd_req_r) begin
                    soc_mem_active <= 1'b1;
                    soc_mem_base   <= soc_rd_req_addr;
                    soc_mem_src    <= soc_rd_req_src;
                    soc_mem_id     <= soc_rd_req_id;
                    soc_mem_beat   <= 2'd0;
                end
            end else begin
                widx = soc_mem_base[11:2] + {8'd0, soc_mem_beat, 2'b00};
                soc_rd_resp_v    <= 1'b1;
                soc_rd_resp_src  <= soc_mem_src;
                soc_rd_resp_id   <= soc_mem_id;
                soc_rd_resp_data <= {
                    soc_mem[(widx + 3) & 1023],
                    soc_mem[(widx + 2) & 1023],
                    soc_mem[(widx + 1) & 1023],
                    soc_mem[ widx      & 1023]
                };
                if (soc_mem_beat == 2'd3) begin
                    soc_rd_resp_last <= 1'b1;
                    soc_mem_active   <= 1'b0;
                    soc_mem_beat     <= 2'd0;
                end else begin
                    soc_mem_beat <= soc_mem_beat + 2'd1;
                end
            end
            if (soc_wr_req_v && soc_wr_req_r) begin
                if (soc_wr_req_strb[ 3: 0] == 4'hF) soc_mem[soc_wr_req_addr[11:2] + 0] <= soc_wr_req_data[ 31:  0];
                if (soc_wr_req_strb[ 7: 4] == 4'hF) soc_mem[soc_wr_req_addr[11:2] + 1] <= soc_wr_req_data[ 63: 32];
                if (soc_wr_req_strb[11: 8] == 4'hF) soc_mem[soc_wr_req_addr[11:2] + 2] <= soc_wr_req_data[ 95: 64];
                if (soc_wr_req_strb[15:12] == 4'hF) soc_mem[soc_wr_req_addr[11:2] + 3] <= soc_wr_req_data[127: 96];
            end
        end
    end

    integer resp_seen;
    reg [31:0] expected_rd_data;

    initial begin
        err_cnt          = 0;
        ic_rst_n         = 1'b0;
        ic_boot_pc       = 32'h0000_0000;
        ic_br_flush      = 1'b0;
        ic_br_pc         = 32'h0000_0040;
        ic_fetch_ready   = 1'b1;
        ic_req_r         = 1'b1;
        ic_resp_v        = 1'b0;
        ic_resp_data     = 128'd0;
        ic_resp_last     = 1'b0;

        m_rst_n          = 1'b0;
        m_req_v          = 1'b0;
        m_req_addr       = 16'd0;
        m_req_is_dma     = 1'b0;
        m_req_rd         = 5'd0;
        m_req_woff       = 4'd0;
        m_st_v           = 1'b0;
        m_st_addr        = 16'd0;
        m_st_wdata       = 32'd0;
        m_rd_req_r       = 1'b1;
        m_rd_resp_v      = 1'b0;
        m_rd_resp_id     = 2'd0;
        m_rd_resp_data   = 128'd0;
        m_rd_resp_last   = 1'b0;
        m_wr_req_r       = 1'b0;

        soc_rst_n        = 1'b0;
        soc_boot_pc      = 32'h0000_0000;
        soc_br_pc        = 32'h0000_0040;
        soc_arena_limit  = 16'h03FF;
        soc_irq_lines    = 8'd0;
        soc_irq_mask     = 8'hFF;
        soc_dma_start    = 1'b0;
        soc_dma_src_base = 16'd0;
        soc_dma_words    = 6'd0;

        // Program memory for Test 4: ADDI / ADD / XOR / NOP stream
        for (i = 0; i < 1024; i = i + 1) soc_mem[i] = 32'd0;
        // OP_ADDI = 4'd6: {op[31:28], rd[27:23], rs1[22:18], imm[12:0]}
        soc_mem[0] = {4'd6, 5'd1, 5'd0, 5'd0, 13'd7};   // ADDI r1, r0, 7
        soc_mem[1] = {4'd6, 5'd2, 5'd0, 5'd0, 13'd11};  // ADDI r2, r0, 11
        soc_mem[2] = {4'd1, 5'd3, 5'd1, 5'd2, 13'd0};   // ADD  r3, r1, r2
        soc_mem[3] = {4'd2, 5'd4, 5'd3, 5'd1, 13'd0};   // XOR  r4, r3, r1
        soc_mem[4] = {4'd6, 5'd5, 5'd4, 5'd0, 13'd3};   // ADDI r5, r4, 3
        soc_mem[5] = {4'd1, 5'd6, 5'd5, 5'd2, 13'd0};   // ADD  r6, r5, r2

        // Release resets sequentially per sub-test
        repeat (3) @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: I-Cache cold miss -> 4-beat refill -> dual-fetch hit
        // ---------------------------------------------------------------------
        ic_rst_n = 1'b1;
        repeat (4) @(posedge clk);
        if (!ic_req_v || ic_req_addr !== 32'h0000_0000) begin
            $display("FAIL Test1: Expected I-Cache miss request at 0x0, got valid=%b addr=%h", ic_req_v, ic_req_addr);
            err_cnt = err_cnt + 1;
        end
        // Supply 4 beats of 128-bit data (words 0..15 = 0xA000_0000 + word)
        @(posedge clk);
        for (b = 0; b < 4; b = b + 1) begin
            ic_resp_v    <= 1'b1;
            ic_resp_data <= {
                32'hA000_0000 + b*4 + 3,
                32'hA000_0000 + b*4 + 2,
                32'hA000_0000 + b*4 + 1,
                32'hA000_0000 + b*4 + 0
            };
            ic_resp_last <= (b == 3);
            @(posedge clk);
        end
        ic_resp_v    <= 1'b0;
        ic_resp_last <= 1'b0;

        repeat (2) @(posedge clk);
        if (!ic_fv0 || !ic_fv1 || ic_fi0 !== 32'hA000_0000 || ic_fi1 !== 32'hA000_0001) begin
            $display("FAIL Test1: Expected dual-fetch hit (A0000000, A0000001), got v0=%b v1=%b i0=%h i1=%h",
                     ic_fv0, ic_fv1, ic_fi0, ic_fi1);
            err_cnt = err_cnt + 1;
        end

        // Check branch redirect triggers a new miss to 0x40
        ic_br_flush <= 1'b1;
        ic_br_pc    <= 32'h0000_0040;
        @(posedge clk);
        ic_br_flush <= 1'b0;
        repeat (4) @(posedge clk);
        if (!ic_req_v || ic_req_addr !== 32'h0000_0040) begin
            $display("FAIL Test1: Expected branch redirect miss at 0x40, got valid=%b addr=%h", ic_req_v, ic_req_addr);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS Test1: fmx_icache_16k miss/refill/dual-fetch/branch-redirect");
        end

        // ---------------------------------------------------------------------
        // Test 2: 4-entry overlapping MSHR refills
        // ---------------------------------------------------------------------
        m_rst_n = 1'b1;
        @(posedge clk);
        for (i = 0; i < 4; i = i + 1) begin
            m_req_v      <= 1'b1;
            m_req_addr   <= 16'h0100 + i * 16'h0010;
            m_req_is_dma <= 1'b0;
            m_req_rd     <= i[4:0] + 5'd1;
            m_req_woff   <= 4'd0;
            @(posedge clk);
        end
        m_req_v <= 1'b0;
        repeat (5) @(posedge clk);
        if (m_busy_cnt !== 3'd4) begin
            $display("FAIL Test2: Expected mshr_busy_cnt=4, got %d", m_busy_cnt);
            err_cnt = err_cnt + 1;
        end
        // Return interleaved beats across IDs 0..3
        resp_seen = 0;
        for (b = 0; b < 4; b = b + 1) begin
            for (i = 0; i < 4; i = i + 1) begin
                m_rd_resp_v    <= 1'b1;
                m_rd_resp_id   <= i[1:0];
                m_rd_resp_data <= {4{32'hB000_0000 + (i << 8) + b}};
                m_rd_resp_last <= (b == 3);
                @(posedge clk);
                if (m_resp_v) resp_seen = resp_seen + 1;
            end
        end
        m_rd_resp_v    <= 1'b0;
        m_rd_resp_last <= 1'b0;
        for (i = 0; i < 8; i = i + 1) begin
            @(posedge clk);
            if (m_resp_v) resp_seen = resp_seen + 1;
        end
        if (resp_seen != 4) begin
            $display("FAIL Test2: Expected 4 MSHR completions, got %d", resp_seen);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS Test2: fmx_mshr_4entry 4-entry overlapping interleaved refills");
        end

        // ---------------------------------------------------------------------
        // Test 3: Store-to-Load Forwarding hit
        // ---------------------------------------------------------------------
        m_wr_req_r <= 1'b0; // Keep store buffer from draining
        m_st_v     <= 1'b1;
        m_st_addr  <= 16'h0204;
        m_st_wdata <= 32'hCAFE_BABE;
        @(posedge clk);
        m_st_v     <= 1'b0;
        // Overwrite with newer store to same address to verify newest-wins forwarding
        m_st_v     <= 1'b1;
        m_st_addr  <= 16'h0204;
        m_st_wdata <= 32'hDEAD_BEEF;
        @(posedge clk);
        m_st_v     <= 1'b0;
        @(posedge clk);

        m_req_v      <= 1'b1;
        m_req_addr   <= 16'h0200;
        m_req_woff   <= 4'd4;
        m_req_rd     <= 5'd9;
        m_req_is_dma <= 1'b0;
        @(posedge clk);
        m_req_v      <= 1'b0;
        @(posedge clk);
        expected_rd_data = 32'hDEAD_BEEF;
        if (m_fwd_hit_cnt < 32'd1 || m_w4 !== expected_rd_data) begin
            $display("FAIL Test3: Expected Store-to-Load fwd DEAD_BEEF (cnt>=1), got w4=%h fwd_cnt=%d",
                     m_w4, m_fwd_hit_cnt);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS Test3: fmx_mshr_4entry Store-to-Load Forwarding newest-wins");
        end

        // ---------------------------------------------------------------------
        // Test 4: fmx_ultra_soc_top end-to-end execution
        // ---------------------------------------------------------------------
        soc_rst_n = 1'b1;
        repeat (40) @(posedge clk);
        if (soc_trap_oob !== 1'b0 || soc_ic_miss < 32'd1 || soc_retired_cnt < 32'd1) begin
            $display("FAIL Test4: trap=%b ic_miss=%d ic_hit=%d retired=%d cycle=%d",
                     soc_trap_oob, soc_ic_miss, soc_ic_hit, soc_retired_cnt, soc_cycle_cnt);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS Test4: fmx_ultra_soc_top e2e (ic_miss=%d ic_hit=%d retired=%d)",
                     soc_ic_miss, soc_ic_hit, soc_retired_cnt);
        end

        if (err_cnt == 0) begin
            $display("ALL TESTS PASSED (err_cnt=0)");
        end else begin
            $display("TESTS FAILED (err_cnt=%d)", err_cnt);
        end
        $finish;
    end
endmodule
