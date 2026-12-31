// FMX-Ultra SoC Top-Level Wrapper (Strict Verilog-2005)
// Instantiates:
//   - fmx_ultra       (16-slot unified dataflow core with DSP/FPU and DMA)
//   - fmx_icache_16k  (16KB direct-mapped instruction cache, dual-issue fetch)
//   - fmx_mshr_4entry (4-entry MSHR + 4-entry Store Buffer with Store-to-Load Forwarding)
// Exposes:
//   - Unified 128-bit burst read channel (ready/valid request + 128-bit beat response)
//   - Unified 128-bit write channel (byte-strobed)
//   - Interrupt, Arena limit, DMA control, and telemetry ports
// Note: fmx_ultra exposes branch_flush without a redirect PC bus, so branch_pc is
//       supplied as a top-level port (keeping rtl/fmx_df_family.v unmodified).

module fmx_ultra_soc_top (
    input  wire         clk,
    input  wire         rst_n,
    // Boot & Branch Redirect Control
    input  wire [31:0]  boot_pc,
    input  wire [31:0]  branch_pc,
    // Arena Bounds CSR
    input  wire [15:0]  arena_limit,
    // 8-Channel NVIC-lite Interrupts
    input  wire [7:0]   irq_lines,
    input  wire [7:0]   irq_mask,
    output wire         irq_ack,
    // Async DMA Control
    input  wire         dma_start,
    input  wire [15:0]  dma_src_base,
    input  wire [5:0]   dma_words,
    output wire         dma_busy,
    output wire         dma_done,
    // 128-bit Burst Read Memory Bus
    output wire         mem_rd_req_valid,
    input  wire         mem_rd_req_ready,
    output wire [31:0]  mem_rd_req_addr,
    output wire         mem_rd_req_src,    // 0 = I-Cache, 1 = D-Cache/MSHR
    output wire [1:0]   mem_rd_req_id,     // MSHR entry ID (0 for I-Cache)
    input  wire         mem_rd_resp_valid,
    input  wire         mem_rd_resp_src,   // 0 = I-Cache, 1 = D-Cache/MSHR
    input  wire [1:0]   mem_rd_resp_id,
    input  wire [127:0] mem_rd_resp_data,
    input  wire         mem_rd_resp_last,
    // 128-bit Burst Write Memory Bus
    output wire         mem_wr_req_valid,
    input  wire         mem_wr_req_ready,
    output wire [31:0]  mem_wr_req_addr,
    output wire [127:0] mem_wr_req_data,
    output wire [15:0]  mem_wr_req_strb,
    // Status & Performance Counters
    output wire         trap_oob,
    output wire         branch_flush,
    output wire [31:0]  mispred_cnt,
    output wire [31:0]  retired_cnt,
    output wire [31:0]  cycle_cnt,
    output wire [31:0]  icache_hit_cnt,
    output wire [31:0]  icache_miss_cnt,
    output wire [2:0]   mshr_busy_cnt,
    output wire [31:0]  mshr_fwd_hit_cnt,
    output wire [31:0]  mshr_stall_cnt
);
    // Core <-> I-Cache wires
    wire        fetch_valid0;
    wire [31:0] fetch_inst0;
    wire        fetch_pred0;
    wire        fetch_valid1;
    wire [31:0] fetch_inst1;
    wire        fetch_ready;

    // Core <-> MSHR wires
    wire        core_bus_req_valid;
    wire        core_bus_req_ready;
    wire [15:0] core_bus_req_addr;
    wire        core_bus_req_is_dma;
    wire [4:0]  core_bus_req_rd;
    wire [3:0]  core_bus_req_woff;

    wire        core_bus_resp_valid;
    wire        core_bus_resp_is_dma;
    wire [15:0] core_bus_resp_base;
    wire [3:0]  core_bus_resp_woff;
    wire [4:0]  core_bus_resp_rd;
    wire [31:0] core_bus_resp_w0,  core_bus_resp_w1,  core_bus_resp_w2,  core_bus_resp_w3;
    wire [31:0] core_bus_resp_w4,  core_bus_resp_w5,  core_bus_resp_w6,  core_bus_resp_w7;
    wire [31:0] core_bus_resp_w8,  core_bus_resp_w9,  core_bus_resp_w10, core_bus_resp_w11;
    wire [31:0] core_bus_resp_w12, core_bus_resp_w13, core_bus_resp_w14, core_bus_resp_w15;

    wire        core_bus_st_valid;
    wire        core_bus_st_ready;
    wire [15:0] core_bus_st_addr;
    wire [31:0] core_bus_st_wdata;

    // Downstream I-Cache <-> Arbiter wires
    wire         imem_req_valid;
    wire         imem_req_ready;
    wire [31:0]  imem_req_addr;
    wire         imem_resp_valid;

    // Downstream MSHR <-> Arbiter wires
    wire         dmem_rd_req_valid;
    wire         dmem_rd_req_ready;
    wire [15:0]  dmem_rd_req_addr;
    wire [1:0]   dmem_rd_req_id;
    wire         dmem_rd_resp_valid;

    wire [15:0]  dmem_wr_req_addr_w;

    // Simple fair read arbiter (priority toggles on handshake when both request)
    reg arb_rr;
    wire pick_dmem = dmem_rd_req_valid && (!imem_req_valid || arb_rr);
    wire pick_imem = imem_req_valid && !pick_dmem;

    assign mem_rd_req_valid  = pick_imem || pick_dmem;
    assign mem_rd_req_addr   = pick_dmem ? {14'd0, dmem_rd_req_addr, 2'b00} : imem_req_addr;
    assign mem_rd_req_src    = pick_dmem ? 1'b1 : 1'b0;
    assign mem_rd_req_id     = pick_dmem ? dmem_rd_req_id : 2'd0;

    assign imem_req_ready    = pick_imem && mem_rd_req_ready;
    assign dmem_rd_req_ready = pick_dmem && mem_rd_req_ready;

    assign imem_resp_valid    = mem_rd_resp_valid && (mem_rd_resp_src == 1'b0);
    assign dmem_rd_resp_valid = mem_rd_resp_valid && (mem_rd_resp_src == 1'b1);

    // Byte-addressed write bus output
    assign mem_wr_req_addr = {14'd0, dmem_wr_req_addr_w, 2'b00};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arb_rr <= 1'b0;
        end else if (mem_rd_req_valid && mem_rd_req_ready) begin
            arb_rr <= ~mem_rd_req_src;
        end
    end

    // -------------------------------------------------------------------------
    // FMX-Ultra Core Instance
    // -------------------------------------------------------------------------
    fmx_ultra u_core (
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
        .dma_start(dma_start),
        .dma_src_base(dma_src_base),
        .dma_words(dma_words),
        .dma_busy(dma_busy),
        .dma_done(dma_done),
        .bus_req_valid(core_bus_req_valid),
        .bus_req_ready(core_bus_req_ready),
        .bus_req_addr(core_bus_req_addr),
        .bus_req_is_dma(core_bus_req_is_dma),
        .bus_req_rd(core_bus_req_rd),
        .bus_req_woff(core_bus_req_woff),
        .bus_resp_valid(core_bus_resp_valid),
        .bus_resp_is_dma(core_bus_resp_is_dma),
        .bus_resp_base(core_bus_resp_base),
        .bus_resp_woff(core_bus_resp_woff),
        .bus_resp_rd(core_bus_resp_rd),
        .bus_resp_w0(core_bus_resp_w0),
        .bus_resp_w1(core_bus_resp_w1),
        .bus_resp_w2(core_bus_resp_w2),
        .bus_resp_w3(core_bus_resp_w3),
        .bus_resp_w4(core_bus_resp_w4),
        .bus_resp_w5(core_bus_resp_w5),
        .bus_resp_w6(core_bus_resp_w6),
        .bus_resp_w7(core_bus_resp_w7),
        .bus_resp_w8(core_bus_resp_w8),
        .bus_resp_w9(core_bus_resp_w9),
        .bus_resp_w10(core_bus_resp_w10),
        .bus_resp_w11(core_bus_resp_w11),
        .bus_resp_w12(core_bus_resp_w12),
        .bus_resp_w13(core_bus_resp_w13),
        .bus_resp_w14(core_bus_resp_w14),
        .bus_resp_w15(core_bus_resp_w15),
        .bus_st_valid(core_bus_st_valid),
        .bus_st_ready(core_bus_st_ready),
        .bus_st_addr(core_bus_st_addr),
        .bus_st_wdata(core_bus_st_wdata),
        .trap_oob(trap_oob),
        .retired_cnt(retired_cnt),
        .cycle_cnt(cycle_cnt)
    );

    // -------------------------------------------------------------------------
    // 16KB Direct-Mapped Instruction Cache
    // -------------------------------------------------------------------------
    fmx_icache_16k u_icache (
        .clk(clk),
        .rst_n(rst_n),
        .boot_pc(boot_pc),
        .branch_flush(branch_flush),
        .branch_pc(branch_pc),
        .fetch_ready(fetch_ready),
        .fetch_valid0(fetch_valid0),
        .fetch_inst0(fetch_inst0),
        .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1),
        .fetch_inst1(fetch_inst1),
        .imem_req_valid(imem_req_valid),
        .imem_req_ready(imem_req_ready),
        .imem_req_addr(imem_req_addr),
        .imem_resp_valid(imem_resp_valid),
        .imem_resp_data(mem_rd_resp_data),
        .imem_resp_last(mem_rd_resp_last),
        .icache_hit_cnt(icache_hit_cnt),
        .icache_miss_cnt(icache_miss_cnt)
    );

    // -------------------------------------------------------------------------
    // 4-Entry MSHR + 4-Entry Store Buffer with Store-to-Load Forwarding
    // -------------------------------------------------------------------------
    fmx_mshr_4entry u_mshr (
        .clk(clk),
        .rst_n(rst_n),
        .core_req_valid(core_bus_req_valid),
        .core_req_ready(core_bus_req_ready),
        .core_req_addr(core_bus_req_addr),
        .core_req_is_dma(core_bus_req_is_dma),
        .core_req_rd(core_bus_req_rd),
        .core_req_woff(core_bus_req_woff),
        .core_resp_valid(core_bus_resp_valid),
        .core_resp_is_dma(core_bus_resp_is_dma),
        .core_resp_base(core_bus_resp_base),
        .core_resp_woff(core_bus_resp_woff),
        .core_resp_rd(core_bus_resp_rd),
        .core_resp_w0(core_bus_resp_w0),
        .core_resp_w1(core_bus_resp_w1),
        .core_resp_w2(core_bus_resp_w2),
        .core_resp_w3(core_bus_resp_w3),
        .core_resp_w4(core_bus_resp_w4),
        .core_resp_w5(core_bus_resp_w5),
        .core_resp_w6(core_bus_resp_w6),
        .core_resp_w7(core_bus_resp_w7),
        .core_resp_w8(core_bus_resp_w8),
        .core_resp_w9(core_bus_resp_w9),
        .core_resp_w10(core_bus_resp_w10),
        .core_resp_w11(core_bus_resp_w11),
        .core_resp_w12(core_bus_resp_w12),
        .core_resp_w13(core_bus_resp_w13),
        .core_resp_w14(core_bus_resp_w14),
        .core_resp_w15(core_bus_resp_w15),
        .core_st_valid(core_bus_st_valid),
        .core_st_ready(core_bus_st_ready),
        .core_st_addr(core_bus_st_addr),
        .core_st_wdata(core_bus_st_wdata),
        .dmem_rd_req_valid(dmem_rd_req_valid),
        .dmem_rd_req_ready(dmem_rd_req_ready),
        .dmem_rd_req_addr(dmem_rd_req_addr),
        .dmem_rd_req_id(dmem_rd_req_id),
        .dmem_rd_resp_valid(dmem_rd_resp_valid),
        .dmem_rd_resp_id(mem_rd_resp_id),
        .dmem_rd_resp_data(mem_rd_resp_data),
        .dmem_rd_resp_last(mem_rd_resp_last),
        .dmem_wr_req_valid(mem_wr_req_valid),
        .dmem_wr_req_ready(mem_wr_req_ready),
        .dmem_wr_req_addr(dmem_wr_req_addr_w),
        .dmem_wr_req_data(mem_wr_req_data),
        .dmem_wr_req_strb(mem_wr_req_strb),
        .mshr_busy_cnt(mshr_busy_cnt),
        .mshr_fwd_hit_cnt(mshr_fwd_hit_cnt),
        .mshr_stall_cnt(mshr_stall_cnt)
    );
endmodule
