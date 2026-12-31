// FMX Heterogeneous Mobile / Edge SoC Top-Level Shell
// Synthesizable Verilog-2005 RTL (100% standalone; clean expansion ports for GPU & Baseband)
//
// Integrated Subsystems:
//   - M0: fmx_ultra          (Host CPU, 16-slot, 64B Burst L1, DMA, BHT)
//   - M1: fmx_pro            (Realtime / Baseband DSP, 8-slot, MUL/MAC/DIV/FP32)
//   - M2: External GPU DMA   (gpu_dma_* expansion port)
//   - M3: fmx_nano           (Always-On Security / PMU, 8-slot)
//   - NoC: fmx_noc_crossbar  (4x4 non-blocking round-robin + firewall)
//   - S0: fmx_dual_bank_spad (16 KB conflict-free dual-bank scratchpad)
//   - S1: External LPDDR/DDR Bridge (ddr_* expansion port)
//   - S2: fmx_uart_lite + fmx_timer_lite (AXI4-Lite system peripherals)
//   - S3: GPU & Baseband MMIO Control (gpu_mmio_*, bb_mmio_*)
//   - Debug/Exc: fmx_debug_tap + fmx_precise_exc

`timescale 1ns/1ps

module fmx_hetero_soc_top #(
    parameter UART_BAUD_DIV = 4,
    parameter [31:0] DEFAULT_MTIMECMP = 32'hFFFF_FFFF
) (
    input  wire        clk,
    input  wire        rst_n,

    // Arena Bounds CSR (shared word-granularity bound)
    input  wire [15:0] arena_limit,

    // Firewall Policy Overrides
    input  wire [3:0]  m0_fw_allow,
    input  wire [3:0]  m1_fw_allow,
    input  wire [3:0]  m2_fw_allow,
    input  wire [3:0]  m3_fw_allow,
    input  wire [3:0]  fw_wr_prot,
    input  wire [3:0]  fw_trusted_mask,
    input  wire        fw_fault_clr,

    // Firewall Telemetry
    output wire        firewall_fault,
    output wire [1:0]  fault_master_id,
    output wire [1:0]  fault_slave_id,
    output wire [31:0] fault_addr,
    output wire        fault_is_write,
    output wire [31:0] fault_cnt,

    // FMX-Ultra Fetch & DMA Control
    input  wire        u_fetch_valid0,
    input  wire [31:0] u_fetch_inst0,
    input  wire        u_fetch_pred0,
    input  wire        u_fetch_valid1,
    input  wire [31:0] u_fetch_inst1,
    output wire        u_fetch_ready,
    output wire        u_branch_flush,
    output wire [31:0] u_mispred_cnt,
    input  wire        u_dma_start,
    input  wire [15:0] u_dma_src_base,
    input  wire [5:0]  u_dma_words,
    output wire        u_dma_busy,
    output wire        u_dma_done,

    // FMX-Pro Fetch
    input  wire        p_fetch_valid0,
    input  wire [31:0] p_fetch_inst0,
    input  wire        p_fetch_valid1,
    input  wire [31:0] p_fetch_inst1,
    output wire        p_fetch_ready,

    // FMX-Nano Fetch
    input  wire        n_fetch_valid0,
    input  wire [31:0] n_fetch_inst0,
    input  wire        n_fetch_valid1,
    input  wire [31:0] n_fetch_inst1,
    output wire        n_fetch_ready,

    // External IRQ & Masks (Baseband IRQ fused into core NVIC-lite)
    input  wire [7:0]  ext_irq_lines,
    input  wire [7:0]  irq_mask,
    input  wire        bb_irq,

    // Scratchpad Ping-Pong Swap Control
    input  wire        spad_bank_swap,
    input  wire        spad_dma_req_valid,
    input  wire        spad_dma_req_we,
    input  wire [3:0]  spad_dma_req_wmask,
    input  wire [10:0] spad_dma_req_addr,
    input  wire [31:0] spad_dma_req_wdata,
    output wire        spad_dma_req_ready,
    output wire        spad_dma_resp_valid,
    output wire [31:0] spad_dma_resp_rdata,
    output wire        spad_swap_ack,
    output wire        spad_active_bank,
    output wire        spad_shadow_ready,
    output wire        spad_trap_oob,

    // External LPDDR/DDR Bridge (NoC S1)
    output wire        ddr_req_valid,
    input  wire        ddr_req_ready,
    output wire        ddr_req_we,
    output wire [3:0]  ddr_req_wmask,
    output wire [31:0] ddr_req_addr,
    output wire [31:0] ddr_req_wdata,
    input  wire        ddr_resp_valid,
    input  wire [31:0] ddr_resp_rdata,
    input  wire        ddr_resp_err,

    // GPU Expansion Ports (MMIO from S3 lower half, DMA into NoC M2)
    output wire        gpu_mmio_req_valid,
    input  wire        gpu_mmio_req_ready,
    output wire        gpu_mmio_req_we,
    output wire [3:0]  gpu_mmio_req_wmask,
    output wire [31:0] gpu_mmio_req_addr,
    output wire [31:0] gpu_mmio_req_wdata,
    input  wire        gpu_mmio_resp_valid,
    input  wire [31:0] gpu_mmio_resp_rdata,
    input  wire        gpu_mmio_resp_err,

    input  wire        gpu_dma_req_valid,
    output wire        gpu_dma_req_ready,
    input  wire        gpu_dma_req_we,
    input  wire [3:0]  gpu_dma_req_wmask,
    input  wire [31:0] gpu_dma_req_addr,
    input  wire [31:0] gpu_dma_req_wdata,
    output wire        gpu_dma_resp_valid,
    output wire [31:0] gpu_dma_resp_rdata,
    output wire        gpu_dma_resp_err,

    // Baseband Expansion Port (MMIO from S3 upper half)
    output wire        bb_mmio_req_valid,
    input  wire        bb_mmio_req_ready,
    output wire        bb_mmio_req_we,
    output wire [3:0]  bb_mmio_req_wmask,
    output wire [31:0] bb_mmio_req_addr,
    output wire [31:0] bb_mmio_req_wdata,
    input  wire        bb_mmio_resp_valid,
    input  wire [31:0] bb_mmio_resp_rdata,
    input  wire        bb_mmio_resp_err,

    // UART Serial Pins
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire        uart_tx_busy,
    output wire        uart_rx_irq,
    output wire        timer_irq,

    // Debug TAP & Precise Exception Control
    input  wire        dbg_halt_req,
    input  wire        dbg_resume_req,
    input  wire        dbg_single_step,
    input  wire [15:0] dbg_bp0_addr,
    input  wire        dbg_bp0_en,
    input  wire [15:0] dbg_bp1_addr,
    input  wire        dbg_bp1_en,
    input  wire        dbg_cmd_valid,
    input  wire        dbg_cmd_write,
    input  wire [15:0] dbg_cmd_addr,
    input  wire [31:0] dbg_cmd_wdata,
    output wire [31:0] dbg_cmd_rdata,
    output wire        dbg_cmd_ready,
    input  wire        exc_mret,
    output wire        dbg_halted,
    output wire        dbg_core_halt,
    output wire        exc_trap_taken,
    output wire [31:0] exc_trap_pc,
    output wire        exc_in_trap,

    // Per-Core Status & Telemetry
    output wire        u_irq_ack,
    output wire        p_irq_ack,
    output wire        n_irq_ack,
    output wire        u_trap_oob,
    output wire        p_trap_oob,
    output wire        n_trap_oob,
    output wire [31:0] u_retired_cnt,
    output wire [31:0] p_retired_cnt,
    output wire [31:0] n_retired_cnt,
    output wire [31:0] u_cycle_cnt,
    output wire [31:0] p_cycle_cnt,
    output wire [31:0] n_cycle_cnt,
    output wire [31:0] p_irq_serviced_cnt
);
    // -------------------------------------------------------------------------
    // Shared Interrupt Vector Aggregation
    // -------------------------------------------------------------------------
    wire [7:0] soc_irq_lines = ext_irq_lines | {5'd0, bb_irq, timer_irq, uart_rx_irq};

    // -------------------------------------------------------------------------
    // Core-to-NoC Master Signals
    // -------------------------------------------------------------------------
    wire        u_bus_req_valid, u_bus_req_ready, u_bus_req_is_dma;
    wire [15:0] u_bus_req_addr;
    wire [4:0]  u_bus_req_rd;
    wire [3:0]  u_bus_req_woff;
    wire        u_bus_st_valid, u_bus_st_ready;
    wire [15:0] u_bus_st_addr;
    wire [31:0] u_bus_st_wdata;

    wire        p_bus_req_valid, p_bus_req_ready;
    wire [15:0] p_bus_req_addr;
    wire [4:0]  p_bus_req_rd;
    wire        p_bus_st_valid, p_bus_st_ready;
    wire [15:0] p_bus_st_addr;
    wire [31:0] p_bus_st_wdata;

    wire        n_bus_req_valid, n_bus_req_ready;
    wire [15:0] n_bus_req_addr;
    wire [4:0]  n_bus_req_rd;
    wire        n_bus_st_valid, n_bus_st_ready;
    wire [15:0] n_bus_st_addr;
    wire [31:0] n_bus_st_wdata;

    // Crossbar Master Side
    wire        m0_req_valid, m0_req_ready, m0_req_we;
    wire [3:0]  m0_req_wmask;
    wire [31:0] m0_req_addr, m0_req_wdata;
    wire        m0_resp_valid, m0_resp_err;
    wire [31:0] m0_resp_rdata;

    wire        m1_req_valid, m1_req_ready, m1_req_we;
    wire [3:0]  m1_req_wmask;
    wire [31:0] m1_req_addr, m1_req_wdata;
    wire        m1_resp_valid, m1_resp_err;
    wire [31:0] m1_resp_rdata;

    wire        m3_req_valid, m3_req_ready, m3_req_we;
    wire [3:0]  m3_req_wmask;
    wire [31:0] m3_req_addr, m3_req_wdata;
    wire        m3_resp_valid, m3_resp_err;
    wire [31:0] m3_resp_rdata;

    // Simple store-priority merge from each core's split load/store ports into 1 NoC master port
    assign m0_req_valid = u_bus_st_valid || u_bus_req_valid;
    assign m0_req_we    = u_bus_st_valid;
    assign m0_req_wmask = 4'hF;
    assign m0_req_addr  = u_bus_st_valid ? {16'h0000, u_bus_st_addr} : {16'h0000, u_bus_req_addr};
    assign m0_req_wdata = u_bus_st_wdata;
    assign u_bus_st_ready  = m0_req_ready;
    assign u_bus_req_ready = !u_bus_st_valid && m0_req_ready;

    assign m1_req_valid = p_bus_st_valid || p_bus_req_valid;
    assign m1_req_we    = p_bus_st_valid;
    assign m1_req_wmask = 4'hF;
    assign m1_req_addr  = p_bus_st_valid ? {16'h0000, p_bus_st_addr} : {16'h0000, p_bus_req_addr};
    assign m1_req_wdata = p_bus_st_wdata;
    assign p_bus_st_ready  = m1_req_ready;
    assign p_bus_req_ready = !p_bus_st_valid && m1_req_ready;

    assign m3_req_valid = n_bus_st_valid || n_bus_req_valid;
    assign m3_req_we    = n_bus_st_valid;
    assign m3_req_wmask = 4'hF;
    assign m3_req_addr  = n_bus_st_valid ? {16'h0000, n_bus_st_addr} : {16'h0000, n_bus_req_addr};
    assign m3_req_wdata = n_bus_st_wdata;
    assign n_bus_st_ready  = m3_req_ready;
    assign n_bus_req_ready = !n_bus_st_valid && m3_req_ready;

    // Capture in-flight destination register ID for load responses
    reg [4:0]  u_inflight_rd, p_inflight_rd, n_inflight_rd;
    reg [15:0] u_inflight_addr;
    reg [3:0]  u_inflight_woff;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            u_inflight_rd   <= 5'd0;
            u_inflight_addr <= 16'd0;
            u_inflight_woff <= 4'd0;
            p_inflight_rd   <= 5'd0;
            n_inflight_rd   <= 5'd0;
        end else begin
            if (u_bus_req_valid && u_bus_req_ready) begin
                u_inflight_rd   <= u_bus_req_rd;
                u_inflight_addr <= u_bus_req_addr;
                u_inflight_woff <= u_bus_req_woff;
            end
            if (p_bus_req_valid && p_bus_req_ready) begin
                p_inflight_rd <= p_bus_req_rd;
            end
            if (n_bus_req_valid && n_bus_req_ready) begin
                n_inflight_rd <= n_bus_req_rd;
            end
        end
    end

    // -------------------------------------------------------------------------
    // CPU Cluster: FMX-Ultra (Host), FMX-Pro (Realtime/DSP), FMX-Nano (Security/PMU)
    // -------------------------------------------------------------------------
    fmx_ultra u_cpu_ultra (
        .clk            (clk),
        .rst_n          (rst_n),
        .fetch_valid0   (u_fetch_valid0 && !dbg_core_halt),
        .fetch_inst0    (u_fetch_inst0),
        .fetch_pred0    (u_fetch_pred0),
        .fetch_valid1   (u_fetch_valid1 && !dbg_core_halt),
        .fetch_inst1    (u_fetch_inst1),
        .fetch_ready    (u_fetch_ready),
        .branch_flush   (u_branch_flush),
        .mispred_cnt    (u_mispred_cnt),
        .arena_limit    (arena_limit),
        .irq_lines      (soc_irq_lines),
        .irq_mask       (irq_mask),
        .irq_ack        (u_irq_ack),
        .dma_start      (u_dma_start),
        .dma_src_base   (u_dma_src_base),
        .dma_words      (u_dma_words),
        .dma_busy       (u_dma_busy),
        .dma_done       (u_dma_done),
        .bus_req_valid  (u_bus_req_valid),
        .bus_req_ready  (u_bus_req_ready),
        .bus_req_addr   (u_bus_req_addr),
        .bus_req_is_dma (u_bus_req_is_dma),
        .bus_req_rd     (u_bus_req_rd),
        .bus_req_woff   (u_bus_req_woff),
        .bus_resp_valid (m0_resp_valid && !m0_resp_err),
        .bus_resp_is_dma(1'b0),
        .bus_resp_base  (u_inflight_addr),
        .bus_resp_woff  (u_inflight_woff),
        .bus_resp_rd    (u_inflight_rd),
        .bus_resp_w0    (m0_resp_rdata),
        .bus_resp_w1    (32'd0),
        .bus_resp_w2    (32'd0),
        .bus_resp_w3    (32'd0),
        .bus_resp_w4    (32'd0),
        .bus_resp_w5    (32'd0),
        .bus_resp_w6    (32'd0),
        .bus_resp_w7    (32'd0),
        .bus_resp_w8    (32'd0),
        .bus_resp_w9    (32'd0),
        .bus_resp_w10   (32'd0),
        .bus_resp_w11   (32'd0),
        .bus_resp_w12   (32'd0),
        .bus_resp_w13   (32'd0),
        .bus_resp_w14   (32'd0),
        .bus_resp_w15   (32'd0),
        .bus_st_valid   (u_bus_st_valid),
        .bus_st_ready   (u_bus_st_ready),
        .bus_st_addr    (u_bus_st_addr),
        .bus_st_wdata   (u_bus_st_wdata),
        .trap_oob       (u_trap_oob),
        .retired_cnt    (u_retired_cnt),
        .cycle_cnt      (u_cycle_cnt)
    );

    fmx_pro u_cpu_pro (
        .clk              (clk),
        .rst_n            (rst_n),
        .fetch_valid0     (p_fetch_valid0),
        .fetch_inst0      (p_fetch_inst0),
        .fetch_valid1     (p_fetch_valid1),
        .fetch_inst1      (p_fetch_inst1),
        .fetch_ready      (p_fetch_ready),
        .arena_limit      (arena_limit),
        .irq_lines        (soc_irq_lines),
        .irq_mask         (irq_mask),
        .irq_ack          (p_irq_ack),
        .irq_serviced_cnt (p_irq_serviced_cnt),
        .bus_req_valid    (p_bus_req_valid),
        .bus_req_ready    (p_bus_req_ready),
        .bus_req_addr     (p_bus_req_addr),
        .bus_req_rd       (p_bus_req_rd),
        .bus_resp_valid   (m1_resp_valid && !m1_resp_err),
        .bus_resp_rd      (p_inflight_rd),
        .bus_resp_rdata   (m1_resp_rdata),
        .bus_st_valid     (p_bus_st_valid),
        .bus_st_ready     (p_bus_st_ready),
        .bus_st_addr      (p_bus_st_addr),
        .bus_st_wdata     (p_bus_st_wdata),
        .trap_oob         (p_trap_oob),
        .retired_cnt      (p_retired_cnt),
        .cycle_cnt        (p_cycle_cnt)
    );

    fmx_nano u_cpu_nano (
        .clk            (clk),
        .rst_n          (rst_n),
        .fetch_valid0   (n_fetch_valid0),
        .fetch_inst0    (n_fetch_inst0),
        .fetch_valid1   (n_fetch_valid1),
        .fetch_inst1    (n_fetch_inst1),
        .fetch_ready    (n_fetch_ready),
        .arena_limit    (arena_limit),
        .irq_lines      (soc_irq_lines),
        .irq_mask       (irq_mask),
        .irq_ack        (n_irq_ack),
        .bus_req_valid  (n_bus_req_valid),
        .bus_req_ready  (n_bus_req_ready),
        .bus_req_addr   (n_bus_req_addr),
        .bus_req_rd     (n_bus_req_rd),
        .bus_resp_valid (m3_resp_valid && !m3_resp_err),
        .bus_resp_rd    (n_inflight_rd),
        .bus_resp_rdata (m3_resp_rdata),
        .bus_st_valid   (n_bus_st_valid),
        .bus_st_ready   (n_bus_st_ready),
        .bus_st_addr    (n_bus_st_addr),
        .bus_st_wdata   (n_bus_st_wdata),
        .trap_oob       (n_trap_oob),
        .retired_cnt    (n_retired_cnt),
        .cycle_cnt      (n_cycle_cnt)
    );

    // -------------------------------------------------------------------------
    // 4x4 Non-Blocking NoC Crossbar with Security Firewall
    // -------------------------------------------------------------------------
    wire        s0_req_valid, s0_req_ready, s0_req_we;
    wire [3:0]  s0_req_wmask;
    wire [31:0] s0_req_addr, s0_req_wdata;
    wire        s0_resp_valid;
    wire [31:0] s0_resp_rdata;

    wire        s2_req_valid, s2_req_ready, s2_req_we;
    wire [3:0]  s2_req_wmask;
    wire [31:0] s2_req_addr, s2_req_wdata;
    wire        s2_resp_valid, s2_resp_err;
    wire [31:0] s2_resp_rdata;

    wire        s3_req_valid, s3_req_ready, s3_req_we;
    wire [3:0]  s3_req_wmask;
    wire [31:0] s3_req_addr, s3_req_wdata;
    wire        s3_resp_valid, s3_resp_err;
    wire [31:0] s3_resp_rdata;

    wire [1:0]  s0_grant_id, s1_grant_id, s2_grant_id, s3_grant_id;
    wire        _unused_grants = &{1'b0, s0_grant_id, s1_grant_id, s2_grant_id, s3_grant_id, u_bus_req_is_dma};

    fmx_noc_crossbar u_noc_xbar (
        .clk             (clk),
        .rst_n           (rst_n),
        .m0_fw_allow     (m0_fw_allow),
        .m1_fw_allow     (m1_fw_allow),
        .m2_fw_allow     (m2_fw_allow),
        .m3_fw_allow     (m3_fw_allow),
        .fw_wr_prot      (fw_wr_prot),
        .fw_trusted_mask (fw_trusted_mask),
        .fw_fault_clr    (fw_fault_clr),
        .firewall_fault  (firewall_fault),
        .fault_master_id (fault_master_id),
        .fault_slave_id  (fault_slave_id),
        .fault_addr      (fault_addr),
        .fault_is_write  (fault_is_write),
        .fault_cnt       (fault_cnt),
        // M0: FMX-Ultra
        .m0_req_valid    (m0_req_valid),
        .m0_req_ready    (m0_req_ready),
        .m0_req_we       (m0_req_we),
        .m0_req_wmask    (m0_req_wmask),
        .m0_req_addr     (m0_req_addr),
        .m0_req_wdata    (m0_req_wdata),
        .m0_resp_valid   (m0_resp_valid),
        .m0_resp_rdata   (m0_resp_rdata),
        .m0_resp_err     (m0_resp_err),
        // M1: FMX-Pro
        .m1_req_valid    (m1_req_valid),
        .m1_req_ready    (m1_req_ready),
        .m1_req_we       (m1_req_we),
        .m1_req_wmask    (m1_req_wmask),
        .m1_req_addr     (m1_req_addr),
        .m1_req_wdata    (m1_req_wdata),
        .m1_resp_valid   (m1_resp_valid),
        .m1_resp_rdata   (m1_resp_rdata),
        .m1_resp_err     (m1_resp_err),
        // M2: GPU DMA Expansion Port
        .m2_req_valid    (gpu_dma_req_valid),
        .m2_req_ready    (gpu_dma_req_ready),
        .m2_req_we       (gpu_dma_req_we),
        .m2_req_wmask    (gpu_dma_req_wmask),
        .m2_req_addr     (gpu_dma_req_addr),
        .m2_req_wdata    (gpu_dma_req_wdata),
        .m2_resp_valid   (gpu_dma_resp_valid),
        .m2_resp_rdata   (gpu_dma_resp_rdata),
        .m2_resp_err     (gpu_dma_resp_err),
        // M3: FMX-Nano
        .m3_req_valid    (m3_req_valid),
        .m3_req_ready    (m3_req_ready),
        .m3_req_we       (m3_req_we),
        .m3_req_wmask    (m3_req_wmask),
        .m3_req_addr     (m3_req_addr),
        .m3_req_wdata    (m3_req_wdata),
        .m3_resp_valid   (m3_resp_valid),
        .m3_resp_rdata   (m3_resp_rdata),
        .m3_resp_err     (m3_resp_err),
        // S0: Shared Dual-Bank Scratchpad
        .s0_req_valid    (s0_req_valid),
        .s0_req_ready    (s0_req_ready),
        .s0_req_we       (s0_req_we),
        .s0_req_wmask    (s0_req_wmask),
        .s0_req_addr     (s0_req_addr),
        .s0_req_wdata    (s0_req_wdata),
        .s0_resp_valid   (s0_resp_valid),
        .s0_resp_rdata   (s0_resp_rdata),
        .s0_resp_err     (spad_trap_oob),
        // S1: External LPDDR/DDR Bridge
        .s1_req_valid    (ddr_req_valid),
        .s1_req_ready    (ddr_req_ready),
        .s1_req_we       (ddr_req_we),
        .s1_req_wmask    (ddr_req_wmask),
        .s1_req_addr     (ddr_req_addr),
        .s1_req_wdata    (ddr_req_wdata),
        .s1_resp_valid   (ddr_resp_valid),
        .s1_resp_rdata   (ddr_resp_rdata),
        .s1_resp_err     (ddr_resp_err),
        // S2: System Peripherals (UART / Timer)
        .s2_req_valid    (s2_req_valid),
        .s2_req_ready    (s2_req_ready),
        .s2_req_we       (s2_req_we),
        .s2_req_wmask    (s2_req_wmask),
        .s2_req_addr     (s2_req_addr),
        .s2_req_wdata    (s2_req_wdata),
        .s2_resp_valid   (s2_resp_valid),
        .s2_resp_rdata   (s2_resp_rdata),
        .s2_resp_err     (s2_resp_err),
        // S3: GPU & Baseband MMIO Control
        .s3_req_valid    (s3_req_valid),
        .s3_req_ready    (s3_req_ready),
        .s3_req_we       (s3_req_we),
        .s3_req_wmask    (s3_req_wmask),
        .s3_req_addr     (s3_req_addr),
        .s3_req_wdata    (s3_req_wdata),
        .s3_resp_valid   (s3_resp_valid),
        .s3_resp_rdata   (s3_resp_rdata),
        .s3_resp_err     (s3_resp_err),
        // Grant Telemetry
        .s0_grant_id     (s0_grant_id),
        .s1_grant_id     (s1_grant_id),
        .s2_grant_id     (s2_grant_id),
        .s3_grant_id     (s3_grant_id)
    );

    // -------------------------------------------------------------------------
    // S0: Conflict-Free 16 KB Dual-Bank Scratchpad
    // -------------------------------------------------------------------------
    fmx_dual_bank_spad u_shared_spad (
        .clk             (clk),
        .rst_n           (rst_n),
        .arena_limit     (arena_limit),
        .cpu_req_valid   (s0_req_valid),
        .cpu_req_we      (s0_req_we),
        .cpu_req_wmask   (s0_req_wmask),
        .cpu_req_addr    (s0_req_addr[15:0]),
        .cpu_req_wdata   (s0_req_wdata),
        .cpu_req_ready   (s0_req_ready),
        .cpu_resp_valid  (s0_resp_valid),
        .cpu_resp_rdata  (s0_resp_rdata),
        .dma_req_valid   (spad_dma_req_valid),
        .dma_req_we      (spad_dma_req_we),
        .dma_req_wmask   (spad_dma_req_wmask),
        .dma_req_addr    (spad_dma_req_addr),
        .dma_req_wdata   (spad_dma_req_wdata),
        .dma_req_ready   (spad_dma_req_ready),
        .dma_resp_valid  (spad_dma_resp_valid),
        .dma_resp_rdata  (spad_dma_resp_rdata),
        .dma_busy        (u_dma_busy),
        .dma_done        (u_dma_done),
        .bank_swap       (spad_bank_swap),
        .swap_ack        (spad_swap_ack),
        .active_bank     (spad_active_bank),
        .shadow_ready    (spad_shadow_ready),
        .trap_oob        (spad_trap_oob),
        .swap_cnt        (),
        .cpu_access_cnt  (),
        .dma_access_cnt  (),
        .overlap_cyc_cnt ()
    );

    // -------------------------------------------------------------------------
    // S2: System Peripheral Decode (UART @ 0x4000_00xx, Timer @ 0x4000_01xx)
    // -------------------------------------------------------------------------
    wire s2_sel_uart  = (s2_req_addr[19:8] == 12'h000);
    wire s2_sel_timer = (s2_req_addr[19:8] == 12'h001);

    wire        uart_awready, uart_wready, uart_bvalid, uart_arready, uart_rvalid;
    wire [1:0]  uart_bresp, uart_rresp;
    wire [31:0] uart_rdata;

    wire        tmr_awready, tmr_wready, tmr_bvalid, tmr_arready, tmr_rvalid;
    wire [1:0]  tmr_bresp, tmr_rresp;
    wire [31:0] tmr_rdata;

    assign s2_req_ready = s2_sel_uart  ? (s2_req_we ? (uart_awready && uart_wready) : uart_arready) :
                          s2_sel_timer ? (s2_req_we ? (tmr_awready  && tmr_wready)  : tmr_arready)  : 1'b1;

    assign s2_resp_valid = uart_rvalid || uart_bvalid || tmr_rvalid || tmr_bvalid;
    assign s2_resp_rdata = uart_rvalid ? uart_rdata :
                           tmr_rvalid  ? tmr_rdata  : 32'd0;
    assign s2_resp_err   = uart_rvalid ? (uart_rresp != 2'b00) :
                           uart_bvalid ? (uart_bresp != 2'b00) :
                           tmr_rvalid  ? (tmr_rresp  != 2'b00) :
                           tmr_bvalid  ? (tmr_bresp  != 2'b00) : 1'b0;

    fmx_uart_lite #(
        .BAUD_DIV (UART_BAUD_DIV)
    ) u_uart_lite (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awvalid (s2_req_valid && s2_sel_uart && s2_req_we),
        .s_axi_awready (uart_awready),
        .s_axi_awaddr  (s2_req_addr),
        .s_axi_awprot  (3'b000),
        .s_axi_wvalid  (s2_req_valid && s2_sel_uart && s2_req_we),
        .s_axi_wready  (uart_wready),
        .s_axi_wdata   (s2_req_wdata),
        .s_axi_wstrb   (s2_req_wmask),
        .s_axi_bvalid  (uart_bvalid),
        .s_axi_bready  (1'b1),
        .s_axi_bresp   (uart_bresp),
        .s_axi_arvalid (s2_req_valid && s2_sel_uart && !s2_req_we),
        .s_axi_arready (uart_arready),
        .s_axi_araddr  (s2_req_addr),
        .s_axi_arprot  (3'b000),
        .s_axi_rvalid  (uart_rvalid),
        .s_axi_rready  (1'b1),
        .s_axi_rdata   (uart_rdata),
        .s_axi_rresp   (uart_rresp),
        .uart_rx       (uart_rx),
        .uart_tx       (uart_tx),
        .tx_busy       (uart_tx_busy),
        .uart_rx_irq   (uart_rx_irq)
    );

    fmx_timer_lite #(
        .DEFAULT_MTIMECMP (DEFAULT_MTIMECMP)
    ) u_timer_lite (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awvalid (s2_req_valid && s2_sel_timer && s2_req_we),
        .s_axi_awready (tmr_awready),
        .s_axi_awaddr  (s2_req_addr),
        .s_axi_awprot  (3'b000),
        .s_axi_wvalid  (s2_req_valid && s2_sel_timer && s2_req_we),
        .s_axi_wready  (tmr_wready),
        .s_axi_wdata   (s2_req_wdata),
        .s_axi_wstrb   (s2_req_wmask),
        .s_axi_bvalid  (tmr_bvalid),
        .s_axi_bready  (1'b1),
        .s_axi_bresp   (tmr_bresp),
        .s_axi_arvalid (s2_req_valid && s2_sel_timer && !s2_req_we),
        .s_axi_arready (tmr_arready),
        .s_axi_araddr  (s2_req_addr),
        .s_axi_arprot  (3'b000),
        .s_axi_rvalid  (tmr_rvalid),
        .s_axi_rready  (1'b1),
        .s_axi_rdata   (tmr_rdata),
        .s_axi_rresp   (tmr_rresp),
        .timer_irq     (timer_irq)
    );

    // -------------------------------------------------------------------------
    // S3: GPU (0x5000_0000..0x5007_FFFF) & Baseband (0x5008_0000..0x500F_FFFF)
    // -------------------------------------------------------------------------
    wire s3_sel_bb = s3_req_addr[19];

    assign gpu_mmio_req_valid = s3_req_valid && !s3_sel_bb;
    assign gpu_mmio_req_we    = s3_req_we;
    assign gpu_mmio_req_wmask = s3_req_wmask;
    assign gpu_mmio_req_addr  = s3_req_addr;
    assign gpu_mmio_req_wdata = s3_req_wdata;

    assign bb_mmio_req_valid  = s3_req_valid && s3_sel_bb;
    assign bb_mmio_req_we     = s3_req_we;
    assign bb_mmio_req_wmask  = s3_req_wmask;
    assign bb_mmio_req_addr   = s3_req_addr;
    assign bb_mmio_req_wdata  = s3_req_wdata;

    assign s3_req_ready  = s3_sel_bb ? bb_mmio_req_ready : gpu_mmio_req_ready;
    assign s3_resp_valid = gpu_mmio_resp_valid || bb_mmio_resp_valid;
    assign s3_resp_rdata = bb_mmio_resp_valid ? bb_mmio_resp_rdata : gpu_mmio_resp_rdata;
    assign s3_resp_err   = bb_mmio_resp_valid ? bb_mmio_resp_err   : gpu_mmio_resp_err;

    // -------------------------------------------------------------------------
    // Debug TAP & Precise Exception / CSR Controller
    // -------------------------------------------------------------------------
    wire        csr_req_valid, csr_req_write, csr_req_ready;
    wire [11:0] csr_req_addr;
    wire [31:0] csr_req_wdata, csr_req_rdata;
    wire        dbg_bp_hit;
    wire [15:0] dbg_bp_hit_addr;
    wire [1:0]  dbg_bp_hit_id;
    wire        dbg_step_pulse;
    wire        exc_trap_ret_valid;
    wire [31:0] exc_mstatus, exc_mtvec, exc_mepc, exc_mcause, exc_mtval;

    wire _unused_dbg_exc = &{1'b0, dbg_bp_hit_id, dbg_step_pulse, exc_trap_ret_valid,
                             exc_mstatus, exc_mtvec, exc_mepc, exc_mcause, exc_mtval};

    fmx_debug_tap u_debug_tap (
        .clk           (clk),
        .rst_n         (rst_n),
        .halt_req      (dbg_halt_req),
        .resume_req    (dbg_resume_req),
        .single_step   (dbg_single_step),
        .bp0_addr      (dbg_bp0_addr),
        .bp0_en        (dbg_bp0_en),
        .bp1_addr      (dbg_bp1_addr),
        .bp1_en        (dbg_bp1_en),
        .probe_valid   (u_bus_req_valid),
        .probe_addr    (u_bus_req_addr),
        .dbg_cmd_valid (dbg_cmd_valid),
        .dbg_cmd_write (dbg_cmd_write),
        .dbg_cmd_addr  (dbg_cmd_addr),
        .dbg_cmd_wdata (dbg_cmd_wdata),
        .dbg_cmd_rdata (dbg_cmd_rdata),
        .dbg_cmd_ready (dbg_cmd_ready),
        .csr_req_valid (csr_req_valid),
        .csr_req_write (csr_req_write),
        .csr_req_addr  (csr_req_addr),
        .csr_req_wdata (csr_req_wdata),
        .csr_req_rdata (csr_req_rdata),
        .csr_req_ready (csr_req_ready),
        .halted        (dbg_halted),
        .core_halt     (dbg_core_halt),
        .step_pulse    (dbg_step_pulse),
        .bp_hit        (dbg_bp_hit),
        .bp_hit_id     (dbg_bp_hit_id),
        .bp_hit_addr   (dbg_bp_hit_addr)
    );

    fmx_precise_exc u_precise_exc (
        .clk              (clk),
        .rst_n            (rst_n),
        .trap_oob         (u_trap_oob || p_trap_oob || n_trap_oob),
        .oob_addr         (u_bus_req_addr),
        .bp_hit           (dbg_bp_hit),
        .bp_addr          (dbg_bp_hit_addr),
        .irq_ack          (u_irq_ack),
        .exc_pc           ({16'd0, u_bus_req_addr}),
        .core_cycle_cnt   (u_cycle_cnt),
        .core_retired_cnt (u_retired_cnt),
        .mret             (exc_mret),
        .csr_req_valid    (csr_req_valid),
        .csr_req_write    (csr_req_write),
        .csr_req_addr     (csr_req_addr),
        .csr_req_wdata    (csr_req_wdata),
        .csr_req_rdata    (csr_req_rdata),
        .csr_req_ready    (csr_req_ready),
        .trap_taken       (exc_trap_taken),
        .trap_pc          (exc_trap_pc),
        .trap_ret_valid   (exc_trap_ret_valid),
        .in_trap          (exc_in_trap),
        .mstatus_out      (exc_mstatus),
        .mtvec_out        (exc_mtvec),
        .mepc_out         (exc_mepc),
        .mcause_out       (exc_mcause),
        .mtval_out        (exc_mtval)
    );
endmodule
