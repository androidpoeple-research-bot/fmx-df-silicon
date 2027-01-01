`timescale 1ns/1ps
// =============================================================================
// FMX-DF SoC v2 — Unified 5-Master x 4-Slave Capability-Token Top-Level
// Strict Verilog-2005 (zero SystemVerilog constructs, zero inferred latches)
//
// Masters (connected via fmx_soc_v2_adapters onto 5-master fmx_cap_noc):
//   M0: fmx_ultra_top  (64-bit native, mcap_id_q CSR 0x7C2 -> m0_req_cap_id)
//   M1: fmx_pro_top    (64-bit native, mcap_id_q CSR 0x7C2 -> m1_req_cap_id)
//   M2: fmx_g_nano     (32-bit tile DMA -> 64-bit adapter, cap_id via sideband)
//   M3: fmx_nano_top   (32-bit LSU -> 64-bit adapter, dmem_req_cap_id -> m3_req_cap_id)
//   M4: fmx_bb_modem   (32-bit streaming DMA -> 64-bit adapter, cap_id via sideband)
//
// Slaves (Canonical Memory Map):
//   S0: 0x0000_0000 .. 0x000F_FFFF (On-chip 64-bit SRAM)
//   S1: 0x1000_0000 .. 0x3FFF_FFFF (fmx_opi_qspi_mem: 0x1xxx -> OPI PSRAM, 0x2xxx -> QSPI XIP)
//   S2: 0x4000_0000 .. 0x400F_FFFF (fmx_uart_lite @ 0x4000_0000, fmx_timer_lite @ 0x4000_0040)
//   S3: 0x5000_0000 .. 0x500F_FFFF (fmx_g_nano MMIO @ 0x5000_0000, fmx_bb_modem @ 0x5008_0000)
// =============================================================================

module fmx_soc_v2_top #(
    parameter integer S0_WORDS     = 1024, // 1024 x 64-bit = 8 KB on-chip SRAM
    parameter integer PRO_ITCM_W   = 256,
    parameter integer PRO_DTCM_W   = 256,
    parameter integer NANO_IMEM_W  = 256,
    parameter integer OPI_LATENCY  = 2,
    parameter integer QSPI_LATENCY = 2
) (
    input  wire        clk,
    input  wire        rst_n,

    // 5th clock domain for RF/ADC/DAC I/Q baseband stream
    input  wire        clk_rf_iq,
    input  wire        rst_rf_n,
    input  wire        rf_rx_valid,
    output wire        rf_rx_ready,
    input  wire [31:0] rf_rx_iq,
    output wire        rf_tx_valid,
    input  wire        rf_tx_ready,
    output wire [31:0] rf_tx_iq,

    // Capability Control Port (CAP_ALLOC / CAP_XFER / CAP_REVOKE)
    input  wire        cap_cmd_valid,
    output wire        cap_cmd_ready,
    input  wire [1:0]  cap_cmd_op,
    input  wire [3:0]  cap_cmd_id,
    input  wire [31:0] cap_cmd_base,
    input  wire [31:0] cap_cmd_limit,
    input  wire [2:0]  cap_cmd_rwx,
    input  wire [2:0]  cap_cmd_new_owner,
    output wire        cap_cmd_done,
    output wire [2:0]  cap_cmd_status,

    // Epoch-wrap scrub handshake
    input  wire        scrub_ack,
    input  wire [3:0]  scrub_ack_id,
    output wire        epoch_wrap_scrub,
    output wire [15:0] cap_scrub_vec,

    // DMA capability & epoch sidebands (isolated per DMA master)
    input  wire [3:0]  gpu_dma_cap_id,
    input  wire [15:0] gpu_dma_epoch,
    input  wire [3:0]  bb_dma_cap_id,
    input  wire [15:0] bb_dma_epoch,

    // Fault telemetry (3-bit master ID covering M0..M4)
    output wire        cap_fault,
    output wire [2:0]  fault_master_id,
    output wire [3:0]  fault_cap_id,
    output wire [31:0] fault_addr,
    output wire [2:0]  fault_status,
    output wire        fault_is_write,
    output wire [31:0] fault_cnt,
    input  wire        fault_clr,

    // External UART pins
    input  wire        uart_rx,
    output wire        uart_tx,

    // External OPI / QSPI split-pad pins
    output wire        opi_cs_n,
    output wire        opi_ck,
    output wire        opi_rwds_oe,
    output wire        opi_rwds_out,
    input  wire        opi_rwds_in,
    output wire        opi_dq_oe,
    output wire [7:0]  opi_dq_out,
    input  wire [7:0]  opi_dq_in,
    output wire        qspi_cs_n,
    output wire        qspi_ck,
    output wire        qspi_io_oe,
    output wire [3:0]  qspi_io_out,
    input  wire [3:0]  qspi_io_in,

    // Observability
    output wire [15:0] ultra_active_epoch,
    output wire [15:0] pro_active_epoch,
    output wire [15:0] nano_active_epoch,
    output wire        timer_irq,
    output wire        uart_rx_irq,
    output wire        bb_irq
);

    // =========================================================================
    // M0: FMX-Ultra v2 (64-bit native Cap-NoC master)
    // =========================================================================
    wire        u_req_valid, u_req_ready, u_req_we;
    wire [31:0] u_req_addr;
    wire [63:0] u_req_wdata;
    wire [7:0]  u_req_wstrb;
    wire [15:0] u_req_epoch;
    wire [3:0]  u_req_cap_id;
    wire [1:0]  u_req_len, u_req_id;
    wire        u_resp_valid, u_resp_ready, u_resp_err, u_resp_epoch_err;
    wire [63:0] u_resp_rdata;
    wire [3:0]  u_resp_tid;
    wire [2:0]  u_resp_status;
    wire [63:0] u_retired_cnt;
    wire [31:0] u_dual_cnt, u_mshr_cnt, u_mispred_cnt, u_trap_cause;
    wire        u_trap_pulse, u_eprev_stall;

    fmx_ultra_top u_ultra (
        .clk               (clk),
        .rst_n             (rst_n),
        .noc_req_valid     (u_req_valid),
        .noc_req_ready     (u_req_ready),
        .noc_req_we        (u_req_we),
        .noc_req_addr      (u_req_addr),
        .noc_req_wdata     (u_req_wdata),
        .noc_req_wstrb     (u_req_wstrb),
        .noc_req_epoch     (u_req_epoch),
        .noc_req_cap_id    (u_req_cap_id),
        .noc_req_len       (u_req_len),
        .noc_req_id        (u_req_id),
        .noc_resp_valid    (u_resp_valid),
        .noc_resp_ready    (u_resp_ready),
        .noc_resp_rdata    (u_resp_rdata),
        .noc_resp_id       (u_resp_tid[1:0]),
        .noc_resp_beat     (2'd0),
        .noc_resp_last     (1'b1),
        .noc_resp_err      (u_resp_err),
        .noc_resp_epoch_err(u_resp_epoch_err),
        .ext_irq           (timer_irq),
        .retired_cnt       (u_retired_cnt),
        .dual_issue_cnt    (u_dual_cnt),
        .mshr_coalesce_cnt (u_mshr_cnt),
        .bpred_mispred_cnt (u_mispred_cnt),
        .trap_pulse        (u_trap_pulse),
        .trap_cause_out    (u_trap_cause),
        .active_epoch_out  (ultra_active_epoch),
        .eprev_stall_out   (u_eprev_stall)
    );

    wire        m0_req_valid, m0_req_ready, m0_req_we;
    wire [7:0]  m0_req_wmask;
    wire [3:0]  m0_req_cap_id, m0_req_tid;
    wire [15:0] m0_req_cap_epoch;
    wire [31:0] m0_req_offset;
    wire [2:0]  m0_req_burst_len;
    wire [63:0] m0_req_wdata;
    wire        m0_resp_valid, m0_resp_ready;
    wire [3:0]  m0_resp_tid;
    wire [2:0]  m0_resp_status;
    wire [63:0] m0_resp_rdata;

    fmx_noc_m64_adapter u_m0_adapt (
        .clk                (clk),
        .rst_n              (rst_n),
        .core_req_valid     (u_req_valid),
        .core_req_ready     (u_req_ready),
        .core_req_we        (u_req_we),
        .core_req_addr      (u_req_addr),
        .core_req_wdata     (u_req_wdata),
        .core_req_wmask     (u_req_wstrb),
        .core_req_cap_id    (u_req_cap_id),
        .core_req_epoch     (u_req_epoch),
        .core_req_burst_len ({1'b0, u_req_len}),
        .core_req_tid       ({2'b00, u_req_id}),
        .core_resp_valid    (u_resp_valid),
        .core_resp_ready    (u_resp_ready),
        .core_resp_rdata    (u_resp_rdata),
        .core_resp_tid      (u_resp_tid),
        .core_resp_status   (u_resp_status),
        .core_resp_err      (u_resp_err),
        .core_resp_epoch_err(u_resp_epoch_err),
        .noc_req_valid      (m0_req_valid),
        .noc_req_ready      (m0_req_ready),
        .noc_req_we         (m0_req_we),
        .noc_req_wmask      (m0_req_wmask),
        .noc_req_cap_id     (m0_req_cap_id),
        .noc_req_cap_epoch  (m0_req_cap_epoch),
        .noc_req_offset     (m0_req_offset),
        .noc_req_burst_len  (m0_req_burst_len),
        .noc_req_tid        (m0_req_tid),
        .noc_req_wdata      (m0_req_wdata),
        .noc_resp_valid     (m0_resp_valid),
        .noc_resp_ready     (m0_resp_ready),
        .noc_resp_tid       (m0_resp_tid),
        .noc_resp_status    (m0_resp_status),
        .noc_resp_rdata     (m0_resp_rdata)
    );

    // =========================================================================
    // M1: FMX-Pro v2 (split I-TCM/D-TCM + 64-bit native Cap-NoC master)
    // =========================================================================
    wire        pro_itcm_req;
    wire [31:0] pro_itcm_addr;
    reg  [31:0] pro_itcm_mem [0:PRO_ITCM_W-1];
    wire        pro_dtcm_req, pro_dtcm_we;
    wire [3:0]  pro_dtcm_be;
    wire [31:0] pro_dtcm_addr, pro_dtcm_wdata;
    wire [15:0] pro_dtcm_epoch;
    reg  [31:0] pro_dtcm_mem [0:PRO_DTCM_W-1];

    always @(posedge clk) begin
        if (pro_dtcm_req && pro_dtcm_we) begin
            if (pro_dtcm_be[0]) pro_dtcm_mem[pro_dtcm_addr[9:2]][7:0]   <= pro_dtcm_wdata[7:0];
            if (pro_dtcm_be[1]) pro_dtcm_mem[pro_dtcm_addr[9:2]][15:8]  <= pro_dtcm_wdata[15:8];
            if (pro_dtcm_be[2]) pro_dtcm_mem[pro_dtcm_addr[9:2]][23:16] <= pro_dtcm_wdata[23:16];
            if (pro_dtcm_be[3]) pro_dtcm_mem[pro_dtcm_addr[9:2]][31:24] <= pro_dtcm_wdata[31:24];
        end
    end

    wire        p_req_valid, p_req_ready, p_req_we;
    wire [31:0] p_req_addr;
    wire [63:0] p_req_wdata;
    wire [7:0]  p_req_be;
    wire [15:0] p_req_epoch;
    wire [3:0]  p_req_cap_id;
    wire        p_resp_valid, p_resp_err, p_resp_epoch_err;
    wire [63:0] p_resp_rdata;
    wire [3:0]  p_resp_tid;
    wire [2:0]  p_resp_status;
    wire [31:0] p_dbg_pc, p_dbg_tc;
    wire        p_dbg_tt, p_dbg_ret, p_dbg_zc;
    wire [63:0] p_dbg_acc;

    fmx_pro_top u_pro (
        .clk             (clk),
        .rst_n           (rst_n),
        .ext_irq         (timer_irq),
        .ext_irq_cause   (32'h8000_0007),
        .itcm_req        (pro_itcm_req),
        .itcm_addr       (pro_itcm_addr),
        .itcm_rdata      (pro_itcm_mem[pro_itcm_addr[9:2]]),
        .itcm_fault      (1'b0),
        .dtcm_req        (pro_dtcm_req),
        .dtcm_we         (pro_dtcm_we),
        .dtcm_be         (pro_dtcm_be),
        .dtcm_addr       (pro_dtcm_addr),
        .dtcm_wdata      (pro_dtcm_wdata),
        .dtcm_epoch      (pro_dtcm_epoch),
        .dtcm_rdata      (pro_dtcm_mem[pro_dtcm_addr[9:2]]),
        .dtcm_fault      (1'b0),
        .noc_req_valid   (p_req_valid),
        .noc_req_we      (p_req_we),
        .noc_req_addr    (p_req_addr),
        .noc_req_wdata   (p_req_wdata),
        .noc_req_be      (p_req_be),
        .noc_req_epoch   (p_req_epoch),
        .noc_req_cap_id  (p_req_cap_id),
        .noc_req_ready   (p_req_ready),
        .noc_resp_valid  (p_resp_valid),
        .noc_resp_rdata  (p_resp_rdata),
        .noc_resp_err    (p_resp_err),
        .noc_resp_epoch  (p_req_epoch),
        .dbg_pc          (p_dbg_pc),
        .dbg_active_epoch(pro_active_epoch),
        .dbg_trap_taken  (p_dbg_tt),
        .dbg_trap_cause  (p_dbg_tc),
        .dbg_inst_retired(p_dbg_ret),
        .dbg_zcmp_active (p_dbg_zc),
        .dbg_dsp_acc     (p_dbg_acc)
    );

    wire        m1_req_valid, m1_req_ready, m1_req_we;
    wire [7:0]  m1_req_wmask;
    wire [3:0]  m1_req_cap_id, m1_req_tid;
    wire [15:0] m1_req_cap_epoch;
    wire [31:0] m1_req_offset;
    wire [2:0]  m1_req_burst_len;
    wire [63:0] m1_req_wdata;
    wire        m1_resp_valid, m1_resp_ready;
    wire [3:0]  m1_resp_tid;
    wire [2:0]  m1_resp_status;
    wire [63:0] m1_resp_rdata;

    fmx_noc_m64_adapter u_m1_adapt (
        .clk                (clk),
        .rst_n              (rst_n),
        .core_req_valid     (p_req_valid),
        .core_req_ready     (p_req_ready),
        .core_req_we        (p_req_we),
        .core_req_addr      (p_req_addr),
        .core_req_wdata     (p_req_wdata),
        .core_req_wmask     (p_req_be),
        .core_req_cap_id    (p_req_cap_id),
        .core_req_epoch     (p_req_epoch),
        .core_req_burst_len (3'd0),
        .core_req_tid       (4'd0),
        .core_resp_valid    (p_resp_valid),
        .core_resp_ready    (1'b1),
        .core_resp_rdata    (p_resp_rdata),
        .core_resp_tid      (p_resp_tid),
        .core_resp_status   (p_resp_status),
        .core_resp_err      (p_resp_err),
        .core_resp_epoch_err(p_resp_epoch_err),
        .noc_req_valid      (m1_req_valid),
        .noc_req_ready      (m1_req_ready),
        .noc_req_we         (m1_req_we),
        .noc_req_wmask      (m1_req_wmask),
        .noc_req_cap_id     (m1_req_cap_id),
        .noc_req_cap_epoch  (m1_req_cap_epoch),
        .noc_req_offset     (m1_req_offset),
        .noc_req_burst_len  (m1_req_burst_len),
        .noc_req_tid        (m1_req_tid),
        .noc_req_wdata      (m1_req_wdata),
        .noc_resp_valid     (m1_resp_valid),
        .noc_resp_ready     (m1_resp_ready),
        .noc_resp_tid       (m1_resp_tid),
        .noc_resp_status    (m1_resp_status),
        .noc_resp_rdata     (m1_resp_rdata)
    );

    // =========================================================================
    // M2: FMX-G Nano GPU DMA (32-bit -> 64-bit Cap-NoC adapter)
    // =========================================================================
    wire        g_busy, g_done, g_oob, g_dma_busy, g_dma_done;
    wire [7:0]  g_lane_oob;
    wire [31:0] g_shm_rdata, g_perf_cyc, g_perf_alu;
    wire        g_dma_req_valid, g_dma_req_ready, g_dma_req_we;
    wire [31:0] g_dma_req_addr, g_dma_req_wdata;
    wire        g_dma_resp_valid, g_dma_resp_err;
    wire [31:0] g_dma_resp_rdata;
    wire [2:0]  g_dma_resp_status;

    reg         g_start_r, g_dma_start_r, g_dma_dir_r;
    reg [15:0]  g_arena_limit_r, g_dma_shm_base_r, g_dma_stride_r;
    reg [31:0]  g_dma_ext_base_r;
    reg [7:0]   g_dma_line_words_r, g_dma_rows_r;

    fmx_g_nano u_gpu (
        .clk           (clk),
        .rst_n         (rst_n),
        .start         (g_start_r),
        .busy          (g_busy),
        .done          (g_done),
        .arena_limit   (g_arena_limit_r),
        .oob_sticky    (g_oob),
        .lane_oob_mask (g_lane_oob),
        .imem_wr_en    (1'b0),
        .imem_wr_addr  (8'd0),
        .imem_wr_data  (32'd0),
        .shm_ext_wr_en (1'b0),
        .shm_ext_rd_en (1'b0),
        .shm_ext_addr  (16'd0),
        .shm_ext_wdata (32'd0),
        .shm_ext_rdata (g_shm_rdata),
        .dma_start     (g_dma_start_r),
        .dma_dir       (g_dma_dir_r),
        .dma_ext_base  (g_dma_ext_base_r),
        .dma_shm_base  (g_dma_shm_base_r),
        .dma_line_words(g_dma_line_words_r),
        .dma_rows      (g_dma_rows_r),
        .dma_ext_stride(g_dma_stride_r),
        .dma_busy      (g_dma_busy),
        .dma_done      (g_dma_done),
        .dma_req_valid (g_dma_req_valid),
        .dma_req_ready (g_dma_req_ready),
        .dma_req_we    (g_dma_req_we),
        .dma_req_addr  (g_dma_req_addr),
        .dma_req_wdata (g_dma_req_wdata),
        .dma_resp_valid(g_dma_resp_valid),
        .dma_resp_rdata(g_dma_resp_rdata),
        .perf_cycles   (g_perf_cyc),
        .perf_alu_ops  (g_perf_alu)
    );

    wire        m2_req_valid, m2_req_ready, m2_req_we;
    wire [7:0]  m2_req_wmask;
    wire [3:0]  m2_req_cap_id, m2_req_tid;
    wire [15:0] m2_req_cap_epoch;
    wire [31:0] m2_req_offset;
    wire [2:0]  m2_req_burst_len;
    wire [63:0] m2_req_wdata;
    wire        m2_resp_valid, m2_resp_ready;
    wire [3:0]  m2_resp_tid;
    wire [2:0]  m2_resp_status;
    wire [63:0] m2_resp_rdata;

    fmx_noc_m32_to_64_adapter u_m2_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .m_req_valid      (g_dma_req_valid),
        .m_req_ready      (g_dma_req_ready),
        .m_req_we         (g_dma_req_we),
        .m_req_addr       (g_dma_req_addr),
        .m_req_wdata      (g_dma_req_wdata),
        .m_req_wmask      (4'hF),
        .m_req_cap_id     (gpu_dma_cap_id),
        .m_req_epoch      (gpu_dma_epoch),
        .m_resp_valid     (g_dma_resp_valid),
        .m_resp_ready     (1'b1),
        .m_resp_rdata     (g_dma_resp_rdata),
        .m_resp_err       (g_dma_resp_err),
        .m_resp_status    (g_dma_resp_status),
        .noc_req_valid    (m2_req_valid),
        .noc_req_ready    (m2_req_ready),
        .noc_req_we       (m2_req_we),
        .noc_req_wmask    (m2_req_wmask),
        .noc_req_cap_id   (m2_req_cap_id),
        .noc_req_cap_epoch(m2_req_cap_epoch),
        .noc_req_offset   (m2_req_offset),
        .noc_req_burst_len(m2_req_burst_len),
        .noc_req_tid      (m2_req_tid),
        .noc_req_wdata    (m2_req_wdata),
        .noc_resp_valid   (m2_resp_valid),
        .noc_resp_ready   (m2_resp_ready),
        .noc_resp_tid     (m2_resp_tid),
        .noc_resp_status  (m2_resp_status),
        .noc_resp_rdata   (m2_resp_rdata)
    );

    // =========================================================================
    // M3: FMX-Nano v2 Security / PMU (32-bit LSU -> 64-bit Cap-NoC adapter)
    // =========================================================================
    wire        n_imem_req_valid;
    wire [31:0] n_imem_req_addr;
    reg  [31:0] nano_imem_mem [0:NANO_IMEM_W-1];
    wire        n_dmem_req_valid, n_dmem_req_ready, n_dmem_req_we;
    wire [31:0] n_dmem_req_addr, n_dmem_req_wdata;
    wire [3:0]  n_dmem_req_wmask, n_dmem_req_cap_id;
    wire [15:0] n_dmem_req_epoch;
    wire        n_dmem_rvalid, n_dmem_err;
    wire [31:0] n_dmem_rdata;
    wire [2:0]  n_dmem_status;
    wire [31:0] n_cur_pc, n_ret_cnt, n_cyc_cnt;
    wire        n_trap_out;

    fmx_nano_top u_nano (
        .clk              (clk),
        .rst_n            (rst_n),
        .imem_req_valid   (n_imem_req_valid),
        .imem_req_addr    (n_imem_req_addr),
        .imem_req_ready   (1'b1),
        .imem_rdata       (nano_imem_mem[n_imem_req_addr[9:2]]),
        .imem_rvalid      (1'b1),
        .imem_err         (1'b0),
        .dmem_req_valid   (n_dmem_req_valid),
        .dmem_req_we      (n_dmem_req_we),
        .dmem_req_addr    (n_dmem_req_addr),
        .dmem_req_wdata   (n_dmem_req_wdata),
        .dmem_req_wmask   (n_dmem_req_wmask),
        .dmem_req_epoch   (n_dmem_req_epoch),
        .dmem_req_cap_id  (n_dmem_req_cap_id),
        .dmem_req_ready   (n_dmem_req_ready),
        .dmem_rdata       (n_dmem_rdata),
        .dmem_rvalid      (n_dmem_rvalid),
        .dmem_err         (n_dmem_err),
        .ext_in_flight_mem(1'b0),
        .irq_ext          (uart_rx_irq),
        .cur_pc           (n_cur_pc),
        .active_epoch_out (nano_active_epoch),
        .trap_out         (n_trap_out),
        .retired_cnt_out  (n_ret_cnt),
        .cycle_cnt_out    (n_cyc_cnt)
    );

    wire        m3_req_valid, m3_req_ready, m3_req_we;
    wire [7:0]  m3_req_wmask;
    wire [3:0]  m3_req_cap_id, m3_req_tid;
    wire [15:0] m3_req_cap_epoch;
    wire [31:0] m3_req_offset;
    wire [2:0]  m3_req_burst_len;
    wire [63:0] m3_req_wdata;
    wire        m3_resp_valid, m3_resp_ready;
    wire [3:0]  m3_resp_tid;
    wire [2:0]  m3_resp_status;
    wire [63:0] m3_resp_rdata;

    fmx_noc_m32_to_64_adapter u_m3_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .m_req_valid      (n_dmem_req_valid),
        .m_req_ready      (n_dmem_req_ready),
        .m_req_we         (n_dmem_req_we),
        .m_req_addr       (n_dmem_req_addr),
        .m_req_wdata      (n_dmem_req_wdata),
        .m_req_wmask      (n_dmem_req_wmask),
        .m_req_cap_id     (n_dmem_req_cap_id),
        .m_req_epoch      (n_dmem_req_epoch),
        .m_resp_valid     (n_dmem_rvalid),
        .m_resp_ready     (1'b1),
        .m_resp_rdata     (n_dmem_rdata),
        .m_resp_err       (n_dmem_err),
        .m_resp_status    (n_dmem_status),
        .noc_req_valid    (m3_req_valid),
        .noc_req_ready    (m3_req_ready),
        .noc_req_we       (m3_req_we),
        .noc_req_wmask    (m3_req_wmask),
        .noc_req_cap_id   (m3_req_cap_id),
        .noc_req_cap_epoch(m3_req_cap_epoch),
        .noc_req_offset   (m3_req_offset),
        .noc_req_burst_len(m3_req_burst_len),
        .noc_req_tid      (m3_req_tid),
        .noc_req_wdata    (m3_req_wdata),
        .noc_resp_valid   (m3_resp_valid),
        .noc_resp_ready   (m3_resp_ready),
        .noc_resp_tid     (m3_resp_tid),
        .noc_resp_status  (m3_resp_status),
        .noc_resp_rdata   (m3_resp_rdata)
    );

    // =========================================================================
    // M4: FMX-BB Modem Streaming DMA (32-bit -> 64-bit Cap-NoC adapter)
    // =========================================================================
    wire        bb_dma_req_valid, bb_dma_req_ready, bb_dma_req_we;
    wire [31:0] bb_dma_req_addr, bb_dma_req_wdata;
    wire        bb_dma_resp_valid, bb_dma_resp_err;
    wire [31:0] bb_dma_resp_rdata;
    wire [2:0]  bb_dma_resp_status;

    wire        bb_awready, bb_wready, bb_bvalid, bb_arready, bb_rvalid;
    wire [1:0]  bb_bresp, bb_rresp;
    wire [31:0] bb_rdata;
    reg         bb_awvalid_r, bb_wvalid_r, bb_arvalid_r;
    reg  [31:0] bb_awaddr_r, bb_wdata_r, bb_araddr_r;

    fmx_bb_modem u_bb_modem (
        .clk             (clk),
        .rst_n           (rst_n),
        .clk_rf_iq       (clk_rf_iq),
        .rst_rf_n        (rst_rf_n),
        .rf_rx_valid     (rf_rx_valid),
        .rf_rx_ready     (rf_rx_ready),
        .rf_rx_iq        (rf_rx_iq),
        .rf_tx_valid     (rf_tx_valid),
        .rf_tx_ready     (rf_tx_ready),
        .rf_tx_iq        (rf_tx_iq),
        .s_axi_awvalid   (bb_awvalid_r),
        .s_axi_awready   (bb_awready),
        .s_axi_awaddr    (bb_awaddr_r),
        .s_axi_awprot    (3'b000),
        .s_axi_wvalid    (bb_wvalid_r),
        .s_axi_wready    (bb_wready),
        .s_axi_wdata     (bb_wdata_r),
        .s_axi_wstrb     (4'hF),
        .s_axi_bvalid    (bb_bvalid),
        .s_axi_bready    (1'b1),
        .s_axi_bresp     (bb_bresp),
        .s_axi_arvalid   (bb_arvalid_r),
        .s_axi_arready   (bb_arready),
        .s_axi_araddr    (bb_araddr_r),
        .s_axi_arprot    (3'b000),
        .s_axi_rvalid    (bb_rvalid),
        .s_axi_rready    (1'b1),
        .s_axi_rdata     (bb_rdata),
        .s_axi_rresp     (bb_rresp),
        .bb_dma_req_valid(bb_dma_req_valid),
        .bb_dma_req_ready(bb_dma_req_ready),
        .bb_dma_req_we   (bb_dma_req_we),
        .bb_dma_req_addr (bb_dma_req_addr),
        .bb_dma_req_wdata(bb_dma_req_wdata),
        .bb_dma_resp_valid(bb_dma_resp_valid),
        .bb_dma_resp_rdata(bb_dma_resp_rdata),
        .bb_irq          (bb_irq)
    );

    wire        m4_req_valid, m4_req_ready, m4_req_we;
    wire [7:0]  m4_req_wmask;
    wire [3:0]  m4_req_cap_id, m4_req_tid;
    wire [15:0] m4_req_cap_epoch;
    wire [31:0] m4_req_offset;
    wire [2:0]  m4_req_burst_len;
    wire [63:0] m4_req_wdata;
    wire        m4_resp_valid, m4_resp_ready;
    wire [3:0]  m4_resp_tid;
    wire [2:0]  m4_resp_status;
    wire [63:0] m4_resp_rdata;

    fmx_noc_m32_to_64_adapter u_m4_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .m_req_valid      (bb_dma_req_valid),
        .m_req_ready      (bb_dma_req_ready),
        .m_req_we         (bb_dma_req_we),
        .m_req_addr       (bb_dma_req_addr),
        .m_req_wdata      (bb_dma_req_wdata),
        .m_req_wmask      (4'hF),
        .m_req_cap_id     (bb_dma_cap_id),
        .m_req_epoch      (bb_dma_epoch),
        .m_resp_valid     (bb_dma_resp_valid),
        .m_resp_ready     (1'b1),
        .m_resp_rdata     (bb_dma_resp_rdata),
        .m_resp_err       (bb_dma_resp_err),
        .m_resp_status    (bb_dma_resp_status),
        .noc_req_valid    (m4_req_valid),
        .noc_req_ready    (m4_req_ready),
        .noc_req_we       (m4_req_we),
        .noc_req_wmask    (m4_req_wmask),
        .noc_req_cap_id   (m4_req_cap_id),
        .noc_req_cap_epoch(m4_req_cap_epoch),
        .noc_req_offset   (m4_req_offset),
        .noc_req_burst_len(m4_req_burst_len),
        .noc_req_tid      (m4_req_tid),
        .noc_req_wdata    (m4_req_wdata),
        .noc_resp_valid   (m4_resp_valid),
        .noc_resp_ready   (m4_resp_ready),
        .noc_resp_tid     (m4_resp_tid),
        .noc_resp_status  (m4_resp_status),
        .noc_resp_rdata   (m4_resp_rdata)
    );

    // =========================================================================
    // 5-Master x 4-Slave Capability-Token NoC
    // (Matches Subagent 2's 5-master fmx_cap_noc port signature)
    // =========================================================================
    wire        s0_req_valid, s0_req_we, s0_resp_ready;
    wire [7:0]  s0_req_wmask;
    wire [31:0] s0_req_addr;
    wire [2:0]  s0_req_burst_len;
    wire [63:0] s0_req_wdata;
    reg         s0_resp_valid;
    reg  [63:0] s0_resp_rdata;

    wire        s1_req_valid, s1_req_ready, s1_req_we, s1_resp_valid, s1_resp_ready, s1_resp_err;
    wire [7:0]  s1_req_wmask;
    wire [31:0] s1_req_addr;
    wire [2:0]  s1_req_burst_len;
    wire [63:0] s1_req_wdata, s1_resp_rdata;

    wire        s2_req_valid, s2_req_ready, s2_req_we, s2_resp_valid, s2_resp_ready, s2_resp_err;
    wire [7:0]  s2_req_wmask;
    wire [31:0] s2_req_addr;
    wire [2:0]  s2_req_burst_len;
    wire [63:0] s2_req_wdata, s2_resp_rdata;

    wire        s3_req_valid, s3_req_ready, s3_req_we, s3_resp_valid, s3_resp_ready, s3_resp_err;
    wire [7:0]  s3_req_wmask;
    wire [31:0] s3_req_addr;
    wire [2:0]  s3_req_burst_len;
    wire [63:0] s3_req_wdata, s3_resp_rdata;

    fmx_cap_noc u_cap_noc (
        .clk              (clk),
        .rst_n            (rst_n),
        .cap_cmd_valid    (cap_cmd_valid),
        .cap_cmd_ready    (cap_cmd_ready),
        .cap_cmd_op       (cap_cmd_op),
        .cap_cmd_id       (cap_cmd_id),
        .cap_cmd_base     (cap_cmd_base),
        .cap_cmd_limit    (cap_cmd_limit),
        .cap_cmd_rwx      (cap_cmd_rwx),
        .cap_cmd_new_owner(cap_cmd_new_owner),
        .cap_cmd_done     (cap_cmd_done),
        .cap_cmd_status   (cap_cmd_status),
        .scrub_ack        (scrub_ack),
        .scrub_ack_id     (scrub_ack_id),
        .epoch_wrap_scrub (epoch_wrap_scrub),
        .cap_scrub_vec    (cap_scrub_vec),
        .cap_fault        (cap_fault),
        .fault_master_id  (fault_master_id),
        .fault_cap_id     (fault_cap_id),
        .fault_addr       (fault_addr),
        .fault_status     (fault_status),
        .fault_is_write   (fault_is_write),
        .fault_cnt        (fault_cnt),
        .fault_clr        (fault_clr),
        // M0
        .m0_req_valid     (m0_req_valid),
        .m0_req_ready     (m0_req_ready),
        .m0_req_we        (m0_req_we),
        .m0_req_wmask     (m0_req_wmask),
        .m0_req_cap_id    (m0_req_cap_id),
        .m0_req_cap_epoch (m0_req_cap_epoch),
        .m0_req_offset    (m0_req_offset),
        .m0_req_burst_len (m0_req_burst_len),
        .m0_req_tid       (m0_req_tid),
        .m0_req_wdata     (m0_req_wdata),
        .m0_resp_valid    (m0_resp_valid),
        .m0_resp_ready    (m0_resp_ready),
        .m0_resp_tid      (m0_resp_tid),
        .m0_resp_status   (m0_resp_status),
        .m0_resp_rdata    (m0_resp_rdata),
        // M1
        .m1_req_valid     (m1_req_valid),
        .m1_req_ready     (m1_req_ready),
        .m1_req_we        (m1_req_we),
        .m1_req_wmask     (m1_req_wmask),
        .m1_req_cap_id    (m1_req_cap_id),
        .m1_req_cap_epoch (m1_req_cap_epoch),
        .m1_req_offset    (m1_req_offset),
        .m1_req_burst_len (m1_req_burst_len),
        .m1_req_tid       (m1_req_tid),
        .m1_req_wdata     (m1_req_wdata),
        .m1_resp_valid    (m1_resp_valid),
        .m1_resp_ready    (m1_resp_ready),
        .m1_resp_tid      (m1_resp_tid),
        .m1_resp_status   (m1_resp_status),
        .m1_resp_rdata    (m1_resp_rdata),
        // M2
        .m2_req_valid     (m2_req_valid),
        .m2_req_ready     (m2_req_ready),
        .m2_req_we        (m2_req_we),
        .m2_req_wmask     (m2_req_wmask),
        .m2_req_cap_id    (m2_req_cap_id),
        .m2_req_cap_epoch (m2_req_cap_epoch),
        .m2_req_offset    (m2_req_offset),
        .m2_req_burst_len (m2_req_burst_len),
        .m2_req_tid       (m2_req_tid),
        .m2_req_wdata     (m2_req_wdata),
        .m2_resp_valid    (m2_resp_valid),
        .m2_resp_ready    (m2_resp_ready),
        .m2_resp_tid      (m2_resp_tid),
        .m2_resp_status   (m2_resp_status),
        .m2_resp_rdata    (m2_resp_rdata),
        // M3
        .m3_req_valid     (m3_req_valid),
        .m3_req_ready     (m3_req_ready),
        .m3_req_we        (m3_req_we),
        .m3_req_wmask     (m3_req_wmask),
        .m3_req_cap_id    (m3_req_cap_id),
        .m3_req_cap_epoch (m3_req_cap_epoch),
        .m3_req_offset    (m3_req_offset),
        .m3_req_burst_len (m3_req_burst_len),
        .m3_req_tid       (m3_req_tid),
        .m3_req_wdata     (m3_req_wdata),
        .m3_resp_valid    (m3_resp_valid),
        .m3_resp_ready    (m3_resp_ready),
        .m3_resp_tid      (m3_resp_tid),
        .m3_resp_status   (m3_resp_status),
        .m3_resp_rdata    (m3_resp_rdata),
        // M4
        .m4_req_valid     (m4_req_valid),
        .m4_req_ready     (m4_req_ready),
        .m4_req_we        (m4_req_we),
        .m4_req_wmask     (m4_req_wmask),
        .m4_req_cap_id    (m4_req_cap_id),
        .m4_req_cap_epoch (m4_req_cap_epoch),
        .m4_req_offset    (m4_req_offset),
        .m4_req_burst_len (m4_req_burst_len),
        .m4_req_tid       (m4_req_tid),
        .m4_req_wdata     (m4_req_wdata),
        .m4_resp_valid    (m4_resp_valid),
        .m4_resp_ready    (m4_resp_ready),
        .m4_resp_tid      (m4_resp_tid),
        .m4_resp_status   (m4_resp_status),
        .m4_resp_rdata    (m4_resp_rdata),
        // S0..S3
        .s0_req_valid     (s0_req_valid),
        .s0_req_ready     (1'b1),
        .s0_req_we        (s0_req_we),
        .s0_req_wmask     (s0_req_wmask),
        .s0_req_addr      (s0_req_addr),
        .s0_req_burst_len (s0_req_burst_len),
        .s0_req_wdata     (s0_req_wdata),
        .s0_resp_valid    (s0_resp_valid),
        .s0_resp_ready    (s0_resp_ready),
        .s0_resp_rdata    (s0_resp_rdata),
        .s0_resp_err      (1'b0),
        .s1_req_valid     (s1_req_valid),
        .s1_req_ready     (s1_req_ready),
        .s1_req_we        (s1_req_we),
        .s1_req_wmask     (s1_req_wmask),
        .s1_req_addr      (s1_req_addr),
        .s1_req_burst_len (s1_req_burst_len),
        .s1_req_wdata     (s1_req_wdata),
        .s1_resp_valid    (s1_resp_valid),
        .s1_resp_ready    (s1_resp_ready),
        .s1_resp_rdata    (s1_resp_rdata),
        .s1_resp_err      (s1_resp_err),
        .s2_req_valid     (s2_req_valid),
        .s2_req_ready     (s2_req_ready),
        .s2_req_we        (s2_req_we),
        .s2_req_wmask     (s2_req_wmask),
        .s2_req_addr      (s2_req_addr),
        .s2_req_burst_len (s2_req_burst_len),
        .s2_req_wdata     (s2_req_wdata),
        .s2_resp_valid    (s2_resp_valid),
        .s2_resp_ready    (s2_resp_ready),
        .s2_resp_rdata    (s2_resp_rdata),
        .s2_resp_err      (s2_resp_err),
        .s3_req_valid     (s3_req_valid),
        .s3_req_ready     (s3_req_ready),
        .s3_req_we        (s3_req_we),
        .s3_req_wmask     (s3_req_wmask),
        .s3_req_addr      (s3_req_addr),
        .s3_req_burst_len (s3_req_burst_len),
        .s3_req_wdata     (s3_req_wdata),
        .s3_resp_valid    (s3_resp_valid),
        .s3_resp_ready    (s3_resp_ready),
        .s3_resp_rdata    (s3_resp_rdata),
        .s3_resp_err      (s3_resp_err)
    );

    // =========================================================================
    // S0: On-chip 64-bit SRAM (0x0000_0000 .. 0x000F_FFFF)
    // =========================================================================
    reg [63:0] s0_mem [0:S0_WORDS-1];
    wire [9:0] s0_idx = s0_req_addr[12:3];
    integer b;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s0_resp_valid <= 1'b0;
            s0_resp_rdata <= 64'd0;
        end else begin
            s0_resp_valid <= 1'b0;
            if (s0_req_valid) begin
                s0_resp_valid <= 1'b1;
                if (s0_req_we) begin
                    for (b = 0; b < 8; b = b + 1) begin
                        if (s0_req_wmask[b]) begin
                            s0_mem[s0_idx][b*8 +: 8] <= s0_req_wdata[b*8 +: 8];
                        end
                    end
                    s0_resp_rdata <= s0_req_wdata;
                end else begin
                    s0_resp_rdata <= s0_mem[s0_idx];
                end
            end
        end
    end

    // =========================================================================
    // S1: fmx_opi_qspi_mem (0x1xxx -> OPI PSRAM, 0x2xxx -> QSPI XIP @ 0x0xxx)
    // =========================================================================
    wire        s1_32_req_valid, s1_32_req_ready, s1_32_req_we;
    wire [3:0]  s1_32_req_wmask, s1_32_req_burst_len;
    wire [31:0] s1_32_req_addr, s1_32_req_wdata, s1_32_resp_rdata;
    wire        s1_32_resp_valid, s1_32_resp_ready, s1_32_resp_err, s1_32_resp_last;
    wire        opi_cmo_done, opi_cmo_pending, opi_fence_ack, opi_fence_stalled;
    wire [31:0] opi_rd_cnt, opi_wr_cnt, qspi_rd_cnt, qspi_wr_err_cnt, cmo_ops_cnt, fence_stall_cnt;

    // Direct pass-through: fmx_opi_qspi_mem natively decodes 0x1xxx (OPI PSRAM) and 0x2xxx (QSPI XIP)
    wire [31:0] s1_mem_addr = s1_32_req_addr;

    fmx_noc_s64_to_32_adapter u_s1_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .noc_req_valid    (s1_req_valid),
        .noc_req_ready    (s1_req_ready),
        .noc_req_we       (s1_req_we),
        .noc_req_wmask    (s1_req_wmask),
        .noc_req_addr     (s1_req_addr),
        .noc_req_burst_len(s1_req_burst_len),
        .noc_req_wdata    (s1_req_wdata),
        .noc_resp_valid   (s1_resp_valid),
        .noc_resp_ready   (s1_resp_ready),
        .noc_resp_rdata   (s1_resp_rdata),
        .noc_resp_err     (s1_resp_err),
        .slv_req_valid    (s1_32_req_valid),
        .slv_req_ready    (s1_32_req_ready),
        .slv_req_we       (s1_32_req_we),
        .slv_req_wmask    (s1_32_req_wmask),
        .slv_req_burst_len(s1_32_req_burst_len),
        .slv_req_addr     (s1_32_req_addr),
        .slv_req_wdata    (s1_32_req_wdata),
        .slv_resp_valid   (s1_32_resp_valid),
        .slv_resp_ready   (s1_32_resp_ready),
        .slv_resp_rdata   (s1_32_resp_rdata),
        .slv_resp_err     (s1_32_resp_err)
    );

    fmx_opi_qspi_mem #(
        .OPI_LATENCY  (OPI_LATENCY),
        .QSPI_LATENCY (QSPI_LATENCY)
    ) u_opi_qspi (
        .clk            (clk),
        .rst_n          (rst_n),
        .req_valid      (s1_32_req_valid),
        .req_we         (s1_32_req_we),
        .req_wmask      (s1_32_req_wmask),
        .req_burst_len  (s1_32_req_burst_len),
        .req_addr       (s1_mem_addr),
        .req_wdata      (s1_32_req_wdata),
        .req_ready      (s1_32_req_ready),
        .resp_valid     (s1_32_resp_valid),
        .resp_last      (s1_32_resp_last),
        .resp_err       (s1_32_resp_err),
        .resp_rdata     (s1_32_resp_rdata),
        .cmo_clean_req  (1'b0),
        .cmo_inv_req    (1'b0),
        .cmo_done       (opi_cmo_done),
        .cmo_pending    (opi_cmo_pending),
        .gpu_dma_busy   (g_dma_busy),
        .bb_dma_busy    (bb_dma_req_valid),
        .fence_req      (1'b0),
        .fence_ack      (opi_fence_ack),
        .fence_stalled  (opi_fence_stalled),
        .opi_cs_n       (opi_cs_n),
        .opi_ck         (opi_ck),
        .opi_rwds_oe    (opi_rwds_oe),
        .opi_rwds_out   (opi_rwds_out),
        .opi_rwds_in    (opi_rwds_in),
        .opi_dq_oe      (opi_dq_oe),
        .opi_dq_out     (opi_dq_out),
        .opi_dq_in      (opi_dq_in),
        .qspi_cs_n      (qspi_cs_n),
        .qspi_ck        (qspi_ck),
        .qspi_io_oe     (qspi_io_oe),
        .qspi_io_out    (qspi_io_out),
        .qspi_io_in     (qspi_io_in),
        .opi_rd_cnt     (opi_rd_cnt),
        .opi_wr_cnt     (opi_wr_cnt),
        .qspi_rd_cnt    (qspi_rd_cnt),
        .qspi_wr_err_cnt(qspi_wr_err_cnt),
        .cmo_ops_cnt    (cmo_ops_cnt),
        .fence_stall_cnt(fence_stall_cnt)
    );

    // =========================================================================
    // S2: Peripherals (fmx_uart_lite @ 0x4000_0000 + fmx_timer_lite @ 0x4000_0040)
    // =========================================================================
    wire        s2_32_req_valid, s2_32_req_we, s2_32_resp_ready;
    wire [3:0]  s2_32_req_wmask, s2_32_req_burst_len;
    wire [31:0] s2_32_req_addr, s2_32_req_wdata;
    reg         s2_32_resp_valid;
    reg  [31:0] s2_32_resp_rdata;
    reg         s2_is_timer_q;

    fmx_noc_s64_to_32_adapter u_s2_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .noc_req_valid    (s2_req_valid),
        .noc_req_ready    (s2_req_ready),
        .noc_req_we       (s2_req_we),
        .noc_req_wmask    (s2_req_wmask),
        .noc_req_addr     (s2_req_addr),
        .noc_req_burst_len(s2_req_burst_len),
        .noc_req_wdata    (s2_req_wdata),
        .noc_resp_valid   (s2_resp_valid),
        .noc_resp_ready   (s2_resp_ready),
        .noc_resp_rdata   (s2_resp_rdata),
        .noc_resp_err     (s2_resp_err),
        .slv_req_valid    (s2_32_req_valid),
        .slv_req_ready    (!s2_32_resp_valid),
        .slv_req_we       (s2_32_req_we),
        .slv_req_wmask    (s2_32_req_wmask),
        .slv_req_burst_len(s2_32_req_burst_len),
        .slv_req_addr     (s2_32_req_addr),
        .slv_req_wdata    (s2_32_req_wdata),
        .slv_resp_valid   (s2_32_resp_valid),
        .slv_resp_ready   (s2_32_resp_ready),
        .slv_resp_rdata   (s2_32_resp_rdata),
        .slv_resp_err     (1'b0)
    );

    wire        s2_sel_timer = s2_32_req_addr[6]; // 0x4000_0040
    wire        uart_awready, uart_wready, uart_bvalid, uart_arready, uart_rvalid, uart_tx_busy;
    wire [1:0]  uart_bresp, uart_rresp;
    wire [31:0] uart_rdata;
    wire        tmr_awready, tmr_wready, tmr_bvalid, tmr_arready, tmr_rvalid;
    wire [1:0]  tmr_bresp, tmr_rresp;
    wire [31:0] tmr_rdata;

    reg         uart_awvalid_r, uart_wvalid_r, uart_arvalid_r;
    reg         tmr_awvalid_r, tmr_wvalid_r, tmr_arvalid_r;
    reg  [31:0] s2_addr_r, s2_wdata_r;

    fmx_uart_lite u_uart (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_axi_awvalid(uart_awvalid_r),
        .s_axi_awready(uart_awready),
        .s_axi_awaddr (s2_addr_r),
        .s_axi_awprot (3'b000),
        .s_axi_wvalid (uart_wvalid_r),
        .s_axi_wready (uart_wready),
        .s_axi_wdata  (s2_wdata_r),
        .s_axi_wstrb  (4'hF),
        .s_axi_bvalid (uart_bvalid),
        .s_axi_bready (1'b1),
        .s_axi_bresp  (uart_bresp),
        .s_axi_arvalid(uart_arvalid_r),
        .s_axi_arready(uart_arready),
        .s_axi_araddr (s2_addr_r),
        .s_axi_arprot (3'b000),
        .s_axi_rvalid (uart_rvalid),
        .s_axi_rready (1'b1),
        .s_axi_rdata  (uart_rdata),
        .s_axi_rresp  (uart_rresp),
        .uart_rx      (uart_rx),
        .uart_tx      (uart_tx),
        .tx_busy      (uart_tx_busy),
        .uart_rx_irq  (uart_rx_irq)
    );

    fmx_timer_lite u_timer (
        .clk          (clk),
        .rst_n        (rst_n),
        .s_axi_awvalid(tmr_awvalid_r),
        .s_axi_awready(tmr_awready),
        .s_axi_awaddr (s2_addr_r),
        .s_axi_awprot (3'b000),
        .s_axi_wvalid (tmr_wvalid_r),
        .s_axi_wready (tmr_wready),
        .s_axi_wdata  (s2_wdata_r),
        .s_axi_wstrb  (4'hF),
        .s_axi_bvalid (tmr_bvalid),
        .s_axi_bready (1'b1),
        .s_axi_bresp  (tmr_bresp),
        .s_axi_arvalid(tmr_arvalid_r),
        .s_axi_arready(tmr_arready),
        .s_axi_araddr (s2_addr_r),
        .s_axi_arprot (3'b000),
        .s_axi_rvalid (tmr_rvalid),
        .s_axi_rready (1'b1),
        .s_axi_rdata  (tmr_rdata),
        .s_axi_rresp  (tmr_rresp),
        .timer_irq    (timer_irq)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uart_awvalid_r   <= 1'b0;
            uart_wvalid_r    <= 1'b0;
            uart_arvalid_r   <= 1'b0;
            tmr_awvalid_r    <= 1'b0;
            tmr_wvalid_r     <= 1'b0;
            tmr_arvalid_r    <= 1'b0;
            s2_addr_r        <= 32'd0;
            s2_wdata_r       <= 32'd0;
            s2_is_timer_q    <= 1'b0;
            s2_32_resp_valid <= 1'b0;
            s2_32_resp_rdata <= 32'd0;
        end else begin
            s2_32_resp_valid <= 1'b0;
            if (uart_awready) uart_awvalid_r <= 1'b0;
            if (uart_wready)  uart_wvalid_r  <= 1'b0;
            if (uart_arready) uart_arvalid_r <= 1'b0;
            if (tmr_awready)  tmr_awvalid_r  <= 1'b0;
            if (tmr_wready)   tmr_wvalid_r   <= 1'b0;
            if (tmr_arready)  tmr_arvalid_r  <= 1'b0;

            if (s2_32_req_valid && !s2_32_resp_valid) begin
                s2_addr_r     <= s2_32_req_addr;
                s2_wdata_r    <= s2_32_req_wdata;
                s2_is_timer_q <= s2_sel_timer;
                if (s2_sel_timer) begin
                    if (s2_32_req_we) begin
                        tmr_awvalid_r <= 1'b1;
                        tmr_wvalid_r  <= 1'b1;
                    end else begin
                        tmr_arvalid_r <= 1'b1;
                    end
                end else begin
                    if (s2_32_req_we) begin
                        uart_awvalid_r <= 1'b1;
                        uart_wvalid_r  <= 1'b1;
                    end else begin
                        uart_arvalid_r <= 1'b1;
                    end
                end
            end

            if (!s2_is_timer_q && uart_bvalid) begin
                s2_32_resp_valid <= 1'b1;
                s2_32_resp_rdata <= 32'd0;
            end else if (!s2_is_timer_q && uart_rvalid) begin
                s2_32_resp_valid <= 1'b1;
                s2_32_resp_rdata <= uart_rdata;
            end else if (s2_is_timer_q && tmr_bvalid) begin
                s2_32_resp_valid <= 1'b1;
                s2_32_resp_rdata <= 32'd0;
            end else if (s2_is_timer_q && tmr_rvalid) begin
                s2_32_resp_valid <= 1'b1;
                s2_32_resp_rdata <= tmr_rdata;
            end
        end
    end

    // =========================================================================
    // S3: GPU (0x5000_0000) + Baseband Modem (0x5008_0000) MMIO
    // =========================================================================
    wire        s3_32_req_valid, s3_32_req_we, s3_32_resp_ready;
    wire [3:0]  s3_32_req_wmask, s3_32_req_burst_len;
    wire [31:0] s3_32_req_addr, s3_32_req_wdata;
    reg         s3_32_resp_valid;
    reg  [31:0] s3_32_resp_rdata;
    wire        s3_sel_bb = s3_32_req_addr[19]; // 0x5008_0000

    fmx_noc_s64_to_32_adapter u_s3_adapt (
        .clk              (clk),
        .rst_n            (rst_n),
        .noc_req_valid    (s3_req_valid),
        .noc_req_ready    (s3_req_ready),
        .noc_req_we       (s3_req_we),
        .noc_req_wmask    (s3_req_wmask),
        .noc_req_addr     (s3_req_addr),
        .noc_req_burst_len(s3_req_burst_len),
        .noc_req_wdata    (s3_req_wdata),
        .noc_resp_valid   (s3_resp_valid),
        .noc_resp_ready   (s3_resp_ready),
        .noc_resp_rdata   (s3_resp_rdata),
        .noc_resp_err     (s3_resp_err),
        .slv_req_valid    (s3_32_req_valid),
        .slv_req_ready    (!s3_32_resp_valid),
        .slv_req_we       (s3_32_req_we),
        .slv_req_wmask    (s3_32_req_wmask),
        .slv_req_burst_len(s3_32_req_burst_len),
        .slv_req_addr     (s3_32_req_addr),
        .slv_req_wdata    (s3_32_req_wdata),
        .slv_resp_valid   (s3_32_resp_valid),
        .slv_resp_ready   (s3_32_resp_ready),
        .slv_resp_rdata   (s3_32_resp_rdata),
        .slv_resp_err     (1'b0)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            g_start_r          <= 1'b0;
            g_dma_start_r      <= 1'b0;
            g_dma_dir_r        <= 1'b0;
            g_arena_limit_r    <= 16'h0400;
            g_dma_shm_base_r   <= 16'd0;
            g_dma_stride_r     <= 16'd0;
            g_dma_ext_base_r   <= 32'd0;
            g_dma_line_words_r <= 8'd0;
            g_dma_rows_r       <= 8'd0;
            bb_awvalid_r       <= 1'b0;
            bb_wvalid_r        <= 1'b0;
            bb_arvalid_r       <= 1'b0;
            bb_awaddr_r        <= 32'd0;
            bb_wdata_r         <= 32'd0;
            bb_araddr_r        <= 32'd0;
            s3_32_resp_valid   <= 1'b0;
            s3_32_resp_rdata   <= 32'd0;
        end else begin
            g_start_r        <= 1'b0;
            g_dma_start_r    <= 1'b0;
            s3_32_resp_valid <= 1'b0;
            if (bb_awready) bb_awvalid_r <= 1'b0;
            if (bb_wready)  bb_wvalid_r  <= 1'b0;
            if (bb_arready) bb_arvalid_r <= 1'b0;

            if (s3_32_req_valid && !s3_32_resp_valid) begin
                if (s3_sel_bb) begin
                    if (s3_32_req_we) begin
                        bb_awvalid_r <= 1'b1;
                        bb_wvalid_r  <= 1'b1;
                        bb_awaddr_r  <= s3_32_req_addr;
                        bb_wdata_r   <= s3_32_req_wdata;
                    end else begin
                        bb_arvalid_r <= 1'b1;
                        bb_araddr_r  <= s3_32_req_addr;
                    end
                end else begin
                    // Simple GPU MMIO register bank @ 0x5000_0000
                    s3_32_resp_valid <= 1'b1;
                    if (s3_32_req_we) begin
                        case (s3_32_req_addr[5:2])
                            4'h0: g_start_r          <= s3_32_req_wdata[0];
                            4'h1: g_arena_limit_r    <= s3_32_req_wdata[15:0];
                            4'h2: g_dma_ext_base_r   <= s3_32_req_wdata;
                            4'h3: g_dma_shm_base_r   <= s3_32_req_wdata[15:0];
                            4'h4: begin
                                g_dma_line_words_r <= s3_32_req_wdata[7:0];
                                g_dma_rows_r       <= s3_32_req_wdata[15:8];
                                g_dma_stride_r     <= s3_32_req_wdata[31:16];
                            end
                            4'h5: begin
                                g_dma_dir_r   <= s3_32_req_wdata[1];
                                g_dma_start_r <= s3_32_req_wdata[0];
                            end
                            default: ;
                        endcase
                        s3_32_resp_rdata <= 32'd0;
                    end else begin
                        case (s3_32_req_addr[5:2])
                            4'h0: s3_32_resp_rdata <= {29'd0, g_oob, g_done, g_busy};
                            4'h1: s3_32_resp_rdata <= {16'd0, g_arena_limit_r};
                            4'h5: s3_32_resp_rdata <= {30'd0, g_dma_done, g_dma_busy};
                            4'h6: s3_32_resp_rdata <= g_perf_cyc;
                            4'h7: s3_32_resp_rdata <= g_perf_alu;
                            default: s3_32_resp_rdata <= 32'd0;
                        endcase
                    end
                end
            end

            if (bb_bvalid) begin
                s3_32_resp_valid <= 1'b1;
                s3_32_resp_rdata <= 32'd0;
            end else if (bb_rvalid) begin
                s3_32_resp_valid <= 1'b1;
                s3_32_resp_rdata <= bb_rdata;
            end
        end
    end

endmodule
