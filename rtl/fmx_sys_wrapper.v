// Parameterized SoC-Ready System Wrapper for FMX-DF Commercial Envelope
// TIER=0: fmx_nano | TIER=1: fmx_pro | TIER=2: fmx_ultra
// Integrates selected core + fmx_debug_tap + fmx_precise_exc + fmx_axi4_lite_bridge
// Enables exact Nangate45 kGE measurement of the complete system-readiness envelope.
// Synthesizable Verilog-2005 RTL

module fmx_sys_wrapper #(
    parameter TIER = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    // Dual-issue Fetch Interface
    input  wire        fetch_valid0,
    input  wire [31:0] fetch_inst0,
    input  wire        fetch_pred0,
    input  wire        fetch_valid1,
    input  wire [31:0] fetch_inst1,
    output wire        fetch_ready,
    output wire        branch_flush,
    output wire [31:0] mispred_cnt,
    // Arena Bounds CSR
    input  wire [15:0] arena_limit,
    // 8-Channel NVIC-lite
    input  wire [7:0]  irq_lines,
    input  wire [7:0]  irq_mask,
    output wire        irq_ack,
    output wire [31:0] irq_serviced_cnt,
    // Async DMA Control (used when TIER=2)
    input  wire        dma_start,
    input  wire [15:0] dma_src_base,
    input  wire [5:0]  dma_words,
    output wire        dma_busy,
    output wire        dma_done,
    // Hardware Debug Interface
    input  wire        halt_req,
    input  wire        resume_req,
    input  wire        single_step,
    input  wire [15:0] bp0_addr,
    input  wire        bp0_en,
    input  wire [15:0] bp1_addr,
    input  wire        bp1_en,
    input  wire        dbg_cmd_valid,
    input  wire        dbg_cmd_write,
    input  wire [15:0] dbg_cmd_addr,
    input  wire [31:0] dbg_cmd_wdata,
    output wire [31:0] dbg_cmd_rdata,
    output wire        dbg_cmd_ready,
    output wire        dbg_halted,
    output wire        dbg_step_pulse,
    // Precise Exception & Trap Interface
    input  wire [31:0] exc_pc,
    input  wire        mret,
    output wire        trap_taken,
    output wire [31:0] trap_pc,
    output wire        trap_ret_valid,
    output wire        exc_in_trap,
    output wire        trap_oob,
    output wire [31:0] mstatus_out,
    output wire [31:0] mtvec_out,
    output wire [31:0] mepc_out,
    output wire [31:0] mcause_out,
    output wire [31:0] mtval_out,
    // AXI4-Lite Master Interface
    output wire        m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [31:0] m_axi_awaddr,
    output wire [2:0]  m_axi_awprot,
    output wire        m_axi_wvalid,
    input  wire        m_axi_wready,
    output wire [31:0] m_axi_wdata,
    output wire [3:0]  m_axi_wstrb,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready,
    input  wire [1:0]  m_axi_bresp,
    output wire        m_axi_arvalid,
    input  wire        m_axi_arready,
    output wire [31:0] m_axi_araddr,
    output wire [2:0]  m_axi_arprot,
    input  wire        m_axi_rvalid,
    output wire        m_axi_rready,
    input  wire [31:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    output wire        axi_rd_err,
    output wire        axi_wr_err,
    // Performance Counters
    output wire [31:0] retired_cnt,
    output wire [31:0] cycle_cnt
);
    // Internal core bus wires
    wire        core_fetch_ready;
    wire        core_halt;
    wire        core_fetch_valid0 = fetch_valid0 && !core_halt;
    wire        core_fetch_valid1 = fetch_valid1 && !core_halt;
    assign      fetch_ready       = core_fetch_ready && !core_halt;

    wire        bus_req_valid;
    wire        bus_req_ready;
    wire [15:0] bus_req_addr;
    wire [4:0]  bus_req_rd;
    wire        bus_resp_valid;
    wire [4:0]  bus_resp_rd;
    wire [31:0] bus_resp_w0;
    wire        bus_st_valid;
    wire        bus_st_ready;
    wire [15:0] bus_st_addr;
    wire [31:0] bus_st_wdata;

    // Debug <-> Exception CSR interconnect
    wire        bp_hit;
    wire [1:0]  bp_hit_id;
    wire [15:0] bp_hit_addr;
    wire        csr_req_valid;
    wire        csr_req_write;
    wire [11:0] csr_req_addr;
    wire [31:0] csr_req_wdata;
    wire [31:0] csr_req_rdata;
    wire        csr_req_ready;

    // Select breakpoint probe source (bus load address when active, else exc_pc[15:0])
    wire        probe_valid = bus_req_valid || bus_st_valid || fetch_valid0;
    wire [15:0] probe_addr  = bus_req_valid ? bus_req_addr :
                              bus_st_valid  ? bus_st_addr  : exc_pc[15:0];
    wire [15:0] oob_addr    = bus_st_valid  ? bus_st_addr  : bus_req_addr;

    // Instantiate selected core tier
    generate
        if (TIER == 0) begin : gen_nano
            assign branch_flush     = 1'b0;
            assign mispred_cnt      = 32'd0;
            assign irq_serviced_cnt = 32'd0;
            assign dma_busy         = 1'b0;
            assign dma_done         = 1'b0;
            fmx_nano u_nano (
                .clk(clk),
                .rst_n(rst_n),
                .fetch_valid0(core_fetch_valid0),
                .fetch_inst0(fetch_inst0),
                .fetch_valid1(core_fetch_valid1),
                .fetch_inst1(fetch_inst1),
                .fetch_ready(core_fetch_ready),
                .arena_limit(arena_limit),
                .irq_lines(irq_lines),
                .irq_mask(irq_mask),
                .irq_ack(irq_ack),
                .bus_req_valid(bus_req_valid),
                .bus_req_ready(bus_req_ready),
                .bus_req_addr(bus_req_addr),
                .bus_req_rd(bus_req_rd),
                .bus_resp_valid(bus_resp_valid),
                .bus_resp_rd(bus_resp_rd),
                .bus_resp_rdata(bus_resp_w0),
                .bus_st_valid(bus_st_valid),
                .bus_st_ready(bus_st_ready),
                .bus_st_addr(bus_st_addr),
                .bus_st_wdata(bus_st_wdata),
                .trap_oob(trap_oob),
                .retired_cnt(retired_cnt),
                .cycle_cnt(cycle_cnt)
            );
        end else if (TIER == 1) begin : gen_pro
            assign branch_flush = 1'b0;
            assign mispred_cnt  = 32'd0;
            assign dma_busy     = 1'b0;
            assign dma_done     = 1'b0;
            fmx_pro u_pro (
                .clk(clk),
                .rst_n(rst_n),
                .fetch_valid0(core_fetch_valid0),
                .fetch_inst0(fetch_inst0),
                .fetch_valid1(core_fetch_valid1),
                .fetch_inst1(fetch_inst1),
                .fetch_ready(core_fetch_ready),
                .arena_limit(arena_limit),
                .irq_lines(irq_lines),
                .irq_mask(irq_mask),
                .irq_ack(irq_ack),
                .irq_serviced_cnt(irq_serviced_cnt),
                .bus_req_valid(bus_req_valid),
                .bus_req_ready(bus_req_ready),
                .bus_req_addr(bus_req_addr),
                .bus_req_rd(bus_req_rd),
                .bus_resp_valid(bus_resp_valid),
                .bus_resp_rd(bus_resp_rd),
                .bus_resp_rdata(bus_resp_w0),
                .bus_st_valid(bus_st_valid),
                .bus_st_ready(bus_st_ready),
                .bus_st_addr(bus_st_addr),
                .bus_st_wdata(bus_st_wdata),
                .trap_oob(trap_oob),
                .retired_cnt(retired_cnt),
                .cycle_cnt(cycle_cnt)
            );
        end else begin : gen_ultra
            assign irq_serviced_cnt = 32'd0;
            fmx_ultra u_ultra (
                .clk(clk),
                .rst_n(rst_n),
                .fetch_valid0(core_fetch_valid0),
                .fetch_inst0(fetch_inst0),
                .fetch_pred0(fetch_pred0),
                .fetch_valid1(core_fetch_valid1),
                .fetch_inst1(fetch_inst1),
                .fetch_ready(core_fetch_ready),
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
                .bus_req_valid(bus_req_valid),
                .bus_req_ready(bus_req_ready),
                .bus_req_addr(bus_req_addr),
                .bus_req_is_dma(),
                .bus_req_rd(bus_req_rd),
                .bus_req_woff(),
                .bus_resp_valid(bus_resp_valid),
                .bus_resp_is_dma(1'b0),
                .bus_resp_base(16'd0),
                .bus_resp_woff(4'd0),
                .bus_resp_rd(bus_resp_rd),
                .bus_resp_w0(bus_resp_w0),
                .bus_resp_w1(32'd0),
                .bus_resp_w2(32'd0),
                .bus_resp_w3(32'd0),
                .bus_resp_w4(32'd0),
                .bus_resp_w5(32'd0),
                .bus_resp_w6(32'd0),
                .bus_resp_w7(32'd0),
                .bus_resp_w8(32'd0),
                .bus_resp_w9(32'd0),
                .bus_resp_w10(32'd0),
                .bus_resp_w11(32'd0),
                .bus_resp_w12(32'd0),
                .bus_resp_w13(32'd0),
                .bus_resp_w14(32'd0),
                .bus_resp_w15(32'd0),
                .bus_st_valid(bus_st_valid),
                .bus_st_ready(bus_st_ready),
                .bus_st_addr(bus_st_addr),
                .bus_st_wdata(bus_st_wdata),
                .trap_oob(trap_oob),
                .retired_cnt(retired_cnt),
                .cycle_cnt(cycle_cnt)
            );
        end
    endgenerate

    // Hardware Debug Module
    fmx_debug_tap u_dbg (
        .clk(clk),
        .rst_n(rst_n),
        .halt_req(halt_req),
        .resume_req(resume_req),
        .single_step(single_step),
        .bp0_addr(bp0_addr),
        .bp0_en(bp0_en),
        .bp1_addr(bp1_addr),
        .bp1_en(bp1_en),
        .probe_valid(probe_valid),
        .probe_addr(probe_addr),
        .dbg_cmd_valid(dbg_cmd_valid),
        .dbg_cmd_write(dbg_cmd_write),
        .dbg_cmd_addr(dbg_cmd_addr),
        .dbg_cmd_wdata(dbg_cmd_wdata),
        .dbg_cmd_rdata(dbg_cmd_rdata),
        .dbg_cmd_ready(dbg_cmd_ready),
        .csr_req_valid(csr_req_valid),
        .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr),
        .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata),
        .csr_req_ready(csr_req_ready),
        .halted(dbg_halted),
        .core_halt(core_halt),
        .step_pulse(dbg_step_pulse),
        .bp_hit(bp_hit),
        .bp_hit_id(bp_hit_id),
        .bp_hit_addr(bp_hit_addr)
    );

    // Precise Exception & CSR Trap Controller
    fmx_precise_exc u_exc (
        .clk(clk),
        .rst_n(rst_n),
        .trap_oob(trap_oob),
        .oob_addr(oob_addr),
        .bp_hit(bp_hit),
        .bp_addr(bp_hit_addr),
        .irq_ack(irq_ack),
        .exc_pc(exc_pc),
        .core_cycle_cnt(cycle_cnt),
        .core_retired_cnt(retired_cnt),
        .mret(mret),
        .csr_req_valid(csr_req_valid),
        .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr),
        .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata),
        .csr_req_ready(csr_req_ready),
        .trap_taken(trap_taken),
        .trap_pc(trap_pc),
        .trap_ret_valid(trap_ret_valid),
        .in_trap(exc_in_trap),
        .mstatus_out(mstatus_out),
        .mtvec_out(mtvec_out),
        .mepc_out(mepc_out),
        .mcause_out(mcause_out),
        .mtval_out(mtval_out)
    );

    // 32-bit AXI4-Lite Master Bridge
    fmx_axi4_lite_bridge u_axi (
        .clk(clk),
        .rst_n(rst_n),
        .bus_req_valid(bus_req_valid),
        .bus_req_ready(bus_req_ready),
        .bus_req_addr(bus_req_addr),
        .bus_req_rd(bus_req_rd),
        .bus_resp_valid(bus_resp_valid),
        .bus_resp_rd(bus_resp_rd),
        .bus_resp_w0(bus_resp_w0),
        .bus_st_valid(bus_st_valid),
        .bus_st_ready(bus_st_ready),
        .bus_st_addr(bus_st_addr),
        .bus_st_wdata(bus_st_wdata),
        .awvalid(m_axi_awvalid),
        .awready(m_axi_awready),
        .awaddr(m_axi_awaddr),
        .awprot(m_axi_awprot),
        .wvalid(m_axi_wvalid),
        .wready(m_axi_wready),
        .wdata(m_axi_wdata),
        .wstrb(m_axi_wstrb),
        .bvalid(m_axi_bvalid),
        .bready(m_axi_bready),
        .bresp(m_axi_bresp),
        .arvalid(m_axi_arvalid),
        .arready(m_axi_arready),
        .araddr(m_axi_araddr),
        .arprot(m_axi_arprot),
        .rvalid(m_axi_rvalid),
        .rready(m_axi_rready),
        .rdata(m_axi_rdata),
        .rresp(m_axi_rresp),
        .rd_err(axi_rd_err),
        .wr_err(axi_wr_err)
    );
endmodule
