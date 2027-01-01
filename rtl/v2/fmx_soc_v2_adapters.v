`timescale 1ns/1ps
// =============================================================================
// FMX-DF SoC v2 — Cap-NoC Master/Slave Bus-Width & Status Adapters
// Strict Verilog-2005 (zero SystemVerilog constructs, zero inferred latches)
//
// Modules:
//   - fmx_noc_m64_adapter     : Native 64-bit CPU (M0 Ultra / M1 Pro) -> Cap-NoC
//   - fmx_noc_m32_to_64_adapter: 32-bit master (M2 GPU DMA / M3 Nano / M4 BB DMA) -> 64-bit Cap-NoC
//   - fmx_noc_s64_to_32_adapter: 64-bit Cap-NoC slave -> 32-bit slave (S1 OPI/QSPI / S2 Periph / S3 MMIO)
// =============================================================================

module fmx_noc_m64_adapter (
    input  wire        clk,
    input  wire        rst_n,

    // Native 64-bit core side
    input  wire        core_req_valid,
    output wire        core_req_ready,
    input  wire        core_req_we,
    input  wire [31:0] core_req_addr,
    input  wire [63:0] core_req_wdata,
    input  wire [7:0]  core_req_wmask,
    input  wire [3:0]  core_req_cap_id,
    input  wire [15:0] core_req_epoch,
    input  wire [2:0]  core_req_burst_len,
    input  wire [3:0]  core_req_tid,

    output wire        core_resp_valid,
    input  wire        core_resp_ready,
    output wire [63:0] core_resp_rdata,
    output wire [3:0]  core_resp_tid,
    output wire [2:0]  core_resp_status,
    output wire        core_resp_err,
    output wire        core_resp_epoch_err,

    // 64-bit fmx_cap_noc master side
    output wire        noc_req_valid,
    input  wire        noc_req_ready,
    output wire        noc_req_we,
    output wire [7:0]  noc_req_wmask,
    output wire [3:0]  noc_req_cap_id,
    output wire [15:0] noc_req_cap_epoch,
    output wire [31:0] noc_req_offset,
    output wire [2:0]  noc_req_burst_len,
    output wire [3:0]  noc_req_tid,
    output wire [63:0] noc_req_wdata,

    input  wire        noc_resp_valid,
    output wire        noc_resp_ready,
    input  wire [3:0]  noc_resp_tid,
    input  wire [2:0]  noc_resp_status,
    input  wire [63:0] noc_resp_rdata
);

    // Status encoding: 3'd0 = OK, 3'd2 = EPOCH_MISMATCH, others = fault
    localparam [2:0] NOC_ST_OK    = 3'd0;
    localparam [2:0] NOC_ST_EPOCH = 3'd2;

    wire _unused_ok = &{1'b0, clk, rst_n};

    assign noc_req_valid     = core_req_valid;
    assign core_req_ready    = noc_req_ready;
    assign noc_req_we        = core_req_we;
    assign noc_req_wmask     = core_req_wmask;
    assign noc_req_cap_id    = core_req_cap_id;
    assign noc_req_cap_epoch = core_req_epoch;
    assign noc_req_offset    = core_req_addr;
    assign noc_req_burst_len = core_req_burst_len;
    assign noc_req_tid       = core_req_tid;
    assign noc_req_wdata     = core_req_wdata;

    assign core_resp_valid     = noc_resp_valid;
    assign noc_resp_ready      = core_resp_ready;
    assign core_resp_rdata     = noc_resp_rdata;
    assign core_resp_tid       = noc_resp_tid;
    assign core_resp_status    = noc_resp_status;
    assign core_resp_err       = noc_resp_valid && (noc_resp_status != NOC_ST_OK);
    assign core_resp_epoch_err = noc_resp_valid && (noc_resp_status == NOC_ST_EPOCH);

endmodule

// -----------------------------------------------------------------------------
// 32-bit Master -> 64-bit Cap-NoC Master Adapter (lane pack/unpack by addr[2])
// -----------------------------------------------------------------------------
module fmx_noc_m32_to_64_adapter (
    input  wire        clk,
    input  wire        rst_n,

    // 32-bit master side
    input  wire        m_req_valid,
    output wire        m_req_ready,
    input  wire        m_req_we,
    input  wire [31:0] m_req_addr,
    input  wire [31:0] m_req_wdata,
    input  wire [3:0]  m_req_wmask,
    input  wire [3:0]  m_req_cap_id,
    input  wire [15:0] m_req_epoch,

    output wire        m_resp_valid,
    input  wire        m_resp_ready,
    output wire [31:0] m_resp_rdata,
    output wire        m_resp_err,
    output wire [2:0]  m_resp_status,

    // 64-bit fmx_cap_noc master side
    output wire        noc_req_valid,
    input  wire        noc_req_ready,
    output wire        noc_req_we,
    output wire [7:0]  noc_req_wmask,
    output wire [3:0]  noc_req_cap_id,
    output wire [15:0] noc_req_cap_epoch,
    output wire [31:0] noc_req_offset,
    output wire [2:0]  noc_req_burst_len,
    output wire [3:0]  noc_req_tid,
    output wire [63:0] noc_req_wdata,

    input  wire        noc_resp_valid,
    output wire        noc_resp_ready,
    input  wire [3:0]  noc_resp_tid,
    input  wire [2:0]  noc_resp_status,
    input  wire [63:0] noc_resp_rdata
);

    localparam [2:0] NOC_ST_OK = 3'd0;

    wire _unused_ok = &{1'b0, noc_resp_tid};

    reg lane_sel_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lane_sel_q <= 1'b0;
        end else if (m_req_valid && noc_req_ready) begin
            lane_sel_q <= m_req_addr[2];
        end
    end

    assign noc_req_valid     = m_req_valid;
    assign m_req_ready       = noc_req_ready;
    assign noc_req_we        = m_req_we;
    assign noc_req_wmask     = m_req_addr[2] ? {m_req_wmask, 4'b0000} : {4'b0000, m_req_wmask};
    assign noc_req_cap_id    = m_req_cap_id;
    assign noc_req_cap_epoch = m_req_epoch;
    assign noc_req_offset    = {m_req_addr[31:3], 3'b000};
    assign noc_req_burst_len = 3'd0; // Single 64-bit beat
    assign noc_req_tid       = 4'd0;
    assign noc_req_wdata     = m_req_addr[2] ? {m_req_wdata, 32'd0} : {32'd0, m_req_wdata};

    assign m_resp_valid   = noc_resp_valid;
    assign noc_resp_ready = m_resp_ready;
    assign m_resp_rdata   = lane_sel_q ? noc_resp_rdata[63:32] : noc_resp_rdata[31:0];
    assign m_resp_err     = noc_resp_valid && (noc_resp_status != NOC_ST_OK);
    assign m_resp_status  = noc_resp_status;

endmodule

// -----------------------------------------------------------------------------
// 64-bit Cap-NoC Slave -> 32-bit Slave Adapter
// -----------------------------------------------------------------------------
module fmx_noc_s64_to_32_adapter (
    input  wire        clk,
    input  wire        rst_n,

    // 64-bit fmx_cap_noc slave side
    input  wire        noc_req_valid,
    output wire        noc_req_ready,
    input  wire        noc_req_we,
    input  wire [7:0]  noc_req_wmask,
    input  wire [31:0] noc_req_addr,
    input  wire [2:0]  noc_req_burst_len,
    input  wire [63:0] noc_req_wdata,

    output wire        noc_resp_valid,
    input  wire        noc_resp_ready,
    output wire [63:0] noc_resp_rdata,
    output wire        noc_resp_err,

    // 32-bit slave side
    output wire        slv_req_valid,
    input  wire        slv_req_ready,
    output wire        slv_req_we,
    output wire [3:0]  slv_req_wmask,
    output wire [3:0]  slv_req_burst_len,
    output wire [31:0] slv_req_addr,
    output wire [31:0] slv_req_wdata,

    input  wire        slv_resp_valid,
    output wire        slv_resp_ready,
    input  wire [31:0] slv_resp_rdata,
    input  wire        slv_resp_err
);

    wire req_hi_lane = noc_req_addr[2] ||
                       ((noc_req_wmask[7:4] != 4'b0000) && (noc_req_wmask[3:0] == 4'b0000));

    reg lane_sel_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lane_sel_q <= 1'b0;
        end else if (noc_req_valid && slv_req_ready) begin
            lane_sel_q <= req_hi_lane;
        end
    end

    assign slv_req_valid     = noc_req_valid;
    assign noc_req_ready     = slv_req_ready;
    assign slv_req_we        = noc_req_we;
    assign slv_req_wmask     = req_hi_lane ? noc_req_wmask[7:4] : noc_req_wmask[3:0];
    assign slv_req_burst_len = {1'b0, noc_req_burst_len};
    assign slv_req_addr      = {noc_req_addr[31:3], req_hi_lane, noc_req_addr[1:0]};
    assign slv_req_wdata     = req_hi_lane ? noc_req_wdata[63:32] : noc_req_wdata[31:0];

    assign noc_resp_valid = slv_resp_valid;
    assign slv_resp_ready = noc_resp_ready;
    assign noc_resp_rdata = lane_sel_q ? {slv_resp_rdata, 32'd0} : {32'd0, slv_resp_rdata};
    assign noc_resp_err   = slv_resp_err;

endmodule
