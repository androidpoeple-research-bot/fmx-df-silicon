// FMX-DF SoC v2: 8-bit OPI/HyperRAM PSRAM + QSPI Flash XIP/DMA Controller
// with Explicit CMO / DMA Fence Coherency Unit.
// Strict Pure Verilog-2005 (iverilog -g2005 / verilator / yosys clean).
//
// Address Apertures (byte address req_addr[31:0]):
//   - 0x2000_0000 .. 0x2FFF_FFFF : QSPI Flash XIP / DMA (Read-Only; writes return resp_err = 1)
//   - 0x1000_0000 .. 0x1FFF_FFFF : 8-bit OPI/HyperRAM PSRAM (R/W burst, latency = OPI_LATENCY)
//   - Other                      : Decode fault (resp_err = 1)
//
// CMO / DMA Fence Coherency Unit:
//   - Tracks cmo_clean_req, cmo_inv_req, cmo_done, gpu_dma_busy, bb_dma_busy,
//     and active memory transactions.
//   - Blocks ownership handoff (fence_ack remains 0, fence_stalled = 1) until
//     all pending CMO ops and DMA bursts have drained cleanly.

`timescale 1ns/1ps

module fmx_opi_qspi_mem #(
    parameter integer OPI_LATENCY  = 4,
    parameter integer QSPI_LATENCY = 2,
    parameter integer CMO_LATENCY  = 3,
    parameter integer PSRAM_WORDS  = 1024,
    parameter integer QSPI_WORDS   = 256,
    parameter [3:0]   QSPI_PREFIX  = 4'h2,
    parameter [3:0]   OPI_PREFIX   = 4'h1
) (
    input  wire        clk,
    input  wire        rst_n,

    // SoC NoC / Host Request Interface
    input  wire        req_valid,
    input  wire        req_we,
    input  wire [3:0]  req_wmask,
    input  wire [3:0]  req_burst_len, // 0 -> 1 beat, N -> N+1 beats (max 15)
    input  wire [31:0] req_addr,
    input  wire [31:0] req_wdata,
    output wire        req_ready,
    output reg         resp_valid,
    output reg         resp_last,
    output reg         resp_err,
    output reg  [31:0] resp_rdata,

    // CMO / DMA Fence Coherency Unit
    input  wire        cmo_clean_req,
    input  wire        cmo_inv_req,
    output reg         cmo_done,
    output wire        cmo_pending,
    input  wire        gpu_dma_busy,
    input  wire        bb_dma_busy,
    input  wire        fence_req,
    output reg         fence_ack,
    output wire        fence_stalled,

    // OPI / HyperRAM PSRAM Split-Pad Interface (no inout for lint/synth cleanliness)
    output reg         opi_cs_n,
    output reg         opi_ck,
    output reg         opi_rwds_oe,
    output reg         opi_rwds_out,
    input  wire        opi_rwds_in,
    output reg         opi_dq_oe,
    output reg  [7:0]  opi_dq_out,
    input  wire [7:0]  opi_dq_in,

    // QSPI Flash XIP Split-Pad Interface
    output reg         qspi_cs_n,
    output reg         qspi_ck,
    output reg         qspi_io_oe,
    output reg  [3:0]  qspi_io_out,
    input  wire [3:0]  qspi_io_in,

    // Observability Counters
    output reg  [31:0] opi_rd_cnt,
    output reg  [31:0] opi_wr_cnt,
    output reg  [31:0] qspi_rd_cnt,
    output reg  [31:0] qspi_wr_err_cnt,
    output reg  [31:0] cmo_ops_cnt,
    output reg  [31:0] fence_stall_cnt
);

    // -------------------------------------------------------------------------
    // FSM States
    // -------------------------------------------------------------------------
    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_OPI_LAT    = 3'd1;
    localparam [2:0] ST_OPI_BURST  = 3'd2;
    localparam [2:0] ST_QSPI_LAT   = 3'd3;
    localparam [2:0] ST_QSPI_BURST = 3'd4;
    localparam [2:0] ST_ERR_RESP   = 3'd5;

    // Aperture decoding
    wire is_qspi_ap;
    wire is_opi_ap;
    assign is_qspi_ap = (req_addr[31:28] == QSPI_PREFIX);
    assign is_opi_ap  = (req_addr[31:28] == OPI_PREFIX);

    // -------------------------------------------------------------------------
    // Behavioral/Synthesizable Backing Arrays for Standalone XIP/PSRAM Model
    // -------------------------------------------------------------------------
    reg [31:0] psram_mem [0:PSRAM_WORDS-1];
    // Read-only XIP Flash backing array (preloaded by testbench / firmware image)
    /* verilator lint_off UNDRIVEN */
    reg [31:0] qspi_mem  [0:QSPI_WORDS-1];
    /* verilator lint_on UNDRIVEN */

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [2:0]  state;
    reg [3:0]  lat_cnt;
    reg [3:0]  beat_rem;
    reg        cur_we;
    reg [3:0]  cur_wmask;
    reg [31:0] cur_addr;
    reg [31:0] cur_wdata;

    // CMO sub-unit state
    reg        cmo_busy;
    reg        cmo_is_clean;
    reg [3:0]  cmo_cnt;

    wire any_cmo_req;
    wire dma_or_cmo_active;
    wire mem_busy;

    assign any_cmo_req       = cmo_clean_req || cmo_inv_req;
    assign cmo_pending       = cmo_busy || any_cmo_req;
    assign mem_busy          = (state != ST_IDLE);
    assign dma_or_cmo_active = cmo_pending || gpu_dma_busy || bb_dma_busy || mem_busy;

    // Hold off new memory requests while a fence is waiting to drain
    assign req_ready     = (state == ST_IDLE) && !fence_req;
    assign fence_stalled = fence_req && dma_or_cmo_active;

    // Word index helpers
    wire [9:0] psram_idx;
    wire [7:0] qspi_idx;
    assign psram_idx = cur_addr[11:2];
    assign qspi_idx  = cur_addr[9:2];

    // Unused external pad input tie-off visibility (keeps verilator clean)
    wire pad_in_unused;
    assign pad_in_unused = opi_rwds_in ^ (^opi_dq_in) ^ (^qspi_io_in);

    // -------------------------------------------------------------------------
    // Main Sequential Logic (Memory Controller + CMO / DMA Fence Unit)
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            lat_cnt         <= 4'd0;
            beat_rem        <= 4'd0;
            cur_we          <= 1'b0;
            cur_wmask       <= 4'h0;
            cur_addr        <= 32'd0;
            cur_wdata       <= 32'd0;

            resp_valid      <= 1'b0;
            resp_last       <= 1'b0;
            resp_err        <= 1'b0;
            resp_rdata      <= 32'd0;

            cmo_busy        <= 1'b0;
            cmo_is_clean    <= 1'b0;
            cmo_cnt         <= 4'd0;
            cmo_done        <= 1'b0;
            fence_ack       <= 1'b0;

            opi_cs_n        <= 1'b1;
            opi_ck          <= 1'b0;
            opi_rwds_oe     <= 1'b0;
            opi_rwds_out    <= 1'b0;
            opi_dq_oe       <= 1'b0;
            opi_dq_out      <= 8'h00;

            qspi_cs_n       <= 1'b1;
            qspi_ck         <= 1'b0;
            qspi_io_oe      <= 1'b0;
            qspi_io_out     <= 4'h0;

            opi_rd_cnt      <= 32'd0;
            opi_wr_cnt      <= 32'd0;
            qspi_rd_cnt     <= 32'd0;
            qspi_wr_err_cnt <= 32'd0;
            cmo_ops_cnt     <= 32'd0;
            fence_stall_cnt <= 32'd0;
        end else begin
            // Default 1-cycle pulses
            resp_valid <= 1'b0;
            resp_last  <= 1'b0;
            resp_err   <= 1'b0;
            cmo_done   <= 1'b0;

            // -----------------------------------------------------------------
            // 1. CMO Clean / Invalidate Drain Tracker
            // -----------------------------------------------------------------
            if (!cmo_busy) begin
                if (any_cmo_req) begin
                    cmo_busy     <= 1'b1;
                    cmo_is_clean <= cmo_clean_req;
                    cmo_cnt      <= (CMO_LATENCY > 0) ? (CMO_LATENCY[3:0] - 4'd1) : 4'd0;
                end
            end else begin
                if (cmo_cnt == 4'd0) begin
                    cmo_busy    <= 1'b0;
                    cmo_done    <= 1'b1;
                    cmo_ops_cnt <= cmo_ops_cnt + 32'd1;
                end else begin
                    cmo_cnt <= cmo_cnt - 4'd1;
                end
            end

            // -----------------------------------------------------------------
            // 2. Ownership Handoff Fence Monitor
            // -----------------------------------------------------------------
            if (fence_req) begin
                if (dma_or_cmo_active) begin
                    fence_ack       <= 1'b0;
                    fence_stall_cnt <= fence_stall_cnt + 32'd1;
                end else begin
                    fence_ack <= 1'b1;
                end
            end else begin
                fence_ack <= 1'b0;
            end

            // -----------------------------------------------------------------
            // 3. OPI PSRAM + QSPI Flash Controller FSM
            // -----------------------------------------------------------------
            case (state)
                ST_IDLE: begin
                    opi_cs_n     <= 1'b1;
                    opi_ck       <= 1'b0;
                    opi_rwds_oe  <= 1'b0;
                    opi_dq_oe    <= 1'b0;
                    qspi_cs_n    <= 1'b1;
                    qspi_ck      <= 1'b0;
                    qspi_io_oe   <= 1'b0;

                    if (req_valid && req_ready) begin
                        cur_we    <= req_we;
                        cur_wmask <= req_wmask;
                        cur_addr  <= req_addr;
                        cur_wdata <= req_wdata;
                        beat_rem  <= req_burst_len;

                        if (is_opi_ap) begin
                            opi_cs_n    <= 1'b0;
                            opi_ck      <= 1'b1;
                            opi_dq_oe   <= 1'b1;
                            opi_dq_out  <= req_addr[7:0];
                            opi_rwds_oe <= req_we;
                            opi_rwds_out <= 1'b0;
                            if (OPI_LATENCY > 1) begin
                                lat_cnt <= OPI_LATENCY[3:0] - 4'd1;
                                state   <= ST_OPI_LAT;
                            end else begin
                                state   <= ST_OPI_BURST;
                            end
                        end else if (is_qspi_ap) begin
                            if (req_we) begin
                                // QSPI XIP is strictly Read-Only
                                qspi_wr_err_cnt <= qspi_wr_err_cnt + 32'd1;
                                state           <= ST_ERR_RESP;
                            end else begin
                                qspi_cs_n   <= 1'b0;
                                qspi_ck     <= 1'b1;
                                qspi_io_oe  <= 1'b1;
                                qspi_io_out <= req_addr[3:0];
                                if (QSPI_LATENCY > 1) begin
                                    lat_cnt <= QSPI_LATENCY[3:0] - 4'd1;
                                    state   <= ST_QSPI_LAT;
                                end else begin
                                    state   <= ST_QSPI_BURST;
                                end
                            end
                        end else begin
                            state <= ST_ERR_RESP;
                        end
                    end
                end

                ST_OPI_LAT: begin
                    opi_ck     <= ~opi_ck;
                    opi_dq_out <= cur_addr[15:8];
                    if (lat_cnt <= 4'd1) begin
                        state <= ST_OPI_BURST;
                    end else begin
                        lat_cnt <= lat_cnt - 4'd1;
                    end
                end

                ST_OPI_BURST: begin
                    opi_ck <= ~opi_ck;
                    if (cur_we) begin
                        // Byte-masked write to OPI PSRAM array
                        if (cur_wmask[0]) psram_mem[psram_idx][7:0]   <= (req_valid && beat_rem != 4'd0) ? req_wdata[7:0]   : cur_wdata[7:0];
                        if (cur_wmask[1]) psram_mem[psram_idx][15:8]  <= (req_valid && beat_rem != 4'd0) ? req_wdata[15:8]  : cur_wdata[15:8];
                        if (cur_wmask[2]) psram_mem[psram_idx][23:16] <= (req_valid && beat_rem != 4'd0) ? req_wdata[23:16] : cur_wdata[23:16];
                        if (cur_wmask[3]) psram_mem[psram_idx][31:24] <= (req_valid && beat_rem != 4'd0) ? req_wdata[31:24] : cur_wdata[31:24];
                        opi_dq_out <= cur_wdata[7:0];
                        resp_rdata <= 32'd0;
                        opi_wr_cnt <= opi_wr_cnt + 32'd1;
                    end else begin
                        resp_rdata <= psram_mem[psram_idx] ^ {31'd0, pad_in_unused & 1'b0};
                        opi_dq_oe  <= 1'b0;
                        opi_rd_cnt <= opi_rd_cnt + 32'd1;
                    end

                    resp_valid <= 1'b1;
                    resp_err   <= 1'b0;
                    if (beat_rem == 4'd0) begin
                        resp_last <= 1'b1;
                        opi_cs_n  <= 1'b1;
                        state     <= ST_IDLE;
                    end else begin
                        resp_last <= 1'b0;
                        beat_rem  <= beat_rem - 4'd1;
                        cur_addr  <= cur_addr + 32'd4;
                        if (req_valid) begin
                            cur_wdata <= req_wdata;
                        end
                    end
                end

                ST_QSPI_LAT: begin
                    qspi_ck     <= ~qspi_ck;
                    qspi_io_out <= cur_addr[7:4];
                    if (lat_cnt <= 4'd1) begin
                        state <= ST_QSPI_BURST;
                    end else begin
                        lat_cnt <= lat_cnt - 4'd1;
                    end
                end

                ST_QSPI_BURST: begin
                    qspi_ck     <= ~qspi_ck;
                    qspi_io_oe  <= 1'b0;
                    resp_valid  <= 1'b1;
                    resp_err    <= 1'b0;
                    resp_rdata  <= qspi_mem[qspi_idx];
                    qspi_rd_cnt <= qspi_rd_cnt + 32'd1;

                    if (beat_rem == 4'd0) begin
                        resp_last <= 1'b1;
                        qspi_cs_n <= 1'b1;
                        state     <= ST_IDLE;
                    end else begin
                        resp_last <= 1'b0;
                        beat_rem  <= beat_rem - 4'd1;
                        cur_addr  <= cur_addr + 32'd4;
                    end
                end

                ST_ERR_RESP: begin
                    resp_valid <= 1'b1;
                    resp_last  <= 1'b1;
                    resp_err   <= 1'b1;
                    resp_rdata <= 32'hDEAD_FA11;
                    state      <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
