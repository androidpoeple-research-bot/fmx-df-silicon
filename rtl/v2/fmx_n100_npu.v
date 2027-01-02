// FMX-N100: 8x8 INT8 Weight-Stationary Systolic Array NPU
// Pure Synthesizable Verilog-2005 RTL (Icarus -g2005, Verilator, Yosys clean)
//
// Features:
//   - 8x8 INT8 Weight-Stationary Systolic MAC Array (64 signed 8x8 -> 32 MACs/cycle)
//     with pipelined wave-front dataflow across rows and columns (23 cycles/tile).
//   - Post-Processing Unit (PPU): per-channel INT32 bias add, configurable arithmetic
//     right-shift requantization (shift[4:0]), optional ReLU (relu_en), and signed
//     INT8 saturation clamp ([-128, +127]).
//   - MMIO Control/Status Slave Port (byte-addressed, 32-bit data):
//       0x00 CTRL        : [0]=start(W1S), [1]=relu_en, [2]=bias_en, [7:3]=shift[4:0],
//                          [8]=irq_en, [9]=clear_status(W1S), [10]=soft_rst(W1S)
//       0x04 STATUS      : [0]=busy, [1]=done, [2]=fault, [31:4]=perf_cycles[27:0]
//       0x08 PERF_CYCLES : [31:0] full cycle counter for last/active run
//       0x0C WEIGHT_BASE : [31:0] byte base address of 8x8 INT8 weight matrix B (16 words)
//       0x10 ACT_BASE    : [31:0] byte base address of 8x8 INT8 activation matrix A (16 words)
//       0x14 OUT_BASE    : [31:0] byte base address of 8x8 INT8 output matrix C (16 words)
//       0x18 BIAS_BASE   : [31:0] byte base address of 8x INT32 bias vector (8 words)
//       0x1C EPOCH_REG   : [15:0] Cap-NoC capability epoch (reset = 16'd1)
//       0x20 CAP_ID_REG  : [3:0]  Cap-NoC capability ID (reset = 4'd0)
//       0x24 VERSION     : [31:0] 32'hF100_0100
//   - Autonomous Cap-NoC DMA Master Engine:
//       Fetches B (16x32b), A (16x32b), optional bias (8x32b), runs systolic array,
//       and writes back C (16x32b). Every transaction is atomically tagged with the
//       latched epoch[15:0] and cap_id[3:0]. Halts cleanly and latches fault on err.
//
// Matrix packing (little-endian 4 x signed INT8 per 32-bit word, row-major):
//   C = clamp_s8(ReLU((A * B + bias) >>> shift))
//   A[i][k] at ACT_BASE    + 4 * (i*2 + (k>>2)), byte lane (k & 3)
//   B[k][j] at WEIGHT_BASE + 4 * (k*2 + (j>>2)), byte lane (j & 3)
//   bias[j] at BIAS_BASE   + 4 * j
//   C[i][j] at OUT_BASE    + 4 * (i*2 + (j>>2)), byte lane (j & 3)

`timescale 1ns/1ps

module fmx_n100_npu #(
    parameter ADDR_W = 32,
    parameter DATA_W = 32
) (
    input  wire              clk,
    input  wire              rst_n,

    // MMIO Control/Status Slave Port
    input  wire              mmio_we,
    input  wire              mmio_re,
    input  wire [7:0]        mmio_addr,
    input  wire [DATA_W-1:0] mmio_wdata,
    output reg  [DATA_W-1:0] mmio_rdata,
    output wire              irq,

    // Cap-NoC DMA Master Interface
    output reg               req_valid,
    input  wire              req_ready,
    output reg               req_we,
    output reg  [ADDR_W-1:0] req_addr,
    output reg  [DATA_W-1:0] req_wdata,
    output reg  [3:0]        req_wmask,
    output wire [15:0]       req_epoch,
    output wire [3:0]        req_cap_id,
    input  wire              rvalid,
    input  wire [DATA_W-1:0] rdata,
    input  wire              err
);

    // -------------------------------------------------------------------------
    // Register Offsets (byte addresses, word-aligned addr[7:2])
    // -------------------------------------------------------------------------
    localparam [5:0] REG_CTRL        = 6'h00; // 0x00
    localparam [5:0] REG_STATUS      = 6'h01; // 0x04
    localparam [5:0] REG_PERF_CYCLES = 6'h02; // 0x08
    localparam [5:0] REG_WEIGHT_BASE = 6'h03; // 0x0C
    localparam [5:0] REG_ACT_BASE    = 6'h04; // 0x10
    localparam [5:0] REG_OUT_BASE    = 6'h05; // 0x14
    localparam [5:0] REG_BIAS_BASE   = 6'h06; // 0x18
    localparam [5:0] REG_EPOCH       = 6'h07; // 0x1C
    localparam [5:0] REG_CAP_ID      = 6'h08; // 0x20
    localparam [5:0] REG_VERSION     = 6'h09; // 0x24

    localparam [31:0] NPU_VERSION    = 32'hF100_0100;

    // -------------------------------------------------------------------------
    // DMA / Compute FSM States
    // -------------------------------------------------------------------------
    localparam [3:0] ST_IDLE      = 4'd0;
    localparam [3:0] ST_RD_W_REQ  = 4'd1;
    localparam [3:0] ST_RD_W_WAIT = 4'd2;
    localparam [3:0] ST_RD_A_REQ  = 4'd3;
    localparam [3:0] ST_RD_A_WAIT = 4'd4;
    localparam [3:0] ST_RD_B_REQ  = 4'd5;
    localparam [3:0] ST_RD_B_WAIT = 4'd6;
    localparam [3:0] ST_COMPUTE   = 4'd7;
    localparam [3:0] ST_WR_O_REQ  = 4'd8;
    localparam [3:0] ST_WR_O_WAIT = 4'd9;

    // -------------------------------------------------------------------------
    // Post-Processing Unit (PPU): bias add, arith shift, optional ReLU, clamp
    // -------------------------------------------------------------------------
    function [7:0] ppu_quant;
        input signed [31:0] acc;
        input signed [31:0] bias;
        input [4:0]         shift_amt;
        input               relu_on;
        reg signed [31:0]   biased;
        reg signed [31:0]   shifted;
        reg signed [31:0]   activated;
        begin
            biased    = acc + bias;
            shifted   = biased >>> shift_amt;
            activated = (relu_on && (shifted < 32'sd0)) ? 32'sd0 : shifted;
            if (activated > 32'sd127)
                ppu_quant = 8'h7F;
            else if (activated < -32'sd128)
                ppu_quant = 8'h80;
            else
                ppu_quant = activated[7:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // MMIO Configuration & Status Registers
    // -------------------------------------------------------------------------
    reg        ctrl_relu_en;
    reg        ctrl_bias_en;
    reg [4:0]  ctrl_shift;
    reg        ctrl_irq_en;

    reg [31:0] weight_base;
    reg [31:0] act_base;
    reg [31:0] out_base;
    reg [31:0] bias_base;
    reg [15:0] epoch_reg;
    reg [3:0]  cap_id_reg;

    reg        busy;
    reg        done;
    reg        fault;
    reg [31:0] perf_cycles;

    // Latched run configuration (atomic snapshot per command)
    reg        relu_lat;
    reg        bias_lat;
    reg [4:0]  shift_lat;
    reg [31:0] w_base_lat;
    reg [31:0] a_base_lat;
    reg [31:0] o_base_lat;
    reg [31:0] b_base_lat;
    reg [15:0] epoch_lat;
    reg [3:0]  cap_id_lat;

    assign req_epoch  = epoch_lat;
    assign req_cap_id = cap_id_lat;
    assign irq        = ctrl_irq_en && (done || fault);

    // -------------------------------------------------------------------------
    // Internal Tile Buffers (flattened 1D arrays for strict Verilog-2005)
    // -------------------------------------------------------------------------
    reg signed [7:0]  w_mem    [0:63]; // B[k*8 + j]
    reg signed [7:0]  a_mem    [0:63]; // A[i*8 + k]
    reg signed [31:0] bias_mem [0:7];  // bias[j]
    reg [7:0]         c_mem    [0:63]; // C[i*8 + j]

    // -------------------------------------------------------------------------
    // 8x8 Weight-Stationary Systolic Array Pipeline Registers
    // -------------------------------------------------------------------------
    reg signed [7:0]  a_pipe    [0:63]; // horizontal activation shift reg [r*8 + c]
    reg signed [31:0] psum_pipe [0:63]; // vertical partial sum pipe reg [r*8 + c]

    reg [3:0] state;
    reg [4:0] word_idx;
    reg [4:0] sys_cnt; // 0..22 (23 systolic wave-front cycles)

    wire [5:0] mmio_word = mmio_addr[7:2];
    wire       mmio_start_pulse = mmio_we && (mmio_word == REG_CTRL) && mmio_wdata[0] && !busy;
    wire       mmio_clr_pulse   = mmio_we && (mmio_word == REG_CTRL) && mmio_wdata[9] && !busy;
    wire       mmio_srst_pulse  = mmio_we && (mmio_word == REG_CTRL) && mmio_wdata[10];

    wire in_dma_state = (state == ST_RD_W_REQ)  || (state == ST_RD_W_WAIT) ||
                        (state == ST_RD_A_REQ)  || (state == ST_RD_A_WAIT) ||
                        (state == ST_RD_B_REQ)  || (state == ST_RD_B_WAIT) ||
                        (state == ST_WR_O_REQ)  || (state == ST_WR_O_WAIT);

    // -------------------------------------------------------------------------
    // Combinational Systolic Array Datapath (64 parallel signed 8x8->32 MACs)
    // -------------------------------------------------------------------------
    wire signed [7:0]  pe_a_in    [0:63];
    wire signed [31:0] pe_p_in    [0:63];
    wire signed [15:0] pe_prod    [0:63];
    wire signed [31:0] pe_p_next  [0:63];

    // Skewed left-edge activation feeder for row r at systolic cycle sys_cnt
    wire [5:0] sys_cnt_ext = {1'b0, sys_cnt};

    genvar gr, gc;
    generate
        for (gr = 0; gr < 8; gr = gr + 1) begin : gen_row
            wire [5:0] row_idx_u = gr;
            wire [5:0] act_row   = sys_cnt_ext - row_idx_u;
            wire       act_valid = (state == ST_COMPUTE) && (sys_cnt_ext >= row_idx_u) && (act_row < 6'd8);
            wire signed [7:0] left_act = act_valid ? a_mem[{act_row[2:0], row_idx_u[2:0]}] : 8'sd0;

            for (gc = 0; gc < 8; gc = gc + 1) begin : gen_col
                localparam integer IDX = gr * 8 + gc;
                if (gc == 0) begin : gen_a_edge
                    assign pe_a_in[IDX] = left_act;
                end else begin : gen_a_int
                    assign pe_a_in[IDX] = a_pipe[IDX - 1];
                end

                if (gr == 0) begin : gen_p_edge
                    assign pe_p_in[IDX] = 32'sd0;
                end else begin : gen_p_int
                    assign pe_p_in[IDX] = psum_pipe[IDX - 8];
                end

                assign pe_prod[IDX]   = pe_a_in[IDX] * w_mem[IDX];
                assign pe_p_next[IDX] = pe_p_in[IDX] + {{16{pe_prod[IDX][15]}}, pe_prod[IDX]};
            end
        end
    endgenerate

    // Helper: packed 32-bit word for output DMA writeback
    wire [31:0] out_pack_word = {
        c_mem[{word_idx[3:0], 2'b11}],
        c_mem[{word_idx[3:0], 2'b10}],
        c_mem[{word_idx[3:0], 2'b01}],
        c_mem[{word_idx[3:0], 2'b00}]
    };

    // -------------------------------------------------------------------------
    // MMIO Read Mux (combinational)
    // -------------------------------------------------------------------------
    always @(*) begin
        mmio_rdata = 32'd0;
        if (mmio_re) begin
            case (mmio_word)
                REG_CTRL:        mmio_rdata = {21'd0, 1'b0, 1'b0, ctrl_irq_en, ctrl_shift, ctrl_bias_en, ctrl_relu_en, 1'b0};
                REG_STATUS:      mmio_rdata = {perf_cycles[27:0], 1'b0, fault, done, busy};
                REG_PERF_CYCLES: mmio_rdata = perf_cycles;
                REG_WEIGHT_BASE: mmio_rdata = weight_base;
                REG_ACT_BASE:    mmio_rdata = act_base;
                REG_OUT_BASE:    mmio_rdata = out_base;
                REG_BIAS_BASE:   mmio_rdata = bias_base;
                REG_EPOCH:       mmio_rdata = {16'd0, epoch_reg};
                REG_CAP_ID:      mmio_rdata = {28'd0, cap_id_reg};
                REG_VERSION:     mmio_rdata = NPU_VERSION;
                default:         mmio_rdata = 32'd0;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Sequential Control, DMA Engine, Systolic Array & PPU Capture
    // -------------------------------------------------------------------------
    integer i;
    integer col_i;
    integer cap_row;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_relu_en <= 1'b0;
            ctrl_bias_en <= 1'b1;
            ctrl_shift   <= 5'd0;
            ctrl_irq_en  <= 1'b1;

            weight_base  <= 32'd0;
            act_base     <= 32'd0;
            out_base     <= 32'd0;
            bias_base    <= 32'd0;
            epoch_reg    <= 16'd1;
            cap_id_reg   <= 4'd0;

            busy         <= 1'b0;
            done         <= 1'b0;
            fault        <= 1'b0;
            perf_cycles  <= 32'd0;

            relu_lat     <= 1'b0;
            bias_lat     <= 1'b1;
            shift_lat    <= 5'd0;
            w_base_lat   <= 32'd0;
            a_base_lat   <= 32'd0;
            o_base_lat   <= 32'd0;
            b_base_lat   <= 32'd0;
            epoch_lat    <= 16'd1;
            cap_id_lat   <= 4'd0;

            req_valid    <= 1'b0;
            req_we       <= 1'b0;
            req_addr     <= 32'd0;
            req_wdata    <= 32'd0;
            req_wmask    <= 4'd0;

            state        <= ST_IDLE;
            word_idx     <= 5'd0;
            sys_cnt      <= 5'd0;

            for (i = 0; i < 64; i = i + 1) begin
                a_pipe[i]    <= 8'sd0;
                psum_pipe[i] <= 32'sd0;
                w_mem[i]     <= 8'sd0;
                a_mem[i]     <= 8'sd0;
                c_mem[i]     <= 8'd0;
            end
            for (i = 0; i < 8; i = i + 1) begin
                bias_mem[i]  <= 32'sd0;
            end
        end else begin
            // MMIO register writes
            if (mmio_we) begin
                case (mmio_word)
                    REG_CTRL: begin
                        ctrl_relu_en <= mmio_wdata[1];
                        ctrl_bias_en <= mmio_wdata[2];
                        ctrl_shift   <= mmio_wdata[7:3];
                        ctrl_irq_en  <= mmio_wdata[8];
                    end
                    REG_WEIGHT_BASE: weight_base <= mmio_wdata;
                    REG_ACT_BASE:    act_base    <= mmio_wdata;
                    REG_OUT_BASE:    out_base    <= mmio_wdata;
                    REG_BIAS_BASE:   bias_base   <= mmio_wdata;
                    REG_EPOCH:       epoch_reg   <= mmio_wdata[15:0];
                    REG_CAP_ID:      cap_id_reg  <= mmio_wdata[3:0];
                    default: ;
                endcase
            end

            // W1C / clear status when idle
            if (mmio_clr_pulse) begin
                done  <= 1'b0;
                fault <= 1'b0;
            end

            // Soft reset aborts active operation
            if (mmio_srst_pulse) begin
                state     <= ST_IDLE;
                busy      <= 1'b0;
                done      <= 1'b0;
                fault     <= 1'b0;
                req_valid <= 1'b0;
                req_we    <= 1'b0;
                req_wmask <= 4'd0;
                word_idx  <= 5'd0;
                sys_cnt   <= 5'd0;
            end else if (in_dma_state && err) begin
                // Immediate Cap-NoC fault abort
                state     <= ST_IDLE;
                busy      <= 1'b0;
                done      <= 1'b0;
                fault     <= 1'b1;
                req_valid <= 1'b0;
                req_we    <= 1'b0;
                req_wmask <= 4'd0;
            end else begin
                // Cycle counter while busy
                if (busy) begin
                    perf_cycles <= perf_cycles + 32'd1;
                end

                case (state)
                    ST_IDLE: begin
                        req_valid <= 1'b0;
                        req_we    <= 1'b0;
                        req_wmask <= 4'd0;
                        if (mmio_start_pulse) begin
                            busy        <= 1'b1;
                            done        <= 1'b0;
                            fault       <= 1'b0;
                            perf_cycles <= 32'd0;

                            // Atomic config snapshot (handle same-cycle CTRL write)
                            relu_lat    <= mmio_wdata[1];
                            bias_lat    <= mmio_wdata[2];
                            shift_lat   <= mmio_wdata[7:3];
                            w_base_lat  <= weight_base;
                            a_base_lat  <= act_base;
                            o_base_lat  <= out_base;
                            b_base_lat  <= bias_base;
                            epoch_lat   <= epoch_reg;
                            cap_id_lat  <= cap_id_reg;

                            word_idx    <= 5'd0;
                            sys_cnt     <= 5'd0;
                            for (i = 0; i < 64; i = i + 1) begin
                                a_pipe[i]    <= 8'sd0;
                                psum_pipe[i] <= 32'sd0;
                            end
                            state <= ST_RD_W_REQ;
                        end
                    end

                    // 1. Fetch 8x8 INT8 Weight Matrix B (16 x 32-bit words)
                    ST_RD_W_REQ: begin
                        req_valid <= 1'b1;
                        req_we    <= 1'b0;
                        req_wmask <= 4'h0;
                        req_addr  <= w_base_lat + {25'd0, word_idx, 2'b00};
                        req_wdata <= 32'd0;
                        if (req_valid && req_ready) begin
                            req_valid <= 1'b0;
                            state     <= ST_RD_W_WAIT;
                        end
                    end

                    ST_RD_W_WAIT: begin
                        if (rvalid) begin
                            w_mem[{word_idx[3:0], 2'b00}] <= $signed(rdata[7:0]);
                            w_mem[{word_idx[3:0], 2'b01}] <= $signed(rdata[15:8]);
                            w_mem[{word_idx[3:0], 2'b10}] <= $signed(rdata[23:16]);
                            w_mem[{word_idx[3:0], 2'b11}] <= $signed(rdata[31:24]);
                            if (word_idx == 5'd15) begin
                                word_idx <= 5'd0;
                                state    <= ST_RD_A_REQ;
                            end else begin
                                word_idx <= word_idx + 5'd1;
                                state    <= ST_RD_W_REQ;
                            end
                        end
                    end

                    // 2. Fetch 8x8 INT8 Activation Matrix A (16 x 32-bit words)
                    ST_RD_A_REQ: begin
                        req_valid <= 1'b1;
                        req_we    <= 1'b0;
                        req_wmask <= 4'h0;
                        req_addr  <= a_base_lat + {25'd0, word_idx, 2'b00};
                        req_wdata <= 32'd0;
                        if (req_valid && req_ready) begin
                            req_valid <= 1'b0;
                            state     <= ST_RD_A_WAIT;
                        end
                    end

                    ST_RD_A_WAIT: begin
                        if (rvalid) begin
                            a_mem[{word_idx[3:0], 2'b00}] <= $signed(rdata[7:0]);
                            a_mem[{word_idx[3:0], 2'b01}] <= $signed(rdata[15:8]);
                            a_mem[{word_idx[3:0], 2'b10}] <= $signed(rdata[23:16]);
                            a_mem[{word_idx[3:0], 2'b11}] <= $signed(rdata[31:24]);
                            if (word_idx == 5'd15) begin
                                word_idx <= 5'd0;
                                if (bias_lat) begin
                                    state <= ST_RD_B_REQ;
                                end else begin
                                    for (i = 0; i < 8; i = i + 1) begin
                                        bias_mem[i] <= 32'sd0;
                                    end
                                    sys_cnt <= 5'd0;
                                    state   <= ST_COMPUTE;
                                end
                            end else begin
                                word_idx <= word_idx + 5'd1;
                                state    <= ST_RD_A_REQ;
                            end
                        end
                    end

                    // 3. Fetch optional 8 x INT32 Bias Vector (8 x 32-bit words)
                    ST_RD_B_REQ: begin
                        req_valid <= 1'b1;
                        req_we    <= 1'b0;
                        req_wmask <= 4'h0;
                        req_addr  <= b_base_lat + {25'd0, word_idx, 2'b00};
                        req_wdata <= 32'd0;
                        if (req_valid && req_ready) begin
                            req_valid <= 1'b0;
                            state     <= ST_RD_B_WAIT;
                        end
                    end

                    ST_RD_B_WAIT: begin
                        if (rvalid) begin
                            bias_mem[word_idx[2:0]] <= $signed(rdata);
                            if (word_idx == 5'd7) begin
                                word_idx <= 5'd0;
                                sys_cnt  <= 5'd0;
                                state    <= ST_COMPUTE;
                            end else begin
                                word_idx <= word_idx + 5'd1;
                                state    <= ST_RD_B_REQ;
                            end
                        end
                    end

                    // 4. Execute 8x8 Weight-Stationary Systolic Wave-Front + PPU Capture
                    ST_COMPUTE: begin
                        for (i = 0; i < 64; i = i + 1) begin
                            a_pipe[i]    <= pe_a_in[i];
                            psum_pipe[i] <= pe_p_next[i];
                        end

                        // Capture bottom-row partial sums through PPU
                        for (col_i = 0; col_i < 8; col_i = col_i + 1) begin
                            if ((sys_cnt >= (col_i + 8)) && (sys_cnt <= (col_i + 15))) begin
                                cap_row = sys_cnt - col_i - 8;
                                c_mem[cap_row * 8 + col_i] <= ppu_quant(
                                    psum_pipe[56 + col_i],
                                    bias_mem[col_i],
                                    shift_lat,
                                    relu_lat
                                );
                            end
                        end

                        if (sys_cnt == 5'd22) begin
                            word_idx <= 5'd0;
                            state    <= ST_WR_O_REQ;
                        end else begin
                            sys_cnt  <= sys_cnt + 5'd1;
                        end
                    end

                    // 5. Writeback 8x8 Quantized INT8 Output Matrix C (16 x 32-bit words)
                    ST_WR_O_REQ: begin
                        req_valid <= 1'b1;
                        req_we    <= 1'b1;
                        req_wmask <= 4'hF;
                        req_addr  <= o_base_lat + {25'd0, word_idx, 2'b00};
                        req_wdata <= out_pack_word;
                        if (req_valid && req_ready) begin
                            req_valid <= 1'b0;
                            state     <= ST_WR_O_WAIT;
                        end
                    end

                    ST_WR_O_WAIT: begin
                        if (rvalid) begin
                            if (word_idx == 5'd15) begin
                                word_idx <= 5'd0;
                                busy     <= 1'b0;
                                done     <= 1'b1;
                                state    <= ST_IDLE;
                            end else begin
                                word_idx <= word_idx + 5'd1;
                                state    <= ST_WR_O_REQ;
                            end
                        end
                    end

                    default: begin
                        state     <= ST_IDLE;
                        busy      <= 1'b0;
                        req_valid <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule
