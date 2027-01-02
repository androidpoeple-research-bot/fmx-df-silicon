// FMX-M100: ISP & Video/Media Transform Engine (FMX-DF Silicon Family)
// Strict Synthesizable Verilog-2005 (Yosys / Icarus -g2005 / Verilator clean)
//
// Hardware Modes (MMIO CTRL[2:1]):
//   Mode 0 (2'd0): RGB888 -> YUV444 (BT.601 integer approximation, [0,255] clamp)
//     Y = (( 66*R + 129*G +  25*B + 128) >> 8) + 16
//     U = ((-38*R -  74*G + 112*B + 128) >> 8) + 128
//     V = ((112*R -  94*G -  18*B + 128) >> 8) + 128
//     Input  : up to 16 pixels, {8'h00, B, G, R} per 32-bit word (in_buf[0..15])
//     Output : up to 16 pixels, {8'h00, V, U, Y} per 32-bit word (out_buf[0..15])
//
//   Mode 1 (2'd1): 3x3 2D Convolution / Sobel Filter (8x8 grayscale tile)
//     Programmable signed 8-bit kernel k00..k22, optional abs() magnitude,
//     arithmetic right shift (CTRL[11:8]), signed 16-bit bias, [0,255] clamp.
//     Boundary policy: ZERO-PADDED 8x8 output (border pixels = 0; interior 6x6
//     coordinates row=[1..6], col=[1..6] hold valid 3x3 convolution outputs).
//     Input  : 64x uint8 grayscale pixels packed 4B/word (in_buf[0..15])
//     Output : 64x uint8 filtered pixels packed 4B/word (out_buf[0..15])
//
//   Mode 2 (2'd2): 4x4 Integer Forward DCT (H.264/AVC exact butterfly)
//     Computes exact integer Y = C * X * C^T with zero floating-point:
//       C = [[ 1,  1,  1,  1],
//            [ 2,  1, -1, -2],
//            [ 1, -1, -1,  1],
//            [ 1, -2,  2, -1]]
//     24-bit signed intermediate precision; output saturated to signed 16-bit.
//     Input  : 16x int16 samples packed 2/word row-major (in_buf[0..7])
//     Output : 16x int16 coeffs  packed 2/word row-major (out_buf[0..7])
//
// Interconnect:
//   - MMIO Slave (32-bit synchronous register interface, 0x00..0xBC)
//   - Cap-NoC Master (64-bit native interface compatible with rtl/fmx_cap_noc.v)
//     with atomic epoch[15:0] and cap_id[3:0] snapshotted on START.

`timescale 1ns/1ps

module fmx_m100_isp_media #(
    parameter DATA_W = 64,
    parameter ADDR_W = 32
) (
    input  wire              clk,
    input  wire              rst_n,

    // MMIO Slave Interface (32-bit, byte-addressed offset 0x00..0xBC)
    input  wire              mmio_req_valid,
    output wire              mmio_req_ready,
    input  wire              mmio_req_we,
    input  wire [7:0]        mmio_req_addr,
    input  wire [31:0]       mmio_req_wdata,
    output reg               mmio_resp_valid,
    output reg  [31:0]       mmio_resp_rdata,

    // Cap-NoC Master Interface (compatible with fmx_cap_noc m*_req / m*_resp)
    output reg               noc_req_valid,
    input  wire              noc_req_ready,
    output reg               noc_req_we,
    output reg  [DATA_W/8-1:0] noc_req_wmask,
    output wire [3:0]        noc_req_cap_id,
    output wire [15:0]       noc_req_cap_epoch,
    output reg  [ADDR_W-1:0] noc_req_offset,
    output wire [2:0]        noc_req_burst_len,
    output reg  [3:0]        noc_req_tid,
    output reg  [DATA_W-1:0] noc_req_wdata,

    input  wire              noc_resp_valid,
    output wire              noc_resp_ready,
    input  wire [3:0]        noc_resp_tid,
    input  wire [2:0]        noc_resp_status,
    input  wire [DATA_W-1:0] noc_resp_rdata,

    // Interrupt outputs
    output wire              irq_done,
    output wire              irq_err
);

    // -------------------------------------------------------------------------
    // Register Map Constants (byte offsets)
    // -------------------------------------------------------------------------
    localparam [7:0] REG_CTRL        = 8'h00;
    localparam [7:0] REG_STATUS      = 8'h04;
    localparam [7:0] REG_SRC_OFFSET  = 8'h08;
    localparam [7:0] REG_DST_OFFSET  = 8'h0C;
    localparam [7:0] REG_CAP_CFG     = 8'h10;
    localparam [7:0] REG_PIXEL_CNT   = 8'h14;
    localparam [7:0] REG_CONV_K0     = 8'h18;
    localparam [7:0] REG_CONV_K1     = 8'h1C;
    localparam [7:0] REG_CONV_K2     = 8'h20;
    localparam [7:0] REG_CONV_BIAS   = 8'h24;
    localparam [7:0] REG_IRQ_STAT    = 8'h28;
    localparam [7:0] REG_VERSION     = 8'h2C;
    localparam [7:0] REG_PERF_CYC    = 8'h30;
    localparam [7:0] REG_DMA_WR_CNT  = 8'h34;

    localparam [31:0] VERSION_ID     = 32'h4D31_0001; // "M1" rev 0001

    // Hardware Modes
    localparam [1:0] MODE_RGB2YUV    = 2'd0;
    localparam [1:0] MODE_CONV3X3    = 2'd1;
    localparam [1:0] MODE_DCT4X4     = 2'd2;

    // FSM States
    localparam [2:0] ST_IDLE         = 3'd0;
    localparam [2:0] ST_DMA_RD_REQ   = 3'd1;
    localparam [2:0] ST_DMA_RD_WAIT  = 3'd2;
    localparam [2:0] ST_COMPUTE      = 3'd3;
    localparam [2:0] ST_DMA_WR_REQ   = 3'd4;
    localparam [2:0] ST_DMA_WR_WAIT  = 3'd5;
    localparam [2:0] ST_DONE         = 3'd6;

    localparam [2:0] NOC_ST_OK       = 3'd0;

    // -------------------------------------------------------------------------
    // Helper Functions (strict Verilog-2005)
    // -------------------------------------------------------------------------
    function [7:0] clamp_u8;
        input signed [23:0] val;
        begin
            if (val < 24'sd0)
                clamp_u8 = 8'd0;
            else if (val > 24'sd255)
                clamp_u8 = 8'd255;
            else
                clamp_u8 = val[7:0];
        end
    endfunction

    function [15:0] sat_s16;
        input signed [23:0] val;
        begin
            if (val > 24'sd32767)
                sat_s16 = 16'h7FFF;
            else if (val < -24'sd32768)
                sat_s16 = 16'h8000;
            else
                sat_s16 = val[15:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Configuration Registers (MMIO writable)
    // -------------------------------------------------------------------------
    reg [1:0]         cfg_mode_q;
    reg               cfg_dma_en_q;
    reg               cfg_conv_abs_q;
    reg [3:0]         cfg_conv_shift_q;
    reg [ADDR_W-1:0]  cfg_src_off_q;
    reg [ADDR_W-1:0]  cfg_dst_off_q;
    reg [3:0]         cfg_cap_id_q;
    reg [15:0]        cfg_cap_epoch_q;
    reg [4:0]         cfg_pixel_cnt_q; // 1..16
    reg signed [7:0]  k00_q, k01_q, k02_q;
    reg signed [7:0]  k10_q, k11_q, k12_q;
    reg signed [7:0]  k20_q, k21_q, k22_q;
    reg signed [15:0] cfg_conv_bias_q;

    // -------------------------------------------------------------------------
    // Atomic Execution Snapshots (latched on START pulse)
    // -------------------------------------------------------------------------
    reg [1:0]         mode_lat_q;
    reg               dma_en_lat_q;
    reg               conv_abs_lat_q;
    reg [3:0]         conv_shift_lat_q;
    reg [ADDR_W-1:0]  src_off_lat_q;
    reg [ADDR_W-1:0]  dst_off_lat_q;
    reg [3:0]         cap_id_lat_q;
    reg [15:0]        cap_epoch_lat_q;
    reg [4:0]         pixel_cnt_lat_q;
    reg [3:0]         total_beats_q; // 1..8 (64-bit DMA beats)

    // -------------------------------------------------------------------------
    // FSM, Counters, Status & Interrupts
    // -------------------------------------------------------------------------
    reg [2:0]         state_q;
    reg [3:0]         beat_idx_q;
    reg [6:0]         comp_idx_q;     // 0..63
    reg               done_q;
    reg               err_q;
    reg [2:0]         last_noc_status_q;
    reg               irq_done_q;
    reg               irq_err_q;
    reg [31:0]        perf_cyc_q;
    reg [3:0]         dma_wr_cnt_q;

    // Local 16-word (64-byte) Input / Output Tile Buffers
    reg [31:0]        in_buf  [0:15];
    reg [31:0]        out_buf [0:15];

    // DCT 4x4 intermediate signed 24-bit matrix (row-major 0..15)
    reg signed [23:0] dct_tmp [0:15];

    // Always-ready MMIO & single-beat Cap-NoC defaults
    assign mmio_req_ready    = 1'b1;
    assign noc_req_cap_id    = cap_id_lat_q;
    assign noc_req_cap_epoch = cap_epoch_lat_q;
    assign noc_req_burst_len = 3'd0; // Single 64-bit beat per transaction
    assign noc_resp_ready    = (state_q == ST_DMA_RD_WAIT) || (state_q == ST_DMA_WR_WAIT);
    assign irq_done          = irq_done_q;
    assign irq_err           = irq_err_q;

    wire _unused_ok = &{1'b0, noc_resp_tid};

    // -------------------------------------------------------------------------
    // Mode 0: RGB888 -> YUV444 Combinational Datapath (BT.601 fixed-point)
    // -------------------------------------------------------------------------
    wire [3:0]  m0_word_idx = comp_idx_q[3:0];
    wire [31:0] m0_pix_word = in_buf[m0_word_idx];
    wire signed [23:0] m0_r = $signed({16'd0, m0_pix_word[7:0]});
    wire signed [23:0] m0_g = $signed({16'd0, m0_pix_word[15:8]});
    wire signed [23:0] m0_b = $signed({16'd0, m0_pix_word[23:16]});

    wire signed [23:0] m0_y_acc = (24'sd66  * m0_r) + (24'sd129 * m0_g) + (24'sd25  * m0_b) + 24'sd128;
    wire signed [23:0] m0_u_acc = (-24'sd38 * m0_r) - (24'sd74  * m0_g) + (24'sd112 * m0_b) + 24'sd128;
    wire signed [23:0] m0_v_acc = (24'sd112 * m0_r) - (24'sd94  * m0_g) - (24'sd18  * m0_b) + 24'sd128;

    wire [7:0] m0_y_u8 = clamp_u8((m0_y_acc >>> 8) + 24'sd16);
    wire [7:0] m0_u_u8 = clamp_u8((m0_u_acc >>> 8) + 24'sd128);
    wire [7:0] m0_v_u8 = clamp_u8((m0_v_acc >>> 8) + 24'sd128);
    wire [31:0] m0_yuv_word = {8'h00, m0_v_u8, m0_u_u8, m0_y_u8};

    // -------------------------------------------------------------------------
    // Mode 1: 3x3 Convolution / Sobel Combinational Datapath (8x8 zero-padded)
    // -------------------------------------------------------------------------
    function [7:0] get_tile_px;
        input [5:0] idx;
        reg [31:0] w;
        begin
            w = in_buf[idx[5:2]];
            case (idx[1:0])
                2'd0: get_tile_px = w[7:0];
                2'd1: get_tile_px = w[15:8];
                2'd2: get_tile_px = w[23:16];
                default: get_tile_px = w[31:24];
            endcase
        end
    endfunction

    wire [2:0] m1_row = comp_idx_q[5:3];
    wire [2:0] m1_col = comp_idx_q[2:0];
    wire       m1_is_border = (m1_row == 3'd0) || (m1_row == 3'd7) ||
                              (m1_col == 3'd0) || (m1_col == 3'd7);

    wire [5:0] m1_idx_00 = {(m1_row - 3'd1), (m1_col - 3'd1)};
    wire [5:0] m1_idx_01 = {(m1_row - 3'd1),  m1_col};
    wire [5:0] m1_idx_02 = {(m1_row - 3'd1), (m1_col + 3'd1)};
    wire [5:0] m1_idx_10 = { m1_row,         (m1_col - 3'd1)};
    wire [5:0] m1_idx_11 = { m1_row,          m1_col};
    wire [5:0] m1_idx_12 = { m1_row,         (m1_col + 3'd1)};
    wire [5:0] m1_idx_20 = {(m1_row + 3'd1), (m1_col - 3'd1)};
    wire [5:0] m1_idx_21 = {(m1_row + 3'd1),  m1_col};
    wire [5:0] m1_idx_22 = {(m1_row + 3'd1), (m1_col + 3'd1)};

    wire signed [23:0] m1_p00 = $signed({16'd0, get_tile_px(m1_idx_00)});
    wire signed [23:0] m1_p01 = $signed({16'd0, get_tile_px(m1_idx_01)});
    wire signed [23:0] m1_p02 = $signed({16'd0, get_tile_px(m1_idx_02)});
    wire signed [23:0] m1_p10 = $signed({16'd0, get_tile_px(m1_idx_10)});
    wire signed [23:0] m1_p11 = $signed({16'd0, get_tile_px(m1_idx_11)});
    wire signed [23:0] m1_p12 = $signed({16'd0, get_tile_px(m1_idx_12)});
    wire signed [23:0] m1_p20 = $signed({16'd0, get_tile_px(m1_idx_20)});
    wire signed [23:0] m1_p21 = $signed({16'd0, get_tile_px(m1_idx_21)});
    wire signed [23:0] m1_p22 = $signed({16'd0, get_tile_px(m1_idx_22)});

    wire signed [23:0] m1_k00 = {{16{k00_q[7]}}, k00_q};
    wire signed [23:0] m1_k01 = {{16{k01_q[7]}}, k01_q};
    wire signed [23:0] m1_k02 = {{16{k02_q[7]}}, k02_q};
    wire signed [23:0] m1_k10 = {{16{k10_q[7]}}, k10_q};
    wire signed [23:0] m1_k11 = {{16{k11_q[7]}}, k11_q};
    wire signed [23:0] m1_k12 = {{16{k12_q[7]}}, k12_q};
    wire signed [23:0] m1_k20 = {{16{k20_q[7]}}, k20_q};
    wire signed [23:0] m1_k21 = {{16{k21_q[7]}}, k21_q};
    wire signed [23:0] m1_k22 = {{16{k22_q[7]}}, k22_q};

    wire signed [23:0] m1_sum =
        (m1_k00 * m1_p00) + (m1_k01 * m1_p01) + (m1_k02 * m1_p02) +
        (m1_k10 * m1_p10) + (m1_k11 * m1_p11) + (m1_k12 * m1_p12) +
        (m1_k20 * m1_p20) + (m1_k21 * m1_p21) + (m1_k22 * m1_p22);

    wire signed [23:0] m1_mag     = (conv_abs_lat_q && (m1_sum < 24'sd0)) ? (-m1_sum) : m1_sum;
    wire signed [23:0] m1_shifted = m1_mag >>> conv_shift_lat_q;
    wire signed [23:0] m1_biased  = m1_shifted + {{8{cfg_conv_bias_q[15]}}, cfg_conv_bias_q};
    wire [7:0]         m1_out_px  = m1_is_border ? 8'd0 : clamp_u8(m1_biased);

    // -------------------------------------------------------------------------
    // Mode 2: 4x4 Integer Forward DCT (H.264/AVC exact shift-and-add butterfly)
    //   C = [[1,1,1,1],[2,1,-1,-2],[1,-1,-1,1],[1,-2,2,-1]]
    //   comp_idx_q[2:0] == 0..3 : row pass (T = X * C^T)
    //   comp_idx_q[2:0] == 4..7 : col pass (Y = C * T)
    // -------------------------------------------------------------------------
    wire       m2_is_col = comp_idx_q[2];
    wire [1:0] m2_rc     = comp_idx_q[1:0];

    // Input word indices for row pass (2x int16 per 32-bit word)
    wire [31:0] m2_row_w0 = in_buf[{1'b0, m2_rc, 1'b0}];
    wire [31:0] m2_row_w1 = in_buf[{1'b0, m2_rc, 1'b1}];

    wire signed [23:0] m2_x0 = m2_is_col ? dct_tmp[{2'd0, m2_rc}] : {{8{m2_row_w0[15]}}, m2_row_w0[15:0]};
    wire signed [23:0] m2_x1 = m2_is_col ? dct_tmp[{2'd1, m2_rc}] : {{8{m2_row_w0[31]}}, m2_row_w0[31:16]};
    wire signed [23:0] m2_x2 = m2_is_col ? dct_tmp[{2'd2, m2_rc}] : {{8{m2_row_w1[15]}}, m2_row_w1[15:0]};
    wire signed [23:0] m2_x3 = m2_is_col ? dct_tmp[{2'd3, m2_rc}] : {{8{m2_row_w1[31]}}, m2_row_w1[31:16]};

    // Exact 1D butterfly (zero multipliers, shift-and-add only)
    wire signed [23:0] m2_s0 = m2_x0 + m2_x3;
    wire signed [23:0] m2_s1 = m2_x1 + m2_x2;
    wire signed [23:0] m2_d0 = m2_x0 - m2_x3;
    wire signed [23:0] m2_d1 = m2_x1 - m2_x2;

    wire signed [23:0] m2_y0 = m2_s0 + m2_s1;
    wire signed [23:0] m2_y1 = (m2_d0 <<< 1) + m2_d1;
    wire signed [23:0] m2_y2 = m2_s0 - m2_s1;
    wire signed [23:0] m2_y3 = m2_d0 - (m2_d1 <<< 1);

    // -------------------------------------------------------------------------
    // Helper: Beat count calculation from mode + pixel count
    // -------------------------------------------------------------------------
    wire [4:0] mmio_pix_clamped =
        (mmio_req_wdata[4:0] == 5'd0) ? 5'd1 :
        (mmio_req_wdata[4:0] > 5'd16) ? 5'd16 : mmio_req_wdata[4:0];

    // -------------------------------------------------------------------------
    // Sequential Control, MMIO, Buffer & DMA FSM
    // -------------------------------------------------------------------------
    integer idx;
    reg [31:0] mmio_rd_mux;

    always @(*) begin
        mmio_rd_mux = 32'd0;
        if (mmio_req_addr >= 8'h40 && mmio_req_addr <= 8'h7F) begin
            mmio_rd_mux = in_buf[mmio_req_addr[5:2]];
        end else if (mmio_req_addr >= 8'h80 && mmio_req_addr <= 8'hBF) begin
            mmio_rd_mux = out_buf[mmio_req_addr[5:2]];
        end else begin
            case (mmio_req_addr)
                REG_CTRL:       mmio_rd_mux = {20'd0, cfg_conv_shift_q, 2'd0, cfg_conv_abs_q, cfg_dma_en_q, 1'b0, cfg_mode_q, 1'b0};
                REG_STATUS:     mmio_rd_mux = {4'd0, cap_epoch_lat_q, cap_id_lat_q, mode_lat_q, last_noc_status_q, err_q, done_q, (state_q != ST_IDLE)};
                REG_SRC_OFFSET: mmio_rd_mux = cfg_src_off_q;
                REG_DST_OFFSET: mmio_rd_mux = cfg_dst_off_q;
                REG_CAP_CFG:    mmio_rd_mux = {cfg_cap_epoch_q, 12'd0, cfg_cap_id_q};
                REG_PIXEL_CNT:  mmio_rd_mux = {27'd0, cfg_pixel_cnt_q};
                REG_CONV_K0:    mmio_rd_mux = {8'd0, k02_q, k01_q, k00_q};
                REG_CONV_K1:    mmio_rd_mux = {8'd0, k12_q, k11_q, k10_q};
                REG_CONV_K2:    mmio_rd_mux = {8'd0, k22_q, k21_q, k20_q};
                REG_CONV_BIAS:  mmio_rd_mux = {{16{cfg_conv_bias_q[15]}}, cfg_conv_bias_q};
                REG_IRQ_STAT:   mmio_rd_mux = {30'd0, irq_err_q, irq_done_q};
                REG_VERSION:    mmio_rd_mux = VERSION_ID;
                REG_PERF_CYC:   mmio_rd_mux = perf_cyc_q;
                REG_DMA_WR_CNT: mmio_rd_mux = {28'd0, dma_wr_cnt_q};
                default:        mmio_rd_mux = 32'd0;
            endcase
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_mode_q        <= MODE_RGB2YUV;
            cfg_dma_en_q      <= 1'b0;
            cfg_conv_abs_q    <= 1'b0;
            cfg_conv_shift_q  <= 4'd0;
            cfg_src_off_q     <= {ADDR_W{1'b0}};
            cfg_dst_off_q     <= {ADDR_W{1'b0}};
            cfg_cap_id_q      <= 4'd0;
            cfg_cap_epoch_q   <= 16'd1;
            cfg_pixel_cnt_q   <= 5'd16;
            k00_q <= 8'sd0; k01_q <= 8'sd0; k02_q <= 8'sd0;
            k10_q <= 8'sd0; k11_q <= 8'sd1; k12_q <= 8'sd0;
            k20_q <= 8'sd0; k21_q <= 8'sd0; k22_q <= 8'sd0;
            cfg_conv_bias_q   <= 16'sd0;

            mode_lat_q        <= MODE_RGB2YUV;
            dma_en_lat_q      <= 1'b0;
            conv_abs_lat_q    <= 1'b0;
            conv_shift_lat_q  <= 4'd0;
            src_off_lat_q     <= {ADDR_W{1'b0}};
            dst_off_lat_q     <= {ADDR_W{1'b0}};
            cap_id_lat_q      <= 4'd0;
            cap_epoch_lat_q   <= 16'd1;
            pixel_cnt_lat_q   <= 5'd16;
            total_beats_q     <= 4'd8;

            state_q           <= ST_IDLE;
            beat_idx_q        <= 4'd0;
            comp_idx_q        <= 7'd0;
            done_q            <= 1'b0;
            err_q             <= 1'b0;
            last_noc_status_q <= NOC_ST_OK;
            irq_done_q        <= 1'b0;
            irq_err_q         <= 1'b0;
            perf_cyc_q        <= 32'd0;
            dma_wr_cnt_q      <= 4'd0;

            mmio_resp_valid   <= 1'b0;
            mmio_resp_rdata   <= 32'd0;

            noc_req_valid     <= 1'b0;
            noc_req_we        <= 1'b0;
            noc_req_wmask     <= 8'd0;
            noc_req_offset    <= {ADDR_W{1'b0}};
            noc_req_tid       <= 4'd0;
            noc_req_wdata     <= {DATA_W{1'b0}};

            for (idx = 0; idx < 16; idx = idx + 1) begin
                in_buf[idx]  <= 32'd0;
                out_buf[idx] <= 32'd0;
                dct_tmp[idx] <= 24'sd0;
            end
        end else begin
            // MMIO response pulse
            mmio_resp_valid <= mmio_req_valid;
            mmio_resp_rdata <= mmio_rd_mux;

            // Active cycle counter
            if (state_q != ST_IDLE && state_q != ST_DONE) begin
                perf_cyc_q <= perf_cyc_q + 32'd1;
            end

            // MMIO writes
            if (mmio_req_valid && mmio_req_we) begin
                if (mmio_req_addr >= 8'h40 && mmio_req_addr <= 8'h7F) begin
                    in_buf[mmio_req_addr[5:2]] <= mmio_req_wdata;
                end else begin
                    case (mmio_req_addr)
                        REG_CTRL: begin
                            cfg_mode_q       <= mmio_req_wdata[2:1];
                            cfg_dma_en_q     <= mmio_req_wdata[4];
                            cfg_conv_abs_q   <= mmio_req_wdata[5];
                            cfg_conv_shift_q <= mmio_req_wdata[11:8];
                            if (mmio_req_wdata[3]) begin
                                // SOFT_RST
                                state_q           <= ST_IDLE;
                                noc_req_valid     <= 1'b0;
                                done_q            <= 1'b0;
                                err_q             <= 1'b0;
                                last_noc_status_q <= NOC_ST_OK;
                                irq_done_q        <= 1'b0;
                                irq_err_q         <= 1'b0;
                                perf_cyc_q        <= 32'd0;
                                dma_wr_cnt_q      <= 4'd0;
                                beat_idx_q        <= 4'd0;
                                comp_idx_q        <= 7'd0;
                            end else if (mmio_req_wdata[0] && (state_q == ST_IDLE)) begin
                                // Snapshot atomic execution context on START
                                mode_lat_q        <= mmio_req_wdata[2:1];
                                dma_en_lat_q      <= mmio_req_wdata[4];
                                conv_abs_lat_q    <= mmio_req_wdata[5];
                                conv_shift_lat_q  <= mmio_req_wdata[11:8];
                                src_off_lat_q     <= cfg_src_off_q;
                                dst_off_lat_q     <= cfg_dst_off_q;
                                cap_id_lat_q      <= cfg_cap_id_q;
                                cap_epoch_lat_q   <= cfg_cap_epoch_q;
                                pixel_cnt_lat_q   <= cfg_pixel_cnt_q;
                                total_beats_q     <=
                                    (mmio_req_wdata[2:1] == MODE_RGB2YUV) ? (({1'b0, cfg_pixel_cnt_q} + 6'd1) >> 1) :
                                    (mmio_req_wdata[2:1] == MODE_CONV3X3) ? 4'd8 :
                                                                            4'd4;
                                done_q            <= 1'b0;
                                err_q             <= 1'b0;
                                last_noc_status_q <= NOC_ST_OK;
                                perf_cyc_q        <= 32'd0;
                                dma_wr_cnt_q      <= 4'd0;
                                beat_idx_q        <= 4'd0;
                                comp_idx_q        <= 7'd0;
                                state_q           <= mmio_req_wdata[4] ? ST_DMA_RD_REQ : ST_COMPUTE;
                            end
                        end
                        REG_SRC_OFFSET: cfg_src_off_q   <= mmio_req_wdata;
                        REG_DST_OFFSET: cfg_dst_off_q   <= mmio_req_wdata;
                        REG_CAP_CFG: begin
                            cfg_cap_id_q    <= mmio_req_wdata[3:0];
                            cfg_cap_epoch_q <= mmio_req_wdata[31:16];
                        end
                        REG_PIXEL_CNT:  cfg_pixel_cnt_q <= mmio_pix_clamped;
                        REG_CONV_K0: begin
                            k00_q <= mmio_req_wdata[7:0];
                            k01_q <= mmio_req_wdata[15:8];
                            k02_q <= mmio_req_wdata[23:16];
                        end
                        REG_CONV_K1: begin
                            k10_q <= mmio_req_wdata[7:0];
                            k11_q <= mmio_req_wdata[15:8];
                            k12_q <= mmio_req_wdata[23:16];
                        end
                        REG_CONV_K2: begin
                            k20_q <= mmio_req_wdata[7:0];
                            k21_q <= mmio_req_wdata[15:8];
                            k22_q <= mmio_req_wdata[23:16];
                        end
                        REG_CONV_BIAS:  cfg_conv_bias_q <= mmio_req_wdata[15:0];
                        REG_IRQ_STAT: begin
                            if (mmio_req_wdata[0]) irq_done_q <= 1'b0;
                            if (mmio_req_wdata[1]) irq_err_q  <= 1'b0;
                        end
                        default: begin
                            // Read-only or reserved
                        end
                    endcase
                end
            end

            // Main Execution FSM
            case (state_q)
                ST_IDLE: begin
                    noc_req_valid <= 1'b0;
                end

                ST_DMA_RD_REQ: begin
                    noc_req_valid  <= 1'b1;
                    noc_req_we     <= 1'b0;
                    noc_req_wmask  <= 8'h00;
                    noc_req_offset <= src_off_lat_q + {25'd0, beat_idx_q, 3'b000};
                    noc_req_tid    <= beat_idx_q;
                    noc_req_wdata  <= 64'd0;
                    if (noc_req_valid && noc_req_ready) begin
                        noc_req_valid <= 1'b0;
                        state_q       <= ST_DMA_RD_WAIT;
                    end
                end

                ST_DMA_RD_WAIT: begin
                    if (noc_resp_valid) begin
                        if (noc_resp_status != NOC_ST_OK) begin
                            err_q             <= 1'b1;
                            irq_err_q         <= 1'b1;
                            last_noc_status_q <= noc_resp_status;
                            state_q           <= ST_DONE;
                        end else begin
                            in_buf[{beat_idx_q[2:0], 1'b0}] <= noc_resp_rdata[31:0];
                            in_buf[{beat_idx_q[2:0], 1'b1}] <= noc_resp_rdata[63:32];
                            if ((beat_idx_q + 4'd1) >= total_beats_q) begin
                                beat_idx_q <= 4'd0;
                                comp_idx_q <= 7'd0;
                                state_q    <= ST_COMPUTE;
                            end else begin
                                beat_idx_q <= beat_idx_q + 4'd1;
                                state_q    <= ST_DMA_RD_REQ;
                            end
                        end
                    end
                end

                ST_COMPUTE: begin
                    case (mode_lat_q)
                        MODE_RGB2YUV: begin
                            out_buf[comp_idx_q[3:0]] <= m0_yuv_word;
                            if (({1'b0, comp_idx_q[4:0]} + 6'd1) >= {1'b0, pixel_cnt_lat_q}) begin
                                beat_idx_q <= 4'd0;
                                state_q    <= dma_en_lat_q ? ST_DMA_WR_REQ : ST_DONE;
                            end else begin
                                comp_idx_q <= comp_idx_q + 7'd1;
                            end
                        end

                        MODE_CONV3X3: begin
                            case (comp_idx_q[1:0])
                                2'd0: out_buf[comp_idx_q[5:2]][7:0]   <= m1_out_px;
                                2'd1: out_buf[comp_idx_q[5:2]][15:8]  <= m1_out_px;
                                2'd2: out_buf[comp_idx_q[5:2]][23:16] <= m1_out_px;
                                default: out_buf[comp_idx_q[5:2]][31:24] <= m1_out_px;
                            endcase
                            if (comp_idx_q == 7'd63) begin
                                beat_idx_q <= 4'd0;
                                state_q    <= dma_en_lat_q ? ST_DMA_WR_REQ : ST_DONE;
                            end else begin
                                comp_idx_q <= comp_idx_q + 7'd1;
                            end
                        end

                        MODE_DCT4X4: begin
                            if (!m2_is_col) begin
                                // Pass 1: row transform -> dct_tmp[row][0..3]
                                dct_tmp[{m2_rc, 2'd0}] <= m2_y0;
                                dct_tmp[{m2_rc, 2'd1}] <= m2_y1;
                                dct_tmp[{m2_rc, 2'd2}] <= m2_y2;
                                dct_tmp[{m2_rc, 2'd3}] <= m2_y3;
                            end else begin
                                // Pass 2: col transform -> out_buf (2x int16 per word)
                                case (m2_rc[0])
                                    1'b0: begin
                                        out_buf[{1'b0, 2'd0, m2_rc[1]}][15:0] <= sat_s16(m2_y0);
                                        out_buf[{1'b0, 2'd1, m2_rc[1]}][15:0] <= sat_s16(m2_y1);
                                        out_buf[{1'b0, 2'd2, m2_rc[1]}][15:0] <= sat_s16(m2_y2);
                                        out_buf[{1'b0, 2'd3, m2_rc[1]}][15:0] <= sat_s16(m2_y3);
                                    end
                                    default: begin
                                        out_buf[{1'b0, 2'd0, m2_rc[1]}][31:16] <= sat_s16(m2_y0);
                                        out_buf[{1'b0, 2'd1, m2_rc[1]}][31:16] <= sat_s16(m2_y1);
                                        out_buf[{1'b0, 2'd2, m2_rc[1]}][31:16] <= sat_s16(m2_y2);
                                        out_buf[{1'b0, 2'd3, m2_rc[1]}][31:16] <= sat_s16(m2_y3);
                                    end
                                endcase
                            end

                            if (comp_idx_q == 7'd7) begin
                                beat_idx_q <= 4'd0;
                                state_q    <= dma_en_lat_q ? ST_DMA_WR_REQ : ST_DONE;
                            end else begin
                                comp_idx_q <= comp_idx_q + 7'd1;
                            end
                        end

                        default: begin
                            state_q <= ST_DONE;
                        end
                    endcase
                end

                ST_DMA_WR_REQ: begin
                    noc_req_valid  <= 1'b1;
                    noc_req_we     <= 1'b1;
                    noc_req_wmask  <= 8'hFF;
                    noc_req_offset <= dst_off_lat_q + {25'd0, beat_idx_q, 3'b000};
                    noc_req_tid    <= beat_idx_q;
                    noc_req_wdata  <= {out_buf[{beat_idx_q[2:0], 1'b1}], out_buf[{beat_idx_q[2:0], 1'b0}]};
                    if (noc_req_valid && noc_req_ready) begin
                        noc_req_valid <= 1'b0;
                        state_q       <= ST_DMA_WR_WAIT;
                    end
                end

                ST_DMA_WR_WAIT: begin
                    if (noc_resp_valid) begin
                        if (noc_resp_status != NOC_ST_OK) begin
                            err_q             <= 1'b1;
                            irq_err_q         <= 1'b1;
                            last_noc_status_q <= noc_resp_status;
                            state_q           <= ST_DONE;
                        end else begin
                            dma_wr_cnt_q <= dma_wr_cnt_q + 4'd1;
                            if ((beat_idx_q + 4'd1) >= total_beats_q) begin
                                state_q <= ST_DONE;
                            end else begin
                                beat_idx_q <= beat_idx_q + 4'd1;
                                state_q    <= ST_DMA_WR_REQ;
                            end
                        end
                    end
                end

                ST_DONE: begin
                    noc_req_valid <= 1'b0;
                    done_q        <= 1'b1;
                    irq_done_q    <= 1'b1;
                    state_q       <= ST_IDLE;
                end

                default: begin
                    state_q <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
