// FMX-B200 v2: Synthesizable Verilog-2005 5G/Wi-Fi OFDM Baseband DSP Engine
// Replaces the minimal v1 stub with a complete fixed-point OFDM transceiver datapath:
//   1. 16-Point Radix-2 Cooley-Tukey DIT FFT / IFFT Engine
//      - Q1.15 signed fixed-point I/O (16-bit I + 16-bit Q)
//      - 32-bit signed internal datapath (8 fractional guard bits + 8 integer bits)
//        guaranteeing zero overflow across full-scale QPSK / 16-QAM constellations
//      - Hardware 4-bit bit-reversal input addressing
//      - Exact Q2.15 twiddle factor ROM (cos/sin(2*pi*k/16), 1.0 = +32768)
//      - inv_mode (1 = IFFT with 1/N = 1/16 scaling, 0 = FFT)
//   2. QPSK (32-bit/sym) & 16-QAM (64-bit/sym) Gray-Coded Mapper & Hard-Decision Demapper
//   3. Hardware CRC-16/CCITT (poly 0x1021, init 0xFFFF) TX framer & RX checker
//   4. AXI4-Lite Slave MMIO + Cap-NoC DMA Master with atomic epoch[15:0] & cap_id[3:0]
//
// Register Map (word-aligned addr[7:2], canonical base 0x5008_0000):
//   0x00 CTRL          (R/W) [0]=irq_en [1]=mod_mode(0=QPSK,1=16QAM) [2]=start(W1S)
//                            [3]=dma_en [4]=loopback_en [5]=corrupt_en [6]=sw_rst(W1S)
//   0x04 STATUS        (R/W1C) [0]=done(W1C) [1]=busy(R) [2]=crc_match(R) [3]=crc_err(R)
//                              [4]=dma_done(W1C) [5]=dma_err(R) [9:6]=fsm_state(R)
//   0x08 VERSION       (R)   32'hFB02_0200
//   0x0C CAP_CFG       (R/W) [3:0]=cap_id [31:16]=epoch (atomically latched on start)
//   0x10 DMA_BASE      (R/W) 32-bit Cap-NoC DMA writeback base address
//   0x14 TX_PAYLOAD_LO (R/W) Payload bits [31:0] (QPSK full payload / 16-QAM low)
//   0x18 TX_PAYLOAD_HI (R/W) Payload bits [63:32] (16-QAM high)
//   0x1C RX_PAYLOAD_LO (R)   Recovered payload bits [31:0]
//   0x20 RX_PAYLOAD_HI (R)   Recovered payload bits [63:32]
//   0x24 CRC_STATUS    (R)   {rx_crc16[15:0], tx_crc16[15:0]}
//   0x28 CORRUPT_MASK  (R/W) [15:0] XOR mask injected into subcarrier 0 I when corrupt_en=1
//   0x2C FFT_ERR_INFO  (R)   {tx_sym0_re[15:0], rx_sym0_re[15:0]}
//
// Strict Verilog-2005 RTL (Icarus -g2005, Verilator lint, and Yosys synthesizable)
`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// 16-Point Radix-2 Cooley-Tukey DIT FFT / IFFT Engine
// -----------------------------------------------------------------------------
module fmx_b200_fft16 #(
    parameter GUARD_BITS = 8,
    parameter INT_W      = 32
) (
    input  wire            clk,
    input  wire            rst_n,
    input  wire            start,
    input  wire            inv_mode,     // 1 = IFFT (1/16 scaling), 0 = FFT
    input  wire            use_hp_in,    // 1 = read high-precision INT_W internal input
    input  wire [255:0]    in_re_flat,   // 16 x signed [15:0] Q1.15
    input  wire [255:0]    in_im_flat,   // 16 x signed [15:0] Q1.15
    input  wire [16*INT_W-1:0] in_hp_re_flat,
    input  wire [16*INT_W-1:0] in_hp_im_flat,
    output reg  [255:0]    out_re_flat,  // 16 x signed [15:0] Q1.15
    output reg  [255:0]    out_im_flat,  // 16 x signed [15:0] Q1.15
    output reg  [16*INT_W-1:0] out_hp_re_flat,
    output reg  [16*INT_W-1:0] out_hp_im_flat,
    output wire            busy,
    output reg             done
);
    localparam [1:0] ST_IDLE      = 2'd0;
    localparam [1:0] ST_LOAD      = 2'd1;
    localparam [1:0] ST_BUTTERFLY = 2'd2;
    localparam [1:0] ST_OUTPUT    = 2'd3;

    // Internal working buffers: signed [INT_W-1:0] with GUARD_BITS extra frac bits
    reg signed [INT_W-1:0] buf_re [0:15];
    reg signed [INT_W-1:0] buf_im [0:15];

    reg [1:0] state;
    reg       inv_q;
    reg [1:0] stage_q;   // 0..3 (4 radix-2 stages)
    reg [2:0] bfly_q;    // 0..7 (8 butterflies per stage)

    assign busy = (state != ST_IDLE);

    // Hardware 4-bit bit-reversal function
    function [3:0] bitrev4;
        input [3:0] x;
        begin
            bitrev4 = {x[0], x[1], x[2], x[3]};
        end
    endfunction

    // Exact Q2.15 twiddle factor ROM: cos(2*pi*k/16) * 32768, sin(2*pi*k/16) * 32768
    function signed [17:0] tw_cos;
        input [2:0] k;
        begin
            case (k)
                3'd0: tw_cos =  18'sd32768;
                3'd1: tw_cos =  18'sd30274;
                3'd2: tw_cos =  18'sd23170;
                3'd3: tw_cos =  18'sd12540;
                3'd4: tw_cos =  18'sd0;
                3'd5: tw_cos = -18'sd12540;
                3'd6: tw_cos = -18'sd23170;
                default: tw_cos = -18'sd30274;
            endcase
        end
    endfunction

    function signed [17:0] tw_sin;
        input [2:0] k;
        begin
            case (k)
                3'd0: tw_sin =  18'sd0;
                3'd1: tw_sin =  18'sd12540;
                3'd2: tw_sin =  18'sd23170;
                3'd3: tw_sin =  18'sd30274;
                3'd4: tw_sin =  18'sd32768;
                3'd5: tw_sin =  18'sd30274;
                3'd6: tw_sin =  18'sd23170;
                default: tw_sin =  18'sd12540;
            endcase
        end
    endfunction

    // Signed arithmetic right shift with round-to-nearest-half-up (INT_W wide)
    function signed [INT_W-1:0] rshift_round_int;
        input signed [INT_W-1:0] val;
        input integer sh;
        reg signed [INT_W-1:0] bias;
        begin
            if (sh <= 0) begin
                rshift_round_int = val;
            end else begin
                bias = ({{(INT_W-1){1'b0}}, 1'b1}) << (sh - 1);
                rshift_round_int = (val + bias) >>> sh;
            end
        end
    endfunction

    // Round & saturate INT_W back to Q1.15 signed 16-bit
    function signed [15:0] round_sat_q15;
        input signed [INT_W-1:0] val;
        reg signed [INT_W-1:0] rnd;
        begin
            rnd = rshift_round_int(val, GUARD_BITS);
            if (rnd > 32767) begin
                round_sat_q15 = 16'sd32767;
            end else if (rnd < -32768) begin
                round_sat_q15 = -16'sd32768;
            end else begin
                round_sat_q15 = rnd[15:0];
            end
        end
    endfunction

    // Combinational DIT butterfly index & twiddle generation
    reg [3:0] bfly_i0;
    reg [3:0] bfly_i1;
    reg [2:0] bfly_tw_idx;

    always @(*) begin
        bfly_i0     = 4'd0;
        bfly_i1     = 4'd0;
        bfly_tw_idx = 3'd0;
        case (stage_q)
            2'd0: begin
                // m=2, half=1, step=8: pairs (0,1), (2,3), ..., (14,15)
                bfly_i0     = {bfly_q, 1'b0};
                bfly_i1     = {bfly_q, 1'b1};
                bfly_tw_idx = 3'd0;
            end
            2'd1: begin
                // m=4, half=2, step=4
                bfly_i0     = {bfly_q[2:1], 1'b0, bfly_q[0]};
                bfly_i1     = {bfly_q[2:1], 1'b1, bfly_q[0]};
                bfly_tw_idx = {bfly_q[0], 2'b00};
            end
            2'd2: begin
                // m=8, half=4, step=2
                bfly_i0     = {bfly_q[2], 1'b0, bfly_q[1:0]};
                bfly_i1     = {bfly_q[2], 1'b1, bfly_q[1:0]};
                bfly_tw_idx = {bfly_q[1:0], 1'b0};
            end
            default: begin
                // m=16, half=8, step=1
                bfly_i0     = {1'b0, bfly_q};
                bfly_i1     = {1'b1, bfly_q};
                bfly_tw_idx = bfly_q;
            end
        endcase
    end

    wire signed [17:0] w_re = tw_cos(bfly_tw_idx);
    wire signed [17:0] w_im = inv_q ? tw_sin(bfly_tw_idx) : (-tw_sin(bfly_tw_idx));

    wire signed [INT_W-1:0] u_re = buf_re[bfly_i0];
    wire signed [INT_W-1:0] u_im = buf_im[bfly_i0];
    wire signed [INT_W-1:0] v_re = buf_re[bfly_i1];
    wire signed [INT_W-1:0] v_im = buf_im[bfly_i1];

    // Exact 50-bit signed complex multiply: v * W (Q*.(15+GUARD) * Q2.15 -> >>> 15)
    wire signed [49:0] p_rr = v_re * w_re;
    wire signed [49:0] p_ii = v_im * w_im;
    wire signed [49:0] p_ri = v_re * w_im;
    wire signed [49:0] p_ir = v_im * w_re;

    wire signed [49:0] t_re_raw = (p_rr - p_ii) + 50'sd16384;
    wire signed [49:0] t_im_raw = (p_ri + p_ir) + 50'sd16384;

    wire signed [INT_W-1:0] t_re = t_re_raw[15+INT_W-1:15];
    wire signed [INT_W-1:0] t_im = t_im_raw[15+INT_W-1:15];

    wire signed [INT_W-1:0] y0_re = u_re + t_re;
    wire signed [INT_W-1:0] y0_im = u_im + t_im;
    wire signed [INT_W-1:0] y1_re = u_re - t_re;
    wire signed [INT_W-1:0] y1_im = u_im - t_im;

    // Temporary variables for output packing & bit-reversed load
    integer idx;
    reg [3:0] ridx;
    reg signed [15:0]      tmp_q15_re;
    reg signed [15:0]      tmp_q15_im;
    reg signed [INT_W-1:0] tmp_hp_re;
    reg signed [INT_W-1:0] tmp_hp_im;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            inv_q          <= 1'b0;
            stage_q        <= 2'd0;
            bfly_q         <= 3'd0;
            done           <= 1'b0;
            out_re_flat    <= 256'd0;
            out_im_flat    <= 256'd0;
            out_hp_re_flat <= {(16*INT_W){1'b0}};
            out_hp_im_flat <= {(16*INT_W){1'b0}};
            for (idx = 0; idx < 16; idx = idx + 1) begin
                buf_re[idx] <= {INT_W{1'b0}};
                buf_im[idx] <= {INT_W{1'b0}};
            end
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        inv_q   <= inv_mode;
                        stage_q <= 2'd0;
                        bfly_q  <= 3'd0;
                        state   <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    for (idx = 0; idx < 16; idx = idx + 1) begin
                        ridx = bitrev4(idx[3:0]);
                        if (use_hp_in) begin
                            buf_re[idx] <= $signed(in_hp_re_flat[ridx*INT_W +: INT_W]);
                            buf_im[idx] <= $signed(in_hp_im_flat[ridx*INT_W +: INT_W]);
                        end else begin
                            tmp_q15_re  = $signed(in_re_flat[ridx*16 +: 16]);
                            tmp_q15_im  = $signed(in_im_flat[ridx*16 +: 16]);
                            buf_re[idx] <= ({{(INT_W-16){tmp_q15_re[15]}}, tmp_q15_re}) <<< GUARD_BITS;
                            buf_im[idx] <= ({{(INT_W-16){tmp_q15_im[15]}}, tmp_q15_im}) <<< GUARD_BITS;
                        end
                    end
                    state <= ST_BUTTERFLY;
                end

                ST_BUTTERFLY: begin
                    buf_re[bfly_i0] <= y0_re;
                    buf_im[bfly_i0] <= y0_im;
                    buf_re[bfly_i1] <= y1_re;
                    buf_im[bfly_i1] <= y1_im;

                    if (bfly_q == 3'd7) begin
                        bfly_q <= 3'd0;
                        if (stage_q == 2'd3) begin
                            stage_q <= 2'd0;
                            state   <= ST_OUTPUT;
                        end else begin
                            stage_q <= stage_q + 2'd1;
                        end
                    end else begin
                        bfly_q <= bfly_q + 3'd1;
                    end
                end

                ST_OUTPUT: begin
                    for (idx = 0; idx < 16; idx = idx + 1) begin
                        // Apply 1/N = 1/16 scaling for IFFT (inv_q == 1)
                        tmp_hp_re = inv_q ? rshift_round_int(buf_re[idx], 4) : buf_re[idx];
                        tmp_hp_im = inv_q ? rshift_round_int(buf_im[idx], 4) : buf_im[idx];
                        out_hp_re_flat[idx*INT_W +: INT_W] <= tmp_hp_re;
                        out_hp_im_flat[idx*INT_W +: INT_W] <= tmp_hp_im;
                        out_re_flat[idx*16 +: 16] <= round_sat_q15(tmp_hp_re);
                        out_im_flat[idx*16 +: 16] <= round_sat_q15(tmp_hp_im);
                    end
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: begin
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule

// -----------------------------------------------------------------------------
// FMX-B200 Top-Level OFDM Baseband DSP Engine
// -----------------------------------------------------------------------------
module fmx_b200_baseband (
    input  wire        clk,
    input  wire        rst_n,

    // AXI4-Lite Slave MMIO Interface (canonical base 0x5008_0000)
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    output wire [1:0]  s_axi_bresp,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    input  wire [31:0] s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,

    // Cap-NoC DMA Master Interface (32-bit, carrying atomic epoch & cap_id)
    output reg         dma_req_valid,
    input  wire        dma_req_ready,
    output reg         dma_req_we,
    output wire [3:0]  dma_req_wmask,
    output reg  [3:0]  dma_req_cap_id,
    output reg  [15:0] dma_req_epoch,
    output reg  [31:0] dma_req_addr,
    output reg  [31:0] dma_req_wdata,
    input  wire        dma_resp_valid,
    output wire        dma_resp_ready,
    input  wire [31:0] dma_resp_rdata,
    input  wire [2:0]  dma_resp_status,
    input  wire        dma_resp_err,

    // Baseband Interrupt
    output wire        bb_irq
);
    // Register map word offsets (addr[7:2])
    localparam [5:0] REG_CTRL          = 6'h00; // 0x00
    localparam [5:0] REG_STATUS        = 6'h01; // 0x04
    localparam [5:0] REG_VERSION       = 6'h02; // 0x08
    localparam [5:0] REG_CAP_CFG       = 6'h03; // 0x0C
    localparam [5:0] REG_DMA_BASE      = 6'h04; // 0x10
    localparam [5:0] REG_TX_PAYLOAD_LO = 6'h05; // 0x14
    localparam [5:0] REG_TX_PAYLOAD_HI = 6'h06; // 0x18
    localparam [5:0] REG_RX_PAYLOAD_LO = 6'h07; // 0x1C
    localparam [5:0] REG_RX_PAYLOAD_HI = 6'h08; // 0x20
    localparam [5:0] REG_CRC_STATUS    = 6'h09; // 0x24
    localparam [5:0] REG_CORRUPT_MASK  = 6'h0A; // 0x28
    localparam [5:0] REG_FFT_ERR_INFO  = 6'h0B; // 0x2C

    localparam [31:0] B200_VERSION     = 32'hFB02_0200;
    localparam [15:0] CRC16_POLY       = 16'h1021;
    localparam [15:0] CRC16_INIT       = 16'hFFFF;

    // QPSK & 16-QAM Q1.15 Constellation Constants
    localparam signed [15:0] QPSK_AMP  = 16'sd23170; //  1/sqrt(2) * 32767
    localparam signed [15:0] QAM16_L1  = 16'sd10362; //  1/sqrt(10) * 32767
    localparam signed [15:0] QAM16_L3  = 16'sd31087; //  3/sqrt(10) * 32767
    localparam signed [15:0] QAM16_TH  = 16'sd20724; //  2/sqrt(10) * 32767

    localparam INT_W      = 32;
    localparam GUARD_BITS = 8;

    // Top-level Transceiver FSM States
    localparam [3:0] FSM_IDLE      = 4'd0;
    localparam [3:0] FSM_MAP_TX    = 4'd1;
    localparam [3:0] FSM_IFFT_WAIT = 4'd2;
    localparam [3:0] FSM_FFT_START = 4'd3;
    localparam [3:0] FSM_FFT_WAIT  = 4'd4;
    localparam [3:0] FSM_DEMAP_RX  = 4'd5;
    localparam [3:0] FSM_DMA_REQ   = 4'd6;
    localparam [3:0] FSM_DMA_WAIT  = 4'd7;
    localparam [3:0] FSM_DONE      = 4'd8;

    // AXI4-Lite constant OKAY responses
    assign s_axi_bresp    = 2'b00;
    assign s_axi_rresp    = 2'b00;
    assign dma_req_wmask  = 4'hF;
    assign dma_resp_ready = 1'b1;

    wire _unused_ok = &{1'b0,
        s_axi_awaddr[31:8], s_axi_awaddr[1:0],
        s_axi_araddr[31:8], s_axi_araddr[1:0],
        s_axi_awprot, s_axi_arprot, s_axi_wstrb,
        dma_resp_rdata, dma_resp_status};

    // AXI4-Lite write channel latching
    reg        aw_hold_v;
    reg [5:0]  aw_hold_addr;
    reg        w_hold_v;
    reg [31:0] w_hold_data;

    assign s_axi_awready = !aw_hold_v && !s_axi_bvalid;
    assign s_axi_wready  = !w_hold_v  && !s_axi_bvalid;
    assign s_axi_arready = !s_axi_rvalid;

    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;
    wire ar_fire = s_axi_arvalid && s_axi_arready;

    wire        wr_do   = (aw_hold_v || aw_fire) && (w_hold_v || w_fire) && !s_axi_bvalid;
    wire [5:0]  wr_addr = aw_hold_v ? aw_hold_addr : s_axi_awaddr[7:2];
    wire [31:0] wr_data = w_hold_v  ? w_hold_data  : s_axi_wdata;

    // CRC-16/CCITT (0x1021, MSB-first, init 0xFFFF) byte update function
    function [15:0] crc16_byte;
        input [15:0] crc_in;
        input [7:0]  data_in;
        reg   [15:0] c;
        integer      bi;
        begin
            c = crc_in ^ {data_in, 8'h00};
            for (bi = 0; bi < 8; bi = bi + 1) begin
                if (c[15]) begin
                    c = {c[14:0], 1'b0} ^ CRC16_POLY;
                end else begin
                    c = {c[14:0], 1'b0};
                end
            end
            crc16_byte = c;
        end
    endfunction

    function [15:0] crc16_compute_32;
        input [31:0] d;
        reg [15:0] c;
        begin
            c = CRC16_INIT;
            c = crc16_byte(c, d[31:24]);
            c = crc16_byte(c, d[23:16]);
            c = crc16_byte(c, d[15:8]);
            c = crc16_byte(c, d[7:0]);
            crc16_compute_32 = c;
        end
    endfunction

    function [15:0] crc16_compute_64;
        input [63:0] d;
        reg [15:0] c;
        begin
            c = crc16_compute_32(d[63:32]);
            c = crc16_byte(c, d[31:24]);
            c = crc16_byte(c, d[23:16]);
            c = crc16_byte(c, d[15:8]);
            c = crc16_byte(c, d[7:0]);
            crc16_compute_64 = c;
        end
    endfunction

    // Safe absolute value for signed 16-bit Q1.15
    function signed [15:0] abs_q15;
        input signed [15:0] v;
        begin
            if (v == -16'sd32768) begin
                abs_q15 = 16'sd32767;
            end else if (v[15]) begin
                abs_q15 = -v;
            end else begin
                abs_q15 = v;
            end
        end
    endfunction

    // Gray-coded 2-bit axis mapper (for 16-QAM)
    function signed [15:0] qam16_axis_map;
        input [1:0] bits;
        begin
            case (bits)
                2'b00: qam16_axis_map =  QAM16_L3;
                2'b01: qam16_axis_map =  QAM16_L1;
                2'b11: qam16_axis_map = -QAM16_L1;
                default: qam16_axis_map = -QAM16_L3;
            endcase
        end
    endfunction

    // Gray-coded 2-bit axis hard-decision demapper (for 16-QAM)
    function [1:0] qam16_axis_demap;
        input signed [15:0] val;
        reg signed [15:0] aval;
        begin
            aval = abs_q15(val);
            qam16_axis_demap = {val[15], (aval < QAM16_TH)};
        end
    endfunction

    // MMIO Registers
    reg        ctrl_irq_en;
    reg        ctrl_mod_mode;     // 0 = QPSK (32b), 1 = 16-QAM (64b)
    reg        ctrl_dma_en;
    reg        ctrl_loopback_en;
    reg        ctrl_corrupt_en;

    reg [3:0]  cap_id_reg;
    reg [15:0] epoch_reg;
    reg [31:0] dma_base_reg;
    reg [31:0] tx_payload_lo;
    reg [31:0] tx_payload_hi;
    reg [15:0] corrupt_mask_reg;

    // Atomic snapshots latched on start
    reg [3:0]  cap_id_snap;
    reg [15:0] epoch_snap;
    reg [31:0] dma_base_snap;
    reg        mod_mode_snap;
    reg        dma_en_snap;
    reg        corrupt_en_snap;
    reg [15:0] corrupt_mask_snap;

    // Status & Results
    reg        done_sticky;
    reg        dma_done_sticky;
    reg        dma_err_sticky;
    reg        crc_match_r;
    reg        crc_err_r;
    reg [31:0] rx_payload_lo;
    reg [31:0] rx_payload_hi;
    reg [15:0] tx_crc16_r;
    reg [15:0] rx_crc16_r;
    reg [15:0] tx_sym0_re_r;
    reg [15:0] rx_sym0_re_r;

    // FSM & Datapath Buffers
    reg [3:0]  fsm_state;
    reg [3:0]  dma_idx;

    reg [255:0] tx_re_flat;
    reg [255:0] tx_im_flat;
    reg [255:0] rx_re_flat;
    reg [255:0] rx_im_flat;
    reg [16*INT_W-1:0] fft_in_hp_re_flat;
    reg [16*INT_W-1:0] fft_in_hp_im_flat;

    // FFT16 Instance Control
    reg         fft_start;
    reg         fft_inv_mode;
    reg         fft_use_hp_in;
    wire [255:0] fft_out_re_flat;
    wire [255:0] fft_out_im_flat;
    wire [16*INT_W-1:0] fft_out_hp_re_flat;
    wire [16*INT_W-1:0] fft_out_hp_im_flat;
    wire        fft_busy;
    wire        fft_done;

    fmx_b200_fft16 #(
        .GUARD_BITS (GUARD_BITS),
        .INT_W      (INT_W)
    ) u_fft16 (
        .clk            (clk),
        .rst_n          (rst_n),
        .start          (fft_start),
        .inv_mode       (fft_inv_mode),
        .use_hp_in      (fft_use_hp_in),
        .in_re_flat     (tx_re_flat),
        .in_im_flat     (tx_im_flat),
        .in_hp_re_flat  (fft_in_hp_re_flat),
        .in_hp_im_flat  (fft_in_hp_im_flat),
        .out_re_flat    (fft_out_re_flat),
        .out_im_flat    (fft_out_im_flat),
        .out_hp_re_flat (fft_out_hp_re_flat),
        .out_hp_im_flat (fft_out_hp_im_flat),
        .busy           (fft_busy),
        .done           (fft_done)
    );

    wire fsm_busy = (fsm_state != FSM_IDLE);
    assign bb_irq = ctrl_irq_en && (done_sticky || dma_done_sticky);

    // Combinational mapper outputs (from tx_payload_{hi,lo} and mod_mode_snap)
    reg [255:0] map_re_comb;
    reg [255:0] map_im_comb;
    integer sc;
    reg [3:0] sym_nibble;
    reg [1:0] sym_pair;

    always @(*) begin
        map_re_comb = 256'd0;
        map_im_comb = 256'd0;
        sym_nibble  = 4'd0;
        sym_pair    = 2'd0;
        for (sc = 0; sc < 16; sc = sc + 1) begin
            if (mod_mode_snap) begin
                // 16-QAM: 4 bits per subcarrier = 64 bits
                if (sc < 8) begin
                    sym_nibble = tx_payload_lo[sc*4 +: 4];
                end else begin
                    sym_nibble = tx_payload_hi[(sc-8)*4 +: 4];
                end
                map_re_comb[sc*16 +: 16] = qam16_axis_map(sym_nibble[3:2]);
                map_im_comb[sc*16 +: 16] = qam16_axis_map(sym_nibble[1:0]);
            end else begin
                // QPSK: 2 bits per subcarrier = 32 bits
                sym_pair = tx_payload_lo[sc*2 +: 2];
                map_re_comb[sc*16 +: 16] = sym_pair[1] ? (-QPSK_AMP) : QPSK_AMP;
                map_im_comb[sc*16 +: 16] = sym_pair[0] ? (-QPSK_AMP) : QPSK_AMP;
            end
        end
    end

    // Combinational demapper outputs (from rx_re_flat, rx_im_flat)
    reg [31:0] demap_lo_comb;
    reg [31:0] demap_hi_comb;
    reg [15:0] rx_crc_comb;
    reg [1:0]  d_i_bits;
    reg [1:0]  d_q_bits;
    reg signed [15:0] d_re;
    reg signed [15:0] d_im;

    always @(*) begin
        demap_lo_comb = 32'd0;
        demap_hi_comb = 32'd0;
        d_i_bits      = 2'd0;
        d_q_bits      = 2'd0;
        d_re          = 16'sd0;
        d_im          = 16'sd0;
        for (sc = 0; sc < 16; sc = sc + 1) begin
            d_re = $signed(rx_re_flat[sc*16 +: 16]);
            d_im = $signed(rx_im_flat[sc*16 +: 16]);
            if (mod_mode_snap) begin
                d_i_bits = qam16_axis_demap(d_re);
                d_q_bits = qam16_axis_demap(d_im);
                if (sc < 8) begin
                    demap_lo_comb[sc*4 +: 4] = {d_i_bits, d_q_bits};
                end else begin
                    demap_hi_comb[(sc-8)*4 +: 4] = {d_i_bits, d_q_bits};
                end
            end else begin
                demap_lo_comb[sc*2 +: 2] = {d_re[15], d_im[15]};
            end
        end
        if (mod_mode_snap) begin
            rx_crc_comb = crc16_compute_64({demap_hi_comb, demap_lo_comb});
        end else begin
            rx_crc_comb = crc16_compute_32(demap_lo_comb);
        end
    end

    // Keep unused warning quiet for fft_busy
    wire _unused_fft_busy = fft_busy;

    // Main Sequential Logic (AXI4-Lite + Transceiver FSM + Cap-NoC DMA Master)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_hold_v    <= 1'b0;
            aw_hold_addr <= 6'd0;
            w_hold_v     <= 1'b0;
            w_hold_data  <= 32'd0;
            s_axi_bvalid <= 1'b0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;

            ctrl_irq_en      <= 1'b0;
            ctrl_mod_mode    <= 1'b0;
            ctrl_dma_en      <= 1'b0;
            ctrl_loopback_en <= 1'b1;
            ctrl_corrupt_en  <= 1'b0;

            cap_id_reg       <= 4'd0;
            epoch_reg        <= 16'd1;
            dma_base_reg     <= 32'd0;
            tx_payload_lo    <= 32'd0;
            tx_payload_hi    <= 32'd0;
            corrupt_mask_reg <= 16'h4000;

            cap_id_snap       <= 4'd0;
            epoch_snap        <= 16'd1;
            dma_base_snap     <= 32'd0;
            mod_mode_snap     <= 1'b0;
            dma_en_snap       <= 1'b0;
            corrupt_en_snap   <= 1'b0;
            corrupt_mask_snap <= 16'd0;

            done_sticky     <= 1'b0;
            dma_done_sticky <= 1'b0;
            dma_err_sticky  <= 1'b0;
            crc_match_r     <= 1'b0;
            crc_err_r       <= 1'b0;
            rx_payload_lo   <= 32'd0;
            rx_payload_hi   <= 32'd0;
            tx_crc16_r      <= 16'd0;
            rx_crc16_r      <= 16'd0;
            tx_sym0_re_r    <= 16'd0;
            rx_sym0_re_r    <= 16'd0;

            fsm_state         <= FSM_IDLE;
            dma_idx           <= 4'd0;
            tx_re_flat        <= 256'd0;
            tx_im_flat        <= 256'd0;
            rx_re_flat        <= 256'd0;
            rx_im_flat        <= 256'd0;
            fft_in_hp_re_flat <= {(16*INT_W){1'b0}};
            fft_in_hp_im_flat <= {(16*INT_W){1'b0}};

            fft_start     <= 1'b0;
            fft_inv_mode  <= 1'b0;
            fft_use_hp_in <= 1'b0;

            dma_req_valid  <= 1'b0;
            dma_req_we     <= 1'b0;
            dma_req_cap_id <= 4'd0;
            dma_req_epoch  <= 16'd0;
            dma_req_addr   <= 32'd0;
            dma_req_wdata  <= 32'd0;
        end else begin
            // Default single-cycle pulse deassertion
            fft_start <= 1'b0;

            // -----------------------------------------------------------------
            // Transceiver & Cap-NoC DMA FSM
            // -----------------------------------------------------------------
            case (fsm_state)
                FSM_IDLE: begin
                    dma_req_valid <= 1'b0;
                end

                FSM_MAP_TX: begin
                    // Latch mapped Q1.15 subcarriers & compute TX CRC-16
                    tx_re_flat   <= map_re_comb;
                    tx_im_flat   <= map_im_comb;
                    tx_sym0_re_r <= map_re_comb[15:0];
                    if (mod_mode_snap) begin
                        tx_crc16_r <= crc16_compute_64({tx_payload_hi, tx_payload_lo});
                    end else begin
                        tx_crc16_r <= crc16_compute_32(tx_payload_lo);
                    end
                    // Kick off 16-pt IFFT (inv_mode = 1, 1/16 scaling)
                    fft_inv_mode  <= 1'b1;
                    fft_use_hp_in <= 1'b0;
                    fft_start     <= 1'b1;
                    fsm_state     <= FSM_IFFT_WAIT;
                end

                FSM_IFFT_WAIT: begin
                    if (fft_done) begin
                        // Loopback IFFT output directly into FFT input (with optional fault injection)
                        fft_in_hp_re_flat <= fft_out_hp_re_flat;
                        fft_in_hp_im_flat <= fft_out_hp_im_flat;
                        if (corrupt_en_snap) begin
                            // XOR corrupt_mask into the Q1.15-aligned bits of subcarrier 0 real
                            fft_in_hp_re_flat[GUARD_BITS +: 16] <=
                                fft_out_hp_re_flat[GUARD_BITS +: 16] ^ corrupt_mask_snap;
                        end
                        fsm_state <= FSM_FFT_START;
                    end
                end

                FSM_FFT_START: begin
                    // Kick off 16-pt FFT (inv_mode = 0)
                    fft_inv_mode  <= 1'b0;
                    fft_use_hp_in <= 1'b1;
                    fft_start     <= 1'b1;
                    fsm_state     <= FSM_FFT_WAIT;
                end

                FSM_FFT_WAIT: begin
                    if (fft_done) begin
                        rx_re_flat   <= fft_out_re_flat;
                        rx_im_flat   <= fft_out_im_flat;
                        rx_sym0_re_r <= fft_out_re_flat[15:0];
                        fsm_state    <= FSM_DEMAP_RX;
                    end
                end

                FSM_DEMAP_RX: begin
                    rx_payload_lo <= demap_lo_comb;
                    rx_payload_hi <= demap_hi_comb;
                    rx_crc16_r    <= rx_crc_comb;
                    crc_match_r   <= (rx_crc_comb == tx_crc16_r);
                    crc_err_r     <= (rx_crc_comb != tx_crc16_r);
                    if (dma_en_snap) begin
                        dma_idx   <= 4'd0;
                        fsm_state <= FSM_DMA_REQ;
                    end else begin
                        fsm_state <= FSM_DONE;
                    end
                end

                FSM_DMA_REQ: begin
                    // Issue 32-bit symbol {I[15:0], Q[15:0]} over Cap-NoC with atomic snapshot
                    dma_req_valid  <= 1'b1;
                    dma_req_we     <= 1'b1;
                    dma_req_cap_id <= cap_id_snap;
                    dma_req_epoch  <= epoch_snap;
                    dma_req_addr   <= dma_base_snap + {26'd0, dma_idx, 2'b00};
                    dma_req_wdata  <= {rx_re_flat[dma_idx*16 +: 16], rx_im_flat[dma_idx*16 +: 16]};
                    if (dma_req_valid && dma_req_ready) begin
                        dma_req_valid <= 1'b0;
                        fsm_state     <= FSM_DMA_WAIT;
                    end
                end

                FSM_DMA_WAIT: begin
                    if (dma_resp_valid) begin
                        if (dma_resp_err) begin
                            dma_err_sticky <= 1'b1;
                        end
                        if (dma_idx == 4'd15) begin
                            dma_done_sticky <= 1'b1;
                            fsm_state       <= FSM_DONE;
                        end else begin
                            dma_idx   <= dma_idx + 4'd1;
                            fsm_state <= FSM_DMA_REQ;
                        end
                    end
                end

                FSM_DONE: begin
                    done_sticky <= 1'b1;
                    fsm_state   <= FSM_IDLE;
                end

                default: begin
                    fsm_state <= FSM_IDLE;
                end
            endcase

            // -----------------------------------------------------------------
            // AXI4-Lite Write Response & Channel Latching
            // -----------------------------------------------------------------
            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end
            if (aw_fire) begin
                aw_hold_v    <= 1'b1;
                aw_hold_addr <= s_axi_awaddr[7:2];
            end
            if (w_fire) begin
                w_hold_v    <= 1'b1;
                w_hold_data <= s_axi_wdata;
            end

            if (wr_do) begin
                aw_hold_v    <= 1'b0;
                w_hold_v     <= 1'b0;
                s_axi_bvalid <= 1'b1;

                case (wr_addr)
                    REG_CTRL: begin
                        ctrl_irq_en      <= wr_data[0];
                        ctrl_mod_mode    <= wr_data[1];
                        ctrl_dma_en      <= wr_data[3];
                        ctrl_loopback_en <= wr_data[4];
                        ctrl_corrupt_en  <= wr_data[5];
                        if (wr_data[6]) begin
                            // Soft reset
                            fsm_state       <= FSM_IDLE;
                            dma_req_valid   <= 1'b0;
                            done_sticky     <= 1'b0;
                            dma_done_sticky <= 1'b0;
                            dma_err_sticky  <= 1'b0;
                            crc_match_r     <= 1'b0;
                            crc_err_r       <= 1'b0;
                        end else if (wr_data[2] && (fsm_state == FSM_IDLE)) begin
                            // Atomic snapshot of capability & control fields on start
                            cap_id_snap       <= cap_id_reg;
                            epoch_snap        <= epoch_reg;
                            dma_base_snap     <= dma_base_reg;
                            mod_mode_snap     <= wr_data[1];
                            dma_en_snap       <= wr_data[3];
                            corrupt_en_snap   <= wr_data[5];
                            corrupt_mask_snap <= corrupt_mask_reg;
                            done_sticky       <= 1'b0;
                            dma_done_sticky   <= 1'b0;
                            dma_err_sticky    <= 1'b0;
                            crc_match_r       <= 1'b0;
                            crc_err_r         <= 1'b0;
                            fsm_state         <= FSM_MAP_TX;
                        end
                    end
                    REG_STATUS: begin
                        if (wr_data[0]) done_sticky     <= 1'b0;
                        if (wr_data[4]) dma_done_sticky <= 1'b0;
                    end
                    REG_CAP_CFG: begin
                        cap_id_reg <= wr_data[3:0];
                        epoch_reg  <= wr_data[31:16];
                    end
                    REG_DMA_BASE: begin
                        dma_base_reg <= wr_data;
                    end
                    REG_TX_PAYLOAD_LO: begin
                        tx_payload_lo <= wr_data;
                    end
                    REG_TX_PAYLOAD_HI: begin
                        tx_payload_hi <= wr_data;
                    end
                    REG_CORRUPT_MASK: begin
                        corrupt_mask_reg <= wr_data[15:0];
                    end
                    default: begin end
                endcase
            end

            // -----------------------------------------------------------------
            // AXI4-Lite Read Channel
            // -----------------------------------------------------------------
            if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
            if (ar_fire) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr[7:2])
                    REG_CTRL:          s_axi_rdata <= {26'd0, ctrl_corrupt_en, ctrl_loopback_en,
                                                       ctrl_dma_en, 1'b0, ctrl_mod_mode, ctrl_irq_en};
                    REG_STATUS:        s_axi_rdata <= {22'd0, fsm_state, dma_err_sticky,
                                                       dma_done_sticky, crc_err_r, crc_match_r,
                                                       fsm_busy, done_sticky};
                    REG_VERSION:       s_axi_rdata <= B200_VERSION;
                    REG_CAP_CFG:       s_axi_rdata <= {epoch_reg, 12'd0, cap_id_reg};
                    REG_DMA_BASE:      s_axi_rdata <= dma_base_reg;
                    REG_TX_PAYLOAD_LO: s_axi_rdata <= tx_payload_lo;
                    REG_TX_PAYLOAD_HI: s_axi_rdata <= tx_payload_hi;
                    REG_RX_PAYLOAD_LO: s_axi_rdata <= rx_payload_lo;
                    REG_RX_PAYLOAD_HI: s_axi_rdata <= rx_payload_hi;
                    REG_CRC_STATUS:    s_axi_rdata <= {rx_crc16_r, tx_crc16_r};
                    REG_CORRUPT_MASK:  s_axi_rdata <= {16'd0, corrupt_mask_reg};
                    REG_FFT_ERR_INFO:  s_axi_rdata <= {tx_sym0_re_r, rx_sym0_re_r};
                    default:           s_axi_rdata <= 32'd0;
                endcase
            end
        end
    end
endmodule
