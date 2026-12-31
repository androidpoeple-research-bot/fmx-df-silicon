// FMX-BB v2: Synthesizable Verilog-2005 Wireless Communication Baseband Accelerator
// AXI4-Lite Slave MMIO Peripheral + 5th Clock Domain (clk_rf_iq) + 8KB Ping-Pong FFT SRAM
// + Autonomous Streaming DMA for FMX-Pro / FMX-DF SoC v2
//
// Integrates 4 core OFDM / 4G-LTE / 5G-NR / Wi-Fi style baseband engines:
//   1. Q1.15 Complex Radix-2 FFT Butterfly Engine (2-stage pipelined MAC + round/sat)
//   2. 8-Tap Signed Q1.15 FIR Channel Equalizer & Pulse-Shaping Filter
//   3. IEEE 802.3 CRC-32 Engine (0xEDB88320 reflected) + 15-bit LFSR Scrambler
//   4. QPSK / 16-QAM Soft-Decision LLR Demapper (4x8-bit signed LLRs)
//
// v2 Additions:
//   - 5th clock domain (clk_rf_iq, rst_rf_n) with dual-clock Gray-pointer async I/Q FIFOs
//     (default IQ_FIFO_AW=10 -> 1024 x 32b = 4 KB each for RX and TX)
//   - 8 KB Ping-Pong FFT SRAM (2 x 1024 x 32b synchronous 1RW banks, zero async reset)
//   - Autonomous Streaming DMA master (RX Gray FIFO -> Ping-Pong SRAM -> Batch FFT -> DMA WB)
//     eliminating per-butterfly CPU MMIO polling
//
// Register Map (word-aligned addr[7:2], canonical base 0x5008_0000):
//   0x00 CTRL         (R/W) [0]=irq_en [1]=fft_start(W1S) [2]=crc_init(W1S)
//                           [3]=scr_init(W1S) [4]=fir_clear(W1S) [5]=mod_mode
//                           [6]=demap_start(W1S) [7]=scr_step_on_crc
//   0x04 STATUS       (R/W1C) [0]=fft_done [1]=fir_done [2]=demap_done
//                             [3]=crc_done [4]=fft_busy
//   0x10 FFT_A        (R/W) {A_re[15:0], A_im[15:0]} (signed Q1.15)
//   0x14 FFT_B        (R/W) {B_re[15:0], B_im[15:0]} (signed Q1.15)
//   0x18 FFT_W        (R/W) {W_re[15:0], W_im[15:0]} (signed Q1.15, also batch FFT twiddle)
//   0x1C FFT_Y0       (R)   {Y0_re[15:0], Y0_im[15:0]} (signed Q1.15)
//   0x20 FFT_Y1       (R)   {Y1_re[15:0], Y1_im[15:0]} (signed Q1.15)
//   0x24 FIR_IN       (W: push sample[15:0] & compute; R: sign-extended last sample)
//   0x28 FIR_OUT      (R)   sign-extended Q1.15 filter output
//   0x2C FIR_COEFF_01 (R/W) {h1[15:0], h0[15:0]}
//   0x30 FIR_COEFF_23 (R/W) {h3[15:0], h2[15:0]}
//   0x34 FIR_COEFF_45 (R/W) {h5[15:0], h4[15:0]}
//   0x38 FIR_COEFF_67 (R/W) {h7[15:0], h6[15:0]}
//   0x3C CRC_DATA     (W: feed byte[7:0]; R: raw crc_reg)
//   0x40 CRC_OUT      (R)   finalized IEEE 802.3 CRC-32 (~crc_reg)
//   0x44 SCR_DATA     (W: step 15-bit LFSR 8 bits & XOR; R: {1'b0, lfsr, 8'd0, out})
//   0x48 SCR_SEED     (R/W) [14:0] 15-bit LFSR seed (default 15'h4A95)
//   0x4C DEMAP_IQ     (R/W) {I[15:0], Q[15:0]} (signed Q1.15)
//   0x50 DEMAP_LLR    (R)   {llr3[7:0], llr2[7:0], llr1[7:0], llr0[7:0]}
//   0x54 VERSION      (R)   32'hFB02_0001
//   0x58 DMA_BASE     (R/W) 32-bit DMA writeback base address
//   0x5C DMA_LEN      (R/W) [11:0] frame length in 32-bit I/Q words (default 8)
//   0x60 DMA_CTRL     (R/W) [0]=dma_en [1]=dma_start(W1S) [2]=pingpong_en
//                           [3]=tx_push_en [4]=dma_irq_en [5]=dma_soft_rst(W1S)
//   0x64 DMA_STATUS   (R/W1C) [0]=dma_done(W1C) [1]=dma_busy(R) [2]=active_bank(R)
//                             [3]=rx_fifo_empty(R) [4]=tx_fifo_full(R)
//                             [5]=fft_frame_done(W1C) [9:6]=dma_state(R)
//                             [21:10]=dma_words_done[11:0](R)
// Synthesizable Verilog-2005 RTL

// -----------------------------------------------------------------------------
// Dual-Clock Asynchronous Gray-Pointer FIFO (Zero async reset on data array)
// -----------------------------------------------------------------------------
module fmx_async_gray_fifo #(
    parameter DATA_W     = 32,
    parameter DEPTH_LOG2 = 10
) (
    input  wire              wr_clk,
    input  wire              wr_rst_n,
    input  wire              wr_en,
    input  wire [DATA_W-1:0] wr_data,
    output wire              wr_full,
    input  wire              rd_clk,
    input  wire              rd_rst_n,
    input  wire              rd_en,
    output reg  [DATA_W-1:0] rd_data,
    output wire              rd_empty
);
    localparam PTR_W = DEPTH_LOG2 + 1;
    localparam DEPTH = (1 << DEPTH_LOG2);

    // Data array intentionally has NO async reset for clean SRAM/BRAM inference
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    reg [PTR_W-1:0] wr_bin, wr_gray;
    reg [PTR_W-1:0] rd_bin, rd_gray;

    // 2-FF Gray pointer synchronizers across clock domains
    reg [PTR_W-1:0] rd_gray_sync1, rd_gray_sync2;
    reg [PTR_W-1:0] wr_gray_sync1, wr_gray_sync2;

    function [PTR_W-1:0] bin2gray;
        input [PTR_W-1:0] b;
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    function [PTR_W-1:0] gray2bin;
        input [PTR_W-1:0] g;
        integer idx;
        begin
            gray2bin[PTR_W-1] = g[PTR_W-1];
            for (idx = PTR_W - 2; idx >= 0; idx = idx - 1) begin
                gray2bin[idx] = gray2bin[idx + 1] ^ g[idx];
            end
        end
    endfunction

    wire [PTR_W-1:0] wr_bin_next  = wr_bin + {{(PTR_W-1){1'b0}}, 1'b1};
    wire [PTR_W-1:0] wr_gray_next = bin2gray(wr_bin_next);
    wire [PTR_W-1:0] rd_bin_next  = rd_bin + {{(PTR_W-1){1'b0}}, 1'b1};
    wire [PTR_W-1:0] rd_gray_next = bin2gray(rd_bin_next);

    // Full when MSB and MSB-1 are inverted and remaining Gray bits match
    assign wr_full  = (wr_gray == {~rd_gray_sync2[PTR_W-1:PTR_W-2], rd_gray_sync2[PTR_W-3:0]});
    // Empty when synchronized write Gray pointer equals local read Gray pointer
    assign rd_empty = (rd_gray == wr_gray_sync2);

    wire wr_fire = wr_en && !wr_full;
    wire rd_fire = rd_en && !rd_empty;

    // Tie off helper gray2bin output cleanly for lint compatibility (usable by CDC monitors)
    wire [PTR_W-1:0] _unused_wr_sync_bin = gray2bin(wr_gray_sync2);
    wire [PTR_W-1:0] _unused_rd_sync_bin = gray2bin(rd_gray_sync2);
    wire _unused_gray_ok = &{1'b0, _unused_wr_sync_bin, _unused_rd_sync_bin};

    // Write clock domain
    always @(posedge wr_clk) begin
        if (wr_fire) begin
            mem[wr_bin[DEPTH_LOG2-1:0]] <= wr_data;
        end
    end

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin        <= {PTR_W{1'b0}};
            wr_gray       <= {PTR_W{1'b0}};
            rd_gray_sync1 <= {PTR_W{1'b0}};
            rd_gray_sync2 <= {PTR_W{1'b0}};
        end else begin
            rd_gray_sync1 <= rd_gray;
            rd_gray_sync2 <= rd_gray_sync1;
            if (wr_fire) begin
                wr_bin  <= wr_bin_next;
                wr_gray <= wr_gray_next;
            end
        end
    end

    // Read clock domain (synchronous read data register)
    always @(posedge rd_clk) begin
        if (rd_fire) begin
            rd_data <= mem[rd_bin[DEPTH_LOG2-1:0]];
        end
    end

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin        <= {PTR_W{1'b0}};
            rd_gray       <= {PTR_W{1'b0}};
            wr_gray_sync1 <= {PTR_W{1'b0}};
            wr_gray_sync2 <= {PTR_W{1'b0}};
        end else begin
            wr_gray_sync1 <= wr_gray;
            wr_gray_sync2 <= wr_gray_sync1;
            if (rd_fire) begin
                rd_bin  <= rd_bin_next;
                rd_gray <= rd_gray_next;
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// FMX-BB v2 Top-Level Baseband Accelerator
// -----------------------------------------------------------------------------
module fmx_bb_modem #(
    parameter IQ_FIFO_AW = 10, // Default 1024 x 32b = 4 KB per RX/TX async FIFO
    parameter SRAM_AW    = 10  // Default 2 x 1024 x 32b = 8 KB ping-pong FFT SRAM
) (
    input  wire        clk,
    input  wire        rst_n,
    // 5th Clock Domain: RF / ADC / DAC I/Q Stream Interface
    input  wire        clk_rf_iq,
    input  wire        rst_rf_n,
    input  wire        rf_rx_valid,
    output wire        rf_rx_ready,
    input  wire [31:0] rf_rx_iq,
    output wire        rf_tx_valid,
    input  wire        rf_tx_ready,
    output wire [31:0] rf_tx_iq,
    // AXI4-Lite Slave Interface (canonical base 0x5008_0000)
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
    // Streaming DMA Master Interface (Ping-Pong FFT SRAM <-> Main Memory)
    output reg         bb_dma_req_valid,
    input  wire        bb_dma_req_ready,
    output reg         bb_dma_req_we,
    output reg  [31:0] bb_dma_req_addr,
    output reg  [31:0] bb_dma_req_wdata,
    input  wire        bb_dma_resp_valid,
    input  wire [31:0] bb_dma_resp_rdata,
    // Baseband Interrupt Output
    output wire        bb_irq
);
    // Word-aligned register offsets (addr[7:2])
    localparam [5:0] REG_CTRL         = 6'h00; // 0x00
    localparam [5:0] REG_STATUS       = 6'h01; // 0x04
    localparam [5:0] REG_FFT_A        = 6'h04; // 0x10
    localparam [5:0] REG_FFT_B        = 6'h05; // 0x14
    localparam [5:0] REG_FFT_W        = 6'h06; // 0x18
    localparam [5:0] REG_FFT_Y0       = 6'h07; // 0x1C
    localparam [5:0] REG_FFT_Y1       = 6'h08; // 0x20
    localparam [5:0] REG_FIR_IN       = 6'h09; // 0x24
    localparam [5:0] REG_FIR_OUT      = 6'h0A; // 0x28
    localparam [5:0] REG_FIR_COEFF_01 = 6'h0B; // 0x2C
    localparam [5:0] REG_FIR_COEFF_23 = 6'h0C; // 0x30
    localparam [5:0] REG_FIR_COEFF_45 = 6'h0D; // 0x34
    localparam [5:0] REG_FIR_COEFF_67 = 6'h0E; // 0x38
    localparam [5:0] REG_CRC_DATA     = 6'h0F; // 0x3C
    localparam [5:0] REG_CRC_OUT      = 6'h10; // 0x40
    localparam [5:0] REG_SCR_DATA     = 6'h11; // 0x44
    localparam [5:0] REG_SCR_SEED     = 6'h12; // 0x48
    localparam [5:0] REG_DEMAP_IQ     = 6'h13; // 0x4C
    localparam [5:0] REG_DEMAP_LLR    = 6'h14; // 0x50
    localparam [5:0] REG_VERSION      = 6'h15; // 0x54
    localparam [5:0] REG_DMA_BASE     = 6'h16; // 0x58
    localparam [5:0] REG_DMA_LEN      = 6'h17; // 0x5C
    localparam [5:0] REG_DMA_CTRL     = 6'h18; // 0x60
    localparam [5:0] REG_DMA_STATUS   = 6'h19; // 0x64

    localparam [31:0] BB_VERSION       = 32'hFB02_0001;
    localparam [31:0] CRC32_POLY_REF   = 32'hEDB8_8320;
    localparam [14:0] DEFAULT_SCR_SEED = 15'h4A95;
    localparam signed [15:0] QAM16_THRESH = 16'sd16384; // 0.5 in Q1.15
    localparam SRAM_DEPTH              = (1 << SRAM_AW);
    localparam [11:0] SRAM_DEPTH_12    = SRAM_DEPTH;

    // Autonomous Streaming DMA FSM states
    localparam [3:0] DMA_IDLE      = 4'd0;
    localparam [3:0] DMA_FILL      = 4'd1;
    localparam [3:0] DMA_FFT_RD_A  = 4'd2;
    localparam [3:0] DMA_FFT_RD_B  = 4'd3;
    localparam [3:0] DMA_FFT_EXEC  = 4'd4;
    localparam [3:0] DMA_FFT_WR_Y0 = 4'd5;
    localparam [3:0] DMA_FFT_WR_Y1 = 4'd6;
    localparam [3:0] DMA_WB_RD     = 4'd7;
    localparam [3:0] DMA_WB_REQ    = 4'd8;

    // AXI4-Lite constant OKAY responses
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // Tie off unused upper address / protection / strobe / DMA response bits for clean linting
    wire _unused_ok = &{1'b0,
        s_axi_awaddr[31:8], s_axi_awaddr[1:0],
        s_axi_araddr[31:8], s_axi_araddr[1:0],
        s_axi_awprot, s_axi_arprot, s_axi_wstrb,
        bb_dma_resp_valid, bb_dma_resp_rdata};

    // AXI4-Lite write latching (accept AW and W independently)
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

    // Helper functions: signed saturation to Q1.15 and 8-bit LLR
    function signed [15:0] sat16;
        input signed [35:0] val;
        begin
            if (val > 36'sd32767) begin
                sat16 = 16'sd32767;
            end else if (val < -36'sd32768) begin
                sat16 = -16'sd32768;
            end else begin
                sat16 = val[15:0];
            end
        end
    endfunction

    function signed [7:0] sat8;
        input signed [15:0] val;
        begin
            if (val > 16'sd127) begin
                sat8 = 8'sd127;
            end else if (val < -16'sd128) begin
                sat8 = -16'sd128;
            end else begin
                sat8 = val[7:0];
            end
        end
    endfunction

    // IEEE 802.3 CRC-32 byte update (reflected polynomial 0xEDB88320)
    function [31:0] crc32_byte;
        input [31:0] crc_in;
        input [7:0]  data_in;
        reg   [31:0] c;
        integer      i;
        begin
            c = crc_in ^ {24'd0, data_in};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[0]) begin
                    c = (c >> 1) ^ CRC32_POLY_REF;
                end else begin
                    c = (c >> 1);
                end
            end
            crc32_byte = c;
        end
    endfunction

    // 15-bit LFSR Scrambler byte step (DVB/telecom polynomial x^15 + x^14 + 1)
    function [22:0] scr_step_byte;
        input [14:0] lfsr_in;
        input [7:0]  data_in;
        reg   [14:0] l;
        reg   [7:0]  mask;
        reg          fb;
        integer      i;
        begin
            l    = lfsr_in;
            mask = 8'd0;
            for (i = 0; i < 8; i = i + 1) begin
                fb      = l[1] ^ l[0];
                l       = {fb, l[14:1]};
                mask[i] = fb;
            end
            scr_step_byte = {l, data_in ^ mask};
        end
    endfunction

    // -------------------------------------------------------------------------
    // 5th Clock Domain: RX / TX Async Gray-Pointer I/Q FIFOs (4 KB each default)
    // -------------------------------------------------------------------------
    wire        rx_fifo_full;
    wire        rx_fifo_empty;
    wire        rx_fifo_rd_en;
    wire [31:0] rx_fifo_rd_data;

    wire        tx_fifo_full;
    wire        tx_fifo_empty;
    wire        tx_fifo_wr_en;
    wire [31:0] tx_fifo_wr_data;
    wire        tx_fifo_rd_en;
    wire [31:0] tx_fifo_rd_data;

    assign rf_rx_ready = !rx_fifo_full;

    fmx_async_gray_fifo #(
        .DATA_W     (32),
        .DEPTH_LOG2 (IQ_FIFO_AW)
    ) u_rx_iq_fifo (
        .wr_clk   (clk_rf_iq),
        .wr_rst_n (rst_rf_n),
        .wr_en    (rf_rx_valid),
        .wr_data  (rf_rx_iq),
        .wr_full  (rx_fifo_full),
        .rd_clk   (clk),
        .rd_rst_n (rst_n),
        .rd_en    (rx_fifo_rd_en),
        .rd_data  (rx_fifo_rd_data),
        .rd_empty (rx_fifo_empty)
    );

    fmx_async_gray_fifo #(
        .DATA_W     (32),
        .DEPTH_LOG2 (IQ_FIFO_AW)
    ) u_tx_iq_fifo (
        .wr_clk   (clk),
        .wr_rst_n (rst_n),
        .wr_en    (tx_fifo_wr_en),
        .wr_data  (tx_fifo_wr_data),
        .wr_full  (tx_fifo_full),
        .rd_clk   (clk_rf_iq),
        .rd_rst_n (rst_rf_n),
        .rd_en    (tx_fifo_rd_en),
        .rd_data  (tx_fifo_rd_data),
        .rd_empty (tx_fifo_empty)
    );

    // RF TX output skid register (adapts 1-cycle synchronous FIFO read to ready/valid)
    reg        tx_rd_pending;
    reg        tx_out_valid_r;
    reg [31:0] tx_out_data_r;

    assign tx_fifo_rd_en = !tx_fifo_empty && !tx_rd_pending;
    assign rf_tx_valid   = tx_out_valid_r;
    assign rf_tx_iq      = tx_out_data_r;

    always @(posedge clk_rf_iq or negedge rst_rf_n) begin
        if (!rst_rf_n) begin
            tx_rd_pending  <= 1'b0;
            tx_out_valid_r <= 1'b0;
            tx_out_data_r  <= 32'd0;
        end else begin
            if (tx_out_valid_r && rf_tx_ready) begin
                if (tx_rd_pending) begin
                    tx_out_data_r  <= tx_fifo_rd_data;
                    tx_out_valid_r <= 1'b1;
                    tx_rd_pending  <= 1'b0;
                end else begin
                    tx_out_valid_r <= 1'b0;
                end
            end else if (!tx_out_valid_r && tx_rd_pending) begin
                tx_out_data_r  <= tx_fifo_rd_data;
                tx_out_valid_r <= 1'b1;
                tx_rd_pending  <= 1'b0;
            end

            if (tx_fifo_rd_en) begin
                tx_rd_pending <= 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 8 KB Ping-Pong FFT SRAM (2 x 1024 x 32b synchronous 1RW, zero async reset)
    // -------------------------------------------------------------------------
    reg [31:0] fft_sram_b0 [0:SRAM_DEPTH-1];
    reg [31:0] fft_sram_b1 [0:SRAM_DEPTH-1];
    reg [31:0] sram_b0_rdata;
    reg [31:0] sram_b1_rdata;

    reg        sram_b0_we;
    reg [SRAM_AW-1:0] sram_b0_addr;
    reg [31:0] sram_b0_wdata;
    reg        sram_b1_we;
    reg [SRAM_AW-1:0] sram_b1_addr;
    reg [31:0] sram_b1_wdata;

    always @(posedge clk) begin
        if (sram_b0_we) begin
            fft_sram_b0[sram_b0_addr] <= sram_b0_wdata;
        end
        sram_b0_rdata <= fft_sram_b0[sram_b0_addr];
    end

    always @(posedge clk) begin
        if (sram_b1_we) begin
            fft_sram_b1[sram_b1_addr] <= sram_b1_wdata;
        end
        sram_b1_rdata <= fft_sram_b1[sram_b1_addr];
    end

    // Control & Sticky Status Registers
    reg ctrl_irq_en;
    reg ctrl_mod_mode;
    reg ctrl_scr_on_crc;

    reg fft_done;
    reg fir_done;
    reg demap_done;
    reg crc_done;

    // Engine 1: Q1.15 Complex Radix-2 FFT Butterfly (2-stage pipeline, MMIO path)
    reg signed [15:0] fft_a_re, fft_a_im;
    reg signed [15:0] fft_b_re, fft_b_im;
    reg signed [15:0] fft_w_re, fft_w_im;
    reg signed [15:0] fft_y0_re, fft_y0_im;
    reg signed [15:0] fft_y1_re, fft_y1_im;

    reg               fft_s1_valid;
    reg signed [15:0] fft_a_re_s1, fft_a_im_s1;
    reg signed [31:0] fft_p_rr_s1, fft_p_ii_s1;
    reg signed [31:0] fft_p_ri_s1, fft_p_ir_s1;

    wire fft_busy = fft_s1_valid;

    // Stage 2 combinational round/saturate and butterfly add/sub (MMIO path)
    wire signed [35:0] wb_re_raw = {{4{fft_p_rr_s1[31]}}, fft_p_rr_s1}
                                 - {{4{fft_p_ii_s1[31]}}, fft_p_ii_s1}
                                 + 36'sd16384;
    wire signed [35:0] wb_im_raw = {{4{fft_p_ri_s1[31]}}, fft_p_ri_s1}
                                 + {{4{fft_p_ir_s1[31]}}, fft_p_ir_s1}
                                 + 36'sd16384;
    wire signed [15:0] wb_re_q15 = sat16(wb_re_raw >>> 15);
    wire signed [15:0] wb_im_q15 = sat16(wb_im_raw >>> 15);

    wire signed [15:0] y0_re_next = sat16({{20{fft_a_re_s1[15]}}, fft_a_re_s1}
                                        + {{20{wb_re_q15[15]}},   wb_re_q15});
    wire signed [15:0] y0_im_next = sat16({{20{fft_a_im_s1[15]}}, fft_a_im_s1}
                                        + {{20{wb_im_q15[15]}},   wb_im_q15});
    wire signed [15:0] y1_re_next = sat16({{20{fft_a_re_s1[15]}}, fft_a_re_s1}
                                        - {{20{wb_re_q15[15]}},   wb_re_q15});
    wire signed [15:0] y1_im_next = sat16({{20{fft_a_im_s1[15]}}, fft_a_im_s1}
                                        - {{20{wb_im_q15[15]}},   wb_im_q15});

    // Autonomous Batch FFT & Streaming DMA Registers
    reg [31:0] dma_base_reg;
    reg [11:0] dma_len_reg;
    reg        dma_en;
    reg        dma_pingpong_en;
    reg        dma_tx_push_en;
    reg        dma_irq_en;
    reg        dma_done;
    reg        fft_frame_done;
    reg        dma_start_pending;

    reg [3:0]  dma_state;
    reg        wr_bank;
    reg        proc_bank;
    reg        fill_rd_pending;
    reg [11:0] fill_idx;
    reg [11:0] proc_idx;
    reg [11:0] dma_idx;
    reg [11:0] dma_words_done;

    reg signed [15:0] batch_a_re, batch_a_im;
    reg signed [15:0] batch_a_re_s1, batch_a_im_s1;
    reg signed [31:0] batch_p_rr_s1, batch_p_ii_s1;
    reg signed [31:0] batch_p_ri_s1, batch_p_ir_s1;
    reg [31:0]        batch_y1_hold;

    wire [31:0] proc_sram_rdata = proc_bank ? sram_b1_rdata : sram_b0_rdata;
    wire dma_busy = (dma_state != DMA_IDLE);

    // Effective frame length clamped to SRAM_DEPTH
    wire [11:0] dma_len_eff = (dma_len_reg == 12'd0) ? 12'd2 :
                              ((dma_len_reg > SRAM_DEPTH_12) ? SRAM_DEPTH_12 : dma_len_reg);

    // Stage 2 combinational round/saturate and butterfly add/sub (autonomous batch path)
    wire signed [35:0] b_wb_re_raw = {{4{batch_p_rr_s1[31]}}, batch_p_rr_s1}
                                   - {{4{batch_p_ii_s1[31]}}, batch_p_ii_s1}
                                   + 36'sd16384;
    wire signed [35:0] b_wb_im_raw = {{4{batch_p_ri_s1[31]}}, batch_p_ri_s1}
                                   + {{4{batch_p_ir_s1[31]}}, batch_p_ir_s1}
                                   + 36'sd16384;
    wire signed [15:0] b_wb_re_q15 = sat16(b_wb_re_raw >>> 15);
    wire signed [15:0] b_wb_im_q15 = sat16(b_wb_im_raw >>> 15);

    wire signed [15:0] b_y0_re = sat16({{20{batch_a_re_s1[15]}}, batch_a_re_s1}
                                     + {{20{b_wb_re_q15[15]}},   b_wb_re_q15});
    wire signed [15:0] b_y0_im = sat16({{20{batch_a_im_s1[15]}}, batch_a_im_s1}
                                     + {{20{b_wb_im_q15[15]}},   b_wb_im_q15});
    wire signed [15:0] b_y1_re = sat16({{20{batch_a_re_s1[15]}}, batch_a_re_s1}
                                     - {{20{b_wb_re_q15[15]}},   b_wb_re_q15});
    wire signed [15:0] b_y1_im = sat16({{20{batch_a_im_s1[15]}}, batch_a_im_s1}
                                     - {{20{b_wb_im_q15[15]}},   b_wb_im_q15});

    // RX FIFO read enable & TX FIFO write enable driven by DMA FSM
    assign rx_fifo_rd_en   = (dma_state == DMA_FILL) && !fill_rd_pending &&
                             !rx_fifo_empty && (fill_idx < dma_len_eff);
    assign tx_fifo_wr_en   = (dma_state == DMA_WB_REQ) && bb_dma_req_valid &&
                             bb_dma_req_ready && dma_tx_push_en && !tx_fifo_full;
    assign tx_fifo_wr_data = bb_dma_req_wdata;

    // Combinational SRAM port multiplexing (strictly loop-free, no latches)
    always @(*) begin
        sram_b0_we    = 1'b0;
        sram_b0_addr  = {SRAM_AW{1'b0}};
        sram_b0_wdata = 32'd0;
        sram_b1_we    = 1'b0;
        sram_b1_addr  = {SRAM_AW{1'b0}};
        sram_b1_wdata = 32'd0;

        case (dma_state)
            DMA_FILL: begin
                if (fill_rd_pending) begin
                    if (wr_bank == 1'b0) begin
                        sram_b0_we    = 1'b1;
                        sram_b0_addr  = fill_idx[SRAM_AW-1:0];
                        sram_b0_wdata = rx_fifo_rd_data;
                    end else begin
                        sram_b1_we    = 1'b1;
                        sram_b1_addr  = fill_idx[SRAM_AW-1:0];
                        sram_b1_wdata = rx_fifo_rd_data;
                    end
                end
            end
            DMA_FFT_RD_A: begin
                if (proc_bank == 1'b0) sram_b0_addr = proc_idx[SRAM_AW-1:0];
                else                   sram_b1_addr = proc_idx[SRAM_AW-1:0];
            end
            DMA_FFT_RD_B: begin
                if (proc_bank == 1'b0) sram_b0_addr = proc_idx[SRAM_AW-1:0] + {{(SRAM_AW-1){1'b0}}, 1'b1};
                else                   sram_b1_addr = proc_idx[SRAM_AW-1:0] + {{(SRAM_AW-1){1'b0}}, 1'b1};
            end
            DMA_FFT_WR_Y0: begin
                if (proc_bank == 1'b0) begin
                    sram_b0_we    = 1'b1;
                    sram_b0_addr  = proc_idx[SRAM_AW-1:0];
                    sram_b0_wdata = {b_y0_re, b_y0_im};
                end else begin
                    sram_b1_we    = 1'b1;
                    sram_b1_addr  = proc_idx[SRAM_AW-1:0];
                    sram_b1_wdata = {b_y0_re, b_y0_im};
                end
            end
            DMA_FFT_WR_Y1: begin
                if ((proc_idx + 12'd1) < dma_len_eff) begin
                    if (proc_bank == 1'b0) begin
                        sram_b0_we    = 1'b1;
                        sram_b0_addr  = proc_idx[SRAM_AW-1:0] + {{(SRAM_AW-1){1'b0}}, 1'b1};
                        sram_b0_wdata = batch_y1_hold;
                    end else begin
                        sram_b1_we    = 1'b1;
                        sram_b1_addr  = proc_idx[SRAM_AW-1:0] + {{(SRAM_AW-1){1'b0}}, 1'b1};
                        sram_b1_wdata = batch_y1_hold;
                    end
                end
            end
            DMA_WB_RD: begin
                if (proc_bank == 1'b0) sram_b0_addr = dma_idx[SRAM_AW-1:0];
                else                   sram_b1_addr = dma_idx[SRAM_AW-1:0];
            end
            default: begin end
        endcase
    end

    assign bb_irq = (ctrl_irq_en && (fft_done || fir_done || demap_done || crc_done))
                 || (dma_irq_en  && dma_done);

    // Engine 2: 8-Tap Signed Q1.15 FIR Filter
    reg signed [15:0] fir_coeff [0:7];
    reg signed [15:0] fir_delay [0:7];
    reg signed [15:0] fir_last_in;
    reg signed [15:0] fir_out_q15;

    wire signed [15:0] fir_x_new = $signed(wr_data[15:0]);
    wire signed [31:0] fir_m0 = fir_x_new    * fir_coeff[0];
    wire signed [31:0] fir_m1 = fir_delay[0] * fir_coeff[1];
    wire signed [31:0] fir_m2 = fir_delay[1] * fir_coeff[2];
    wire signed [31:0] fir_m3 = fir_delay[2] * fir_coeff[3];
    wire signed [31:0] fir_m4 = fir_delay[3] * fir_coeff[4];
    wire signed [31:0] fir_m5 = fir_delay[4] * fir_coeff[5];
    wire signed [31:0] fir_m6 = fir_delay[5] * fir_coeff[6];
    wire signed [31:0] fir_m7 = fir_delay[6] * fir_coeff[7];

    wire signed [35:0] fir_acc = {{4{fir_m0[31]}}, fir_m0}
                               + {{4{fir_m1[31]}}, fir_m1}
                               + {{4{fir_m2[31]}}, fir_m2}
                               + {{4{fir_m3[31]}}, fir_m3}
                               + {{4{fir_m4[31]}}, fir_m4}
                               + {{4{fir_m5[31]}}, fir_m5}
                               + {{4{fir_m6[31]}}, fir_m6}
                               + {{4{fir_m7[31]}}, fir_m7}
                               + 36'sd16384;
    wire signed [15:0] fir_y_next = sat16(fir_acc >>> 15);

    // Engine 3: IEEE 802.3 CRC-32 + 15-bit LFSR Scrambler
    reg [31:0] crc_reg;
    reg [14:0] scr_seed_reg;
    reg [14:0] scr_lfsr_reg;
    reg [7:0]  scr_out_byte;

    wire [22:0] scr_crc_res = scr_step_byte(scr_lfsr_reg, wr_data[7:0]);
    wire [7:0]  crc_in_byte = ctrl_scr_on_crc ? scr_crc_res[7:0] : wr_data[7:0];

    // Engine 4: QPSK / 16-QAM Soft-Decision Demapper
    reg signed [15:0] demap_i;
    reg signed [15:0] demap_q;
    reg signed [7:0]  llr0_reg, llr1_reg, llr2_reg, llr3_reg;

    wire signed [15:0] demap_abs_i = demap_i[15] ? (-demap_i) : demap_i;
    wire signed [15:0] demap_abs_q = demap_q[15] ? (-demap_q) : demap_q;
    wire signed [15:0] demap_i_mag = QAM16_THRESH - demap_abs_i;
    wire signed [15:0] demap_q_mag = QAM16_THRESH - demap_abs_q;

    wire              demap_mod_eff = (wr_fire && (wr_addr_word == REG_CTRL)) ? wr_data[5] : ctrl_mod_mode;
    wire signed [7:0] llr0_next = sat8(demap_i >>> 7);
    wire signed [7:0] llr1_next = demap_mod_eff ? sat8(demap_i_mag >>> 7) : sat8(demap_q >>> 7);
    wire signed [7:0] llr2_next = demap_mod_eff ? sat8(demap_q >>> 7)     : 8'sd0;
    wire signed [7:0] llr3_next = demap_mod_eff ? sat8(demap_q_mag >>> 7) : 8'sd0;

    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_hold_v    <= 1'b0;
            aw_hold_addr <= 6'd0;
            w_hold_v     <= 1'b0;
            w_hold_data  <= 32'd0;
            s_axi_bvalid <= 1'b0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;

            ctrl_irq_en     <= 1'b0;
            ctrl_mod_mode   <= 1'b0;
            ctrl_scr_on_crc <= 1'b0;

            fft_done   <= 1'b0;
            fir_done   <= 1'b0;
            demap_done <= 1'b0;
            crc_done   <= 1'b0;

            fft_a_re     <= 16'sd0;
            fft_a_im     <= 16'sd0;
            fft_b_re     <= 16'sd0;
            fft_b_im     <= 16'sd0;
            fft_w_re     <= 16'sd32767;
            fft_w_im     <= 16'sd0;
            fft_y0_re    <= 16'sd0;
            fft_y0_im    <= 16'sd0;
            fft_y1_re    <= 16'sd0;
            fft_y1_im    <= 16'sd0;
            fft_s1_valid <= 1'b0;
            fft_a_re_s1  <= 16'sd0;
            fft_a_im_s1  <= 16'sd0;
            fft_p_rr_s1  <= 32'sd0;
            fft_p_ii_s1  <= 32'sd0;
            fft_p_ri_s1  <= 32'sd0;
            fft_p_ir_s1  <= 32'sd0;

            dma_base_reg      <= 32'd0;
            dma_len_reg       <= 12'd8;
            dma_en            <= 1'b0;
            dma_pingpong_en   <= 1'b1;
            dma_tx_push_en    <= 1'b0;
            dma_irq_en        <= 1'b0;
            dma_done          <= 1'b0;
            fft_frame_done    <= 1'b0;
            dma_start_pending <= 1'b0;

            dma_state         <= DMA_IDLE;
            wr_bank           <= 1'b0;
            proc_bank         <= 1'b0;
            fill_rd_pending   <= 1'b0;
            fill_idx          <= 12'd0;
            proc_idx          <= 12'd0;
            dma_idx           <= 12'd0;
            dma_words_done    <= 12'd0;

            batch_a_re        <= 16'sd0;
            batch_a_im        <= 16'sd0;
            batch_a_re_s1     <= 16'sd0;
            batch_a_im_s1     <= 16'sd0;
            batch_p_rr_s1     <= 32'sd0;
            batch_p_ii_s1     <= 32'sd0;
            batch_p_ri_s1     <= 32'sd0;
            batch_p_ir_s1     <= 32'sd0;
            batch_y1_hold     <= 32'd0;

            bb_dma_req_valid  <= 1'b0;
            bb_dma_req_we     <= 1'b0;
            bb_dma_req_addr   <= 32'd0;
            bb_dma_req_wdata  <= 32'd0;

            for (k = 0; k < 8; k = k + 1) begin
                fir_coeff[k] <= 16'sd0;
                fir_delay[k] <= 16'sd0;
            end
            fir_last_in <= 16'sd0;
            fir_out_q15 <= 16'sd0;

            crc_reg      <= 32'hFFFF_FFFF;
            scr_seed_reg <= DEFAULT_SCR_SEED;
            scr_lfsr_reg <= DEFAULT_SCR_SEED;
            scr_out_byte <= 8'd0;

            demap_i  <= 16'sd0;
            demap_q  <= 16'sd0;
            llr0_reg <= 8'sd0;
            llr1_reg <= 8'sd0;
            llr2_reg <= 8'sd0;
            llr3_reg <= 8'sd0;
        end else begin
            // FFT Butterfly Stage 2 completion (MMIO path)
            if (fft_s1_valid) begin
                fft_y0_re    <= y0_re_next;
                fft_y0_im    <= y0_im_next;
                fft_y1_re    <= y1_re_next;
                fft_y1_im    <= y1_im_next;
                fft_done     <= 1'b1;
                fft_s1_valid <= 1'b0;
            end

            // Autonomous Streaming DMA & Batch FFT FSM
            case (dma_state)
                DMA_IDLE: begin
                    bb_dma_req_valid <= 1'b0;
                    fill_rd_pending  <= 1'b0;
                    if (dma_en && (dma_start_pending || (dma_pingpong_en && !rx_fifo_empty))) begin
                        dma_start_pending <= 1'b0;
                        fill_idx          <= 12'd0;
                        dma_words_done    <= 12'd0;
                        dma_state         <= DMA_FILL;
                    end
                end
                DMA_FILL: begin
                    if (rx_fifo_rd_en) begin
                        fill_rd_pending <= 1'b1;
                    end
                    if (fill_rd_pending) begin
                        fill_rd_pending <= 1'b0;
                        if ((fill_idx + 12'd1) >= dma_len_eff) begin
                            proc_bank <= wr_bank;
                            wr_bank   <= ~wr_bank;
                            fill_idx  <= 12'd0;
                            proc_idx  <= 12'd0;
                            dma_state <= DMA_FFT_RD_A;
                        end else begin
                            fill_idx <= fill_idx + 12'd1;
                        end
                    end
                end
                DMA_FFT_RD_A: begin
                    dma_state <= DMA_FFT_RD_B;
                end
                DMA_FFT_RD_B: begin
                    batch_a_re <= $signed(proc_sram_rdata[31:16]);
                    batch_a_im <= $signed(proc_sram_rdata[15:0]);
                    dma_state  <= DMA_FFT_EXEC;
                end
                DMA_FFT_EXEC: begin
                    batch_a_re_s1 <= batch_a_re;
                    batch_a_im_s1 <= batch_a_im;
                    if ((proc_idx + 12'd1) < dma_len_eff) begin
                        batch_p_rr_s1 <= $signed(proc_sram_rdata[31:16]) * fft_w_re;
                        batch_p_ii_s1 <= $signed(proc_sram_rdata[15:0])  * fft_w_im;
                        batch_p_ri_s1 <= $signed(proc_sram_rdata[31:16]) * fft_w_im;
                        batch_p_ir_s1 <= $signed(proc_sram_rdata[15:0])  * fft_w_re;
                    end else begin
                        batch_p_rr_s1 <= 32'sd0;
                        batch_p_ii_s1 <= 32'sd0;
                        batch_p_ri_s1 <= 32'sd0;
                        batch_p_ir_s1 <= 32'sd0;
                    end
                    dma_state <= DMA_FFT_WR_Y0;
                end
                DMA_FFT_WR_Y0: begin
                    batch_y1_hold <= {b_y1_re, b_y1_im};
                    dma_state     <= DMA_FFT_WR_Y1;
                end
                DMA_FFT_WR_Y1: begin
                    if ((proc_idx + 12'd2) >= dma_len_eff) begin
                        dma_idx   <= 12'd0;
                        dma_state <= DMA_WB_RD;
                    end else begin
                        proc_idx  <= proc_idx + 12'd2;
                        dma_state <= DMA_FFT_RD_A;
                    end
                end
                DMA_WB_RD: begin
                    dma_state <= DMA_WB_REQ;
                end
                DMA_WB_REQ: begin
                    if (!bb_dma_req_valid) begin
                        bb_dma_req_valid <= 1'b1;
                        bb_dma_req_we    <= 1'b1;
                        bb_dma_req_addr  <= dma_base_reg + {18'd0, dma_idx, 2'b00};
                        bb_dma_req_wdata <= proc_sram_rdata;
                    end else if (bb_dma_req_ready) begin
                        bb_dma_req_valid <= 1'b0;
                        dma_words_done   <= dma_words_done + 12'd1;
                        if ((dma_idx + 12'd1) >= dma_len_eff) begin
                            dma_done       <= 1'b1;
                            fft_frame_done <= 1'b1;
                            dma_idx        <= 12'd0;
                            dma_state      <= DMA_IDLE;
                        end else begin
                            dma_idx   <= dma_idx + 12'd1;
                            dma_state <= DMA_WB_RD;
                        end
                    end
                end
                default: begin
                    dma_state <= DMA_IDLE;
                end
            endcase

            // AXI4-Lite Write Channel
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
                        ctrl_irq_en     <= wr_data[0];
                        ctrl_mod_mode   <= wr_data[5];
                        ctrl_scr_on_crc <= wr_data[7];
                        // W1S: start 2-stage FFT butterfly (MMIO path)
                        if (wr_data[1]) begin
                            fft_s1_valid <= 1'b1;
                            fft_a_re_s1  <= fft_a_re;
                            fft_a_im_s1  <= fft_a_im;
                            fft_p_rr_s1  <= fft_b_re * fft_w_re;
                            fft_p_ii_s1  <= fft_b_im * fft_w_im;
                            fft_p_ri_s1  <= fft_b_re * fft_w_im;
                            fft_p_ir_s1  <= fft_b_im * fft_w_re;
                        end
                        // W1S: init CRC-32 accumulator
                        if (wr_data[2]) begin
                            crc_reg  <= 32'hFFFF_FFFF;
                            crc_done <= 1'b0;
                        end
                        // W1S: reload 15-bit LFSR scrambler
                        if (wr_data[3]) begin
                            scr_lfsr_reg <= scr_seed_reg;
                            scr_out_byte <= 8'd0;
                        end
                        // W1S: clear FIR delay line & accumulator
                        if (wr_data[4]) begin
                            for (k = 0; k < 8; k = k + 1) begin
                                fir_delay[k] <= 16'sd0;
                            end
                            fir_last_in <= 16'sd0;
                            fir_out_q15 <= 16'sd0;
                            fir_done    <= 1'b0;
                        end
                        // W1S: latch soft-decision LLR demapper
                        if (wr_data[6]) begin
                            llr0_reg   <= llr0_next;
                            llr1_reg   <= llr1_next;
                            llr2_reg   <= llr2_next;
                            llr3_reg   <= llr3_next;
                            demap_done <= 1'b1;
                        end
                    end
                    REG_STATUS: begin
                        // W1C sticky completion / interrupt flags
                        if (wr_data[0]) fft_done   <= 1'b0;
                        if (wr_data[1]) fir_done   <= 1'b0;
                        if (wr_data[2]) demap_done <= 1'b0;
                        if (wr_data[3]) crc_done   <= 1'b0;
                    end
                    REG_FFT_A: begin
                        fft_a_re <= $signed(wr_data[31:16]);
                        fft_a_im <= $signed(wr_data[15:0]);
                    end
                    REG_FFT_B: begin
                        fft_b_re <= $signed(wr_data[31:16]);
                        fft_b_im <= $signed(wr_data[15:0]);
                    end
                    REG_FFT_W: begin
                        fft_w_re <= $signed(wr_data[31:16]);
                        fft_w_im <= $signed(wr_data[15:0]);
                    end
                    REG_FIR_IN: begin
                        fir_delay[0] <= fir_x_new;
                        for (k = 1; k < 8; k = k + 1) begin
                            fir_delay[k] <= fir_delay[k - 1];
                        end
                        fir_last_in <= fir_x_new;
                        fir_out_q15 <= fir_y_next;
                        fir_done    <= 1'b1;
                    end
                    REG_FIR_COEFF_01: begin
                        fir_coeff[0] <= $signed(wr_data[15:0]);
                        fir_coeff[1] <= $signed(wr_data[31:16]);
                    end
                    REG_FIR_COEFF_23: begin
                        fir_coeff[2] <= $signed(wr_data[15:0]);
                        fir_coeff[3] <= $signed(wr_data[31:16]);
                    end
                    REG_FIR_COEFF_45: begin
                        fir_coeff[4] <= $signed(wr_data[15:0]);
                        fir_coeff[5] <= $signed(wr_data[31:16]);
                    end
                    REG_FIR_COEFF_67: begin
                        fir_coeff[6] <= $signed(wr_data[15:0]);
                        fir_coeff[7] <= $signed(wr_data[31:16]);
                    end
                    REG_CRC_DATA: begin
                        if (ctrl_scr_on_crc) begin
                            scr_lfsr_reg <= scr_crc_res[22:8];
                            scr_out_byte <= scr_crc_res[7:0];
                        end
                        crc_reg  <= crc32_byte(crc_reg, crc_in_byte);
                        crc_done <= 1'b1;
                    end
                    REG_SCR_DATA: begin
                        scr_lfsr_reg <= scr_crc_res[22:8];
                        scr_out_byte <= scr_crc_res[7:0];
                    end
                    REG_SCR_SEED: begin
                        if (wr_data[14:0] != 15'd0) begin
                            scr_seed_reg <= wr_data[14:0];
                        end
                    end
                    REG_DEMAP_IQ: begin
                        demap_i <= $signed(wr_data[31:16]);
                        demap_q <= $signed(wr_data[15:0]);
                    end
                    REG_DMA_BASE: begin
                        dma_base_reg <= wr_data;
                    end
                    REG_DMA_LEN: begin
                        dma_len_reg <= wr_data[11:0];
                    end
                    REG_DMA_CTRL: begin
                        dma_en          <= wr_data[0];
                        dma_pingpong_en <= wr_data[2];
                        dma_tx_push_en  <= wr_data[3];
                        dma_irq_en      <= wr_data[4];
                        if (wr_data[1]) begin
                            dma_start_pending <= 1'b1;
                        end
                        if (wr_data[5]) begin
                            dma_state         <= DMA_IDLE;
                            bb_dma_req_valid  <= 1'b0;
                            fill_rd_pending   <= 1'b0;
                            fill_idx          <= 12'd0;
                            proc_idx          <= 12'd0;
                            dma_idx           <= 12'd0;
                            dma_words_done    <= 12'd0;
                            wr_bank           <= 1'b0;
                            proc_bank         <= 1'b0;
                            dma_done          <= 1'b0;
                            fft_frame_done    <= 1'b0;
                            dma_start_pending <= 1'b0;
                        end
                    end
                    REG_DMA_STATUS: begin
                        if (wr_data[0]) dma_done       <= 1'b0;
                        if (wr_data[5]) fft_frame_done <= 1'b0;
                    end
                    default: begin end
                endcase
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            // AXI4-Lite Read Channel
            if (ar_fire) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr[7:2])
                    REG_CTRL:         s_axi_rdata <= {24'd0, ctrl_scr_on_crc, 1'b0, ctrl_mod_mode, 4'd0, ctrl_irq_en};
                    REG_STATUS:       s_axi_rdata <= {27'd0, fft_busy, crc_done, demap_done, fir_done, fft_done};
                    REG_FFT_A:        s_axi_rdata <= {fft_a_re, fft_a_im};
                    REG_FFT_B:        s_axi_rdata <= {fft_b_re, fft_b_im};
                    REG_FFT_W:        s_axi_rdata <= {fft_w_re, fft_w_im};
                    REG_FFT_Y0:       s_axi_rdata <= {fft_y0_re, fft_y0_im};
                    REG_FFT_Y1:       s_axi_rdata <= {fft_y1_re, fft_y1_im};
                    REG_FIR_IN:       s_axi_rdata <= {{16{fir_last_in[15]}}, fir_last_in};
                    REG_FIR_OUT:      s_axi_rdata <= {{16{fir_out_q15[15]}}, fir_out_q15};
                    REG_FIR_COEFF_01: s_axi_rdata <= {fir_coeff[1], fir_coeff[0]};
                    REG_FIR_COEFF_23: s_axi_rdata <= {fir_coeff[3], fir_coeff[2]};
                    REG_FIR_COEFF_45: s_axi_rdata <= {fir_coeff[5], fir_coeff[4]};
                    REG_FIR_COEFF_67: s_axi_rdata <= {fir_coeff[7], fir_coeff[6]};
                    REG_CRC_DATA:     s_axi_rdata <= crc_reg;
                    REG_CRC_OUT:      s_axi_rdata <= ~crc_reg;
                    REG_SCR_DATA:     s_axi_rdata <= {1'b0, scr_lfsr_reg, 8'd0, scr_out_byte};
                    REG_SCR_SEED:     s_axi_rdata <= {17'd0, scr_seed_reg};
                    REG_DEMAP_IQ:     s_axi_rdata <= {demap_i, demap_q};
                    REG_DEMAP_LLR:    s_axi_rdata <= {llr3_reg, llr2_reg, llr1_reg, llr0_reg};
                    REG_VERSION:      s_axi_rdata <= BB_VERSION;
                    REG_DMA_BASE:     s_axi_rdata <= dma_base_reg;
                    REG_DMA_LEN:      s_axi_rdata <= {20'd0, dma_len_reg};
                    REG_DMA_CTRL:     s_axi_rdata <= {27'd0, dma_irq_en, dma_tx_push_en, dma_pingpong_en, 1'b0, dma_en};
                    REG_DMA_STATUS:   s_axi_rdata <= {10'd0, dma_words_done, dma_state, fft_frame_done,
                                                      tx_fifo_full, rx_fifo_empty, proc_bank, dma_busy, dma_done};
                    default:          s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule
