// Self-checking Testbench for FMX-M100 ISP & Video/Media Transform Engine
// Strict Verilog-2005 (Icarus -g2005 & Verilator compatible)
//
// Verifies:
//   1. Mode 0: RGB888 -> YUV444 (BT.601 integer approximation) via Cap-NoC DMA
//   2. Mode 1: 3x3 Sobel Gx 2D convolution on 8x8 grayscale tile (zero-padded 8x8)
//   3. Mode 2: 4x4 H.264/AVC exact integer forward DCT butterfly (C * X * C^T)
//   4. Atomic epoch[15:0] & cap_id[3:0] snapshotting under mid-flight MMIO mutation
//   5. Cap-NoC fault propagation (ERR_CAP_EPOCH = 3'd2)

`timescale 1ns/1ps

module tb_fmx_m100_isp_media;

    // -------------------------------------------------------------------------
    // Register Offsets
    // -------------------------------------------------------------------------
    localparam [7:0] REG_CTRL       = 8'h00;
    localparam [7:0] REG_STATUS     = 8'h04;
    localparam [7:0] REG_SRC_OFFSET = 8'h08;
    localparam [7:0] REG_DST_OFFSET = 8'h0C;
    localparam [7:0] REG_CAP_CFG    = 8'h10;
    localparam [7:0] REG_PIXEL_CNT  = 8'h14;
    localparam [7:0] REG_CONV_K0    = 8'h18;
    localparam [7:0] REG_CONV_K1    = 8'h1C;
    localparam [7:0] REG_CONV_K2    = 8'h20;
    localparam [7:0] REG_CONV_BIAS  = 8'h24;
    localparam [7:0] REG_IRQ_STAT   = 8'h28;
    localparam [7:0] REG_VERSION    = 8'h2C;
    localparam [7:0] REG_PERF_CYC   = 8'h30;
    localparam [7:0] REG_DMA_WR_CNT = 8'h34;

    localparam [31:0] EXPECT_VERSION = 32'h4D31_0001;

    // -------------------------------------------------------------------------
    // DUT Signals
    // -------------------------------------------------------------------------
    reg         clk;
    reg         rst_n;

    reg         mmio_req_valid;
    wire        mmio_req_ready;
    reg         mmio_req_we;
    reg  [7:0]  mmio_req_addr;
    reg  [31:0] mmio_req_wdata;
    wire        mmio_resp_valid;
    wire [31:0] mmio_resp_rdata;

    wire        noc_req_valid;
    reg         noc_req_ready;
    wire        noc_req_we;
    wire [7:0]  noc_req_wmask;
    wire [3:0]  noc_req_cap_id;
    wire [15:0] noc_req_cap_epoch;
    wire [31:0] noc_req_offset;
    wire [2:0]  noc_req_burst_len;
    wire [3:0]  noc_req_tid;
    wire [63:0] noc_req_wdata;

    reg         noc_resp_valid;
    wire        noc_resp_ready;
    reg  [3:0]  noc_resp_tid;
    reg  [2:0]  noc_resp_status;
    reg  [63:0] noc_resp_rdata;

    wire        irq_done;
    wire        irq_err;

    fmx_m100_isp_media #(
        .DATA_W(64),
        .ADDR_W(32)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .mmio_req_valid    (mmio_req_valid),
        .mmio_req_ready    (mmio_req_ready),
        .mmio_req_we       (mmio_req_we),
        .mmio_req_addr     (mmio_req_addr),
        .mmio_req_wdata    (mmio_req_wdata),
        .mmio_resp_valid   (mmio_resp_valid),
        .mmio_resp_rdata   (mmio_resp_rdata),
        .noc_req_valid     (noc_req_valid),
        .noc_req_ready     (noc_req_ready),
        .noc_req_we        (noc_req_we),
        .noc_req_wmask     (noc_req_wmask),
        .noc_req_cap_id    (noc_req_cap_id),
        .noc_req_cap_epoch (noc_req_cap_epoch),
        .noc_req_offset    (noc_req_offset),
        .noc_req_burst_len (noc_req_burst_len),
        .noc_req_tid       (noc_req_tid),
        .noc_req_wdata     (noc_req_wdata),
        .noc_resp_valid    (noc_resp_valid),
        .noc_resp_ready    (noc_resp_ready),
        .noc_resp_tid      (noc_resp_tid),
        .noc_resp_status   (noc_resp_status),
        .noc_resp_rdata    (noc_resp_rdata),
        .irq_done          (irq_done),
        .irq_err           (irq_err)
    );

    // -------------------------------------------------------------------------
    // Clock Generation (100 MHz)
    // -------------------------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Mock Cap-NoC Memory (256 x 64-bit words = 2 KB) + Atomic Tag Monitor
    // -------------------------------------------------------------------------
    reg [63:0] mem [0:255];
    reg [3:0]  expect_cap_id;
    reg [15:0] expect_cap_epoch;
    reg        check_cap_tag;
    reg        inject_epoch_err;
    integer    noc_req_seen;
    integer    noc_wr_seen;
    integer    noc_rd_seen;

    reg        pend_valid;
    reg        pend_we;
    reg [3:0]  pend_tid;
    reg [7:0]  pend_widx;
    reg [63:0] pend_wdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            noc_req_ready   <= 1'b1;
            noc_resp_valid  <= 1'b0;
            noc_resp_tid    <= 4'd0;
            noc_resp_status <= 3'd0;
            noc_resp_rdata  <= 64'd0;
            pend_valid      <= 1'b0;
            pend_we         <= 1'b0;
            pend_tid        <= 4'd0;
            pend_widx       <= 8'd0;
            pend_wdata      <= 64'd0;
            noc_req_seen    <= 0;
            noc_wr_seen     <= 0;
            noc_rd_seen     <= 0;
        end else begin
            if (noc_resp_valid && noc_resp_ready) begin
                noc_resp_valid <= 1'b0;
            end

            if (noc_req_valid && noc_req_ready) begin
                noc_req_seen <= noc_req_seen + 1;
                if (noc_req_we) noc_wr_seen <= noc_wr_seen + 1;
                else            noc_rd_seen <= noc_rd_seen + 1;

                if (check_cap_tag) begin
                    if (noc_req_cap_id !== expect_cap_id ||
                        noc_req_cap_epoch !== expect_cap_epoch) begin
                        $display("FAIL: atomic cap tag mismatch! got id=%h epoch=%h, exp id=%h epoch=%h",
                                 noc_req_cap_id, noc_req_cap_epoch, expect_cap_id, expect_cap_epoch);
                        $fatal(1);
                    end
                end

                pend_valid <= 1'b1;
                pend_we    <= noc_req_we;
                pend_tid   <= noc_req_tid;
                pend_widx  <= noc_req_offset[10:3];
                pend_wdata <= noc_req_wdata;
            end

            if (pend_valid && (!noc_resp_valid || noc_resp_ready)) begin
                pend_valid     <= 1'b0;
                noc_resp_valid <= 1'b1;
                noc_resp_tid   <= pend_tid;
                if (inject_epoch_err) begin
                    noc_resp_status <= 3'd2; // ERR_CAP_EPOCH
                    noc_resp_rdata  <= 64'd0;
                end else if (pend_we) begin
                    mem[pend_widx]  <= pend_wdata;
                    noc_resp_status <= 3'd0;
                    noc_resp_rdata  <= 64'd0;
                end else begin
                    noc_resp_status <= 3'd0;
                    noc_resp_rdata  <= mem[pend_widx];
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // MMIO Helper Tasks
    // -------------------------------------------------------------------------
    task mmio_write;
        input [7:0]  addr;
        input [31:0] data;
        begin
            @(posedge clk);
            mmio_req_valid <= 1'b1;
            mmio_req_we    <= 1'b1;
            mmio_req_addr  <= addr;
            mmio_req_wdata <= data;
            @(posedge clk);
            mmio_req_valid <= 1'b0;
            mmio_req_we    <= 1'b0;
        end
    endtask

    task mmio_read;
        input  [7:0]  addr;
        output [31:0] data;
        begin
            @(posedge clk);
            mmio_req_valid <= 1'b1;
            mmio_req_we    <= 1'b0;
            mmio_req_addr  <= addr;
            mmio_req_wdata <= 32'd0;
            @(posedge clk);
            mmio_req_valid <= 1'b0;
            @(posedge clk);
            data = mmio_resp_rdata;
        end
    endtask

    task wait_done;
        output [31:0] status_out;
        integer timeout;
        begin
            timeout = 0;
            status_out = 32'd0;
            while (timeout < 400) begin
                mmio_read(REG_STATUS, status_out);
                if (status_out[1]) begin
                    timeout = 9999;
                end else begin
                    timeout = timeout + 1;
                end
            end
            if (timeout != 9999) begin
                $display("FAIL: timeout waiting for DONE (STATUS=%08h)", status_out);
                $fatal(1);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Golden Reference Functions (strict Verilog-2005)
    // -------------------------------------------------------------------------
    function [7:0] ref_clamp_u8;
        input signed [23:0] val;
        begin
            if (val < 24'sd0)
                ref_clamp_u8 = 8'd0;
            else if (val > 24'sd255)
                ref_clamp_u8 = 8'd255;
            else
                ref_clamp_u8 = val[7:0];
        end
    endfunction

    function [31:0] ref_rgb2yuv;
        input [7:0] r;
        input [7:0] g;
        input [7:0] b;
        reg signed [23:0] rs, gs, bs;
        reg signed [23:0] ya, ua, va;
        reg [7:0] y, u, v;
        begin
            rs = $signed({16'd0, r});
            gs = $signed({16'd0, g});
            bs = $signed({16'd0, b});
            ya = (24'sd66  * rs) + (24'sd129 * gs) + (24'sd25  * bs) + 24'sd128;
            ua = (-24'sd38 * rs) - (24'sd74  * gs) + (24'sd112 * bs) + 24'sd128;
            va = (24'sd112 * rs) - (24'sd94  * gs) - (24'sd18  * bs) + 24'sd128;
            y  = ref_clamp_u8((ya >>> 8) + 24'sd16);
            u  = ref_clamp_u8((ua >>> 8) + 24'sd128);
            v  = ref_clamp_u8((va >>> 8) + 24'sd128);
            ref_rgb2yuv = {8'h00, v, u, y};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    integer i, r, c;
    reg [31:0] rd_val;
    reg [31:0] st_val;

    reg [31:0] rgb_vec [0:7];
    reg [31:0] exp_yuv [0:7];

    reg [7:0]  tile_in  [0:63];
    reg [7:0]  tile_exp [0:63];
    reg signed [23:0] acc;

    reg signed [15:0] dct_in  [0:15];
    reg signed [23:0] dct_t   [0:15];
    reg signed [23:0] dct_exp [0:15];
    reg signed [23:0] s0, s1, d0, d1;
    reg [15:0] got_s16;

    initial begin
        mmio_req_valid   = 1'b0;
        mmio_req_we      = 1'b0;
        mmio_req_addr    = 8'd0;
        mmio_req_wdata   = 32'd0;
        check_cap_tag    = 1'b0;
        expect_cap_id    = 4'd0;
        expect_cap_epoch = 16'd0;
        inject_epoch_err = 1'b0;
        rst_n            = 1'b0;

        for (i = 0; i < 256; i = i + 1) begin
            mem[i] = 64'd0;
        end

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 0. Check VERSION register
        mmio_read(REG_VERSION, rd_val);
        if (rd_val !== EXPECT_VERSION) begin
            $display("FAIL: VERSION mismatch got=%08h exp=%08h", rd_val, EXPECT_VERSION);
            $fatal(1);
        end

        // ---------------------------------------------------------------------
        // Test 1: Mode 0 — RGB888 -> YUV444 (BT.601) + Atomic Tag Check
        // ---------------------------------------------------------------------
        rgb_vec[0] = 32'h00_00_00_00; // black
        rgb_vec[1] = 32'h00_FF_FF_FF; // white
        rgb_vec[2] = 32'h00_00_00_FF; // pure red
        rgb_vec[3] = 32'h00_00_FF_00; // pure green
        rgb_vec[4] = 32'h00_FF_00_00; // pure blue
        rgb_vec[5] = 32'h00_80_80_80; // mid gray
        rgb_vec[6] = 32'h00_20_78_E0; // warm orange
        rgb_vec[7] = 32'h00_D4_C8_12; // cyan

        for (i = 0; i < 8; i = i + 1) begin
            exp_yuv[i] = ref_rgb2yuv(rgb_vec[i][7:0], rgb_vec[i][15:8], rgb_vec[i][23:16]);
        end

        // Load into mock memory at byte offset 0x000 (word index 0..3)
        mem[0] = {rgb_vec[1], rgb_vec[0]};
        mem[1] = {rgb_vec[3], rgb_vec[2]};
        mem[2] = {rgb_vec[5], rgb_vec[4]};
        mem[3] = {rgb_vec[7], rgb_vec[6]};

        expect_cap_id    = 4'h5;
        expect_cap_epoch = 16'h002A;
        check_cap_tag    = 1'b1;
        noc_wr_seen      = 0;
        noc_rd_seen      = 0;

        mmio_write(REG_SRC_OFFSET, 32'h0000_0000);
        mmio_write(REG_DST_OFFSET, 32'h0000_0100); // word index 32..35
        mmio_write(REG_CAP_CFG,    {16'h002A, 12'd0, 4'h5});
        mmio_write(REG_PIXEL_CNT,  32'd8);
        // START=1, MODE=0 (RGB->YUV), DMA_EN=1 -> 0x0011
        mmio_write(REG_CTRL,       32'h0000_0011);

        // Mutate CAP_CFG mid-flight to verify atomic snapshot holds 4'h5 / 16'h002A
        mmio_write(REG_CAP_CFG,    {16'hDEAD, 12'd0, 4'hF});

        wait_done(st_val);
        if (st_val[2] || (st_val[11:8] !== 4'h5) || (st_val[27:12] !== 16'h002A)) begin
            $display("FAIL: Mode 0 STATUS unexpected: %08h", st_val);
            $fatal(1);
        end
        if (noc_rd_seen != 4 || noc_wr_seen != 4) begin
            $display("FAIL: Mode 0 DMA beat counts rd=%0d wr=%0d (exp 4/4)", noc_rd_seen, noc_wr_seen);
            $fatal(1);
        end

        for (i = 0; i < 4; i = i + 1) begin
            if (mem[32 + i][31:0] !== exp_yuv[2*i]) begin
                $display("FAIL: Mode 0 pix[%0d] got=%08h exp=%08h", 2*i, mem[32+i][31:0], exp_yuv[2*i]);
                $fatal(1);
            end
            if (mem[32 + i][63:32] !== exp_yuv[2*i + 1]) begin
                $display("FAIL: Mode 0 pix[%0d] got=%08h exp=%08h", 2*i+1, mem[32+i][63:32], exp_yuv[2*i+1]);
                $fatal(1);
            end
        end
        $display("OK: Mode 0 RGB888->YUV444 (8 pixels + atomic cap snapshot)");

        // ---------------------------------------------------------------------
        // Test 2: Mode 1 — 3x3 Sobel Gx on 8x8 grayscale tile (zero-padded)
        //   Kernel: [[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], abs=1, shift=0
        // ---------------------------------------------------------------------
        for (r = 0; r < 8; r = r + 1) begin
            for (c = 0; c < 8; c = c + 1) begin
                tile_in[r*8 + c] = (c >= 4) ? (8'd180 + r*4) : (8'd20 + r*4);
            end
        end

        // Compute golden Sobel |Gx| with zero-padded border
        for (r = 0; r < 8; r = r + 1) begin
            for (c = 0; c < 8; c = c + 1) begin
                if (r == 0 || r == 7 || c == 0 || c == 7) begin
                    tile_exp[r*8 + c] = 8'd0;
                end else begin
                    acc = (-24'sd1 * $signed({16'd0, tile_in[(r-1)*8 + (c-1)]})) +
                          ( 24'sd1 * $signed({16'd0, tile_in[(r-1)*8 + (c+1)]})) +
                          (-24'sd2 * $signed({16'd0, tile_in[ r   *8 + (c-1)]})) +
                          ( 24'sd2 * $signed({16'd0, tile_in[ r   *8 + (c+1)]})) +
                          (-24'sd1 * $signed({16'd0, tile_in[(r+1)*8 + (c-1)]})) +
                          ( 24'sd1 * $signed({16'd0, tile_in[(r+1)*8 + (c+1)]}));
                    if (acc < 24'sd0) acc = -acc;
                    tile_exp[r*8 + c] = ref_clamp_u8(acc);
                end
            end
        end

        // Pack 64 bytes into 8 x 64-bit beats at offset 0x200 (word index 64..71)
        for (i = 0; i < 8; i = i + 1) begin
            mem[64 + i] = {
                tile_in[i*8 + 7], tile_in[i*8 + 6], tile_in[i*8 + 5], tile_in[i*8 + 4],
                tile_in[i*8 + 3], tile_in[i*8 + 2], tile_in[i*8 + 1], tile_in[i*8 + 0]
            };
        end

        expect_cap_id    = 4'h9;
        expect_cap_epoch = 16'h1357;
        check_cap_tag    = 1'b1;
        noc_wr_seen      = 0;
        noc_rd_seen      = 0;

        mmio_write(REG_SRC_OFFSET, 32'h0000_0200);
        mmio_write(REG_DST_OFFSET, 32'h0000_0300); // word index 96..103
        mmio_write(REG_CAP_CFG,    {16'h1357, 12'd0, 4'h9});
        mmio_write(REG_CONV_K0,    {8'h00, 8'h01, 8'h00, 8'hFF}); // [-1, 0, +1]
        mmio_write(REG_CONV_K1,    {8'h00, 8'h02, 8'h00, 8'hFE}); // [-2, 0, +2]
        mmio_write(REG_CONV_K2,    {8'h00, 8'h01, 8'h00, 8'hFF}); // [-1, 0, +1]
        mmio_write(REG_CONV_BIAS,  32'd0);
        // START=1, MODE=1 (Conv3x3), DMA_EN=1, CONV_ABS_EN=1, CONV_SHIFT=0 -> 0x0033
        mmio_write(REG_CTRL,       32'h0000_0033);

        wait_done(st_val);
        if (st_val[2] || noc_rd_seen != 8 || noc_wr_seen != 8) begin
            $display("FAIL: Mode 1 STATUS=%08h rd=%0d wr=%0d", st_val, noc_rd_seen, noc_wr_seen);
            $fatal(1);
        end

        for (r = 0; r < 8; r = r + 1) begin
            if (mem[96 + r] !== {
                    tile_exp[r*8 + 7], tile_exp[r*8 + 6], tile_exp[r*8 + 5], tile_exp[r*8 + 4],
                    tile_exp[r*8 + 3], tile_exp[r*8 + 2], tile_exp[r*8 + 1], tile_exp[r*8 + 0]
                }) begin
                $display("FAIL: Mode 1 row %0d got=%016h exp=%016h", r, mem[96+r],
                    {tile_exp[r*8+7], tile_exp[r*8+6], tile_exp[r*8+5], tile_exp[r*8+4],
                     tile_exp[r*8+3], tile_exp[r*8+2], tile_exp[r*8+1], tile_exp[r*8+0]});
                $fatal(1);
            end
        end
        $display("OK: Mode 1 3x3 Sobel Gx (8x8 zero-padded tile)");

        // ---------------------------------------------------------------------
        // Test 3: Mode 2 — 4x4 H.264 Integer Forward DCT (exact C * X * C^T)
        // ---------------------------------------------------------------------
        dct_in[0]  =  16'sd10; dct_in[1]  =  16'sd20; dct_in[2]  =  16'sd30; dct_in[3]  =  16'sd40;
        dct_in[4]  = -16'sd5;  dct_in[5]  =  16'sd15; dct_in[6]  = -16'sd25; dct_in[7]  =  16'sd35;
        dct_in[8]  =  16'sd8;  dct_in[9]  = -16'sd12; dct_in[10] =  16'sd16; dct_in[11] = -16'sd20;
        dct_in[12] =  16'sd50; dct_in[13] =  16'sd40; dct_in[14] =  16'sd30; dct_in[15] =  16'sd20;

        // Pass 1 (rows)
        for (r = 0; r < 4; r = r + 1) begin
            s0 = dct_in[r*4 + 0] + dct_in[r*4 + 3];
            s1 = dct_in[r*4 + 1] + dct_in[r*4 + 2];
            d0 = dct_in[r*4 + 0] - dct_in[r*4 + 3];
            d1 = dct_in[r*4 + 1] - dct_in[r*4 + 2];
            dct_t[r*4 + 0] = s0 + s1;
            dct_t[r*4 + 1] = (d0 <<< 1) + d1;
            dct_t[r*4 + 2] = s0 - s1;
            dct_t[r*4 + 3] = d0 - (d1 <<< 1);
        end
        // Pass 2 (cols)
        for (c = 0; c < 4; c = c + 1) begin
            s0 = dct_t[0*4 + c] + dct_t[3*4 + c];
            s1 = dct_t[1*4 + c] + dct_t[2*4 + c];
            d0 = dct_t[0*4 + c] - dct_t[3*4 + c];
            d1 = dct_t[1*4 + c] - dct_t[2*4 + c];
            dct_exp[0*4 + c] = s0 + s1;
            dct_exp[1*4 + c] = (d0 <<< 1) + d1;
            dct_exp[2*4 + c] = s0 - s1;
            dct_exp[3*4 + c] = d0 - (d1 <<< 1);
        end

        // Load 4 rows into 4 x 64-bit beats at offset 0x400 (word index 128..131)
        for (r = 0; r < 4; r = r + 1) begin
            mem[128 + r] = {
                dct_in[r*4 + 3], dct_in[r*4 + 2], dct_in[r*4 + 1], dct_in[r*4 + 0]
            };
        end

        expect_cap_id    = 4'hC;
        expect_cap_epoch = 16'hBEEF;
        check_cap_tag    = 1'b1;
        noc_wr_seen      = 0;
        noc_rd_seen      = 0;

        mmio_write(REG_SRC_OFFSET, 32'h0000_0400);
        mmio_write(REG_DST_OFFSET, 32'h0000_0500); // word index 160..163
        mmio_write(REG_CAP_CFG,    {16'hBEEF, 12'd0, 4'hC});
        // START=1, MODE=2 (DCT4x4), DMA_EN=1 -> 0x0015
        mmio_write(REG_CTRL,       32'h0000_0015);

        wait_done(st_val);
        if (st_val[2] || noc_rd_seen != 4 || noc_wr_seen != 4) begin
            $display("FAIL: Mode 2 STATUS=%08h rd=%0d wr=%0d", st_val, noc_rd_seen, noc_wr_seen);
            $fatal(1);
        end

        for (r = 0; r < 4; r = r + 1) begin
            for (c = 0; c < 4; c = c + 1) begin
                case (c)
                    0: got_s16 = mem[160 + r][15:0];
                    1: got_s16 = mem[160 + r][31:16];
                    2: got_s16 = mem[160 + r][47:32];
                    default: got_s16 = mem[160 + r][63:48];
                endcase
                if (got_s16 !== dct_exp[r*4 + c][15:0]) begin
                    $display("FAIL: Mode 2 DCT[%0d][%0d] got=%04h exp=%04h", r, c, got_s16, dct_exp[r*4+c][15:0]);
                    $fatal(1);
                end
            end
        end
        $display("OK: Mode 2 4x4 H.264 Integer Forward DCT");

        // ---------------------------------------------------------------------
        // Test 4: Cap-NoC Fault Propagation (ERR_CAP_EPOCH = 3'd2)
        // ---------------------------------------------------------------------
        check_cap_tag    = 1'b0;
        inject_epoch_err = 1'b1;
        mmio_write(REG_IRQ_STAT, 32'h0000_0003);
        mmio_write(REG_CTRL,     32'h0000_0015);
        wait_done(st_val);
        if (!st_val[2] || (st_val[5:3] !== 3'd2) || !irq_err) begin
            $display("FAIL: Fault propagation check failed! STATUS=%08h irq_err=%b", st_val, irq_err);
            $fatal(1);
        end
        $display("OK: Cap-NoC ERR_CAP_EPOCH fault propagation");

        $display("PASS: tb_fmx_m100_isp_media");
        $finish;
    end

endmodule
