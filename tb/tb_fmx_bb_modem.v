// Self-Checking Verilog-2005 Testbench for FMX-BB v2 Wireless Baseband Accelerator
// Dual-simulator (Icarus & Verilator) compatible
// Tests:
//   1. VERSION register (0xFB02_0001) & AXI4-Lite handshake (canonical base 0x5008_0000)
//   2. Q1.15 Complex Radix-2 FFT Butterfly (W = 1+0j, W = 0-1j, W = 0.7071-0.7071j)
//   3. 8-Tap FIR impulse response & multi-sample convolution
//   4. IEEE 802.3 CRC-32 of ASCII "123456789" == 32'hCBF43926 + 15-bit LFSR Scrambler
//   5. QPSK & 16-QAM Soft-Decision LLR Demapper across all 4 quadrants
//   6. bb_irq firing and clean W1C clearing
//   7. Async Gray-pointer I/Q FIFO across non-integer clock ratio (10 ns vs 17 ns)
//   8. 8 KB Ping-Pong FFT SRAM + Autonomous Streaming DMA burst writeback (0 CPU butterfly polling)
`timescale 1ns/1ps

module tb_fmx_bb_modem;
    reg         clk;
    reg         rst_n;

    // 5th Clock Domain: asynchronous RF I/Q clock (17 ns period vs 10 ns system clk)
    reg         clk_rf_iq;
    reg         rst_rf_n;
    reg         rf_rx_valid;
    wire        rf_rx_ready;
    reg  [31:0] rf_rx_iq;
    wire        rf_tx_valid;
    reg         rf_tx_ready;
    wire [31:0] rf_tx_iq;

    reg         s_axi_awvalid;
    wire        s_axi_awready;
    reg  [31:0] s_axi_awaddr;
    reg  [2:0]  s_axi_awprot;
    reg         s_axi_wvalid;
    wire        s_axi_wready;
    reg  [31:0] s_axi_wdata;
    reg  [3:0]  s_axi_wstrb;
    wire        s_axi_bvalid;
    reg         s_axi_bready;
    wire [1:0]  s_axi_bresp;
    reg         s_axi_arvalid;
    wire        s_axi_arready;
    reg  [31:0] s_axi_araddr;
    reg  [2:0]  s_axi_arprot;
    wire        s_axi_rvalid;
    reg         s_axi_rready;
    wire [31:0] s_axi_rdata;
    wire [1:0]  s_axi_rresp;

    // Streaming DMA master signals
    wire        bb_dma_req_valid;
    reg         bb_dma_req_ready;
    wire        bb_dma_req_we;
    wire [31:0] bb_dma_req_addr;
    wire [31:0] bb_dma_req_wdata;
    reg         bb_dma_resp_valid;
    reg  [31:0] bb_dma_resp_rdata;

    wire        bb_irq;

    // Canonical base address 0x5008_0000 (lower 8 bits decoded by slave)
    localparam [31:0] BB_BASE           = 32'h5008_0000;
    localparam [31:0] ADDR_CTRL         = BB_BASE + 32'h0000_0000;
    localparam [31:0] ADDR_STATUS       = BB_BASE + 32'h0000_0004;
    localparam [31:0] ADDR_FFT_A        = BB_BASE + 32'h0000_0010;
    localparam [31:0] ADDR_FFT_B        = BB_BASE + 32'h0000_0014;
    localparam [31:0] ADDR_FFT_W        = BB_BASE + 32'h0000_0018;
    localparam [31:0] ADDR_FFT_Y0       = BB_BASE + 32'h0000_001C;
    localparam [31:0] ADDR_FFT_Y1       = BB_BASE + 32'h0000_0020;
    localparam [31:0] ADDR_FIR_IN       = BB_BASE + 32'h0000_0024;
    localparam [31:0] ADDR_FIR_OUT      = BB_BASE + 32'h0000_0028;
    localparam [31:0] ADDR_FIR_COEFF_01 = BB_BASE + 32'h0000_002C;
    localparam [31:0] ADDR_FIR_COEFF_23 = BB_BASE + 32'h0000_0030;
    localparam [31:0] ADDR_FIR_COEFF_45 = BB_BASE + 32'h0000_0034;
    localparam [31:0] ADDR_FIR_COEFF_67 = BB_BASE + 32'h0000_0038;
    localparam [31:0] ADDR_CRC_DATA     = BB_BASE + 32'h0000_003C;
    localparam [31:0] ADDR_CRC_OUT      = BB_BASE + 32'h0000_0040;
    localparam [31:0] ADDR_SCR_DATA     = BB_BASE + 32'h0000_0044;
    localparam [31:0] ADDR_DEMAP_IQ     = BB_BASE + 32'h0000_004C;
    localparam [31:0] ADDR_DEMAP_LLR    = BB_BASE + 32'h0000_0050;
    localparam [31:0] ADDR_VERSION      = BB_BASE + 32'h0000_0054;
    localparam [31:0] ADDR_DMA_BASE     = BB_BASE + 32'h0000_0058;
    localparam [31:0] ADDR_DMA_LEN      = BB_BASE + 32'h0000_005C;
    localparam [31:0] ADDR_DMA_CTRL     = BB_BASE + 32'h0000_0060;
    localparam [31:0] ADDR_DMA_STATUS   = BB_BASE + 32'h0000_0064;

    localparam [31:0] DMA_DST_BASE      = 32'h2000_0000;

    fmx_bb_modem dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .clk_rf_iq         (clk_rf_iq),
        .rst_rf_n          (rst_rf_n),
        .rf_rx_valid       (rf_rx_valid),
        .rf_rx_ready       (rf_rx_ready),
        .rf_rx_iq          (rf_rx_iq),
        .rf_tx_valid       (rf_tx_valid),
        .rf_tx_ready       (rf_tx_ready),
        .rf_tx_iq          (rf_tx_iq),
        .s_axi_awvalid     (s_axi_awvalid),
        .s_axi_awready     (s_axi_awready),
        .s_axi_awaddr      (s_axi_awaddr),
        .s_axi_awprot      (s_axi_awprot),
        .s_axi_wvalid      (s_axi_wvalid),
        .s_axi_wready      (s_axi_wready),
        .s_axi_wdata       (s_axi_wdata),
        .s_axi_wstrb       (s_axi_wstrb),
        .s_axi_bvalid      (s_axi_bvalid),
        .s_axi_bready      (s_axi_bready),
        .s_axi_bresp       (s_axi_bresp),
        .s_axi_arvalid     (s_axi_arvalid),
        .s_axi_arready     (s_axi_arready),
        .s_axi_araddr      (s_axi_araddr),
        .s_axi_arprot      (s_axi_arprot),
        .s_axi_rvalid      (s_axi_rvalid),
        .s_axi_rready      (s_axi_rready),
        .s_axi_rdata       (s_axi_rdata),
        .s_axi_rresp       (s_axi_rresp),
        .bb_dma_req_valid  (bb_dma_req_valid),
        .bb_dma_req_ready  (bb_dma_req_ready),
        .bb_dma_req_we     (bb_dma_req_we),
        .bb_dma_req_addr   (bb_dma_req_addr),
        .bb_dma_req_wdata  (bb_dma_req_wdata),
        .bb_dma_resp_valid (bb_dma_resp_valid),
        .bb_dma_resp_rdata (bb_dma_resp_rdata),
        .bb_irq            (bb_irq)
    );

    integer err_cnt;
    reg [31:0] rval;
    reg [31:0] y0_val, y1_val;
    reg [31:0] fir_exp [0:7];
    reg [31:0] fir_in_vec [0:7];
    reg [31:0] dma_cap [0:15];
    reg [31:0] dma_addr_cap [0:15];
    reg [31:0] tx_cap [0:15];
    reg [31:0] frame_exp [0:7];
    integer    dma_cnt;
    integer    tx_cnt;
    integer    idx;
    integer    wait_cycles;
    reg        bank_f1, bank_f2;

    // 100 MHz system clock (10 ns period)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Asynchronous RF I/Q clock (17 ns period, non-integer ratio vs 10 ns)
    initial clk_rf_iq = 1'b0;
    always #8.5 clk_rf_iq = ~clk_rf_iq;

    // Capture autonomous DMA writeback beats on clk domain
    always @(posedge clk) begin
        if (rst_n && bb_dma_req_valid && bb_dma_req_ready && bb_dma_req_we) begin
            if (dma_cnt < 16) begin
                dma_cap[dma_cnt]      <= bb_dma_req_wdata;
                dma_addr_cap[dma_cnt] <= bb_dma_req_addr;
            end
            dma_cnt <= dma_cnt + 1;
        end
    end

    // Capture TX async Gray-FIFO stream on clk_rf_iq domain
    always @(posedge clk_rf_iq) begin
        if (rst_rf_n && rf_tx_valid && rf_tx_ready) begin
            if (tx_cnt < 16) begin
                tx_cap[tx_cnt] <= rf_tx_iq;
            end
            tx_cnt <= tx_cnt + 1;
        end
    end

    task axi_write;
        input [31:0] addr;
        input [31:0] data;
        begin
            @(posedge clk);
            s_axi_awaddr  <= addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            wait (s_axi_awready && s_axi_wready);
            @(posedge clk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            wait (s_axi_bvalid);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    task axi_read;
        input  [31:0] addr;
        output [31:0] data;
        begin
            @(posedge clk);
            s_axi_araddr  <= addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;
            wait (s_axi_arready);
            @(posedge clk);
            s_axi_arvalid <= 1'b0;
            wait (s_axi_rvalid);
            data = s_axi_rdata;
            @(posedge clk);
            s_axi_rready  <= 1'b0;
        end
    endtask

    task rf_push_iq;
        input [31:0] sample;
        begin
            @(posedge clk_rf_iq);
            rf_rx_valid <= 1'b1;
            rf_rx_iq    <= sample;
            while (!rf_rx_ready) begin
                @(posedge clk_rf_iq);
            end
            @(posedge clk_rf_iq);
            rf_rx_valid <= 1'b0;
        end
    endtask

    task check_eq32;
        input [31:0] got;
        input [31:0] exp;
        input [159:0] tag;
        begin
            if (got !== exp) begin
                $display("[FAIL] %0s: got 0x%08X, exp 0x%08X", tag, got, exp);
                err_cnt = err_cnt + 1;
            end else begin
                $display("[PASS] %0s: 0x%08X", tag, got);
            end
        end
    endtask

    task check_bit;
        input got;
        input exp;
        input [159:0] tag;
        begin
            if (got !== exp) begin
                $display("[FAIL] %0s: got %b, exp %b", tag, got, exp);
                err_cnt = err_cnt + 1;
            end else begin
                $display("[PASS] %0s: %b", tag, got);
            end
        end
    endtask

    initial begin
        err_cnt           = 0;
        dma_cnt           = 0;
        tx_cnt            = 0;
        rst_n             = 1'b0;
        rst_rf_n          = 1'b0;
        rf_rx_valid       = 1'b0;
        rf_rx_iq          = 32'd0;
        rf_tx_ready       = 1'b1;
        bb_dma_req_ready  = 1'b1;
        bb_dma_resp_valid = 1'b0;
        bb_dma_resp_rdata = 32'd0;
        s_axi_awvalid     = 1'b0;
        s_axi_awaddr      = 32'd0;
        s_axi_awprot      = 3'd0;
        s_axi_wvalid      = 1'b0;
        s_axi_wdata       = 32'd0;
        s_axi_wstrb       = 4'hF;
        s_axi_bready      = 1'b0;
        s_axi_arvalid     = 1'b0;
        s_axi_araddr      = 32'd0;
        s_axi_arprot      = 3'd0;
        s_axi_rready      = 1'b0;

        repeat (4) @(posedge clk);
        rst_n    = 1'b1;
        rst_rf_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Check VERSION and AXI4-Lite OKAY
        axi_read(ADDR_VERSION, rval);
        check_eq32(rval, 32'hFB02_0001, "VERSION_V2");
        check_bit(bb_irq, 1'b0, "IRQ_INIT_LOW");

        // 2. Radix-2 FFT Butterfly Engine Tests
        axi_write(ADDR_CTRL, 32'h0000_0001);

        // Test 2a: W = 1 + 0j (32767, 0)
        axi_write(ADDR_FFT_A, {16'sd8192,  16'sd4096});
        axi_write(ADDR_FFT_B, {16'sd4096, -16'sd2048});
        axi_write(ADDR_FFT_W, {16'sd32767, 16'sd0});
        axi_write(ADDR_CTRL, 32'h0000_0003);
        repeat (3) @(posedge clk);
        check_bit(bb_irq, 1'b1, "FFT_IRQ_FIRE");
        axi_read(ADDR_FFT_Y0, y0_val);
        axi_read(ADDR_FFT_Y1, y1_val);
        check_eq32(y0_val, {16'sd12288, 16'sd2048}, "FFT_T1_Y0");
        check_eq32(y1_val, {16'sd4096,  16'sd6144}, "FFT_T1_Y1");
        axi_write(ADDR_STATUS, 32'h0000_0001);
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "FFT_IRQ_CLR");

        // Test 2b: W = 0 - 1j (0, -32768)
        axi_write(ADDR_FFT_A, {16'sd10000, 16'sd2000});
        axi_write(ADDR_FFT_B, {16'sd4000,  16'sd6000});
        axi_write(ADDR_FFT_W, {16'sd0,    -16'sd32768});
        axi_write(ADDR_CTRL, 32'h0000_0003);
        repeat (3) @(posedge clk);
        axi_read(ADDR_FFT_Y0, y0_val);
        axi_read(ADDR_FFT_Y1, y1_val);
        check_eq32(y0_val, {16'sd16000, -16'sd2000}, "FFT_T2_Y0");
        check_eq32(y1_val, {16'sd4000,   16'sd6000}, "FFT_T2_Y1");
        axi_write(ADDR_STATUS, 32'h0000_0001);

        // Test 2c: General twiddle W = 0.7071 - 0.7071j (23170, -23170)
        axi_write(ADDR_FFT_A, {16'sd12000, -16'sd4000});
        axi_write(ADDR_FFT_B, {16'sd8000,   16'sd8000});
        axi_write(ADDR_FFT_W, {16'sd23170, -16'sd23170});
        axi_write(ADDR_CTRL, 32'h0000_0003);
        repeat (3) @(posedge clk);
        axi_read(ADDR_FFT_Y0, y0_val);
        axi_read(ADDR_FFT_Y1, y1_val);
        check_eq32(y0_val, {16'sd23313, -16'sd4000}, "FFT_T3_Y0");
        check_eq32(y1_val, {16'sd687,   -16'sd4000}, "FFT_T3_Y1");
        axi_write(ADDR_STATUS, 32'h0000_0001);

        // 3. 8-Tap FIR Channel Equalizer Tests
        axi_write(ADDR_FIR_COEFF_01, {16'sd8192, 16'sd16384});
        axi_write(ADDR_FIR_COEFF_23, {16'sd2048, 16'sd4096});
        axi_write(ADDR_FIR_COEFF_45, {16'sd0,    16'sd0});
        axi_write(ADDR_FIR_COEFF_67, {16'sd0,    16'sd0});
        axi_write(ADDR_CTRL, 32'h0000_0011);

        fir_in_vec[0] = 32'd16384; fir_exp[0] = 32'd8192;
        fir_in_vec[1] = 32'd0;     fir_exp[1] = 32'd4096;
        fir_in_vec[2] = 32'd0;     fir_exp[2] = 32'd2048;
        fir_in_vec[3] = 32'd0;     fir_exp[3] = 32'd1024;
        fir_in_vec[4] = 32'd0;     fir_exp[4] = 32'd0;
        fir_in_vec[5] = 32'd16384; fir_exp[5] = 32'd8192;
        fir_in_vec[6] = 32'd16384; fir_exp[6] = 32'd12288;
        fir_in_vec[7] = 32'd0;     fir_exp[7] = 32'd6144;

        for (idx = 0; idx < 8; idx = idx + 1) begin
            axi_write(ADDR_FIR_IN, fir_in_vec[idx]);
            axi_read(ADDR_FIR_OUT, rval);
            check_eq32(rval, fir_exp[idx], "FIR_CONV");
        end
        check_bit(bb_irq, 1'b1, "FIR_IRQ_FIRE");
        axi_write(ADDR_STATUS, 32'h0000_0002);
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "FIR_IRQ_CLR");

        // 4. IEEE 802.3 CRC-32 ("123456789" -> 0xCBF43926)
        axi_write(ADDR_CTRL, 32'h0000_0005);
        axi_write(ADDR_CRC_DATA, 32'h31);
        axi_write(ADDR_CRC_DATA, 32'h32);
        axi_write(ADDR_CRC_DATA, 32'h33);
        axi_write(ADDR_CRC_DATA, 32'h34);
        axi_write(ADDR_CRC_DATA, 32'h35);
        axi_write(ADDR_CRC_DATA, 32'h36);
        axi_write(ADDR_CRC_DATA, 32'h37);
        axi_write(ADDR_CRC_DATA, 32'h38);
        axi_write(ADDR_CRC_DATA, 32'h39);
        axi_read(ADDR_CRC_OUT, rval);
        check_eq32(rval, 32'hCBF4_3926, "CRC32_123456789");
        check_bit(bb_irq, 1'b1, "CRC_IRQ_FIRE");
        axi_write(ADDR_STATUS, 32'h0000_0008);
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "CRC_IRQ_CLR");

        // 4b. 15-bit LFSR Scrambler round-trip check
        axi_write(ADDR_CTRL, 32'h0000_0009);
        axi_write(ADDR_SCR_DATA, 32'h0000_00A5);
        axi_read(ADDR_SCR_DATA, rval);
        y0_val = rval & 32'h0000_00FF;
        axi_write(ADDR_CTRL, 32'h0000_0009);
        axi_write(ADDR_SCR_DATA, y0_val);
        axi_read(ADDR_SCR_DATA, rval);
        check_eq32(rval & 32'h0000_00FF, 32'h0000_00A5, "SCR_ROUNDTRIP");

        // 5. QPSK Soft-Decision LLR Demapper (all 4 quadrants)
        axi_write(ADDR_DEMAP_IQ, {16'sd16384,  16'sd16384});
        axi_write(ADDR_CTRL, 32'h0000_0041);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h0000_7F7F, "QPSK_Q1");

        axi_write(ADDR_DEMAP_IQ, {-16'sd16384, 16'sd16384});
        axi_write(ADDR_CTRL, 32'h0000_0041);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h0000_7F80, "QPSK_Q2");

        axi_write(ADDR_DEMAP_IQ, {-16'sd16384, -16'sd16384});
        axi_write(ADDR_CTRL, 32'h0000_0041);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h0000_8080, "QPSK_Q3");

        axi_write(ADDR_DEMAP_IQ, {16'sd16384, -16'sd16384});
        axi_write(ADDR_CTRL, 32'h0000_0041);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h0000_807F, "QPSK_Q4");

        // 6. 16-QAM Soft-Decision LLR Demapper (all 4 quadrants)
        axi_write(ADDR_DEMAP_IQ, {16'sd24576,  16'sd24576});
        axi_write(ADDR_CTRL, 32'h0000_0061);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'hC07F_C07F, "16QAM_Q1_OUTER");

        axi_write(ADDR_DEMAP_IQ, {-16'sd8192,  16'sd8192});
        axi_write(ADDR_CTRL, 32'h0000_0061);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h4040_40C0, "16QAM_Q2_INNER");

        axi_write(ADDR_DEMAP_IQ, {-16'sd24576, -16'sd24576});
        axi_write(ADDR_CTRL, 32'h0000_0061);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'hC080_C080, "16QAM_Q3_OUTER");

        axi_write(ADDR_DEMAP_IQ, {16'sd8192,  -16'sd8192});
        axi_write(ADDR_CTRL, 32'h0000_0061);
        axi_read(ADDR_DEMAP_LLR, rval);
        check_eq32(rval, 32'h40C0_4040, "16QAM_Q4_INNER");

        check_bit(bb_irq, 1'b1, "DEMAP_IRQ_FIRE");
        axi_write(ADDR_STATUS, 32'h0000_0004);
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "DEMAP_IRQ_CLR");

        // 7. v2 Autonomous Streaming Test:
        //    clk_rf_iq (17 ns) -> Async Gray RX FIFO -> Ping-Pong FFT SRAM -> Batch FFT -> DMA WB + TX Gray FIFO
        axi_write(ADDR_FFT_W,    {16'sd32767, 16'sd0}); // W = 1 + 0j
        axi_write(ADDR_DMA_BASE, DMA_DST_BASE);
        axi_write(ADDR_DMA_LEN,  32'd8);                // 8 words = 4 radix-2 butterflies
        // dma_en[0] | pingpong_en[2] | tx_push_en[3] | dma_irq_en[4]
        axi_write(ADDR_DMA_CTRL, 32'h0000_001D);

        // Expected outputs for W = 1+0j (32767/32768 round-to-nearest):
        // Pair 0: A=(8192,4096),  B=(4096,-2048) -> Y0=(12288,2048), Y1=(4096,6144)
        // Pair 1: A=(4000,2000),  B=(2000,1000)  -> Y0=(6000,3000),  Y1=(2000,1000)
        // Pair 2: A=(-1000,500),  B=(3000,-1500) -> Y0=(2000,-1000), Y1=(-4000,2000)
        // Pair 3: A=(6000,-6000), B=(2000,2000)  -> Y0=(8000,-4000), Y1=(4000,-8000)
        frame_exp[0] = {16'sd12288,  16'sd2048};
        frame_exp[1] = {16'sd4096,   16'sd6144};
        frame_exp[2] = {16'sd6000,   16'sd3000};
        frame_exp[3] = {16'sd2000,   16'sd1000};
        frame_exp[4] = {16'sd2000,  -16'sd1000};
        frame_exp[5] = {-16'sd4000,  16'sd2000};
        frame_exp[6] = {16'sd8000,  -16'sd4000};
        frame_exp[7] = {16'sd4000,  -16'sd8000};

        // Frame 1 pushed on asynchronous clk_rf_iq domain (NO CPU butterfly polling!)
        rf_push_iq({16'sd8192,   16'sd4096});
        rf_push_iq({16'sd4096,  -16'sd2048});
        rf_push_iq({16'sd4000,   16'sd2000});
        rf_push_iq({16'sd2000,   16'sd1000});
        rf_push_iq({-16'sd1000,  16'sd500});
        rf_push_iq({16'sd3000,  -16'sd1500});
        rf_push_iq({16'sd6000,  -16'sd6000});
        rf_push_iq({16'sd2000,   16'sd2000});

        // Wait for autonomous Frame 1 DMA completion
        wait_cycles = 0;
        while (dma_cnt < 8 && wait_cycles < 400) begin
            @(posedge clk);
            wait_cycles = wait_cycles + 1;
        end
        axi_read(ADDR_DMA_STATUS, rval);
        bank_f1 = rval[2];
        check_bit(rval[0], 1'b1, "DMA_F1_DONE");
        check_bit(bb_irq,  1'b1, "DMA_F1_IRQ");

        for (idx = 0; idx < 8; idx = idx + 1) begin
            check_eq32(dma_addr_cap[idx], DMA_DST_BASE + (idx * 4), "DMA_F1_ADDR");
            check_eq32(dma_cap[idx],      frame_exp[idx],           "DMA_F1_DATA");
        end
        axi_write(ADDR_DMA_STATUS, 32'h0000_0021); // W1C dma_done & fft_frame_done
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "DMA_F1_IRQ_CLR");

        // Frame 2 pushed on clk_rf_iq to verify Ping-Pong bank toggle (0 -> 1)
        rf_push_iq({16'sd8192,   16'sd4096});
        rf_push_iq({16'sd4096,  -16'sd2048});
        rf_push_iq({16'sd4000,   16'sd2000});
        rf_push_iq({16'sd2000,   16'sd1000});
        rf_push_iq({-16'sd1000,  16'sd500});
        rf_push_iq({16'sd3000,  -16'sd1500});
        rf_push_iq({16'sd6000,  -16'sd6000});
        rf_push_iq({16'sd2000,   16'sd2000});

        wait_cycles = 0;
        while (dma_cnt < 16 && wait_cycles < 400) begin
            @(posedge clk);
            wait_cycles = wait_cycles + 1;
        end
        axi_read(ADDR_DMA_STATUS, rval);
        bank_f2 = rval[2];
        check_bit(bank_f1 ^ bank_f2, 1'b1, "PINGPONG_BANK_TOGGLE");

        for (idx = 0; idx < 8; idx = idx + 1) begin
            check_eq32(dma_cap[8 + idx], frame_exp[idx], "DMA_F2_DATA");
        end

        // Wait for async Gray TX FIFO drain on clk_rf_iq
        wait_cycles = 0;
        while (tx_cnt < 16 && wait_cycles < 400) begin
            @(posedge clk_rf_iq);
            wait_cycles = wait_cycles + 1;
        end
        for (idx = 0; idx < 8; idx = idx + 1) begin
            check_eq32(tx_cap[idx],     frame_exp[idx], "TX_FIFO_F1");
            check_eq32(tx_cap[8 + idx], frame_exp[idx], "TX_FIFO_F2");
        end

        if (err_cnt == 0) begin
            $display("PASS: tb_fmx_bb_modem");
        end else begin
            $display("FMX-BB TESTS FAILED: %0d errors", err_cnt);
            $fatal(1, "FMX-BB verification failed");
        end
        $finish;
    end
endmodule
