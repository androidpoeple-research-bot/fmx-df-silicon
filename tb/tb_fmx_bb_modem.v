// Self-Checking Verilog-2005 Testbench for FMX-BB Wireless Baseband Accelerator
// Verilator + Icarus Verilog compatible
// Tests:
//   1. VERSION register & AXI4-Lite handshake
//   2. Q1.15 Complex Radix-2 FFT Butterfly (W = 1+0j, W = 0-1j, W = 0.7071-0.7071j)
//   3. 8-Tap FIR impulse response & multi-sample convolution
//   4. IEEE 802.3 CRC-32 of ASCII "123456789" == 32'hCBF43926 + 15-bit LFSR Scrambler
//   5. QPSK & 16-QAM Soft-Decision LLR Demapper across all 4 quadrants
//   6. bb_irq firing and clean W1C clearing
`timescale 1ns/1ps

module tb_fmx_bb_modem;
    reg         clk;
    reg         rst_n;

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
    wire        bb_irq;

    // Register byte offsets
    localparam [31:0] ADDR_CTRL         = 32'h0000_0000;
    localparam [31:0] ADDR_STATUS       = 32'h0000_0004;
    localparam [31:0] ADDR_FFT_A        = 32'h0000_0010;
    localparam [31:0] ADDR_FFT_B        = 32'h0000_0014;
    localparam [31:0] ADDR_FFT_W        = 32'h0000_0018;
    localparam [31:0] ADDR_FFT_Y0       = 32'h0000_001C;
    localparam [31:0] ADDR_FFT_Y1       = 32'h0000_0020;
    localparam [31:0] ADDR_FIR_IN       = 32'h0000_0024;
    localparam [31:0] ADDR_FIR_OUT      = 32'h0000_0028;
    localparam [31:0] ADDR_FIR_COEFF_01 = 32'h0000_002C;
    localparam [31:0] ADDR_FIR_COEFF_23 = 32'h0000_0030;
    localparam [31:0] ADDR_FIR_COEFF_45 = 32'h0000_0034;
    localparam [31:0] ADDR_FIR_COEFF_67 = 32'h0000_0038;
    localparam [31:0] ADDR_CRC_DATA     = 32'h0000_003C;
    localparam [31:0] ADDR_CRC_OUT      = 32'h0000_0040;
    localparam [31:0] ADDR_SCR_DATA     = 32'h0000_0044;
    localparam [31:0] ADDR_DEMAP_IQ     = 32'h0000_004C;
    localparam [31:0] ADDR_DEMAP_LLR    = 32'h0000_0050;
    localparam [31:0] ADDR_VERSION      = 32'h0000_0054;

    fmx_bb_modem dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .s_axi_awvalid (s_axi_awvalid),
        .s_axi_awready (s_axi_awready),
        .s_axi_awaddr  (s_axi_awaddr),
        .s_axi_awprot  (s_axi_awprot),
        .s_axi_wvalid  (s_axi_wvalid),
        .s_axi_wready  (s_axi_wready),
        .s_axi_wdata   (s_axi_wdata),
        .s_axi_wstrb   (s_axi_wstrb),
        .s_axi_bvalid  (s_axi_bvalid),
        .s_axi_bready  (s_axi_bready),
        .s_axi_bresp   (s_axi_bresp),
        .s_axi_arvalid (s_axi_arvalid),
        .s_axi_arready (s_axi_arready),
        .s_axi_araddr  (s_axi_araddr),
        .s_axi_arprot  (s_axi_arprot),
        .s_axi_rvalid  (s_axi_rvalid),
        .s_axi_rready  (s_axi_rready),
        .s_axi_rdata   (s_axi_rdata),
        .s_axi_rresp   (s_axi_rresp),
        .bb_irq        (bb_irq)
    );

    integer err_cnt;
    reg [31:0] rval;
    reg [31:0] y0_val, y1_val;
    reg [31:0] fir_exp [0:7];
    reg [31:0] fir_in_vec [0:7];
    integer idx;

    // 100 MHz clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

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

    task check_eq32;
        input [31:0] got;
        input [31:0] exp;
        input [127:0] tag;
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
        input [127:0] tag;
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
        err_cnt       = 0;
        rst_n         = 1'b0;
        s_axi_awvalid = 1'b0;
        s_axi_awaddr  = 32'd0;
        s_axi_awprot  = 3'd0;
        s_axi_wvalid  = 1'b0;
        s_axi_wdata   = 32'd0;
        s_axi_wstrb   = 4'hF;
        s_axi_bready  = 1'b0;
        s_axi_arvalid = 1'b0;
        s_axi_araddr  = 32'd0;
        s_axi_arprot  = 3'd0;
        s_axi_rready  = 1'b0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Check VERSION and AXI4-Lite OKAY
        axi_read(ADDR_VERSION, rval);
        check_eq32(rval, 32'hFB01_0001, "VERSION");
        check_bit(bb_irq, 1'b0, "IRQ_INIT_LOW");

        // 2. Radix-2 FFT Butterfly Engine Tests
        // Enable irq_en (bit 0)
        axi_write(ADDR_CTRL, 32'h0000_0001);

        // Test 2a: W = 1 + 0j (32767, 0)
        // A = (8192, 4096), B = (4096, -2048) -> Y0 = (12288, 2048), Y1 = (4096, 6144)
        axi_write(ADDR_FFT_A, {16'sd8192,  16'sd4096});
        axi_write(ADDR_FFT_B, {16'sd4096, -16'sd2048});
        axi_write(ADDR_FFT_W, {16'sd32767, 16'sd0});
        axi_write(ADDR_CTRL, 32'h0000_0003); // irq_en | fft_start
        repeat (3) @(posedge clk);
        check_bit(bb_irq, 1'b1, "FFT_IRQ_FIRE");
        axi_read(ADDR_FFT_Y0, y0_val);
        axi_read(ADDR_FFT_Y1, y1_val);
        check_eq32(y0_val, {16'sd12288, 16'sd2048}, "FFT_T1_Y0");
        check_eq32(y1_val, {16'sd4096,  16'sd6144}, "FFT_T1_Y1");
        axi_write(ADDR_STATUS, 32'h0000_0001); // W1C fft_done
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "FFT_IRQ_CLR");

        // Test 2b: W = 0 - 1j (0, -32768)
        // A = (10000, 2000), B = (4000, 6000) -> Y0 = (16000, -2000), Y1 = (4000, 6000)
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
        // A = (12000, -4000), B = (8000, 8000) -> Y0 = (23313, -4000), Y1 = (687, -4000)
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
        axi_write(ADDR_FIR_COEFF_01, {16'sd8192, 16'sd16384}); // h1, h0
        axi_write(ADDR_FIR_COEFF_23, {16'sd2048, 16'sd4096});  // h3, h2
        axi_write(ADDR_FIR_COEFF_45, {16'sd0,    16'sd0});
        axi_write(ADDR_FIR_COEFF_67, {16'sd0,    16'sd0});
        axi_write(ADDR_CTRL, 32'h0000_0011); // irq_en | fir_clear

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
        axi_write(ADDR_STATUS, 32'h0000_0002); // W1C fir_done
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "FIR_IRQ_CLR");

        // 4. IEEE 802.3 CRC-32 ("123456789" -> 0xCBF43926)
        axi_write(ADDR_CTRL, 32'h0000_0005); // irq_en | crc_init
        axi_write(ADDR_CRC_DATA, 32'h31); // '1'
        axi_write(ADDR_CRC_DATA, 32'h32); // '2'
        axi_write(ADDR_CRC_DATA, 32'h33); // '3'
        axi_write(ADDR_CRC_DATA, 32'h34); // '4'
        axi_write(ADDR_CRC_DATA, 32'h35); // '5'
        axi_write(ADDR_CRC_DATA, 32'h36); // '6'
        axi_write(ADDR_CRC_DATA, 32'h37); // '7'
        axi_write(ADDR_CRC_DATA, 32'h38); // '8'
        axi_write(ADDR_CRC_DATA, 32'h39); // '9'
        axi_read(ADDR_CRC_OUT, rval);
        check_eq32(rval, 32'hCBF4_3926, "CRC32_123456789");
        check_bit(bb_irq, 1'b1, "CRC_IRQ_FIRE");
        axi_write(ADDR_STATUS, 32'h0000_0008); // W1C crc_done
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "CRC_IRQ_CLR");

        // 4b. 15-bit LFSR Scrambler smoke check (round-trip self-inverse)
        axi_write(ADDR_CTRL, 32'h0000_0009); // irq_en | scr_init
        axi_write(ADDR_SCR_DATA, 32'h0000_00A5);
        axi_read(ADDR_SCR_DATA, rval);
        y0_val = rval & 32'h0000_00FF;
        // Re-init same seed and scramble the scrambled byte back to 0xA5
        axi_write(ADDR_CTRL, 32'h0000_0009);
        axi_write(ADDR_SCR_DATA, y0_val);
        axi_read(ADDR_SCR_DATA, rval);
        check_eq32(rval & 32'h0000_00FF, 32'h0000_00A5, "SCR_ROUNDTRIP");

        // 5. QPSK Soft-Decision LLR Demapper (all 4 quadrants)
        axi_write(ADDR_DEMAP_IQ, {16'sd16384,  16'sd16384});
        axi_write(ADDR_CTRL, 32'h0000_0041); // irq_en | demap_start (mod_mode=0)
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
        axi_write(ADDR_CTRL, 32'h0000_0061); // irq_en | demap_start | mod_mode=1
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
        axi_write(ADDR_STATUS, 32'h0000_0004); // W1C demap_done
        @(posedge clk);
        check_bit(bb_irq, 1'b0, "DEMAP_IRQ_CLR");

        if (err_cnt == 0) begin
            $display("ALL FMX-BB TESTS PASSED!");
        end else begin
            $display("FMX-BB TESTS FAILED: %0d errors", err_cnt);
            $fatal(1, "FMX-BB verification failed");
        end
        $finish;
    end
endmodule
