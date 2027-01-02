// Self-Checking Verilog-2005 Testbench for FMX-B200 OFDM Baseband DSP Engine
// Dual-simulator (Icarus -g2005 & Verilator) compatible
// Tests:
//   1. End-to-end QPSK TX -> 16-pt IFFT -> Loopback -> 16-pt FFT -> QPSK RX
//      (bit-exact 32-bit payload recovery + CRC-16/CCITT match)
//   2. End-to-end 16-QAM TX -> 16-pt IFFT -> Loopback -> 16-pt FFT -> 16-QAM RX
//      (bit-exact 64-bit payload recovery + CRC-16/CCITT match)
//   3. Atomic epoch[15:0] & cap_id[3:0] snapshot on Cap-NoC DMA writeback
//      (mid-flight CAP_CFG mutation does not alter active burst)
//      + corrupted-symbol CRC-16 error detection
`timescale 1ns/1ps

module tb_fmx_b200_baseband;
    reg         clk;
    reg         rst_n;

    // AXI4-Lite Slave signals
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

    // Cap-NoC DMA Master signals
    wire        dma_req_valid;
    reg         dma_req_ready;
    wire        dma_req_we;
    wire [3:0]  dma_req_wmask;
    wire [3:0]  dma_req_cap_id;
    wire [15:0] dma_req_epoch;
    wire [31:0] dma_req_addr;
    wire [31:0] dma_req_wdata;
    reg         dma_resp_valid;
    wire        dma_resp_ready;
    reg  [31:0] dma_resp_rdata;
    reg  [2:0]  dma_resp_status;
    reg         dma_resp_err;

    wire        bb_irq;

    // Register map addresses (canonical base 0x5008_0000)
    localparam [31:0] BB_BASE           = 32'h5008_0000;
    localparam [31:0] ADDR_CTRL         = BB_BASE + 32'h00;
    localparam [31:0] ADDR_STATUS       = BB_BASE + 32'h04;
    localparam [31:0] ADDR_VERSION      = BB_BASE + 32'h08;
    localparam [31:0] ADDR_CAP_CFG      = BB_BASE + 32'h0C;
    localparam [31:0] ADDR_DMA_BASE     = BB_BASE + 32'h10;
    localparam [31:0] ADDR_TX_PAY_LO    = BB_BASE + 32'h14;
    localparam [31:0] ADDR_TX_PAY_HI    = BB_BASE + 32'h18;
    localparam [31:0] ADDR_RX_PAY_LO    = BB_BASE + 32'h1C;
    localparam [31:0] ADDR_RX_PAY_HI    = BB_BASE + 32'h20;
    localparam [31:0] ADDR_CRC_STATUS   = BB_BASE + 32'h24;
    localparam [31:0] ADDR_CORRUPT_MASK = BB_BASE + 32'h28;
    localparam [31:0] ADDR_FFT_ERR_INFO = BB_BASE + 32'h2C;

    // Expected test vectors (verified with Python reference script)
    localparam [31:0] QPSK_PAYLOAD       = 32'hA53C_96F1;
    localparam [15:0] QPSK_CRC16_EXP     = 16'h2F44;
    localparam [31:0] QAM16_PAYLOAD_LO   = 32'h89AB_CDEF;
    localparam [31:0] QAM16_PAYLOAD_HI   = 32'h0123_4567;
    localparam [15:0] QAM16_CRC16_EXP    = 16'h986B;

    localparam [3:0]  TEST_CAP_ID        = 4'h7;
    localparam [15:0] TEST_EPOCH         = 16'h0042;
    localparam [31:0] TEST_DMA_BASE      = 32'h2000_1000;

    fmx_b200_baseband dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .s_axi_awvalid   (s_axi_awvalid),
        .s_axi_awready   (s_axi_awready),
        .s_axi_awaddr    (s_axi_awaddr),
        .s_axi_awprot    (s_axi_awprot),
        .s_axi_wvalid    (s_axi_wvalid),
        .s_axi_wready    (s_axi_wready),
        .s_axi_wdata     (s_axi_wdata),
        .s_axi_wstrb     (s_axi_wstrb),
        .s_axi_bvalid    (s_axi_bvalid),
        .s_axi_bready    (s_axi_bready),
        .s_axi_bresp     (s_axi_bresp),
        .s_axi_arvalid   (s_axi_arvalid),
        .s_axi_arready   (s_axi_arready),
        .s_axi_araddr    (s_axi_araddr),
        .s_axi_arprot    (s_axi_arprot),
        .s_axi_rvalid    (s_axi_rvalid),
        .s_axi_rready    (s_axi_rready),
        .s_axi_rdata     (s_axi_rdata),
        .s_axi_rresp     (s_axi_rresp),
        .dma_req_valid   (dma_req_valid),
        .dma_req_ready   (dma_req_ready),
        .dma_req_we      (dma_req_we),
        .dma_req_wmask   (dma_req_wmask),
        .dma_req_cap_id  (dma_req_cap_id),
        .dma_req_epoch   (dma_req_epoch),
        .dma_req_addr    (dma_req_addr),
        .dma_req_wdata   (dma_req_wdata),
        .dma_resp_valid  (dma_resp_valid),
        .dma_resp_ready  (dma_resp_ready),
        .dma_resp_rdata  (dma_resp_rdata),
        .dma_resp_status (dma_resp_status),
        .dma_resp_err    (dma_resp_err),
        .bb_irq          (bb_irq)
    );

    // 100 MHz clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Simple Cap-NoC DMA responder & epoch/cap_id monitor
    reg        dma_mon_en;
    integer    dma_beats_seen;
    reg        dma_atomic_ok;
    reg [31:0] dma_last_addr;
    reg [31:0] dma_last_wdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_resp_valid  <= 1'b0;
            dma_resp_rdata  <= 32'd0;
            dma_resp_status <= 3'd0;
            dma_resp_err    <= 1'b0;
            dma_beats_seen  <= 0;
            dma_atomic_ok   <= 1'b1;
            dma_last_addr   <= 32'd0;
            dma_last_wdata  <= 32'd0;
        end else begin
            dma_resp_valid <= 1'b0;
            if (dma_req_valid && dma_req_ready) begin
                dma_resp_valid  <= 1'b1;
                dma_resp_status <= 3'd0;
                dma_resp_err    <= 1'b0;
                dma_last_addr   <= dma_req_addr;
                dma_last_wdata  <= dma_req_wdata;
                if (dma_mon_en) begin
                    if (dma_req_cap_id !== TEST_CAP_ID) begin
                        dma_atomic_ok <= 1'b0;
                        $display("FAIL: DMA beat %0d cap_id=%0h expected %0h",
                                 dma_beats_seen, dma_req_cap_id, TEST_CAP_ID);
                        $fatal(1);
                    end
                    if (dma_req_epoch !== TEST_EPOCH) begin
                        dma_atomic_ok <= 1'b0;
                        $display("FAIL: DMA beat %0d epoch=%0h expected %0h",
                                 dma_beats_seen, dma_req_epoch, TEST_EPOCH);
                        $fatal(1);
                    end
                    if (dma_req_addr !== (TEST_DMA_BASE + (dma_beats_seen * 4))) begin
                        $display("FAIL: DMA beat %0d addr=%08h expected %08h",
                                 dma_beats_seen, dma_req_addr, TEST_DMA_BASE + (dma_beats_seen * 4));
                        $fatal(1);
                    end
                    dma_beats_seen <= dma_beats_seen + 1;
                end
            end
        end
    end

    // AXI4-Lite Write Task
    task axi_write;
        input [31:0] addr;
        input [31:0] data;
        integer tmo;
        begin
            @(posedge clk);
            s_axi_awvalid <= 1'b1;
            s_axi_awaddr  <= addr;
            s_axi_wvalid  <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_bready  <= 1'b1;
            tmo = 0;
            while (!s_axi_bvalid && tmo < 100) begin
                @(posedge clk);
                if (s_axi_awready) s_axi_awvalid <= 1'b0;
                if (s_axi_wready)  s_axi_wvalid  <= 1'b0;
                tmo = tmo + 1;
            end
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            if (!s_axi_bvalid) begin
                $display("FAIL: AXI write timeout at 0x%08h", addr);
                $fatal(1);
            end
            @(posedge clk);
            s_axi_bready <= 1'b0;
        end
    endtask

    // AXI4-Lite Read Task
    task axi_read;
        input  [31:0] addr;
        output [31:0] data;
        integer tmo;
        begin
            @(posedge clk);
            s_axi_arvalid <= 1'b1;
            s_axi_araddr  <= addr;
            s_axi_rready  <= 1'b1;
            tmo = 0;
            while (!s_axi_rvalid && tmo < 100) begin
                @(posedge clk);
                if (s_axi_arready) s_axi_arvalid <= 1'b0;
                tmo = tmo + 1;
            end
            s_axi_arvalid <= 1'b0;
            if (!s_axi_rvalid) begin
                $display("FAIL: AXI read timeout at 0x%08h", addr);
                $fatal(1);
            end
            data = s_axi_rdata;
            @(posedge clk);
            s_axi_rready <= 1'b0;
        end
    endtask

    // Poll STATUS[0] (done)
    task wait_done;
        output [31:0] status_out;
        integer polls;
        begin
            polls = 0;
            status_out = 32'd0;
            while (!status_out[0] && polls < 500) begin
                axi_read(ADDR_STATUS, status_out);
                polls = polls + 1;
            end
            if (!status_out[0]) begin
                $display("FAIL: Timeout waiting for FMX-B200 done (status=0x%08h)", status_out);
                $fatal(1);
            end
        end
    endtask

    reg [31:0] rd_val;
    reg [31:0] rx_lo;
    reg [31:0] rx_hi;
    reg [31:0] crc_val;
    reg [31:0] fft_info;
    reg signed [15:0] tx0_re;
    reg signed [15:0] rx0_re;
    integer err0;

    initial begin
        // Init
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
        dma_req_ready = 1'b1;
        dma_mon_en    = 1'b0;

        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (3) @(posedge clk);

        // Sanity check VERSION register
        axi_read(ADDR_VERSION, rd_val);
        if (rd_val !== 32'hFB02_0200) begin
            $display("FAIL: VERSION mismatch got 0x%08h expected 0xFB020200", rd_val);
            $fatal(1);
        end

        // ---------------------------------------------------------------------
        // TEST 1: QPSK TX -> 16-pt IFFT -> Loopback -> 16-pt FFT -> QPSK RX
        // ---------------------------------------------------------------------
        axi_write(ADDR_TX_PAY_LO, QPSK_PAYLOAD);
        axi_write(ADDR_TX_PAY_HI, 32'd0);
        // CTRL: irq_en=1, mod_mode=0 (QPSK), start=1, dma_en=0, loopback_en=1, corrupt_en=0
        axi_write(ADDR_CTRL, 32'h0000_0015);
        wait_done(rd_val);

        axi_read(ADDR_RX_PAY_LO, rx_lo);
        axi_read(ADDR_CRC_STATUS, crc_val);
        axi_read(ADDR_FFT_ERR_INFO, fft_info);
        tx0_re = $signed(fft_info[31:16]);
        rx0_re = $signed(fft_info[15:0]);
        err0   = (tx0_re > rx0_re) ? (tx0_re - rx0_re) : (rx0_re - tx0_re);

        if (rx_lo !== QPSK_PAYLOAD) begin
            $display("FAIL: T1 QPSK payload mismatch got 0x%08h expected 0x%08h", rx_lo, QPSK_PAYLOAD);
            $fatal(1);
        end
        if (crc_val[15:0] !== QPSK_CRC16_EXP || crc_val[31:16] !== QPSK_CRC16_EXP || !rd_val[2] || rd_val[3]) begin
            $display("FAIL: T1 QPSK CRC mismatch status=0x%08h crc=0x%08h exp=0x%04h",
                     rd_val, crc_val, QPSK_CRC16_EXP);
            $fatal(1);
        end
        if (err0 > 2) begin
            $display("FAIL: T1 QPSK FFT round-trip error %0d LSB (tx0=%0d rx0=%0d)", err0, tx0_re, rx0_re);
            $fatal(1);
        end
        if (!bb_irq) begin
            $display("FAIL: T1 bb_irq not asserted with irq_en=1");
            $fatal(1);
        end
        axi_write(ADDR_STATUS, 32'h0000_0011); // W1C done + dma_done
        $display("PASS: T1 QPSK loopback (payload=0x%08h crc16=0x%04h err0=%0d LSB)",
                 rx_lo, crc_val[15:0], err0);

        // ---------------------------------------------------------------------
        // TEST 2: 16-QAM TX -> 16-pt IFFT -> Loopback -> 16-pt FFT -> 16-QAM RX
        // ---------------------------------------------------------------------
        axi_write(ADDR_TX_PAY_LO, QAM16_PAYLOAD_LO);
        axi_write(ADDR_TX_PAY_HI, QAM16_PAYLOAD_HI);
        // CTRL: irq_en=1, mod_mode=1 (16-QAM), start=1, dma_en=0, loopback_en=1, corrupt_en=0
        axi_write(ADDR_CTRL, 32'h0000_0017);
        wait_done(rd_val);

        axi_read(ADDR_RX_PAY_LO, rx_lo);
        axi_read(ADDR_RX_PAY_HI, rx_hi);
        axi_read(ADDR_CRC_STATUS, crc_val);
        axi_read(ADDR_FFT_ERR_INFO, fft_info);
        tx0_re = $signed(fft_info[31:16]);
        rx0_re = $signed(fft_info[15:0]);
        err0   = (tx0_re > rx0_re) ? (tx0_re - rx0_re) : (rx0_re - tx0_re);

        if (rx_lo !== QAM16_PAYLOAD_LO || rx_hi !== QAM16_PAYLOAD_HI) begin
            $display("FAIL: T2 16-QAM payload mismatch got 0x%08h_%08h expected 0x%08h_%08h",
                     rx_hi, rx_lo, QAM16_PAYLOAD_HI, QAM16_PAYLOAD_LO);
            $fatal(1);
        end
        if (crc_val[15:0] !== QAM16_CRC16_EXP || crc_val[31:16] !== QAM16_CRC16_EXP || !rd_val[2] || rd_val[3]) begin
            $display("FAIL: T2 16-QAM CRC mismatch status=0x%08h crc=0x%08h exp=0x%04h",
                     rd_val, crc_val, QAM16_CRC16_EXP);
            $fatal(1);
        end
        if (err0 > 2) begin
            $display("FAIL: T2 16-QAM FFT round-trip error %0d LSB (tx0=%0d rx0=%0d)", err0, tx0_re, rx0_re);
            $fatal(1);
        end
        axi_write(ADDR_STATUS, 32'h0000_0011);
        $display("PASS: T2 16-QAM loopback (payload=0x%08h_%08h crc16=0x%04h err0=%0d LSB)",
                 rx_hi, rx_lo, crc_val[15:0], err0);

        // ---------------------------------------------------------------------
        // TEST 3: Atomic epoch/cap_id on Cap-NoC DMA + Corrupted-Symbol CRC Error
        // ---------------------------------------------------------------------
        dma_mon_en     = 1'b1;
        dma_beats_seen = 0;
        axi_write(ADDR_CAP_CFG,      {TEST_EPOCH, 12'd0, TEST_CAP_ID});
        axi_write(ADDR_DMA_BASE,     TEST_DMA_BASE);
        axi_write(ADDR_TX_PAY_LO,    QPSK_PAYLOAD);
        axi_write(ADDR_CORRUPT_MASK, 32'h0000_7FFF);
        // CTRL: irq_en=1, mod_mode=0 (QPSK), start=1, dma_en=1, loopback_en=1, corrupt_en=1
        axi_write(ADDR_CTRL, 32'h0000_003D);

        // Mutate CAP_CFG while transaction is in flight — active DMA must retain snapshot!
        repeat (4) @(posedge clk);
        axi_write(ADDR_CAP_CFG, {16'hBEEF, 12'd0, 4'hF});

        wait_done(rd_val);
        dma_mon_en = 1'b0;

        if (!rd_val[3] || rd_val[2]) begin
            $display("FAIL: T3 expected CRC error on corrupted symbol (status=0x%08h)", rd_val);
            $fatal(1);
        end
        if (!rd_val[4]) begin
            $display("FAIL: T3 expected dma_done=1 (status=0x%08h)", rd_val);
            $fatal(1);
        end
        if (dma_beats_seen !== 16 || !dma_atomic_ok) begin
            $display("FAIL: T3 DMA beats=%0d atomic_ok=%b (expected 16, 1)", dma_beats_seen, dma_atomic_ok);
            $fatal(1);
        end
        if (dma_req_we !== 1'b1 && dma_beats_seen == 0) begin
            $display("FAIL: T3 DMA write never occurred");
            $fatal(1);
        end
        $display("PASS: T3 atomic epoch=0x%04h/cap_id=0x%0h (16 beats) + CRC error detected",
                 TEST_EPOCH, TEST_CAP_ID);

        $display("PASS: tb_fmx_b200_baseband");
        $finish;
    end
endmodule
