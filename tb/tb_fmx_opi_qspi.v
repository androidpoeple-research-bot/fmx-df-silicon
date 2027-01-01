`timescale 1ns/1ps

// Self-Checking Verification Testbench for fmx_opi_qspi_mem (Pure Verilog-2005)
// Verifies:
//   1. OPI PSRAM 4-beat burst write & read with OPI_LATENCY=4 timing check.
//   2. QSPI Flash XIP read returns preloaded firmware word cleanly.
//   3. QSPI Flash write protection returns resp_err=1 and does not corrupt XIP data.
//   4. CMO clean/invalidate + DMA fence stall/release ordering:
//      - fence_ack stays 0 while cmo_pending or gpu_dma_busy or bb_dma_busy is high.
//      - fence_ack asserts 1 strictly after all CMO ops and DMA bursts drain.
//   5. Prints "PASS: tb_fmx_opi_qspi" on zero errors.

module tb_fmx_opi_qspi;
    localparam integer OPI_LATENCY  = 4;
    localparam integer QSPI_LATENCY = 2;
    localparam integer CMO_LATENCY  = 3;

    reg         clk;
    reg         rst_n;

    reg         req_valid;
    reg         req_we;
    reg  [3:0]  req_wmask;
    reg  [3:0]  req_burst_len;
    reg  [31:0] req_addr;
    reg  [31:0] req_wdata;
    wire        req_ready;
    wire        resp_valid;
    wire        resp_last;
    wire        resp_err;
    wire [31:0] resp_rdata;

    reg         cmo_clean_req;
    reg         cmo_inv_req;
    wire        cmo_done;
    wire        cmo_pending;
    reg         gpu_dma_busy;
    reg         bb_dma_busy;
    reg         fence_req;
    wire        fence_ack;
    wire        fence_stalled;

    wire        opi_cs_n;
    wire        opi_ck;
    wire        opi_rwds_oe;
    wire        opi_rwds_out;
    reg         opi_rwds_in;
    wire        opi_dq_oe;
    wire [7:0]  opi_dq_out;
    reg  [7:0]  opi_dq_in;

    wire        qspi_cs_n;
    wire        qspi_ck;
    wire        qspi_io_oe;
    wire [3:0]  qspi_io_out;
    reg  [3:0]  qspi_io_in;

    wire [31:0] opi_rd_cnt;
    wire [31:0] opi_wr_cnt;
    wire [31:0] qspi_rd_cnt;
    wire [31:0] qspi_wr_err_cnt;
    wire [31:0] cmo_ops_cnt;
    wire [31:0] fence_stall_cnt;

    fmx_opi_qspi_mem #(
        .OPI_LATENCY  (OPI_LATENCY),
        .QSPI_LATENCY (QSPI_LATENCY),
        .CMO_LATENCY  (CMO_LATENCY)
    ) dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .req_valid       (req_valid),
        .req_we          (req_we),
        .req_wmask       (req_wmask),
        .req_burst_len   (req_burst_len),
        .req_addr        (req_addr),
        .req_wdata       (req_wdata),
        .req_ready       (req_ready),
        .resp_valid      (resp_valid),
        .resp_last       (resp_last),
        .resp_err        (resp_err),
        .resp_rdata      (resp_rdata),
        .cmo_clean_req   (cmo_clean_req),
        .cmo_inv_req     (cmo_inv_req),
        .cmo_done        (cmo_done),
        .cmo_pending     (cmo_pending),
        .gpu_dma_busy    (gpu_dma_busy),
        .bb_dma_busy     (bb_dma_busy),
        .fence_req       (fence_req),
        .fence_ack       (fence_ack),
        .fence_stalled   (fence_stalled),
        .opi_cs_n        (opi_cs_n),
        .opi_ck          (opi_ck),
        .opi_rwds_oe     (opi_rwds_oe),
        .opi_rwds_out    (opi_rwds_out),
        .opi_rwds_in     (opi_rwds_in),
        .opi_dq_oe       (opi_dq_oe),
        .opi_dq_out      (opi_dq_out),
        .opi_dq_in       (opi_dq_in),
        .qspi_cs_n       (qspi_cs_n),
        .qspi_ck         (qspi_ck),
        .qspi_io_oe      (qspi_io_oe),
        .qspi_io_out     (qspi_io_out),
        .qspi_io_in      (qspi_io_in),
        .opi_rd_cnt      (opi_rd_cnt),
        .opi_wr_cnt      (opi_wr_cnt),
        .qspi_rd_cnt     (qspi_rd_cnt),
        .qspi_wr_err_cnt (qspi_wr_err_cnt),
        .cmo_ops_cnt     (cmo_ops_cnt),
        .fence_stall_cnt (fence_stall_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i;
    integer errors;
    integer cyc;
    reg [31:0] exp_burst [0:3];
    reg        saw_done;

    task clear_inputs;
        begin
            req_valid     = 1'b0;
            req_we        = 1'b0;
            req_wmask     = 4'hF;
            req_burst_len = 4'd0;
            req_addr      = 32'd0;
            req_wdata     = 32'd0;
            cmo_clean_req = 1'b0;
            cmo_inv_req   = 1'b0;
            gpu_dma_busy  = 1'b0;
            bb_dma_busy   = 1'b0;
            fence_req     = 1'b0;
            opi_rwds_in   = 1'b0;
            opi_dq_in     = 8'h00;
            qspi_io_in    = 4'h0;
        end
    endtask

    initial begin
        errors = 0;
        clear_inputs();
        rst_n = 1'b0;

        // Preload QSPI Flash XIP aperture with known boot words
        dut.qspi_mem[0] = 32'hF00D_0001;
        dut.qspi_mem[1] = 32'hCAFE_BABE;

        exp_burst[0] = 32'h1122_3344;
        exp_burst[1] = 32'h5566_7788;
        exp_burst[2] = 32'h99AA_BBCC;
        exp_burst[3] = 32'hDDEE_FF00;

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // ---------------------------------------------------------------------
        // Test 1: OPI PSRAM 4-beat burst write (single-word beats + latency check)
        // ---------------------------------------------------------------------
        for (i = 0; i < 4; i = i + 1) begin
            @(negedge clk);
            req_valid     = 1'b1;
            req_we        = 1'b1;
            req_wmask     = 4'hF;
            req_burst_len = 4'd0;
            req_addr      = 32'h1000_0000 + (i * 4);
            req_wdata     = exp_burst[i];
            @(posedge clk);
            @(negedge clk);
            req_valid = 1'b0;

            cyc = 0;
            while (!resp_valid && cyc < 16) begin
                @(posedge clk);
                #1;
                cyc = cyc + 1;
            end
            if (!resp_valid || resp_err || !resp_last) begin
                $display("FAIL: OPI write beat %0d bad resp (valid=%b err=%b last=%b)", i, resp_valid, resp_err, resp_last);
                errors = errors + 1;
            end
            if (cyc < OPI_LATENCY) begin
                $display("FAIL: OPI write beat %0d latency too short (%0d < %0d)", i, cyc, OPI_LATENCY);
                errors = errors + 1;
            end
        end

        // ---------------------------------------------------------------------
        // Test 2: OPI PSRAM 4-beat burst read back & verify data integrity
        // ---------------------------------------------------------------------
        @(negedge clk);
        req_valid     = 1'b1;
        req_we        = 1'b0;
        req_burst_len = 4'd3; // 4 beats
        req_addr      = 32'h1000_0000;
        @(posedge clk);
        @(negedge clk);
        req_valid = 1'b0;

        i = 0;
        cyc = 0;
        while (i < 4 && cyc < 32) begin
            @(posedge clk);
            #1;
            cyc = cyc + 1;
            if (resp_valid) begin
                if (resp_err || resp_rdata !== exp_burst[i]) begin
                    $display("FAIL: OPI burst read beat %0d got 0x%08X exp 0x%08X err=%b", i, resp_rdata, exp_burst[i], resp_err);
                    errors = errors + 1;
                end
                if ((i == 3) && !resp_last) begin
                    $display("FAIL: OPI burst read missing resp_last on beat 3");
                    errors = errors + 1;
                end
                i = i + 1;
            end
        end
        if (i != 4) begin
            $display("FAIL: OPI burst read returned only %0d beats", i);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 3: QSPI Flash XIP read returns preloaded firmware word (0x2000_0000)
        // ---------------------------------------------------------------------
        @(negedge clk);
        req_valid     = 1'b1;
        req_we        = 1'b0;
        req_burst_len = 4'd1; // 2 beats
        req_addr      = 32'h2000_0000;
        @(posedge clk);
        @(negedge clk);
        req_valid = 1'b0;

        i = 0;
        cyc = 0;
        while (i < 2 && cyc < 16) begin
            @(posedge clk);
            #1;
            cyc = cyc + 1;
            if (resp_valid) begin
                if (resp_err) begin
                    $display("FAIL: QSPI XIP read unexpected resp_err");
                    errors = errors + 1;
                end
                if (i == 0 && resp_rdata !== 32'hF00D_0001) begin
                    $display("FAIL: QSPI beat 0 got 0x%08X exp 0xF00D0001", resp_rdata);
                    errors = errors + 1;
                end
                if (i == 1 && resp_rdata !== 32'hCAFE_BABE) begin
                    $display("FAIL: QSPI beat 1 got 0x%08X exp 0xCAFEBABE", resp_rdata);
                    errors = errors + 1;
                end
                i = i + 1;
            end
        end

        // ---------------------------------------------------------------------
        // Test 4: QSPI Flash XIP Read-Only Protection (write -> resp_err = 1)
        // ---------------------------------------------------------------------
        @(negedge clk);
        req_valid     = 1'b1;
        req_we        = 1'b1;
        req_burst_len = 4'd0;
        req_addr      = 32'h2000_0000;
        req_wdata     = 32'hBAD0_BEEF;
        @(posedge clk);
        #1;
        if (!resp_valid || !resp_err) begin
            cyc = 0;
            while (!resp_valid && cyc < 8) begin
                @(negedge clk);
                req_valid = 1'b0;
                @(posedge clk);
                #1;
                cyc = cyc + 1;
            end
        end
        @(negedge clk);
        req_valid = 1'b0;
        if (!resp_valid || !resp_err) begin
            $display("FAIL: QSPI write did not assert resp_err (valid=%b err=%b)", resp_valid, resp_err);
            errors = errors + 1;
        end
        if (dut.qspi_mem[0] !== 32'hF00D_0001) begin
            $display("FAIL: QSPI write corrupted read-only Flash memory!");
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 4b: Verify 0x0000_0000 (S0 SRAM window) is unmapped in QSPI/OPI
        // ---------------------------------------------------------------------
        @(negedge clk);
        req_valid     = 1'b1;
        req_we        = 1'b0;
        req_burst_len = 4'd0;
        req_addr      = 32'h0000_0000;
        @(posedge clk);
        #1;
        if (!resp_valid || !resp_err) begin
            cyc = 0;
            while (!resp_valid && cyc < 8) begin
                @(negedge clk);
                req_valid = 1'b0;
                @(posedge clk);
                #1;
                cyc = cyc + 1;
            end
        end
        @(negedge clk);
        req_valid = 1'b0;
        if (!resp_valid || !resp_err) begin
            $display("FAIL: 0x0000_0000 did not return unmapped resp_err (valid=%b err=%b)", resp_valid, resp_err);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // Test 5: CMO + DMA Fence Stall / Release Ordering
        // ---------------------------------------------------------------------
        @(negedge clk);
        cmo_clean_req = 1'b1;
        gpu_dma_busy  = 1'b1;
        bb_dma_busy   = 1'b1;
        fence_req     = 1'b1;
        @(posedge clk);
        @(negedge clk);
        cmo_clean_req = 1'b0;

        saw_done = 1'b0;
        repeat (CMO_LATENCY + 2) begin
            @(posedge clk);
            #1;
            if (fence_ack) begin
                $display("FAIL: fence_ack asserted prematurely while DMA busy!");
                errors = errors + 1;
            end
            if (!fence_stalled) begin
                $display("FAIL: fence_stalled not asserted while CMO/DMA busy!");
                errors = errors + 1;
            end
            if (cmo_done) begin
                saw_done = 1'b1;
            end
        end
        if (!saw_done) begin
            $display("FAIL: cmo_done never pulsed for cmo_clean_req!");
            errors = errors + 1;
        end

        // Release GPU DMA only — BB DMA still active, fence must stay stalled
        @(negedge clk);
        gpu_dma_busy = 1'b0;
        @(posedge clk);
        #1;
        if (fence_ack || !fence_stalled) begin
            $display("FAIL: fence released while bb_dma_busy still active!");
            errors = errors + 1;
        end

        // Release BB DMA — fence_ack must assert cleanly
        @(negedge clk);
        bb_dma_busy = 1'b0;
        @(posedge clk);
        @(posedge clk);
        #1;
        if (!fence_ack || fence_stalled) begin
            $display("FAIL: fence_ack failed to assert after CMO and DMA drained (ack=%b stalled=%b)", fence_ack, fence_stalled);
            errors = errors + 1;
        end

        // Drop fence_req and verify clean deassertion
        @(negedge clk);
        fence_req = 1'b0;
        @(posedge clk);
        #1;
        if (fence_ack) begin
            $display("FAIL: fence_ack remained asserted after fence_req cleared!");
            errors = errors + 1;
        end

        if (opi_rd_cnt != 32'd4 || opi_wr_cnt != 32'd4 || qspi_rd_cnt != 32'd2 || qspi_wr_err_cnt != 32'd1 || cmo_ops_cnt != 32'd1) begin
            $display("FAIL: Counter mismatch rd=%0d wr=%0d qrd=%0d qerr=%0d cmo=%0d",
                     opi_rd_cnt, opi_wr_cnt, qspi_rd_cnt, qspi_wr_err_cnt, cmo_ops_cnt);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: tb_fmx_opi_qspi");
        end else begin
            $display("FAIL: tb_fmx_opi_qspi (%0d errors)", errors);
        end
        $finish;
    end

endmodule
