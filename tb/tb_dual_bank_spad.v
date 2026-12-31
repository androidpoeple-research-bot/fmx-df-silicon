`timescale 1ns/1ps

// Standalone Verification Testbench for fmx_dual_bank_spad + fmx_sram_1rw_2048x32
// Verifies:
//   1. Concurrent CPU read/write on active Bank 0 while DMA fills shadow Bank 1
//      with zero contention (overlap_cyc_cnt > 0).
//   2. Atomic bank_swap handshake (active_bank flips 0 -> 1, shadow_ready clears).
//   3. Full data integrity across both banks after swap (including byte write masks).
//   4. Zero-bubble read-on-swap-edge safety via cpu_resp_bank tracking.
//   5. Hardware Arena bounds check asserts sticky trap_oob on out-of-bounds access.

module tb_dual_bank_spad;
    reg         clk;
    reg         rst_n;
    reg  [15:0] arena_limit;

    reg         cpu_req_valid;
    reg         cpu_req_we;
    reg  [3:0]  cpu_req_wmask;
    reg  [15:0] cpu_req_addr;
    reg  [31:0] cpu_req_wdata;
    wire        cpu_req_ready;
    wire        cpu_resp_valid;
    wire [31:0] cpu_resp_rdata;

    reg         dma_req_valid;
    reg         dma_req_we;
    reg  [3:0]  dma_req_wmask;
    reg  [10:0] dma_req_addr;
    reg  [31:0] dma_req_wdata;
    wire        dma_req_ready;
    wire        dma_resp_valid;
    wire [31:0] dma_resp_rdata;
    reg         dma_busy;
    reg         dma_done;

    reg         bank_swap;
    wire        swap_ack;
    wire        active_bank;
    wire        shadow_ready;
    wire        trap_oob;
    wire [31:0] swap_cnt;
    wire [31:0] cpu_access_cnt;
    wire [31:0] dma_access_cnt;
    wire [31:0] overlap_cyc_cnt;

    fmx_dual_bank_spad dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .arena_limit     (arena_limit),
        .cpu_req_valid   (cpu_req_valid),
        .cpu_req_we      (cpu_req_we),
        .cpu_req_wmask   (cpu_req_wmask),
        .cpu_req_addr    (cpu_req_addr),
        .cpu_req_wdata   (cpu_req_wdata),
        .cpu_req_ready   (cpu_req_ready),
        .cpu_resp_valid  (cpu_resp_valid),
        .cpu_resp_rdata  (cpu_resp_rdata),
        .dma_req_valid   (dma_req_valid),
        .dma_req_we      (dma_req_we),
        .dma_req_wmask   (dma_req_wmask),
        .dma_req_addr    (dma_req_addr),
        .dma_req_wdata   (dma_req_wdata),
        .dma_req_ready   (dma_req_ready),
        .dma_resp_valid  (dma_resp_valid),
        .dma_resp_rdata  (dma_resp_rdata),
        .dma_busy        (dma_busy),
        .dma_done        (dma_done),
        .bank_swap       (bank_swap),
        .swap_ack        (swap_ack),
        .active_bank     (active_bank),
        .shadow_ready    (shadow_ready),
        .trap_oob        (trap_oob),
        .swap_cnt        (swap_cnt),
        .cpu_access_cnt  (cpu_access_cnt),
        .dma_access_cnt  (dma_access_cnt),
        .overlap_cyc_cnt (overlap_cyc_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i;
    integer errors;
    reg [31:0] exp_b0 [0:63];
    reg [31:0] exp_b1 [0:63];

    task clear_inputs;
        begin
            cpu_req_valid = 1'b0;
            cpu_req_we    = 1'b0;
            cpu_req_wmask = 4'hF;
            cpu_req_addr  = 16'd0;
            cpu_req_wdata = 32'd0;
            dma_req_valid = 1'b0;
            dma_req_we    = 1'b0;
            dma_req_wmask = 4'hF;
            dma_req_addr  = 11'd0;
            dma_req_wdata = 32'd0;
            dma_busy      = 1'b0;
            dma_done      = 1'b0;
            bank_swap     = 1'b0;
        end
    endtask

    initial begin
        errors      = 0;
        rst_n       = 1'b0;
        arena_limit = 16'd1024;
        clear_inputs();

        for (i = 0; i < 64; i = i + 1) begin
            exp_b0[i] = 32'hA000_0000 + i;
            exp_b1[i] = 32'hB100_0000 + (i * 32'h11);
        end

        repeat (3) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;

        // -----------------------------------------------------------------
        // Phase 1: Concurrent CPU writes to Bank 0 & DMA writes to Bank 1
        // -----------------------------------------------------------------
        for (i = 0; i < 64; i = i + 1) begin
            @(negedge clk);
            cpu_req_valid = 1'b1;
            cpu_req_we    = 1'b1;
            cpu_req_wmask = 4'hF;
            cpu_req_addr  = i[15:0];
            cpu_req_wdata = exp_b0[i];

            dma_req_valid = 1'b1;
            dma_req_we    = 1'b1;
            dma_req_wmask = 4'hF;
            dma_req_addr  = i[10:0];
            dma_req_wdata = exp_b1[i];
            dma_busy      = (i < 63);
            dma_done      = (i == 63);
        end

        @(negedge clk);
        clear_inputs();

        if (overlap_cyc_cnt != 32'd64) begin
            $display("FAIL: Expected overlap_cyc_cnt=64, got %0d", overlap_cyc_cnt);
            errors = errors + 1;
        end
        if (shadow_ready != 1'b1) begin
            $display("FAIL: Expected shadow_ready=1 after dma_done");
            errors = errors + 1;
        end

        // -----------------------------------------------------------------
        // Phase 2: Byte-mask partial write check on Bank 0 word 5
        // -----------------------------------------------------------------
        @(negedge clk);
        cpu_req_valid = 1'b1;
        cpu_req_we    = 1'b1;
        cpu_req_wmask = 4'b0010;
        cpu_req_addr  = 16'd5;
        cpu_req_wdata = 32'h0000_5A00;
        exp_b0[5]     = (exp_b0[5] & 32'hFFFF_00FF) | 32'h0000_5A00;

        @(negedge clk);
        clear_inputs();

        // -----------------------------------------------------------------
        // Phase 3: Read-on-swap-edge check + atomic bank swap (0 -> 1)
        // -----------------------------------------------------------------
        @(negedge clk);
        cpu_req_valid = 1'b1;
        cpu_req_we    = 1'b0;
        cpu_req_addr  = 16'd5;
        bank_swap     = 1'b1;
        dma_busy      = 1'b0;

        @(posedge clk);
        #1;
        if (!swap_ack || active_bank != 1'b1 || shadow_ready != 1'b0) begin
            $display("FAIL: Bank swap failed (ack=%0d active=%0d shadow_rdy=%0d)",
                     swap_ack, active_bank, shadow_ready);
            errors = errors + 1;
        end
        if (!cpu_resp_valid || cpu_resp_rdata !== exp_b0[5]) begin
            $display("FAIL: Read-on-swap-edge mismatch: got 0x%08h exp 0x%08h (v=%0d)",
                     cpu_resp_rdata, exp_b0[5], cpu_resp_valid);
            errors = errors + 1;
        end

        @(negedge clk);
        clear_inputs();

        // -----------------------------------------------------------------
        // Phase 4: After swap, CPU reads Bank 1 & DMA reads back Bank 0
        // -----------------------------------------------------------------
        for (i = 0; i < 64; i = i + 1) begin
            @(negedge clk);
            cpu_req_valid = 1'b1;
            cpu_req_we    = 1'b0;
            cpu_req_addr  = i[15:0];

            dma_req_valid = 1'b1;
            dma_req_we    = 1'b0;
            dma_req_addr  = i[10:0];

            @(posedge clk);
            #1;
            if (!cpu_resp_valid || cpu_resp_rdata !== exp_b1[i]) begin
                $display("FAIL: Post-swap CPU Bank1[%0d] got 0x%08h exp 0x%08h",
                         i, cpu_resp_rdata, exp_b1[i]);
                errors = errors + 1;
            end
            if (!dma_resp_valid || dma_resp_rdata !== exp_b0[i]) begin
                $display("FAIL: Post-swap DMA Bank0[%0d] got 0x%08h exp 0x%08h",
                         i, dma_resp_rdata, exp_b0[i]);
                errors = errors + 1;
            end
        end

        @(negedge clk);
        clear_inputs();

        // -----------------------------------------------------------------
        // Phase 5: Out-of-bounds Arena trap verification
        // -----------------------------------------------------------------
        @(negedge clk);
        cpu_req_valid = 1'b1;
        cpu_req_we    = 1'b0;
        cpu_req_addr  = 16'd1024; // Equal to arena_limit -> OOB trap

        @(posedge clk);
        #1;
        if (!trap_oob) begin
            $display("FAIL: Expected trap_oob=1 for addr=1024 (arena_limit=1024)");
            errors = errors + 1;
        end
        if (cpu_resp_valid) begin
            $display("FAIL: cpu_resp_valid must stay 0 on OOB access");
            errors = errors + 1;
        end

        @(negedge clk);
        clear_inputs();

        $display("DUAL_BANK_SPAD_TB | Swaps=%0d | CPU=%0d | DMA=%0d | Overlap=%0d | OOB=%0d | Errors=%0d",
                 swap_cnt, cpu_access_cnt, dma_access_cnt, overlap_cyc_cnt, trap_oob, errors);
        if (errors == 0) $display("PASS");
        else             $display("FAIL");
        $finish;
    end
endmodule
