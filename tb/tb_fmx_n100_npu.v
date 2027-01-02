// Self-checking testbench for FMX-N100 8x8 INT8 Systolic Array NPU
// Strict Verilog-2005 (Icarus -g2005 & Verilator compatible)
//
// Tests:
//   1. Exact 8x8 signed INT8 GEMM with bias, arithmetic right-shift, and ReLU:
//      C = clamp_s8(ReLU((A * B + bias) >>> shift)) vs inline golden nested loop.
//   2. Non-ReLU negative value saturation test (clamping to -128 and +127).
//   3. Atomic epoch / cap_id verification on every DMA transaction + Cap-NoC err fault abort.

`timescale 1ns/1ps

module tb_fmx_n100_npu;

    reg         clk;
    reg         rst_n;

    // MMIO signals
    reg         mmio_we;
    reg         mmio_re;
    reg  [7:0]  mmio_addr;
    reg  [31:0] mmio_wdata;
    wire [31:0] mmio_rdata;
    wire        irq;

    // Cap-NoC DMA signals
    wire        req_valid;
    reg         req_ready;
    wire        req_we;
    wire [31:0] req_addr;
    wire [31:0] req_wdata;
    wire [3:0]  req_wmask;
    wire [15:0] req_epoch;
    wire [3:0]  req_cap_id;
    reg         rvalid;
    reg  [31:0] rdata;
    reg         err;

    // Register offsets
    localparam [7:0] REG_CTRL        = 8'h00;
    localparam [7:0] REG_STATUS      = 8'h04;
    localparam [7:0] REG_PERF_CYCLES = 8'h08;
    localparam [7:0] REG_WEIGHT_BASE = 8'h0C;
    localparam [7:0] REG_ACT_BASE    = 8'h10;
    localparam [7:0] REG_OUT_BASE    = 8'h14;
    localparam [7:0] REG_BIAS_BASE   = 8'h18;
    localparam [7:0] REG_EPOCH       = 8'h1C;
    localparam [7:0] REG_CAP_ID      = 8'h20;
    localparam [7:0] REG_VERSION     = 8'h24;

    // Base addresses inside mock SRAM (word-addressed 256 words = 1024 bytes)
    localparam [31:0] BASE_W    = 32'h0000_0000; // words 0..15
    localparam [31:0] BASE_A    = 32'h0000_0040; // words 16..31
    localparam [31:0] BASE_BIAS = 32'h0000_0080; // words 32..39
    localparam [31:0] BASE_O    = 32'h0000_00C0; // words 48..63

    // Mock Cap-NoC memory
    reg [31:0] mem [0:255];

    // Tag checker & fault injection controls
    reg [15:0] exp_epoch;
    reg [3:0]  exp_cap_id;
    reg        check_tags_en;
    integer    txn_count;
    reg        inject_err_en;
    integer    inject_err_at_txn;
    reg        tag_mismatch;

    // Reference matrices
    reg signed [7:0]  mat_a    [0:63];
    reg signed [7:0]  mat_b    [0:63];
    reg signed [31:0] vec_bias [0:7];
    reg signed [7:0]  gold_c   [0:63];

    // Instantiate DUT
    fmx_n100_npu dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .mmio_we    (mmio_we),
        .mmio_re    (mmio_re),
        .mmio_addr  (mmio_addr),
        .mmio_wdata (mmio_wdata),
        .mmio_rdata (mmio_rdata),
        .irq        (irq),
        .req_valid  (req_valid),
        .req_ready  (req_ready),
        .req_we     (req_we),
        .req_addr   (req_addr),
        .req_wdata  (req_wdata),
        .req_wmask  (req_wmask),
        .req_epoch  (req_epoch),
        .req_cap_id (req_cap_id),
        .rvalid     (rvalid),
        .rdata      (rdata),
        .err        (err)
    );

    // 100 MHz clock
    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // Mock Cap-NoC Responder with atomic tag checking & fault injection
    reg        pending_rsp;
    reg        pending_we;
    reg [7:0]  pending_widx;
    reg [31:0] pending_wdata;
    reg [3:0]  pending_wmask;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_ready     <= 1'b1;
            rvalid        <= 1'b0;
            rdata         <= 32'd0;
            err           <= 1'b0;
            pending_rsp   <= 1'b0;
            pending_we    <= 1'b0;
            pending_widx  <= 8'd0;
            pending_wdata <= 32'd0;
            pending_wmask <= 4'd0;
            txn_count     <= 0;
            tag_mismatch  <= 1'b0;
        end else begin
            rvalid <= 1'b0;
            err    <= 1'b0;

            if (pending_rsp) begin
                pending_rsp <= 1'b0;
                if (pending_we) begin
                    if (pending_wmask[0]) mem[pending_widx][7:0]   <= pending_wdata[7:0];
                    if (pending_wmask[1]) mem[pending_widx][15:8]  <= pending_wdata[15:8];
                    if (pending_wmask[2]) mem[pending_widx][23:16] <= pending_wdata[23:16];
                    if (pending_wmask[3]) mem[pending_widx][31:24] <= pending_wdata[31:24];
                    rdata <= 32'd0;
                end else begin
                    rdata <= mem[pending_widx];
                end
                rvalid <= 1'b1;
            end else if (req_valid && req_ready) begin
                txn_count <= txn_count + 1;
                if (check_tags_en && ((req_epoch !== exp_epoch) || (req_cap_id !== exp_cap_id))) begin
                    $display("FAIL: Cap-NoC tag mismatch at txn %0d: got epoch=%0d cap_id=%0d, expected epoch=%0d cap_id=%0d",
                             txn_count, req_epoch, req_cap_id, exp_epoch, exp_cap_id);
                    tag_mismatch <= 1'b1;
                    $fatal(1);
                end

                if (inject_err_en && (txn_count == inject_err_at_txn)) begin
                    err <= 1'b1;
                end else begin
                    pending_rsp   <= 1'b1;
                    pending_we    <= req_we;
                    pending_widx  <= req_addr[9:2];
                    pending_wdata <= req_wdata;
                    pending_wmask <= req_wmask;
                end
            end
        end
    end

    // MMIO helper tasks
    task mmio_write;
        input [7:0]  addr;
        input [31:0] data;
        begin
            @(posedge clk);
            mmio_we    <= 1'b1;
            mmio_re    <= 1'b0;
            mmio_addr  <= addr;
            mmio_wdata <= data;
            @(posedge clk);
            mmio_we    <= 1'b0;
            mmio_addr  <= 8'd0;
            mmio_wdata <= 32'd0;
        end
    endtask

    task mmio_read;
        input  [7:0]  addr;
        output [31:0] data;
        begin
            @(negedge clk);
            mmio_re   = 1'b1;
            mmio_addr = addr;
            #1;
            data = mmio_rdata;
            @(posedge clk);
            mmio_re   = 1'b0;
            mmio_addr = 8'd0;
        end
    endtask

    // Pack mat_a, mat_b, vec_bias into mock memory
    task load_matrices_to_mem;
        integer idx;
        begin
            for (idx = 0; idx < 16; idx = idx + 1) begin
                mem[idx]      = {mat_b[idx*4 + 3], mat_b[idx*4 + 2], mat_b[idx*4 + 1], mat_b[idx*4 + 0]};
                mem[16 + idx] = {mat_a[idx*4 + 3], mat_a[idx*4 + 2], mat_a[idx*4 + 1], mat_a[idx*4 + 0]};
                mem[48 + idx] = 32'hA5A5_A5A5; // sentinel
            end
            for (idx = 0; idx < 8; idx = idx + 1) begin
                mem[32 + idx] = vec_bias[idx];
            end
        end
    endtask

    // Compute inline golden reference C = clamp_s8(ReLU((A * B + bias) >>> shift))
    task compute_golden;
        input [4:0] shift_val;
        input       relu_val;
        input       bias_val;
        integer r, c, k;
        reg signed [31:0] acc;
        reg signed [31:0] shifted;
        reg signed [31:0] actv;
        reg signed [31:0] a_ext;
        reg signed [31:0] b_ext;
        begin
            for (r = 0; r < 8; r = r + 1) begin
                for (c = 0; c < 8; c = c + 1) begin
                    acc = 32'sd0;
                    for (k = 0; k < 8; k = k + 1) begin
                        a_ext = {{24{mat_a[r*8 + k][7]}}, mat_a[r*8 + k]};
                        b_ext = {{24{mat_b[k*8 + c][7]}}, mat_b[k*8 + c]};
                        acc = acc + (a_ext * b_ext);
                    end
                    if (bias_val) begin
                        acc = acc + vec_bias[c];
                    end
                    shifted = acc >>> shift_val;
                    actv = (relu_val && (shifted < 32'sd0)) ? 32'sd0 : shifted;
                    if (actv > 32'sd127)
                        gold_c[r*8 + c] = 8'sd127;
                    else if (actv < -32'sd128)
                        gold_c[r*8 + c] = -8'sd128;
                    else
                        gold_c[r*8 + c] = actv[7:0];
                end
            end
        end
    endtask

    // Compare all 64 output elements against golden reference
    task check_outputs;
        input [127:0] test_name;
        integer r, c;
        integer widx;
        reg [31:0] word;
        reg signed [7:0] got;
        begin
            for (r = 0; r < 8; r = r + 1) begin
                for (c = 0; c < 8; c = c + 1) begin
                    widx = 48 + (r * 2) + (c >> 2);
                    word = mem[widx];
                    case (c & 3)
                        0: got = $signed(word[7:0]);
                        1: got = $signed(word[15:8]);
                        2: got = $signed(word[23:16]);
                        default: got = $signed(word[31:24]);
                    endcase
                    if (got !== gold_c[r*8 + c]) begin
                        $display("FAIL: %0s mismatch at C[%0d][%0d]: got=%0d (0x%02h), expected=%0d (0x%02h)",
                                 test_name, r, c, got, got[7:0], gold_c[r*8 + c], gold_c[r*8 + c][7:0]);
                        $fatal(1);
                    end
                end
            end
        end
    endtask

    // Poll STATUS until done or fault or timeout
    task wait_done_or_fault;
        output [31:0] status_out;
        integer timeout;
        begin
            timeout = 0;
            status_out = 32'd0;
            while ((status_out[1] == 1'b0) && (status_out[2] == 1'b0) && (timeout < 2000)) begin
                mmio_read(REG_STATUS, status_out);
                timeout = timeout + 1;
            end
            if (timeout >= 2000) begin
                $display("FAIL: Timeout waiting for NPU done/fault");
                $fatal(1);
            end
        end
    endtask

    // Main test sequence
    integer idx;
    reg [31:0] status;
    reg [31:0] ver;
    reg [31:0] cycles;

    initial begin
        rst_n             = 1'b0;
        mmio_we           = 1'b0;
        mmio_re           = 1'b0;
        mmio_addr         = 8'd0;
        mmio_wdata        = 32'd0;
        check_tags_en     = 1'b0;
        exp_epoch         = 16'd1;
        exp_cap_id        = 4'd0;
        inject_err_en     = 1'b0;
        inject_err_at_txn = 0;

        for (idx = 0; idx < 256; idx = idx + 1) mem[idx] = 32'd0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // Verify VERSION register
        mmio_read(REG_VERSION, ver);
        if (ver !== 32'hF100_0100) begin
            $display("FAIL: VERSION mismatch: got 0x%08h, expected 0xF1000100", ver);
            $fatal(1);
        end

        // Program base addresses
        mmio_write(REG_WEIGHT_BASE, BASE_W);
        mmio_write(REG_ACT_BASE,    BASE_A);
        mmio_write(REG_OUT_BASE,    BASE_O);
        mmio_write(REG_BIAS_BASE,   BASE_BIAS);

        // =====================================================================
        // TEST 1: Exact 8x8 signed INT8 GEMM with bias + shift + ReLU
        // =====================================================================
        for (idx = 0; idx < 64; idx = idx + 1) begin
            mat_a[idx] = $signed(((idx * 7) % 19) - 9);   // [-9, +9]
            mat_b[idx] = $signed(((idx * 5) % 17) - 8);   // [-8, +8]
        end
        vec_bias[0] =  32'sd12;
        vec_bias[1] = -32'sd40;
        vec_bias[2] =  32'sd5;
        vec_bias[3] =  32'sd100;
        vec_bias[4] = -32'sd25;
        vec_bias[5] =  32'sd0;
        vec_bias[6] =  32'sd64;
        vec_bias[7] = -32'sd12;

        load_matrices_to_mem();
        compute_golden(5'd2, 1'b1, 1'b1);

        exp_epoch     = 16'h002A;
        exp_cap_id    = 4'h5;
        check_tags_en = 1'b1;
        inject_err_en = 1'b0;
        txn_count     = 0;

        mmio_write(REG_EPOCH,  {16'd0, exp_epoch});
        mmio_write(REG_CAP_ID, {28'd0, exp_cap_id});
        // CTRL: irq_en=1, shift=2, bias_en=1, relu_en=1, start=1
        mmio_write(REG_CTRL, {21'd0, 1'b0, 1'b0, 1'b1, 5'd2, 1'b1, 1'b1, 1'b1});

        // Attempt mid-run epoch/cap_id mutation to verify atomic latching
        repeat (3) @(posedge clk);
        mmio_write(REG_EPOCH,  32'h0000_DEAD);
        mmio_write(REG_CAP_ID, 32'h0000_000F);

        wait_done_or_fault(status);
        if ((status[1] !== 1'b1) || (status[2] !== 1'b0)) begin
            $display("FAIL: Test 1 unexpected STATUS=0x%08h", status);
            $fatal(1);
        end
        if (txn_count !== 56) begin // 16 W + 16 A + 8 bias + 16 O = 56
            $display("FAIL: Test 1 expected 56 DMA txns, got %0d", txn_count);
            $fatal(1);
        end
        check_outputs("TEST1_GEMM_RELU");
        mmio_read(REG_PERF_CYCLES, cycles);
        $display("INFO: TEST 1 PASS (perf_cycles=%0d, txns=%0d)", cycles, txn_count);

        // Clear status
        mmio_write(REG_CTRL, 32'h0000_0200); // clear_status=1

        // =====================================================================
        // TEST 2: Non-ReLU negative & positive saturation clamp (-128 / +127)
        // =====================================================================
        for (idx = 0; idx < 64; idx = idx + 1) begin
            mat_a[idx] = -8'sd100;
            mat_b[idx] = ((idx % 8) < 4) ? 8'sd100 : -8'sd100;
        end
        for (idx = 0; idx < 8; idx = idx + 1) begin
            vec_bias[idx] = (idx < 4) ? -32'sd500 : 32'sd500;
        end
        load_matrices_to_mem();
        compute_golden(5'd0, 1'b0, 1'b1); // shift=0, relu=0, bias=1

        exp_epoch     = 16'h1234;
        exp_cap_id    = 4'h9;
        txn_count     = 0;
        mmio_write(REG_EPOCH,  {16'd0, exp_epoch});
        mmio_write(REG_CAP_ID, {28'd0, exp_cap_id});
        // CTRL: irq_en=1, shift=0, bias_en=1, relu_en=0, start=1
        mmio_write(REG_CTRL, {21'd0, 1'b0, 1'b0, 1'b1, 5'd0, 1'b1, 1'b0, 1'b1});

        wait_done_or_fault(status);
        if ((status[1] !== 1'b1) || (status[2] !== 1'b0)) begin
            $display("FAIL: Test 2 unexpected STATUS=0x%08h", status);
            $fatal(1);
        end
        check_outputs("TEST2_SAT_CLAMP");
        $display("INFO: TEST 2 PASS (clamped -128/+127 verified, txns=%0d)", txn_count);

        // Clear status
        mmio_write(REG_CTRL, 32'h0000_0200);

        // =====================================================================
        // TEST 3: Atomic epoch/cap_id + Cap-NoC err fault abort
        // =====================================================================
        exp_epoch         = 16'hBEEF;
        exp_cap_id        = 4'hC;
        check_tags_en     = 1'b1;
        inject_err_en     = 1'b1;
        inject_err_at_txn = 5;
        txn_count         = 0;

        mmio_write(REG_EPOCH,  {16'd0, exp_epoch});
        mmio_write(REG_CAP_ID, {28'd0, exp_cap_id});
        // Start with bias_en=0, relu_en=1, shift=1
        mmio_write(REG_CTRL, {21'd0, 1'b0, 1'b0, 1'b1, 5'd1, 1'b0, 1'b1, 1'b1});

        wait_done_or_fault(status);
        if ((status[0] !== 1'b0) || (status[1] !== 1'b0) || (status[2] !== 1'b1)) begin
            $display("FAIL: Test 3 expected fault=1, done=0, busy=0; got STATUS=0x%08h", status);
            $fatal(1);
        end
        if (irq !== 1'b1) begin
            $display("FAIL: Test 3 expected irq=1 on fault");
            $fatal(1);
        end
        if (txn_count > 7) begin
            $display("FAIL: Test 3 did not halt promptly on err (txns=%0d)", txn_count);
            $fatal(1);
        end
        $display("INFO: TEST 3 PASS (atomic tags verified + clean fault abort at txn %0d)", txn_count);

        $display("PASS: tb_fmx_n100_npu");
        $finish;
    end

endmodule
