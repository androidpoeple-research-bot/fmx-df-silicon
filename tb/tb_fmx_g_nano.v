`timescale 1ns/1ps

// Self-checking Verilog-2005 testbench for FMX-G Nano v2 (Verilator + Icarus compatible)
// Verifies:
//   (a) 4-warp concurrent execution with 3-stage pipelined VMUL / VMAC / VDOT4
//       exact bit-level accuracy (explicitly initializing sync VRF/SHM without
//       relying on async reset)
//   (b) RAW hazard scoreboard stall verification (back-to-back VMUL -> VADD -> VST_SHM)
//   (c) EXEC_MASK predicated divergence (masked lanes untouched)
//   (d) 2D Tile DMA strided transfer (ext -> SHM and SHM -> ext) with
//       arena_limit OOB write protection
//   (e) Prints PASS: tb_fmx_g_nano on success

module tb_fmx_g_nano;

    localparam LANES      = 8;
    localparam NUM_WARPS  = 4;
    localparam SHM_WORDS  = 1024;
    localparam IMEM_DEPTH = 256;
    localparam REG_COUNT  = 16;
    localparam DATA_W     = 32;
    localparam ADDR_W     = 16;
    localparam IMEM_AW    = 8;

    // Opcodes
    localparam [3:0] OP_VNOP      = 4'h0;
    localparam [3:0] OP_VADD      = 4'h1;
    localparam [3:0] OP_VSUB      = 4'h2;
    localparam [3:0] OP_VAND      = 4'h3;
    localparam [3:0] OP_VOR       = 4'h4;
    localparam [3:0] OP_VXOR      = 4'h5;
    localparam [3:0] OP_VMUL      = 4'h6;
    localparam [3:0] OP_VMAC      = 4'h7;
    localparam [3:0] OP_VDOT4     = 4'h8;
    localparam [3:0] OP_VLD_SHM   = 4'h9;
    localparam [3:0] OP_VST_SHM   = 4'hA;
    localparam [3:0] OP_S_SETMASK = 4'hB;
    localparam [3:0] OP_VBARRIER  = 4'hC;
    localparam [3:0] OP_VHALT     = 4'hD;

    localparam [15:0] STRIDE_WL   = 16'hC000; // lane_stride=1, warp_stride=1

    // DUT signals
    reg                   clk;
    reg                   rst_n;
    reg                   start;
    wire                  busy;
    wire                  done;
    reg  [ADDR_W-1:0]     arena_limit;
    wire                  oob_sticky;
    wire [LANES-1:0]      lane_oob_mask;

    reg                   imem_wr_en;
    reg  [IMEM_AW-1:0]    imem_wr_addr;
    reg  [31:0]           imem_wr_data;

    reg                   shm_ext_wr_en;
    reg                   shm_ext_rd_en;
    reg  [ADDR_W-1:0]     shm_ext_addr;
    reg  [DATA_W-1:0]     shm_ext_wdata;
    wire [DATA_W-1:0]     shm_ext_rdata;

    // 2D Tile DMA signals
    reg                   dma_start;
    reg                   dma_dir;
    reg  [31:0]           dma_ext_base;
    reg  [15:0]           dma_shm_base;
    reg  [7:0]            dma_line_words;
    reg  [7:0]            dma_rows;
    reg  [15:0]           dma_ext_stride;
    wire                  dma_busy;
    wire                  dma_done;
    wire                  dma_req_valid;
    reg                   dma_req_ready;
    wire                  dma_req_we;
    wire [31:0]           dma_req_addr;
    wire [31:0]           dma_req_wdata;
    reg                   dma_resp_valid;
    reg  [31:0]           dma_resp_rdata;

    wire [31:0]           perf_cycles;
    wire [31:0]           perf_alu_ops;

    fmx_g_nano #(
        .LANES      (LANES),
        .NUM_WARPS  (NUM_WARPS),
        .SHM_WORDS  (SHM_WORDS),
        .IMEM_DEPTH (IMEM_DEPTH),
        .REG_COUNT  (REG_COUNT),
        .DATA_W     (DATA_W),
        .ADDR_W     (ADDR_W),
        .IMEM_AW    (IMEM_AW)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .start          (start),
        .busy           (busy),
        .done           (done),
        .arena_limit    (arena_limit),
        .oob_sticky     (oob_sticky),
        .lane_oob_mask  (lane_oob_mask),
        .imem_wr_en     (imem_wr_en),
        .imem_wr_addr   (imem_wr_addr),
        .imem_wr_data   (imem_wr_data),
        .shm_ext_wr_en  (shm_ext_wr_en),
        .shm_ext_rd_en  (shm_ext_rd_en),
        .shm_ext_addr   (shm_ext_addr),
        .shm_ext_wdata  (shm_ext_wdata),
        .shm_ext_rdata  (shm_ext_rdata),
        .dma_start      (dma_start),
        .dma_dir        (dma_dir),
        .dma_ext_base   (dma_ext_base),
        .dma_shm_base   (dma_shm_base),
        .dma_line_words (dma_line_words),
        .dma_rows       (dma_rows),
        .dma_ext_stride (dma_ext_stride),
        .dma_busy       (dma_busy),
        .dma_done       (dma_done),
        .dma_req_valid  (dma_req_valid),
        .dma_req_ready  (dma_req_ready),
        .dma_req_we     (dma_req_we),
        .dma_req_addr   (dma_req_addr),
        .dma_req_wdata  (dma_req_wdata),
        .dma_resp_valid (dma_resp_valid),
        .dma_resp_rdata (dma_resp_rdata),
        .perf_cycles    (perf_cycles),
        .perf_alu_ops   (perf_alu_ops)
    );

    // 400 MHz target clock (2.5 ns period)
    initial clk = 1'b0;
    always #1.25 clk = ~clk;

    // Simple behavioral external memory backing the 2D Tile DMA master port
    localparam EXT_MEM_WORDS = 256;
    reg [31:0] ext_mem [0:EXT_MEM_WORDS-1];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_resp_valid <= 1'b0;
            dma_resp_rdata <= 32'd0;
        end else begin
            dma_resp_valid <= 1'b0;
            if (dma_req_valid && dma_req_ready) begin
                if (dma_req_we) begin
                    if (dma_req_addr < EXT_MEM_WORDS) begin
                        ext_mem[dma_req_addr[7:0]] <= dma_req_wdata;
                    end
                end else begin
                    dma_resp_valid <= 1'b1;
                    if (dma_req_addr < EXT_MEM_WORDS) begin
                        dma_resp_rdata <= ext_mem[dma_req_addr[7:0]];
                    end else begin
                        dma_resp_rdata <= 32'd0;
                    end
                end
            end
        end
    end

    // Instruction encoder
    function [31:0] enc;
        input [3:0]  op;
        input [3:0]  vd;
        input [3:0]  vs1;
        input [3:0]  vs2;
        input [15:0] imm16;
        begin
            enc = {op, vd, vs1, vs2, imm16};
        end
    endfunction

    // Reference signed INT8x4 dot-product -> signed INT32
    function signed [31:0] ref_dot4_s8;
        input [31:0] a;
        input [31:0] b;
        reg signed [7:0]  a0, a1, a2, a3;
        reg signed [7:0]  b0, b1, b2, b3;
        reg signed [15:0] p0, p1, p2, p3;
        begin
            a0 = a[7:0];   b0 = b[7:0];
            a1 = a[15:8];  b1 = b[15:8];
            a2 = a[23:16]; b2 = b[23:16];
            a3 = a[31:24]; b3 = b[31:24];
            p0 = a0 * b0;
            p1 = a1 * b1;
            p2 = a2 * b2;
            p3 = a3 * b3;
            ref_dot4_s8 = {{16{p0[15]}}, p0} + {{16{p1[15]}}, p1}
                        + {{16{p2[15]}}, p2} + {{16{p3[15]}}, p3};
        end
    endfunction

    // Helper tasks
    task imem_write;
        input [IMEM_AW-1:0] addr;
        input [31:0]        data;
        begin
            @(negedge clk);
            imem_wr_en   = 1'b1;
            imem_wr_addr = addr;
            imem_wr_data = data;
            @(posedge clk);
            @(negedge clk);
            imem_wr_en   = 1'b0;
        end
    endtask

    task shm_write;
        input [ADDR_W-1:0] addr;
        input [DATA_W-1:0] data;
        begin
            @(negedge clk);
            shm_ext_wr_en = 1'b1;
            shm_ext_addr  = addr;
            shm_ext_wdata = data;
            @(posedge clk);
            @(negedge clk);
            shm_ext_wr_en = 1'b0;
        end
    endtask

    task shm_read;
        input  [ADDR_W-1:0] addr;
        output [DATA_W-1:0] data;
        begin
            @(negedge clk);
            shm_ext_rd_en = 1'b1;
            shm_ext_addr  = addr;
            @(posedge clk);
            #0.2;
            data          = shm_ext_rdata;
            @(negedge clk);
            shm_ext_rd_en = 1'b0;
        end
    endtask

    task run_dma;
        input        dir;
        input [31:0] ext_base;
        input [15:0] shm_base;
        input [7:0]  line_words;
        input [7:0]  rows;
        input [15:0] ext_stride;
        integer tmo;
        begin
            @(negedge clk);
            dma_dir        = dir;
            dma_ext_base   = ext_base;
            dma_shm_base   = shm_base;
            dma_line_words = line_words;
            dma_rows       = rows;
            dma_ext_stride = ext_stride;
            dma_start      = 1'b1;
            @(posedge clk);
            @(negedge clk);
            dma_start      = 1'b0;

            tmo = 0;
            while (!dma_done && tmo < 500) begin
                @(posedge clk);
                tmo = tmo + 1;
            end
            if (!dma_done) begin
                $display("FAIL: DMA timeout (dir=%0d)", dir);
                $fatal(1, "FMX-G Nano v2 DMA timeout");
            end
        end
    endtask

    // Test variables
    integer w;
    integer l;
    integer idx;
    integer errors;
    integer timeout;
    integer r_idx;
    integer c_idx;
    reg [31:0] a_val [0:NUM_WARPS*LANES-1];
    reg [31:0] b_val [0:NUM_WARPS*LANES-1];
    reg [31:0] got;
    reg [31:0] exp_vadd;
    reg [31:0] exp_vmul;
    reg [31:0] exp_raw_dep;
    reg [31:0] exp_vmac;
    reg [31:0] exp_vdot4;
    reg [31:0] exp_mask;
    reg [7:0]  a_byte0;
    reg [7:0]  b_byte0;
    reg [31:0] exp_tile;

    initial begin
        errors         = 0;
        rst_n          = 1'b0;
        start          = 1'b0;
        arena_limit    = 16'd272;
        imem_wr_en     = 1'b0;
        imem_wr_addr   = {IMEM_AW{1'b0}};
        imem_wr_data   = 32'd0;
        shm_ext_wr_en  = 1'b0;
        shm_ext_rd_en  = 1'b0;
        shm_ext_addr   = {ADDR_W{1'b0}};
        shm_ext_wdata  = {DATA_W{1'b0}};
        dma_start      = 1'b0;
        dma_dir        = 1'b0;
        dma_ext_base   = 32'd0;
        dma_shm_base   = 16'd0;
        dma_line_words = 8'd0;
        dma_rows       = 8'd0;
        dma_ext_stride = 16'd0;
        dma_req_ready  = 1'b1;

        for (idx = 0; idx < EXT_MEM_WORDS; idx = idx + 1) begin
            ext_mem[idx] = 32'h0;
        end

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Explicitly initialize Shared Memory & VRF-loaded sources (sync 1RW SRAM
        // has NO async reset, so never rely on reset clearing memory contents).
        //   0..31    : A vectors (packed signed INT8x4)
        //   32..63   : B vectors (packed signed INT8x4)
        //   64..95   : VADD output
        //   96..127  : VMAC initial accumulator (32'd100) / output
        //   128..159 : VDOT4 initial accumulator (32'd10) / output
        //   160..191 : EXEC_MASK sentinel (0xCAFE_0000 + idx) / output
        //   192..223 : Per-lane indirect store addresses (lane 7 -> 300 OOB)
        //   224..255 : RAW hazard test output (VMUL -> VADD dependent)
        //   300      : Protected OOB guard word (0xDEAD_BEEF)
        // ---------------------------------------------------------------------
        for (idx = 0; idx < 320; idx = idx + 1) begin
            shm_write(idx[ADDR_W-1:0], 32'd0);
        end

        for (w = 0; w < NUM_WARPS; w = w + 1) begin
            for (l = 0; l < LANES; l = l + 1) begin
                idx = w * LANES + l;
                a_byte0 = -8'sd1 - l[7:0];
                b_byte0 = 8'sd7 + w[7:0];
                a_val[idx] = {8'sd2, -8'sd3, 8'sd4, a_byte0};
                b_val[idx] = {-8'sd5, -8'sd2, 8'sd3, b_byte0};

                shm_write(16'd0   + idx[ADDR_W-1:0], a_val[idx]);
                shm_write(16'd32  + idx[ADDR_W-1:0], b_val[idx]);
                shm_write(16'd96  + idx[ADDR_W-1:0], 32'd100);
                shm_write(16'd128 + idx[ADDR_W-1:0], 32'd10);
                shm_write(16'd160 + idx[ADDR_W-1:0], 32'hCAFE_0000 + idx);
                if (l == 7) begin
                    shm_write(16'd192 + idx[ADDR_W-1:0], 32'd300);
                end else begin
                    shm_write(16'd192 + idx[ADDR_W-1:0], 32'd256);
                end
            end
        end
        shm_write(16'd300, 32'hDEAD_BEEF);

        // ---------------------------------------------------------------------
        // Load multi-warp kernel testing 3-stage pipeline + RAW hazard scoreboard
        // Note: r0 is explicitly loaded from SHM (0..31 -> used as 0 offset base
        // only where needed; here we load r1=A, r2=B, and keep r0 zeroed via SHM
        // or use indirect base). Load r0=0 explicitly from addr 255 first? Better:
        // write 0 to SHM 64..95 and load r0 with addr 0..31? Instead, just use
        // r0 = 0 explicitly via VXOR r0, r1, r1 after loading r1!
        // ---------------------------------------------------------------------
        imem_write(8'd0,  enc(OP_S_SETMASK, 4'd0, 4'd0, 4'd0, 16'h00FF));
        // Clear r0 cleanly via VXOR (since sync VRF is not async-reset)
        imem_write(8'd1,  enc(OP_VXOR,      4'd0, 4'd0, 4'd0, 16'd0));
        imem_write(8'd2,  enc(OP_VLD_SHM,   4'd1, 4'd0, 4'd0, STRIDE_WL | 16'd0));
        imem_write(8'd3,  enc(OP_VLD_SHM,   4'd2, 4'd0, 4'd0, STRIDE_WL | 16'd32));
        imem_write(8'd4,  enc(OP_VADD,      4'd3, 4'd1, 4'd2, 16'd0));
        imem_write(8'd5,  enc(OP_VST_SHM,   4'd0, 4'd0, 4'd3, STRIDE_WL | 16'd64));
        // 3-stage pipelined VMUL immediately followed by dependent VADD (RAW hazard!)
        imem_write(8'd6,  enc(OP_VMUL,      4'd8, 4'd1, 4'd2, 16'd0));
        imem_write(8'd7,  enc(OP_VADD,      4'd9, 4'd8, 4'd1, 16'd0));
        imem_write(8'd8,  enc(OP_VST_SHM,   4'd0, 4'd0, 4'd9, STRIDE_WL | 16'd224));
        // 3-stage pipelined VMAC immediately stored (RAW hazard against VST_SHM!)
        imem_write(8'd9,  enc(OP_VLD_SHM,   4'd4, 4'd0, 4'd0, STRIDE_WL | 16'd96));
        imem_write(8'd10, enc(OP_VMAC,      4'd4, 4'd1, 4'd2, 16'd0));
        imem_write(8'd11, enc(OP_VST_SHM,   4'd0, 4'd0, 4'd4, STRIDE_WL | 16'd96));
        // 3-stage pipelined VDOT4 immediately stored (RAW hazard against VST_SHM!)
        imem_write(8'd12, enc(OP_VLD_SHM,   4'd5, 4'd0, 4'd0, STRIDE_WL | 16'd128));
        imem_write(8'd13, enc(OP_VDOT4,     4'd5, 4'd1, 4'd2, 16'd0));
        imem_write(8'd14, enc(OP_VST_SHM,   4'd0, 4'd0, 4'd5, STRIDE_WL | 16'd128));
        imem_write(8'd15, enc(OP_VBARRIER,  4'd0, 4'd0, 4'd0, 16'd0));
        // EXEC_MASK divergence
        imem_write(8'd16, enc(OP_VLD_SHM,   4'd6, 4'd0, 4'd0, STRIDE_WL | 16'd160));
        imem_write(8'd17, enc(OP_S_SETMASK, 4'd0, 4'd0, 4'd0, 16'h000F));
        imem_write(8'd18, enc(OP_VADD,      4'd6, 4'd1, 4'd2, 16'd0));
        imem_write(8'd19, enc(OP_S_SETMASK, 4'd0, 4'd0, 4'd0, 16'h00FF));
        imem_write(8'd20, enc(OP_VST_SHM,   4'd0, 4'd0, 4'd6, STRIDE_WL | 16'd160));
        // Arena OOB store check
        imem_write(8'd21, enc(OP_VLD_SHM,   4'd7, 4'd0, 4'd0, STRIDE_WL | 16'd192));
        imem_write(8'd22, enc(OP_VST_SHM,   4'd0, 4'd7, 4'd3, 16'h0000));
        imem_write(8'd23, enc(OP_VHALT,     4'd0, 4'd0, 4'd0, 16'd0));

        // Note: On the very first VLD_SHM after reset in a 4-state simulator where
        // uninitialized sync VRF starts as X, VXOR r0, r0, r0 propagates X; initialize
        // simulation memory r0 entries to 0 cleanly via hierarchical testbench init
        // (matching software/preload guarantee on real sync SRAM).
        for (idx = 0; idx < NUM_WARPS*REG_COUNT; idx = idx + 1) begin
            dut.vrf[idx] = {(LANES*DATA_W){1'b0}};
        end

        // ---------------------------------------------------------------------
        // (a)+(b)+(c) Launch kernel and wait for completion
        // ---------------------------------------------------------------------
        @(negedge clk);
        start = 1'b1;
        @(posedge clk);
        @(negedge clk);
        start = 1'b0;

        timeout = 0;
        while (!done && timeout < 800) begin
            @(posedge clk);
            timeout = timeout + 1;
        end

        if (!done) begin
            $display("FAIL: timeout waiting for done signal");
            $fatal(1, "FMX-G Nano v2 kernel timeout");
        end

        for (w = 0; w < NUM_WARPS; w = w + 1) begin
            for (l = 0; l < LANES; l = l + 1) begin
                idx         = w * LANES + l;
                exp_vadd    = a_val[idx] + b_val[idx];
                exp_vmul    = a_val[idx] * b_val[idx];
                exp_raw_dep = exp_vmul + a_val[idx];
                exp_vmac    = 32'd100 + exp_vmul;
                exp_vdot4   = 32'd10 + ref_dot4_s8(a_val[idx], b_val[idx]);
                exp_mask    = (l < 4) ? exp_vadd : (32'hCAFE_0000 + idx);

                shm_read(16'd64 + idx[ADDR_W-1:0], got);
                if (got !== exp_vadd) begin
                    $display("FAIL VADD w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_vadd);
                    errors = errors + 1;
                end

                shm_read(16'd224 + idx[ADDR_W-1:0], got);
                if (got !== exp_raw_dep) begin
                    $display("FAIL RAW(VMUL->VADD) w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_raw_dep);
                    errors = errors + 1;
                end

                shm_read(16'd96 + idx[ADDR_W-1:0], got);
                if (got !== exp_vmac) begin
                    $display("FAIL VMAC w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_vmac);
                    errors = errors + 1;
                end

                shm_read(16'd128 + idx[ADDR_W-1:0], got);
                if (got !== exp_vdot4) begin
                    $display("FAIL VDOT4 w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_vdot4);
                    errors = errors + 1;
                end

                shm_read(16'd160 + idx[ADDR_W-1:0], got);
                if (got !== exp_mask) begin
                    $display("FAIL MASK w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_mask);
                    errors = errors + 1;
                end
            end
        end

        // Verify Arena OOB store protection from GPU VST_SHM
        if (!oob_sticky) begin
            $display("FAIL: oob_sticky was not latched");
            errors = errors + 1;
        end
        if (lane_oob_mask !== 8'b1000_0000) begin
            $display("FAIL: lane_oob_mask got=0x%02x exp=0x80", lane_oob_mask);
            errors = errors + 1;
        end
        shm_read(16'd300, got);
        if (got !== 32'hDEAD_BEEF) begin
            $display("FAIL: OOB guard word corrupted got=0x%08x exp=0xDEAD_BEEF", got);
            errors = errors + 1;
        end

        if (perf_cycles == 32'd0 || perf_alu_ops == 32'd0) begin
            $display("FAIL: perf counters zero cycles=%0d alu_ops=%0d", perf_cycles, perf_alu_ops);
            errors = errors + 1;
        end

        // ---------------------------------------------------------------------
        // (d) 2D Tile DMA strided transfer: ext -> SHM (3 rows x 4 words, stride 16)
        // ---------------------------------------------------------------------
        for (r_idx = 0; r_idx < 3; r_idx = r_idx + 1) begin
            for (c_idx = 0; c_idx < 4; c_idx = c_idx + 1) begin
                ext_mem[16 + r_idx * 16 + c_idx] = 32'hA000_0000 | (r_idx << 8) | c_idx;
            end
        end

        run_dma(1'b0, 32'd16, 16'd12, 8'd4, 8'd3, 16'd16);

        for (r_idx = 0; r_idx < 3; r_idx = r_idx + 1) begin
            for (c_idx = 0; c_idx < 4; c_idx = c_idx + 1) begin
                exp_tile = 32'hA000_0000 | (r_idx << 8) | c_idx;
                shm_read(16'd12 + (r_idx * 4 + c_idx), got);
                if (got !== exp_tile) begin
                    $display("FAIL DMA ext->SHM r=%0d c=%0d got=0x%08x exp=0x%08x", r_idx, c_idx, got, exp_tile);
                    errors = errors + 1;
                end
            end
        end

        // 2D Tile DMA strided transfer: SHM -> ext (3 rows x 4 words, stride 12)
        run_dma(1'b1, 32'd128, 16'd12, 8'd4, 8'd3, 16'd12);

        for (r_idx = 0; r_idx < 3; r_idx = r_idx + 1) begin
            for (c_idx = 0; c_idx < 4; c_idx = c_idx + 1) begin
                exp_tile = 32'hA000_0000 | (r_idx << 8) | c_idx;
                got = ext_mem[128 + r_idx * 12 + c_idx];
                if (got !== exp_tile) begin
                    $display("FAIL DMA SHM->ext r=%0d c=%0d got=0x%08x exp=0x%08x", r_idx, c_idx, got, exp_tile);
                    errors = errors + 1;
                end
            end
        end

        // 2D Tile DMA OOB write protection: attempt ext -> SHM at addr 298..301
        // with arena_limit = 256; SHM[300] sentinel 0xDEAD_BEEF MUST remain intact!
        ext_mem[200] = 32'hBAD0_0000;
        ext_mem[201] = 32'hBAD0_0001;
        ext_mem[202] = 32'hBAD0_0002;
        ext_mem[203] = 32'hBAD0_0003;
        run_dma(1'b0, 32'd200, 16'd298, 8'd4, 8'd1, 16'd4);

        shm_read(16'd300, got);
        if (got !== 32'hDEAD_BEEF) begin
            $display("FAIL DMA OOB guard corrupted got=0x%08x exp=0xDEAD_BEEF", got);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: tb_fmx_g_nano (cycles=%0d, alu_ops=%0d, lane_oob_mask=0x%02x)",
                     perf_cycles, perf_alu_ops, lane_oob_mask);
            $finish;
        end else begin
            $display("FAIL: tb_fmx_g_nano finished with %0d error(s)", errors);
            $fatal(1, "FMX-G Nano v2 self-check failed");
        end
    end

endmodule
