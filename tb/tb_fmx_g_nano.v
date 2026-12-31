`timescale 1ns/1ps

// Self-checking Verilog-2005 testbench for FMX-G Nano (Verilator + Icarus compatible)
// Verifies:
//   1. Multi-warp round-robin execution + VBARRIER synchronization
//   2. 8-wide SIMD VADD, VMAC, and VDOT4 (signed INT8x4 -> INT32) bit-exact results
//   3. EXEC_MASK predicated divergence (masked lanes untouched)
//   4. 8-bank interleaved Shared Memory load/store
//   5. Hardware Arena OOB store protection (lane_oob_mask latches, OOB word untouched)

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
        .clk           (clk),
        .rst_n         (rst_n),
        .start         (start),
        .busy          (busy),
        .done          (done),
        .arena_limit   (arena_limit),
        .oob_sticky    (oob_sticky),
        .lane_oob_mask (lane_oob_mask),
        .imem_wr_en    (imem_wr_en),
        .imem_wr_addr  (imem_wr_addr),
        .imem_wr_data  (imem_wr_data),
        .shm_ext_wr_en (shm_ext_wr_en),
        .shm_ext_rd_en (shm_ext_rd_en),
        .shm_ext_addr  (shm_ext_addr),
        .shm_ext_wdata (shm_ext_wdata),
        .shm_ext_rdata (shm_ext_rdata),
        .perf_cycles   (perf_cycles),
        .perf_alu_ops  (perf_alu_ops)
    );

    // 100 MHz clock
    initial clk = 1'b0;
    always #5 clk = ~clk;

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
            #1;
            data          = shm_ext_rdata;
            @(negedge clk);
            shm_ext_rd_en = 1'b0;
        end
    endtask

    // Test variables
    integer w;
    integer l;
    integer idx;
    integer errors;
    integer timeout;
    reg [31:0] a_val [0:NUM_WARPS*LANES-1];
    reg [31:0] b_val [0:NUM_WARPS*LANES-1];
    reg [31:0] got;
    reg [31:0] exp_vadd;
    reg [31:0] exp_vmac;
    reg [31:0] exp_vdot4;
    reg [31:0] exp_mask;
    reg [7:0]  a_byte0;
    reg [7:0]  b_byte0;

    initial begin
        errors        = 0;
        rst_n         = 1'b0;
        start         = 1'b0;
        arena_limit   = 16'd256;
        imem_wr_en    = 1'b0;
        imem_wr_addr  = {IMEM_AW{1'b0}};
        imem_wr_data  = 32'd0;
        shm_ext_wr_en = 1'b0;
        shm_ext_rd_en = 1'b0;
        shm_ext_addr  = {ADDR_W{1'b0}};
        shm_ext_wdata = {DATA_W{1'b0}};

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // ---------------------------------------------------------------------
        // Load Shared Memory test vectors via host DMA port
        //   0..31    : A vectors (packed signed INT8x4)
        //   32..63   : B vectors (packed signed INT8x4)
        //   96..127  : VMAC initial accumulator (32'd100)
        //   128..159 : VDOT4 initial accumulator (32'd10)
        //   160..191 : EXEC_MASK sentinel (0xCAFE_0000 + idx)
        //   192..223 : Per-lane indirect store addresses (lane 7 -> 300 OOB)
        //   300      : Protected OOB guard word (0xDEAD_BEEF)
        // ---------------------------------------------------------------------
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
                    shm_write(16'd192 + idx[ADDR_W-1:0], 32'd224);
                end
            end
        end
        shm_write(16'd300, 32'hDEAD_BEEF);

        // ---------------------------------------------------------------------
        // Load multi-warp kernel into IMEM
        // ---------------------------------------------------------------------
        imem_write(8'd0,  enc(OP_VLD_SHM,   4'd1, 4'd0, 4'd0, STRIDE_WL | 16'd0));
        imem_write(8'd1,  enc(OP_VLD_SHM,   4'd2, 4'd0, 4'd0, STRIDE_WL | 16'd32));
        imem_write(8'd2,  enc(OP_VADD,      4'd3, 4'd1, 4'd2, 16'd0));
        imem_write(8'd3,  enc(OP_VST_SHM,   4'd0, 4'd0, 4'd3, STRIDE_WL | 16'd64));
        imem_write(8'd4,  enc(OP_VLD_SHM,   4'd4, 4'd0, 4'd0, STRIDE_WL | 16'd96));
        imem_write(8'd5,  enc(OP_VMAC,      4'd4, 4'd1, 4'd2, 16'd0));
        imem_write(8'd6,  enc(OP_VST_SHM,   4'd0, 4'd0, 4'd4, STRIDE_WL | 16'd96));
        imem_write(8'd7,  enc(OP_VLD_SHM,   4'd5, 4'd0, 4'd0, STRIDE_WL | 16'd128));
        imem_write(8'd8,  enc(OP_VDOT4,     4'd5, 4'd1, 4'd2, 16'd0));
        imem_write(8'd9,  enc(OP_VST_SHM,   4'd0, 4'd0, 4'd5, STRIDE_WL | 16'd128));
        imem_write(8'd10, enc(OP_VBARRIER,  4'd0, 4'd0, 4'd0, 16'd0));
        imem_write(8'd11, enc(OP_VLD_SHM,   4'd6, 4'd0, 4'd0, STRIDE_WL | 16'd160));
        imem_write(8'd12, enc(OP_S_SETMASK, 4'd0, 4'd0, 4'd0, 16'h000F));
        imem_write(8'd13, enc(OP_VADD,      4'd6, 4'd1, 4'd2, 16'd0));
        imem_write(8'd14, enc(OP_S_SETMASK, 4'd0, 4'd0, 4'd0, 16'h00FF));
        imem_write(8'd15, enc(OP_VST_SHM,   4'd0, 4'd0, 4'd6, STRIDE_WL | 16'd160));
        imem_write(8'd16, enc(OP_VLD_SHM,   4'd7, 4'd0, 4'd0, STRIDE_WL | 16'd192));
        imem_write(8'd17, enc(OP_VST_SHM,   4'd0, 4'd7, 4'd3, 16'h0000));
        imem_write(8'd18, enc(OP_VHALT,     4'd0, 4'd0, 4'd0, 16'd0));

        // ---------------------------------------------------------------------
        // Launch kernel and wait for completion
        // ---------------------------------------------------------------------
        @(negedge clk);
        start = 1'b1;
        @(posedge clk);
        @(negedge clk);
        start = 1'b0;

        timeout = 0;
        while (!done && timeout < 500) begin
            @(posedge clk);
            timeout = timeout + 1;
        end

        if (!done) begin
            $display("FAIL: timeout waiting for done signal");
            $fatal(1, "FMX-G Nano kernel timeout");
        end

        // ---------------------------------------------------------------------
        // Verify VADD, VMAC, VDOT4, and EXEC_MASK divergence across all warps
        // ---------------------------------------------------------------------
        for (w = 0; w < NUM_WARPS; w = w + 1) begin
            for (l = 0; l < LANES; l = l + 1) begin
                idx       = w * LANES + l;
                exp_vadd  = a_val[idx] + b_val[idx];
                exp_vmac  = 32'd100 + (a_val[idx] * b_val[idx]);
                exp_vdot4 = 32'd10 + ref_dot4_s8(a_val[idx], b_val[idx]);
                exp_mask  = (l < 4) ? exp_vadd : (32'hCAFE_0000 + idx);

                shm_read(16'd64 + idx[ADDR_W-1:0], got);
                if (got !== exp_vadd) begin
                    $display("FAIL VADD w=%0d l=%0d got=0x%08x exp=0x%08x", w, l, got, exp_vadd);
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

        // ---------------------------------------------------------------------
        // Verify Arena OOB store protection
        // ---------------------------------------------------------------------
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

        // Check performance counters
        if (perf_cycles == 32'd0 || perf_alu_ops == 32'd0) begin
            $display("FAIL: perf counters zero cycles=%0d alu_ops=%0d", perf_cycles, perf_alu_ops);
            errors = errors + 1;
        end

        if (errors == 0) begin
            $display("PASS: FMX-G Nano verified (cycles=%0d, alu_ops=%0d, lane_oob_mask=0x%02x)",
                     perf_cycles, perf_alu_ops, lane_oob_mask);
            $finish;
        end else begin
            $display("FAIL: FMX-G Nano finished with %0d error(s)", errors);
            $fatal(1, "FMX-G Nano self-check failed");
        end
    end

endmodule
