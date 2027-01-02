`timescale 1ns/1ps

// Self-checking Verilog-2005 testbench for OpenRAM SRAM macros & FMX-G216 GPU
// Tests:
//   1. fmx_sram_1rw_256x32, fmx_sram_1rw_512x32, fmx_sram_1r1w_128x64 byte-mask R/W
//   2. 16-lane VMAC + VLERP compute kernel exact result across all 16 lanes
//   3. Divergent branch (VSETLT -> SIMT_PUSH_MASK -> VADD -> SIMT_ELSE -> VSUB -> SIMT_POP)
//   4. Atomic epoch[15:0] / cap_id[3:0] verification on Cap-NoC DMA store-back

module tb_fmx_g216_gpu;

    // -------------------------------------------------------------------------
    // Clock & reset
    // -------------------------------------------------------------------------
    reg clk;
    reg rst_n;

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // Helper instruction encoder:
    //   {opcode[31:27], vd[26:23], vs1[22:19], vs2[18:15], imm15[14:0]}
    // -------------------------------------------------------------------------
    function [31:0] enc_inst;
        input [4:0]  op;
        input [3:0]  vd;
        input [3:0]  vs1;
        input [3:0]  vs2;
        input [14:0] imm;
        begin
            enc_inst = {op, vd, vs1, vs2, imm};
        end
    endfunction

    localparam [4:0] OP_VNOP           = 5'h00;
    localparam [4:0] OP_VADD           = 5'h01;
    localparam [4:0] OP_VSUB           = 5'h02;
    localparam [4:0] OP_VMUL           = 5'h03;
    localparam [4:0] OP_VMAC           = 5'h04;
    localparam [4:0] OP_VSETLT         = 5'h0C;
    localparam [4:0] OP_VLERP          = 5'h0D;
    localparam [4:0] OP_SIMT_PUSH_MASK = 5'h10;
    localparam [4:0] OP_SIMT_ELSE      = 5'h11;
    localparam [4:0] OP_SIMT_POP       = 5'h12;
    localparam [4:0] OP_VLD_SHM        = 5'h14;
    localparam [4:0] OP_VST_SHM        = 5'h15;
    localparam [4:0] OP_VHALT          = 5'h1F;

    // -------------------------------------------------------------------------
    // Test 1: SRAM macro instances
    // -------------------------------------------------------------------------
    reg         s256_ce, s256_we;
    reg  [3:0]  s256_wmask;
    reg  [7:0]  s256_addr;
    reg  [31:0] s256_wdata;
    wire [31:0] s256_rdata;

    fmx_sram_1rw_256x32 u_s256 (
        .clk   (clk),
        .ce    (s256_ce),
        .we    (s256_we),
        .wmask (s256_wmask),
        .addr  (s256_addr),
        .wdata (s256_wdata),
        .rdata (s256_rdata)
    );

    reg         s512_ce, s512_we;
    reg  [3:0]  s512_wmask;
    reg  [8:0]  s512_addr;
    reg  [31:0] s512_wdata;
    wire [31:0] s512_rdata;

    fmx_sram_1rw_512x32 u_s512 (
        .clk   (clk),
        .ce    (s512_ce),
        .we    (s512_we),
        .wmask (s512_wmask),
        .addr  (s512_addr),
        .wdata (s512_wdata),
        .rdata (s512_rdata)
    );

    reg         s128_r_ce, s128_w_ce;
    reg  [6:0]  s128_r_addr, s128_w_addr;
    reg  [7:0]  s128_w_mask;
    reg  [63:0] s128_w_data;
    wire [63:0] s128_r_data;

    fmx_sram_1r1w_128x64 u_s128 (
        .clk    (clk),
        .r_ce   (s128_r_ce),
        .r_addr (s128_r_addr),
        .r_data (s128_r_data),
        .w_ce   (s128_w_ce),
        .w_mask (s128_w_mask),
        .w_addr (s128_w_addr),
        .w_data (s128_w_data)
    );

    // -------------------------------------------------------------------------
    // FMX-G216 DUT
    // -------------------------------------------------------------------------
    reg         mmio_valid;
    reg         mmio_we;
    reg  [11:0] mmio_addr;
    reg  [31:0] mmio_wdata;
    wire [31:0] mmio_rdata;
    wire        mmio_ready;

    wire        noc_req_valid;
    reg         noc_req_ready;
    wire        noc_req_we;
    wire [31:0] noc_req_addr;
    wire [31:0] noc_req_wdata;
    wire [15:0] noc_req_epoch;
    wire [3:0]  noc_req_cap_id;
    reg         noc_resp_valid;
    reg  [31:0] noc_resp_rdata;
    reg         noc_resp_err;

    wire        busy;
    wire        done;
    wire        cap_fault_sticky;

    fmx_g216_gpu dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .mmio_valid       (mmio_valid),
        .mmio_we          (mmio_we),
        .mmio_addr        (mmio_addr),
        .mmio_wdata       (mmio_wdata),
        .mmio_rdata       (mmio_rdata),
        .mmio_ready       (mmio_ready),
        .noc_req_valid    (noc_req_valid),
        .noc_req_ready    (noc_req_ready),
        .noc_req_we       (noc_req_we),
        .noc_req_addr     (noc_req_addr),
        .noc_req_wdata    (noc_req_wdata),
        .noc_req_epoch    (noc_req_epoch),
        .noc_req_cap_id   (noc_req_cap_id),
        .noc_resp_valid   (noc_resp_valid),
        .noc_resp_rdata   (noc_resp_rdata),
        .noc_resp_err     (noc_resp_err),
        .busy             (busy),
        .done             (done),
        .cap_fault_sticky (cap_fault_sticky)
    );

    // -------------------------------------------------------------------------
    // MMIO & SHM helper tasks
    // -------------------------------------------------------------------------
    task mmio_write;
        input [11:0] addr;
        input [31:0] data;
        begin
            @(negedge clk);
            mmio_valid = 1'b1;
            mmio_we    = 1'b1;
            mmio_addr  = addr;
            mmio_wdata = data;
            @(posedge clk);
            @(negedge clk);
            mmio_valid = 1'b0;
            mmio_we    = 1'b0;
        end
    endtask

    task imem_load;
        input [5:0]  idx;
        input [31:0] inst;
        begin
            mmio_write({4'h1, idx, 2'b00}, inst);
        end
    endtask

    task wait_kernel_done;
        integer timeout;
        begin
            timeout = 0;
            while (!done && timeout < 500) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            if (!done) begin
                $display("FAIL: kernel timeout waiting for done");
                $fatal(1);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Test variables
    // -------------------------------------------------------------------------
    integer i;
    reg [31:0] exp_mac;
    reg [31:0] exp_lerp;
    reg [31:0] exp_div;
    reg [31:0] dma_cap_mem [0:15];
    reg [15:0] cap_epoch_seen;
    reg [3:0]  cap_id_seen;
    integer    dma_wr_count;
    integer    wait_cnt;

    initial begin
        // Default init
        rst_n          = 1'b0;
        mmio_valid     = 1'b0;
        mmio_we        = 1'b0;
        mmio_addr      = 12'd0;
        mmio_wdata     = 32'd0;
        noc_req_ready  = 1'b1;
        noc_resp_valid = 1'b0;
        noc_resp_rdata = 32'd0;
        noc_resp_err   = 1'b0;

        s256_ce    = 1'b0; s256_we    = 1'b0; s256_wmask = 4'h0; s256_addr = 8'd0; s256_wdata = 32'd0;
        s512_ce    = 1'b0; s512_we    = 1'b0; s512_wmask = 4'h0; s512_addr = 9'd0; s512_wdata = 32'd0;
        s128_r_ce  = 1'b0; s128_w_ce  = 1'b0; s128_r_addr = 7'd0; s128_w_addr = 7'd0;
        s128_w_mask = 8'h00; s128_w_data = 64'd0;

        repeat (4) @(posedge clk);
        rst_n = 1'b1;
        repeat (2) @(posedge clk);

        // =====================================================================
        // TEST 1: Byte-masked write & readback on all 3 new SRAM macros
        // =====================================================================
        // 1a. fmx_sram_1rw_256x32
        @(negedge clk);
        s256_ce = 1'b1; s256_we = 1'b1; s256_wmask = 4'hF;
        s256_addr = 8'h12; s256_wdata = 32'h11223344;
        @(posedge clk);
        @(negedge clk);
        s256_wmask = 4'b0101; s256_wdata = 32'hAABBCCDD;
        @(posedge clk);
        @(negedge clk);
        s256_we = 1'b0;
        @(posedge clk);
        #1;
        if (s256_rdata !== 32'h11BB33DD) begin
            $display("FAIL: fmx_sram_1rw_256x32 got=%h exp=11bb33dd", s256_rdata);
            $fatal(1);
        end
        s256_ce = 1'b0;

        // 1b. fmx_sram_1rw_512x32
        @(negedge clk);
        s512_ce = 1'b1; s512_we = 1'b1; s512_wmask = 4'hF;
        s512_addr = 9'h1A5; s512_wdata = 32'hDEAD0000;
        @(posedge clk);
        @(negedge clk);
        s512_wmask = 4'b0011; s512_wdata = 32'h0000BEEF;
        @(posedge clk);
        @(negedge clk);
        s512_we = 1'b0;
        @(posedge clk);
        #1;
        if (s512_rdata !== 32'hDEADBEEF) begin
            $display("FAIL: fmx_sram_1rw_512x32 got=%h exp=deadbeef", s512_rdata);
            $fatal(1);
        end
        s512_ce = 1'b0;

        // 1c. fmx_sram_1r1w_128x64
        @(negedge clk);
        s128_w_ce = 1'b1; s128_w_mask = 8'hFF;
        s128_w_addr = 7'h3F; s128_w_data = 64'h01234567_89ABCDEF;
        @(posedge clk);
        @(negedge clk);
        s128_w_mask = 8'hA5; s128_w_data = 64'hFF00EE00_00CC00DD;
        @(posedge clk);
        @(negedge clk);
        s128_w_ce = 1'b0;
        s128_r_ce = 1'b1; s128_r_addr = 7'h3F;
        @(posedge clk);
        #1;
        if (s128_r_data !== 64'hFF23EE67_89CCCDDD) begin
            $display("FAIL: fmx_sram_1r1w_128x64 got=%h exp=ff23ee6789cccddd", s128_r_data);
            $fatal(1);
        end
        s128_r_ce = 1'b0;

        // =====================================================================
        // TEST 2: 16-lane VMAC + VLERP compute kernel exact check
        // =====================================================================
        // Preload SHM:
        //   [0..15]  : r1 (a) = 100 + l * 10
        //   [16..31] : r2 (b) = 200 + l * 10
        //   [32..47] : r3 (acc init) = l * 5
        for (i = 0; i < 16; i = i + 1) begin
            dut.u_shm_sram.mem[i]      = 32'd100 + (i * 10);
            dut.u_shm_sram.mem[16 + i] = 32'd200 + (i * 10);
            dut.u_shm_sram.mem[32 + i] = i * 5;
        end

        // Program:
        //   0: VLD_SHM r1, imm=0     (a)
        //   1: VLD_SHM r2, imm=16    (b)
        //   2: VLD_SHM r3, imm=32    (acc)
        //   3: VMAC    r3, r1, r2    (r3 = r3 + r1 * r2)
        //   4: VLERP   r4, r1, r2, 128 (r4 = a + ((b-a)*128 >>> 8) = a + 50)
        //   5: VST_SHM r3, imm=48
        //   6: VST_SHM r4, imm=64
        //   7: VHALT
        imem_load(6'd0, enc_inst(OP_VLD_SHM, 4'd1, 4'd0, 4'd0, 15'd0));
        imem_load(6'd1, enc_inst(OP_VLD_SHM, 4'd2, 4'd0, 4'd0, 15'd16));
        imem_load(6'd2, enc_inst(OP_VLD_SHM, 4'd3, 4'd0, 4'd0, 15'd32));
        imem_load(6'd3, enc_inst(OP_VMAC,    4'd3, 4'd1, 4'd2, 15'd0));
        imem_load(6'd4, enc_inst(OP_VLERP,   4'd4, 4'd1, 4'd2, 15'd128));
        imem_load(6'd5, enc_inst(OP_VST_SHM, 4'd0, 4'd3, 4'd0, 15'd48));
        imem_load(6'd6, enc_inst(OP_VST_SHM, 4'd0, 4'd4, 4'd0, 15'd64));
        imem_load(6'd7, enc_inst(OP_VHALT,   4'd0, 4'd0, 4'd0, 15'd0));

        // Start kernel
        mmio_write(12'h000, 32'h0000_0001);
        wait_kernel_done;

        for (i = 0; i < 16; i = i + 1) begin
            exp_mac  = (i * 5) + ((100 + i * 10) * (200 + i * 10));
            exp_lerp = (100 + i * 10) + 50;
            if (dut.u_shm_sram.mem[48 + i] !== exp_mac) begin
                $display("FAIL: VMAC lane %0d got=%0d exp=%0d", i, dut.u_shm_sram.mem[48 + i], exp_mac);
                $fatal(1);
            end
            if (dut.u_shm_sram.mem[64 + i] !== exp_lerp) begin
                $display("FAIL: VLERP lane %0d got=%0d exp=%0d", i, dut.u_shm_sram.mem[64 + i], exp_lerp);
                $fatal(1);
            end
        end

        // =====================================================================
        // TEST 3: Divergent branch across 16 lanes
        //   VSETLT (r1 < r2) -> SIMT_PUSH_MASK -> VADD (true) ->
        //   SIMT_ELSE -> VSUB (false) -> SIMT_POP -> VST_SHM
        // =====================================================================
        for (i = 0; i < 16; i = i + 1) begin
            dut.u_shm_sram.mem[80 + i]  = i;               // r1 = lane index 0..15
            dut.u_shm_sram.mem[96 + i]  = 32'd8;           // r2 = threshold 8
            dut.u_shm_sram.mem[112 + i] = 32'd1000;        // r3 = offset
        end

        // Clear done flag
        mmio_write(12'h000, 32'h0000_0008);

        imem_load(6'd0, enc_inst(OP_VLD_SHM,        4'd1, 4'd0, 4'd0, 15'd80));
        imem_load(6'd1, enc_inst(OP_VLD_SHM,        4'd2, 4'd0, 4'd0, 15'd96));
        imem_load(6'd2, enc_inst(OP_VLD_SHM,        4'd3, 4'd0, 4'd0, 15'd112));
        imem_load(6'd3, enc_inst(OP_VSETLT,         4'd0, 4'd1, 4'd2, 15'd0));
        imem_load(6'd4, enc_inst(OP_SIMT_PUSH_MASK, 4'd0, 4'd0, 4'd0, 15'd0));
        imem_load(6'd5, enc_inst(OP_VADD,           4'd4, 4'd3, 4'd1, 15'd0)); // true: 1000 + i
        imem_load(6'd6, enc_inst(OP_SIMT_ELSE,      4'd0, 4'd0, 4'd0, 15'd0));
        imem_load(6'd7, enc_inst(OP_VSUB,           4'd4, 4'd3, 4'd1, 15'd0)); // false: 1000 - i
        imem_load(6'd8, enc_inst(OP_SIMT_POP,       4'd0, 4'd0, 4'd0, 15'd0));
        imem_load(6'd9, enc_inst(OP_VST_SHM,        4'd0, 4'd4, 4'd0, 15'd128));
        imem_load(6'd10, enc_inst(OP_VHALT,         4'd0, 4'd0, 4'd0, 15'd0));

        mmio_write(12'h000, 32'h0000_0001);
        wait_kernel_done;

        for (i = 0; i < 16; i = i + 1) begin
            exp_div = (i < 8) ? (32'd1000 + i) : (32'd1000 - i);
            if (dut.u_shm_sram.mem[128 + i] !== exp_div) begin
                $display("FAIL: SIMT branch lane %0d got=%0d exp=%0d", i, dut.u_shm_sram.mem[128 + i], exp_div);
                $fatal(1);
            end
        end

        // =====================================================================
        // TEST 4: Atomic epoch[15:0] / cap_id[3:0] on Cap-NoC DMA store-back
        // =====================================================================
        // Configure cap_id = 4'hA, epoch = 16'h5A3C
        mmio_write(12'h00C, 32'h000A_5A3C);
        // External base = 0x2000_0000
        mmio_write(12'h010, 32'h2000_0000);
        // SHM base = 128, len = 16 words
        mmio_write(12'h014, {16'd0, 8'd16, 8'd128});
        // Launch DMA store-back: dma_start (bit1=1) | dma_dir (bit2=1)
        mmio_write(12'h000, 32'h0000_0006);

        dma_wr_count   = 0;
        cap_epoch_seen = 16'd0;
        cap_id_seen    = 4'd0;
        wait_cnt       = 0;

        while (dma_wr_count < 16 && wait_cnt < 200) begin
            @(posedge clk);
            wait_cnt = wait_cnt + 1;
            if (noc_req_valid && noc_req_ready && noc_req_we) begin
                if (noc_req_epoch !== 16'h5A3C || noc_req_cap_id !== 4'hA) begin
                    $display("FAIL: Cap-NoC tag mismatch epoch=%h cap_id=%h", noc_req_epoch, noc_req_cap_id);
                    $fatal(1);
                end
                if (noc_req_addr !== (32'h2000_0000 + dma_wr_count)) begin
                    $display("FAIL: Cap-NoC addr mismatch beat %0d got=%h", dma_wr_count, noc_req_addr);
                    $fatal(1);
                end
                dma_cap_mem[dma_wr_count] = noc_req_wdata;
                cap_epoch_seen            = noc_req_epoch;
                cap_id_seen               = noc_req_cap_id;
                dma_wr_count              = dma_wr_count + 1;
            end
        end

        if (dma_wr_count !== 16) begin
            $display("FAIL: expected 16 Cap-NoC DMA write beats, got %0d", dma_wr_count);
            $fatal(1);
        end

        for (i = 0; i < 16; i = i + 1) begin
            exp_div = (i < 8) ? (32'd1000 + i) : (32'd1000 - i);
            if (dma_cap_mem[i] !== exp_div) begin
                $display("FAIL: DMA store-back word %0d got=%0d exp=%0d", i, dma_cap_mem[i], exp_div);
                $fatal(1);
            end
        end

        // Test fault capture when noc_resp_err is asserted on a revoked epoch
        mmio_write(12'h00C, 32'h0005_DEAD);
        mmio_write(12'h014, {16'd0, 8'd2, 8'd128});
        noc_resp_err = 1'b1;
        mmio_write(12'h000, 32'h0000_0006);
        repeat (10) @(posedge clk);
        noc_resp_err = 1'b0;

        if (!cap_fault_sticky) begin
            $display("FAIL: cap_fault_sticky did not assert on noc_resp_err");
            $fatal(1);
        end

        $display("PASS: tb_fmx_g216_gpu");
        $finish;
    end

endmodule
