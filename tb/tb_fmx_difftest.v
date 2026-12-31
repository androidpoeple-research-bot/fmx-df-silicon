`timescale 1ns/1ps

// Self-checking Verilog-2005 Difftest harness for FMX-DF v2026.12.31-isa1.1 (ISA 1.1.0).
// Compatible with both Verilator and Icarus Verilog (zero C++ DPI required).
//
// Parameter TIER selects the processor configuration sharing the same ISA:
//   0 = Nano  (WIN_SLOTS=8,  ENABLE_DSP_FPU=0, ENABLE_L1_DMA=0)
//   1 = Pro   (WIN_SLOTS=8,  ENABLE_DSP_FPU=1, ENABLE_L1_DMA=0)
//   2 = Ultra (WIN_SLOTS=16, ENABLE_DSP_FPU=1, ENABLE_L1_DMA=1)
//
// Golden reference values below are emitted by tools/fmx_iss.py (linear_mode=True,
// arena_limit=64) using FNV-1a 32-bit store-trace checksum.

module tb_fmx_difftest #(
    parameter integer TIER = 0
);
    localparam integer WIN_SLOTS      = (TIER == 2) ? 16 : 8;
    localparam integer ENABLE_DSP_FPU = (TIER >= 1) ? 1  : 0;
    localparam integer ENABLE_L1_DMA  = (TIER == 2) ? 1  : 0;

    localparam [15:0]  ARENA_LIMIT        = 16'd64;
    localparam integer PROG_LEN           = 32;
    localparam [31:0]  GOLDEN_RETIRED     = 32'd32;
    localparam         GOLDEN_TRAP_OOB    = 1'b0;
    localparam integer GOLDEN_ST_COUNT    = 5;
    localparam [31:0]  GOLDEN_ST_CHECKSUM = 32'hB5CB_9F19;
    localparam [31:0]  FNV_INIT           = 32'h811C_9DC5;
    localparam [31:0]  FNV_PRIME          = 32'h0100_0193;

    reg         clk;
    reg         rst_n;
    reg         fetch_valid0, fetch_valid1, fetch_pred0;
    reg  [31:0] fetch_inst0, fetch_inst1;
    wire        fetch_ready, branch_flush, irq_ack, dma_busy, dma_done;
    wire        bus_req_valid, bus_req_is_dma, bus_st_valid, trap_oob;
    wire [15:0] bus_req_addr, bus_st_addr;
    wire [4:0]  bus_req_rd;
    wire [3:0]  bus_req_woff;
    wire [31:0] bus_st_wdata, retired_cnt, cycle_cnt, mispred_cnt, irq_serviced_cnt;

    reg         bus_resp_valid;
    reg         bus_resp_is_dma;
    reg  [15:0] bus_resp_base;
    reg  [3:0]  bus_resp_woff;
    reg  [4:0]  bus_resp_rd;
    reg  [31:0] bus_resp_w0,  bus_resp_w1,  bus_resp_w2,  bus_resp_w3;
    reg  [31:0] bus_resp_w4,  bus_resp_w5,  bus_resp_w6,  bus_resp_w7;
    reg  [31:0] bus_resp_w8,  bus_resp_w9,  bus_resp_w10, bus_resp_w11;
    reg  [31:0] bus_resp_w12, bus_resp_w13, bus_resp_w14, bus_resp_w15;

    fmx_df_family #(
        .WIN_SLOTS(WIN_SLOTS),
        .ENABLE_DSP_FPU(ENABLE_DSP_FPU),
        .ENABLE_L1_DMA(ENABLE_L1_DMA)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1),
        .fetch_ready(fetch_ready), .branch_flush(branch_flush), .mispred_cnt(mispred_cnt),
        .arena_limit(ARENA_LIMIT),
        .irq_lines(8'd0), .irq_mask(8'd0), .irq_ack(irq_ack),
        .irq_serviced_cnt(irq_serviced_cnt),
        .dma_start(1'b0), .dma_src_base(16'd0), .dma_words(6'd0),
        .dma_busy(dma_busy), .dma_done(dma_done),
        .bus_req_valid(bus_req_valid), .bus_req_ready(1'b1),
        .bus_req_addr(bus_req_addr), .bus_req_is_dma(bus_req_is_dma),
        .bus_req_rd(bus_req_rd), .bus_req_woff(bus_req_woff),
        .bus_resp_valid(bus_resp_valid), .bus_resp_is_dma(bus_resp_is_dma),
        .bus_resp_base(bus_resp_base), .bus_resp_woff(bus_resp_woff),
        .bus_resp_rd(bus_resp_rd),
        .bus_resp_w0(bus_resp_w0),   .bus_resp_w1(bus_resp_w1),
        .bus_resp_w2(bus_resp_w2),   .bus_resp_w3(bus_resp_w3),
        .bus_resp_w4(bus_resp_w4),   .bus_resp_w5(bus_resp_w5),
        .bus_resp_w6(bus_resp_w6),   .bus_resp_w7(bus_resp_w7),
        .bus_resp_w8(bus_resp_w8),   .bus_resp_w9(bus_resp_w9),
        .bus_resp_w10(bus_resp_w10), .bus_resp_w11(bus_resp_w11),
        .bus_resp_w12(bus_resp_w12), .bus_resp_w13(bus_resp_w13),
        .bus_resp_w14(bus_resp_w14), .bus_resp_w15(bus_resp_w15),
        .bus_st_valid(bus_st_valid), .bus_st_ready(1'b1),
        .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [31:0] prog [0:PROG_LEN-1];
    reg [31:0] dmem [0:63];
    reg [15:0] exp_st_addr [0:GOLDEN_ST_COUNT-1];
    reg [31:0] exp_st_data [0:GOLDEN_ST_COUNT-1];

    integer st_idx;
    integer err_cnt;
    integer i;
    reg [31:0] st_checksum;

    function [31:0] fnv_step;
        input [31:0] h;
        input [31:0] v;
        begin
            fnv_step = (h ^ v) * FNV_PRIME;
        end
    endfunction

    // Unified 1-cycle load responder + store checker
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bus_resp_valid  <= 1'b0;
            bus_resp_is_dma <= 1'b0;
            bus_resp_base   <= 16'd0;
            bus_resp_woff   <= 4'd0;
            bus_resp_rd     <= 5'd0;
            bus_resp_w0     <= 32'd0; bus_resp_w1  <= 32'd0;
            bus_resp_w2     <= 32'd0; bus_resp_w3  <= 32'd0;
            bus_resp_w4     <= 32'd0; bus_resp_w5  <= 32'd0;
            bus_resp_w6     <= 32'd0; bus_resp_w7  <= 32'd0;
            bus_resp_w8     <= 32'd0; bus_resp_w9  <= 32'd0;
            bus_resp_w10    <= 32'd0; bus_resp_w11 <= 32'd0;
            bus_resp_w12    <= 32'd0; bus_resp_w13 <= 32'd0;
            bus_resp_w14    <= 32'd0; bus_resp_w15 <= 32'd0;
            st_idx          <= 0;
            st_checksum     <= FNV_INIT;
        end else begin
            bus_resp_valid <= 1'b0;
            if (bus_req_valid) begin
                bus_resp_valid  <= 1'b1;
                bus_resp_is_dma <= bus_req_is_dma;
                bus_resp_base   <= bus_req_addr;
                bus_resp_woff   <= bus_req_woff;
                bus_resp_rd     <= bus_req_rd;
                if (ENABLE_L1_DMA != 0) begin
                    bus_resp_w0  <= dmem[bus_req_addr[5:0] + 6'd0];
                    bus_resp_w1  <= dmem[bus_req_addr[5:0] + 6'd1];
                    bus_resp_w2  <= dmem[bus_req_addr[5:0] + 6'd2];
                    bus_resp_w3  <= dmem[bus_req_addr[5:0] + 6'd3];
                    bus_resp_w4  <= dmem[bus_req_addr[5:0] + 6'd4];
                    bus_resp_w5  <= dmem[bus_req_addr[5:0] + 6'd5];
                    bus_resp_w6  <= dmem[bus_req_addr[5:0] + 6'd6];
                    bus_resp_w7  <= dmem[bus_req_addr[5:0] + 6'd7];
                    bus_resp_w8  <= dmem[bus_req_addr[5:0] + 6'd8];
                    bus_resp_w9  <= dmem[bus_req_addr[5:0] + 6'd9];
                    bus_resp_w10 <= dmem[bus_req_addr[5:0] + 6'd10];
                    bus_resp_w11 <= dmem[bus_req_addr[5:0] + 6'd11];
                    bus_resp_w12 <= dmem[bus_req_addr[5:0] + 6'd12];
                    bus_resp_w13 <= dmem[bus_req_addr[5:0] + 6'd13];
                    bus_resp_w14 <= dmem[bus_req_addr[5:0] + 6'd14];
                    bus_resp_w15 <= dmem[bus_req_addr[5:0] + 6'd15];
                end else begin
                    bus_resp_w0  <= dmem[bus_req_addr[5:0]];
                end
            end

            if (bus_st_valid) begin
                if (bus_st_addr < ARENA_LIMIT) begin
                    dmem[bus_st_addr[5:0]] <= bus_st_wdata;
                end
                st_checksum <= fnv_step(fnv_step(st_checksum, {16'd0, bus_st_addr}), bus_st_wdata);
                if (st_idx >= GOLDEN_ST_COUNT) begin
                    $display("FAIL [ST_OVERFLOW]: unexpected extra store addr=%0d data=0x%08X", bus_st_addr, bus_st_wdata);
                    err_cnt = err_cnt + 1;
                end else if (bus_st_addr !== exp_st_addr[st_idx] || bus_st_wdata !== exp_st_data[st_idx]) begin
                    $display("FAIL [ST_%0d]: got (addr=%0d, data=0x%08X), expected (addr=%0d, data=0x%08X)",
                             st_idx, bus_st_addr, bus_st_wdata, exp_st_addr[st_idx], exp_st_data[st_idx]);
                    err_cnt = err_cnt + 1;
                end
                st_idx <= st_idx + 1;
            end
        end
    end

    task wait_cycles;
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) @(posedge clk);
            #1;
        end
    endtask

    task issue_one;
        input [31:0] inst;
        begin
            @(negedge clk);
            while (!fetch_ready) @(negedge clk);
            fetch_valid0 = 1'b1;
            fetch_inst0  = inst;
            fetch_pred0  = 1'b0;
            fetch_valid1 = 1'b0;
            fetch_inst1  = 32'd0;
            @(posedge clk);
            #1;
            fetch_valid0 = 1'b0;
        end
    endtask

    initial begin
        err_cnt      = 0;
        rst_n        = 1'b0;
        fetch_valid0 = 1'b0;
        fetch_valid1 = 1'b0;
        fetch_pred0  = 1'b0;
        fetch_inst0  = 32'd0;
        fetch_inst1  = 32'd0;

        for (i = 0; i < 64; i = i + 1) dmem[i] = 32'd0;

        // Golden program generated by tools/fmx_iss.py (32 instructions, 5 stores)
        prog[0]  = 32'h60FC0014;
        prog[1]  = 32'h617C0006;
        prog[2]  = 32'h61FC1FF8;
        prog[3]  = 32'hE2801A5B;
        prog[4]  = 32'h13044000;
        prog[5]  = 32'h23844000;
        prog[6]  = 32'h34040004;
        prog[7]  = 32'hD4844000;
        prog[8]  = 32'hD5044001;
        prog[9]  = 32'hD5844002;
        prog[10] = 32'hD6044003;
        prog[11] = 32'hD68C4004;
        prog[12] = 32'hD70C4005;
        prog[13] = 32'hD78C4006;
        prog[14] = 32'hD80C4007;
        prog[15] = 32'hD8844008;
        prog[16] = 32'hD9048009;
        prog[17] = 32'hD9844009;
        prog[18] = 32'hDA04800A;
        prog[19] = 32'hDA84400A;
        prog[20] = 32'hDB04400B;
        prog[21] = 32'hDB8C200C;
        prog[22] = 32'hFC04000F;
        prog[23] = 32'hFC840901;
        prog[24] = 32'hFD04103F;
        prog[25] = 32'hFD841802;
        prog[26] = 32'h507CC004;
        prog[27] = 32'h507D8008;
        prog[28] = 32'h507E200C;
        prog[29] = 32'h507CA010;
        prog[30] = 32'h4E7C0004;
        prog[31] = 32'h507F8014;

        exp_st_addr[0] = 16'd4;  exp_st_data[0] = 32'h0000001A;
        exp_st_addr[1] = 16'd8;  exp_st_data[1] = 32'h00000500;
        exp_st_addr[2] = 16'd12; exp_st_data[2] = 32'h50000000;
        exp_st_addr[3] = 16'd16; exp_st_data[3] = 32'hD2D80000;
        exp_st_addr[4] = 16'd20; exp_st_data[4] = 32'h0000001A;

        wait_cycles(4);
        rst_n = 1'b1;
        wait_cycles(2);

        // Issue ALU instructions
        for (i = 0; i < 26; i = i + 1) begin
            issue_one(prog[i]);
        end
        wait_cycles(8);

        // Issue memory instructions serially to guarantee deterministic store-trace order
        for (i = 26; i < PROG_LEN; i = i + 1) begin
            issue_one(prog[i]);
            wait_cycles(8);
        end
        wait_cycles(16);

        if (retired_cnt !== GOLDEN_RETIRED) begin
            $display("FAIL [RETIRED]: got %0d, expected %0d", retired_cnt, GOLDEN_RETIRED);
            err_cnt = err_cnt + 1;
        end
        if (trap_oob !== GOLDEN_TRAP_OOB) begin
            $display("FAIL [TRAP_OOB]: got %0d, expected %0d", trap_oob, GOLDEN_TRAP_OOB);
            err_cnt = err_cnt + 1;
        end
        if (st_idx !== GOLDEN_ST_COUNT) begin
            $display("FAIL [ST_COUNT]: got %0d, expected %0d", st_idx, GOLDEN_ST_COUNT);
            err_cnt = err_cnt + 1;
        end
        if (st_checksum !== GOLDEN_ST_CHECKSUM) begin
            $display("FAIL [ST_CHECKSUM]: got 0x%08X, expected 0x%08X", st_checksum, GOLDEN_ST_CHECKSUM);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("DIFFTEST PASS [TIER=%0d]: retired=%0d trap_oob=%0d stores=%0d checksum=0x%08X",
                     TIER, retired_cnt, trap_oob, st_idx, st_checksum);
            $finish;
        end else begin
            $display("DIFFTEST FAIL [TIER=%0d]: %0d errors", TIER, err_cnt);
            $fatal(1, "FMX-DF Difftest mismatch");
        end
    end
endmodule
