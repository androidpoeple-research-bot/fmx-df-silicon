`timescale 1ns/1ps

// Self-checking Verilog-2005 testbench for FMX-DF ISA v2026.12.31-isa1.1 (ISA 1.1.0)
// Exercises:
//   - OP_ALU_EXT (13): SUB, AND, OR, SLL, SRL, SRA, SLT, SLTU, ROR, CZERO.EQZ, CZERO.NEZ, MINU, MAXU
//   - OP_LUI     (14): LUI (upper 13 bits [31:19])
//   - OP_BITI    (15): ANDI, ORI, XORI, RORI
//   - OP_BNE     (12): 6-way branches BNE(0), BEQ(1), BLT(2), BGE(3), BLTU(4), BGEU(5)
//   - Dual-issue ALU Lane 0 + Lane 1 execution and architectural register checking

module tb_fmx_isa_v11;
    localparam OP_NOP     = 4'd0;
    localparam OP_ADDI    = 4'd6;
    localparam OP_BNE     = 4'd12;
    localparam OP_ALU_EXT = 4'd13;
    localparam OP_LUI     = 4'd14;
    localparam OP_BITI    = 4'd15;

    localparam EXT_SUB       = 13'd0;
    localparam EXT_AND       = 13'd1;
    localparam EXT_OR        = 13'd2;
    localparam EXT_SLL       = 13'd3;
    localparam EXT_SRL       = 13'd4;
    localparam EXT_SRA       = 13'd5;
    localparam EXT_SLT       = 13'd6;
    localparam EXT_SLTU      = 13'd7;
    localparam EXT_ROR       = 13'd8;
    localparam EXT_CZERO_EQZ = 13'd9;
    localparam EXT_CZERO_NEZ = 13'd10;
    localparam EXT_MINU      = 13'd11;
    localparam EXT_MAXU      = 13'd12;

    localparam BR_BNE  = 5'd0;
    localparam BR_BEQ  = 5'd1;
    localparam BR_BLT  = 5'd2;
    localparam BR_BGE  = 5'd3;
    localparam BR_BLTU = 5'd4;
    localparam BR_BGEU = 5'd5;

    function [31:0] enc;
        input [3:0]  op;
        input [4:0]  rd;
        input [4:0]  rs1;
        input [4:0]  rs2;
        input [12:0] imm;
        begin
            enc = {op, rd, rs1, rs2, imm};
        end
    endfunction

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

    // Instantiate Ultra configuration so both dual-issue ALU lanes AND 6-way branch resolution are active
    fmx_df_family #(.WIN_SLOTS(16), .ENABLE_DSP_FPU(1), .ENABLE_L1_DMA(1)) dut (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(fetch_valid0), .fetch_inst0(fetch_inst0), .fetch_pred0(fetch_pred0),
        .fetch_valid1(fetch_valid1), .fetch_inst1(fetch_inst1),
        .fetch_ready(fetch_ready), .branch_flush(branch_flush), .mispred_cnt(mispred_cnt),
        .arena_limit(16'd4096), .irq_lines(8'd0), .irq_mask(8'd0), .irq_ack(irq_ack),
        .irq_serviced_cnt(irq_serviced_cnt),
        .dma_start(1'b0), .dma_src_base(16'd0), .dma_words(6'd0),
        .dma_busy(dma_busy), .dma_done(dma_done),
        .bus_req_valid(bus_req_valid), .bus_req_ready(1'b1),
        .bus_req_addr(bus_req_addr), .bus_req_is_dma(bus_req_is_dma),
        .bus_req_rd(bus_req_rd), .bus_req_woff(bus_req_woff),
        .bus_resp_valid(1'b0), .bus_resp_is_dma(1'b0),
        .bus_resp_base(16'd0), .bus_resp_woff(4'd0), .bus_resp_rd(5'd0),
        .bus_resp_w0(32'd0),  .bus_resp_w1(32'd0),  .bus_resp_w2(32'd0),  .bus_resp_w3(32'd0),
        .bus_resp_w4(32'd0),  .bus_resp_w5(32'd0),  .bus_resp_w6(32'd0),  .bus_resp_w7(32'd0),
        .bus_resp_w8(32'd0),  .bus_resp_w9(32'd0),  .bus_resp_w10(32'd0), .bus_resp_w11(32'd0),
        .bus_resp_w12(32'd0), .bus_resp_w13(32'd0), .bus_resp_w14(32'd0), .bus_resp_w15(32'd0),
        .bus_st_valid(bus_st_valid), .bus_st_ready(1'b1),
        .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .trap_oob(trap_oob), .retired_cnt(retired_cnt), .cycle_cnt(cycle_cnt)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;

    task issue_pair;
        input [31:0] i0;
        input        p0;
        input [31:0] i1;
        begin
            @(negedge clk);
            while (!fetch_ready) @(negedge clk);
            fetch_valid0 = 1'b1;
            fetch_inst0  = i0;
            fetch_pred0  = p0;
            fetch_valid1 = 1'b1;
            fetch_inst1  = i1;
            @(posedge clk);
            #1;
            fetch_valid0 = 1'b0;
            fetch_valid1 = 1'b0;
            fetch_pred0  = 1'b0;
        end
    endtask

    task wait_cycles;
        input integer n;
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) @(posedge clk);
            #1;
        end
    endtask

    task check_reg;
        input [4:0]  r;
        input [31:0] exp;
        input [127:0] tag;
        begin
            if (dut.rf[r] !== exp) begin
                $display("FAIL [%0s]: r%0d got 0x%08X, expected 0x%08X", tag, r, dut.rf[r], exp);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task check_mispred;
        input [31:0] exp;
        input [127:0] tag;
        begin
            if (mispred_cnt !== exp) begin
                $display("FAIL [%0s]: mispred_cnt got %0d, expected %0d", tag, mispred_cnt, exp);
                err_cnt = err_cnt + 1;
            end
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

        wait_cycles(4);
        rst_n = 1'b1;
        wait_cycles(2);

        // -----------------------------------------------------------------
        // Seed operand registers (r31 == 0 after reset):
        //   r1 =  20  (0x0000_0014)
        //   r2 =   6  (0x0000_0006)
        //   r3 =  -8  (0xFFFF_FFF8)
        //   r4 =   0  (0x0000_0000)
        //   r5 = 0x1A5B << 19 = 0xD2D8_0000 (via OP_LUI)
        // -----------------------------------------------------------------
        issue_pair(enc(OP_ADDI, 5'd1, 5'd31, 5'd0, 13'd20),   1'b0,
                   enc(OP_ADDI, 5'd2, 5'd31, 5'd0, 13'd6));
        issue_pair(enc(OP_ADDI, 5'd3, 5'd31, 5'd0, 13'h1FF8), 1'b0,
                   enc(OP_LUI,  5'd5, 5'd0,  5'd0, 13'h1A5B));
        wait_cycles(8);

        check_reg(5'd1, 32'd20,         "SEED_R1");
        check_reg(5'd2, 32'd6,          "SEED_R2");
        check_reg(5'd3, 32'hFFFF_FFF8,  "SEED_R3");
        check_reg(5'd4, 32'd0,          "SEED_R4");
        check_reg(5'd5, 32'hD2D8_0000,  "LUI");

        // -----------------------------------------------------------------
        // OP_ALU_EXT (13) tests — paired across Lane 0 and Lane 1
        // -----------------------------------------------------------------
        // SUB: r6 = r1 - r2 = 14,   AND: r7 = r1 & r2 = 4
        issue_pair(enc(OP_ALU_EXT, 5'd6,  5'd1, 5'd2, EXT_SUB), 1'b0,
                   enc(OP_ALU_EXT, 5'd7,  5'd1, 5'd2, EXT_AND));
        // OR: r8 = r1 | r2 = 22,    SLL: r9 = r1 << r2[4:0] = 20 << 6 = 1280
        issue_pair(enc(OP_ALU_EXT, 5'd8,  5'd1, 5'd2, EXT_OR),  1'b0,
                   enc(OP_ALU_EXT, 5'd9,  5'd1, 5'd2, EXT_SLL));
        // SRL: r10 = r3 >> 6,       SRA: r11 = $signed(r3) >>> 6
        issue_pair(enc(OP_ALU_EXT, 5'd10, 5'd3, 5'd2, EXT_SRL), 1'b0,
                   enc(OP_ALU_EXT, 5'd11, 5'd3, 5'd2, EXT_SRA));
        // SLT: r12 = (-8 < 6) = 1,  SLTU: r13 = (0xFFFFFFF8 < 6) = 0
        issue_pair(enc(OP_ALU_EXT, 5'd12, 5'd3, 5'd2, EXT_SLT), 1'b0,
                   enc(OP_ALU_EXT, 5'd13, 5'd3, 5'd2, EXT_SLTU));
        // ROR: r14 = ROR(20, 6),    ROR(sh=0): r15 = ROR(20, 0) = 20
        issue_pair(enc(OP_ALU_EXT, 5'd14, 5'd1, 5'd2, EXT_ROR), 1'b0,
                   enc(OP_ALU_EXT, 5'd15, 5'd1, 5'd4, EXT_ROR));
        // CZERO.EQZ: r16 = (r4==0)?0:r1 = 0,  CZERO.EQZ: r17 = (r2==0)?0:r1 = 20
        issue_pair(enc(OP_ALU_EXT, 5'd16, 5'd1, 5'd4, EXT_CZERO_EQZ), 1'b0,
                   enc(OP_ALU_EXT, 5'd17, 5'd1, 5'd2, EXT_CZERO_EQZ));
        // CZERO.NEZ: r18 = (r4!=0)?0:r1 = 20, CZERO.NEZ: r19 = (r2!=0)?0:r1 = 0
        issue_pair(enc(OP_ALU_EXT, 5'd18, 5'd1, 5'd4, EXT_CZERO_NEZ), 1'b0,
                   enc(OP_ALU_EXT, 5'd19, 5'd1, 5'd2, EXT_CZERO_NEZ));
        // MINU: r20 = minu(20, 6) = 6,        MAXU: r21 = maxu(0xFFFFFFF8, 20) = 0xFFFFFFF8
        issue_pair(enc(OP_ALU_EXT, 5'd20, 5'd1, 5'd2, EXT_MINU), 1'b0,
                   enc(OP_ALU_EXT, 5'd21, 5'd3, 5'd1, EXT_MAXU));
        wait_cycles(16);

        check_reg(5'd6,  32'd14,         "SUB");
        check_reg(5'd7,  32'd4,          "AND");
        check_reg(5'd8,  32'd22,         "OR");
        check_reg(5'd9,  32'd1280,       "SLL");
        check_reg(5'd10, 32'h03FF_FFFF,  "SRL");
        check_reg(5'd11, 32'hFFFF_FFFF,  "SRA");
        check_reg(5'd12, 32'd1,          "SLT");
        check_reg(5'd13, 32'd0,          "SLTU");
        check_reg(5'd14, 32'h5000_0000,  "ROR");
        check_reg(5'd15, 32'd20,         "ROR_SH0");
        check_reg(5'd16, 32'd0,          "CZERO_EQZ_T");
        check_reg(5'd17, 32'd20,         "CZERO_EQZ_F");
        check_reg(5'd18, 32'd20,         "CZERO_NEZ_F");
        check_reg(5'd19, 32'd0,          "CZERO_NEZ_T");
        check_reg(5'd20, 32'd6,          "MINU");
        check_reg(5'd21, 32'hFFFF_FFF8,  "MAXU");

        // -----------------------------------------------------------------
        // OP_BITI (15) tests — paired across Lane 0 and Lane 1
        // -----------------------------------------------------------------
        // ANDI: r22 = 20 & 0x00F = 4,      ORI:  r23 = 20 | 0x101 = 0x115
        issue_pair(enc(OP_BITI, 5'd22, 5'd1, 5'd0, {2'b00, 11'h00F}), 1'b0,
                   enc(OP_BITI, 5'd23, 5'd1, 5'd0, {2'b01, 11'h101}));
        // XORI: r24 = 20 ^ 0x03F = 0x02B,  RORI: r25 = ROR(20, 2) = 5
        issue_pair(enc(OP_BITI, 5'd24, 5'd1, 5'd0, {2'b10, 11'h03F}), 1'b0,
                   enc(OP_BITI, 5'd25, 5'd1, 5'd0, {2'b11, 11'd2}));
        wait_cycles(10);

        check_reg(5'd22, 32'd4,     "ANDI");
        check_reg(5'd23, 32'h0115,  "ORI");
        check_reg(5'd24, 32'h002B,  "XORI");
        check_reg(5'd25, 32'd5,     "RORI");

        // -----------------------------------------------------------------
        // 6-way branch tests on OP_BNE (12) using rd[2:0]
        // Pass fetch_pred0 = expected_taken -> mispred_cnt stays 0!
        // Then pass one inverted prediction per branch check if needed.
        // -----------------------------------------------------------------
        issue_pair(enc(OP_BNE, BR_BNE,  5'd1, 5'd2, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 20 != 6  -> taken
        wait_cycles(4);
        issue_pair(enc(OP_BNE, BR_BEQ,  5'd1, 5'd1, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 20 == 20 -> taken
        wait_cycles(4);
        issue_pair(enc(OP_BNE, BR_BLT,  5'd3, 5'd2, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // -8 < 6   -> taken
        wait_cycles(4);
        issue_pair(enc(OP_BNE, BR_BGE,  5'd1, 5'd3, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 20 >= -8 -> taken
        wait_cycles(4);
        issue_pair(enc(OP_BNE, BR_BLTU, 5'd2, 5'd3, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 6 < 0xFFFFFFF8 -> taken
        wait_cycles(4);
        issue_pair(enc(OP_BNE, BR_BGEU, 5'd3, 5'd1, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 0xFFFFFFF8 >= 20 -> taken
        wait_cycles(6);
        check_mispred(32'd0, "BR_6WAY_EXACT");

        // Verify a single intentional misprediction increments mispred_cnt to 1
        issue_pair(enc(OP_BNE, BR_BLTU, 5'd3, 5'd2, 13'd0), 1'b1, enc(OP_NOP, 5'd0, 5'd0, 5'd0, 13'd0)); // 0xFFFFFFF8 < 6 is FALSE
        wait_cycles(6);
        check_mispred(32'd1, "BR_BLTU_MISPRED");

        if (trap_oob) begin
            $display("FAIL: unexpected trap_oob asserted");
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS: tb_fmx_isa_v11 all 36-ISA checks passed (cycles=%0d, retired=%0d, mispred=%0d)",
                     cycle_cnt, retired_cnt, mispred_cnt);
        end else begin
            $display("FAIL: tb_fmx_isa_v11 completed with %0d error(s)", err_cnt);
            $fatal(1);
        end
        $finish;
    end
endmodule
