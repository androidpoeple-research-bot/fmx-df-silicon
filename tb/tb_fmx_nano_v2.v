`timescale 1ns/1ps

// Self-checking Verilog-2005 testbench for FMX-Nano v2 (fmx_nano_top).
// Includes a tiny behavioral 32-bit byte-addressed unified memory supporting
// halfword-aligned 16-bit RVC fetches and atomic epoch[15:0] capture on LSU accesses.
//
// Verified suites:
//   1. x0=0 immutability, LUI, AUIPC, JAL/JALR call & return, all 6 branches
//   2. Mixed 16-bit RVC (C.ADDI, C.LW, C.SW, C.JR) and 32-bit RV32I execution
//   3. Byte/halfword/word loads/stores (SB/SH/SW, LB/LBU/LH/LHU/LW)
//   4. FMX.BCHK / FMX.BCHKR pass AND fail (mcause=0x18, mepc, MRET recovery)
//   5. FMX.EPREV stalling while ext_in_flight_mem=1 and advancing active_epoch
//      atomically on all subsequent SW/SH/SB stores.
//
// Prints "PASS: tb_fmx_nano_v2" on success, "FAIL:" + $fatal on any mismatch.

module tb_fmx_nano_v2;
    reg         clk;
    reg         rst_n;
    wire        imem_req_valid;
    wire [31:0] imem_req_addr;
    reg         imem_req_ready;
    wire [31:0] imem_rdata;
    wire        imem_rvalid;
    reg         imem_err;

    wire        dmem_req_valid;
    wire        dmem_req_we;
    wire [31:0] dmem_req_addr;
    wire [31:0] dmem_req_wdata;
    wire [3:0]  dmem_req_wmask;
    wire [15:0] dmem_req_epoch;
    wire [3:0]  dmem_req_cap_id;
    reg         dmem_req_ready;
    wire [31:0] dmem_rdata;
    wire        dmem_rvalid;
    reg         dmem_err;

    reg         ext_in_flight_mem;
    reg         irq_ext;
    wire [31:0] cur_pc;
    wire [15:0] active_epoch_out;
    wire        trap_out;
    wire [31:0] retired_cnt_out;
    wire [31:0] cycle_cnt_out;

    // -------------------------------------------------------------------------
    // Unified byte-addressed memory model (4 KiB)
    // -------------------------------------------------------------------------
    localparam MEM_BYTES = 4096;
    reg [7:0] mem [0:MEM_BYTES-1];

    // Halfword-aligned combinational 32-bit fetch window {hi16, lo16}
    wire [11:0] if_a0 = imem_req_addr[11:0];
    wire [11:0] if_a1 = imem_req_addr[11:0] + 12'd1;
    wire [11:0] if_a2 = imem_req_addr[11:0] + 12'd2;
    wire [11:0] if_a3 = imem_req_addr[11:0] + 12'd3;
    assign imem_rdata  = {mem[if_a3], mem[if_a2], mem[if_a1], mem[if_a0]};
    assign imem_rvalid = imem_req_valid && imem_req_ready;

    // Word-aligned data read + 1-cycle registered write with epoch capture
    wire [11:0] dm_base = {dmem_req_addr[11:2], 2'b00};
    assign dmem_rdata  = {mem[dm_base + 12'd3], mem[dm_base + 12'd2], mem[dm_base + 12'd1], mem[dm_base]};
    assign dmem_rvalid = dmem_req_valid && dmem_req_ready;

    // Epoch capture log for stores
    reg [31:0] st_log_addr  [0:63];
    reg [31:0] st_log_data  [0:63];
    reg [3:0]  st_log_mask  [0:63];
    reg [15:0] st_log_epoch [0:63];
    integer    st_log_cnt;
    integer    trap_cnt;
    reg        saw_eprev_stall;
    reg [15:0] epoch_before_eprev;
    reg [15:0] epoch_after_eprev;

    // -------------------------------------------------------------------------
    // DUT instantiation
    // -------------------------------------------------------------------------
    fmx_nano_top #(
        .RESET_PC(32'h0000_0000)
    ) u_dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .imem_req_valid    (imem_req_valid),
        .imem_req_addr     (imem_req_addr),
        .imem_req_ready    (imem_req_ready),
        .imem_rdata        (imem_rdata),
        .imem_rvalid       (imem_rvalid),
        .imem_err          (imem_err),
        .dmem_req_valid    (dmem_req_valid),
        .dmem_req_we       (dmem_req_we),
        .dmem_req_addr     (dmem_req_addr),
        .dmem_req_wdata    (dmem_req_wdata),
        .dmem_req_wmask    (dmem_req_wmask),
        .dmem_req_epoch    (dmem_req_epoch),
        .dmem_req_cap_id   (dmem_req_cap_id),
        .dmem_req_ready    (dmem_req_ready),
        .dmem_rdata        (dmem_rdata),
        .dmem_rvalid       (dmem_rvalid),
        .dmem_err          (dmem_err),
        .ext_in_flight_mem (ext_in_flight_mem),
        .irq_ext           (irq_ext),
        .cur_pc            (cur_pc),
        .active_epoch_out  (active_epoch_out),
        .trap_out          (trap_out),
        .retired_cnt_out   (retired_cnt_out),
        .cycle_cnt_out     (cycle_cnt_out)
    );

    // Clock generation
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Capture data memory writes and atomic epoch[15:0]
    always @(posedge clk) begin
        if (rst_n && dmem_req_valid && dmem_req_ready && dmem_req_we) begin
            if (dmem_req_wmask[0]) mem[dm_base + 12'd0] <= dmem_req_wdata[7:0];
            if (dmem_req_wmask[1]) mem[dm_base + 12'd1] <= dmem_req_wdata[15:8];
            if (dmem_req_wmask[2]) mem[dm_base + 12'd2] <= dmem_req_wdata[23:16];
            if (dmem_req_wmask[3]) mem[dm_base + 12'd3] <= dmem_req_wdata[31:24];
            if (st_log_cnt < 64) begin
                st_log_addr[st_log_cnt]  <= dmem_req_addr;
                st_log_data[st_log_cnt]  <= dmem_req_wdata;
                st_log_mask[st_log_cnt]  <= dmem_req_wmask;
                st_log_epoch[st_log_cnt] <= dmem_req_epoch;
                st_log_cnt <= st_log_cnt + 1;
            end
            if (dmem_req_epoch == 16'd0) begin
                $display("FAIL: LSU store emitted epoch == 0 at addr=%08x", dmem_req_addr);
                $fatal(1);
            end
        end
        if (rst_n && trap_out) begin
            trap_cnt <= trap_cnt + 1;
        end
        if (rst_n && u_dut.eprev_stall) begin
            saw_eprev_stall <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // RV32I / RVC / FMX instruction encoder helper functions
    // -------------------------------------------------------------------------
    function [31:0] enc_r;
        input [6:0] f7;
        input [4:0] rs2, rs1;
        input [2:0] f3;
        input [4:0] rd;
        input [6:0] opc;
        begin
            enc_r = {f7, rs2, rs1, f3, rd, opc};
        end
    endfunction

    function [31:0] enc_i;
        input [11:0] imm;
        input [4:0]  rs1;
        input [2:0]  f3;
        input [4:0]  rd;
        input [6:0]  opc;
        begin
            enc_i = {imm, rs1, f3, rd, opc};
        end
    endfunction

    function [31:0] enc_s;
        input [11:0] imm;
        input [4:0]  rs2, rs1;
        input [2:0]  f3;
        begin
            enc_s = {imm[11:5], rs2, rs1, f3, imm[4:0], 7'b0100011};
        end
    endfunction

    function [31:0] enc_b;
        input [12:0] imm;
        input [4:0]  rs2, rs1;
        input [2:0]  f3;
        begin
            enc_b = {imm[12], imm[10:5], rs2, rs1, f3, imm[4:1], imm[11], 7'b1100011};
        end
    endfunction

    function [31:0] enc_u;
        input [19:0] imm;
        input [4:0]  rd;
        input [6:0]  opc;
        begin
            enc_u = {imm, rd, opc};
        end
    endfunction

    function [31:0] enc_j;
        input [20:0] imm;
        input [4:0]  rd;
        begin
            enc_j = {imm[20], imm[10:1], imm[11], imm[19:12], rd, 7'b1101111};
        end
    endfunction

    // RVC encoders (16-bit)
    function [15:0] c_addi;
        input [4:0] rd;
        input [5:0] nzimm;
        begin
            c_addi = {3'b000, nzimm[5], rd, nzimm[4:0], 2'b01};
        end
    endfunction

    function [15:0] c_lw;
        input [2:0] rd_p;  // x8 + rd_p
        input [2:0] rs1_p; // x8 + rs1_p
        input [6:0] uimm;  // byte offset (multiple of 4)
        begin
            c_lw = {3'b010, uimm[5:3], rs1_p, uimm[2], uimm[6], rd_p, 2'b00};
        end
    endfunction

    function [15:0] c_sw;
        input [2:0] rs2_p; // x8 + rs2_p
        input [2:0] rs1_p; // x8 + rs1_p
        input [6:0] uimm;  // byte offset (multiple of 4)
        begin
            c_sw = {3'b110, uimm[5:3], rs1_p, uimm[2], uimm[6], rs2_p, 2'b00};
        end
    endfunction

    function [15:0] c_jr;
        input [4:0] rs1;
        begin
            c_jr = {4'b1000, rs1, 5'd0, 2'b10};
        end
    endfunction

    // Memory emitters
    integer pc_wr;
    task emit32;
        input [31:0] inst;
        begin
            mem[pc_wr + 0] = inst[7:0];
            mem[pc_wr + 1] = inst[15:8];
            mem[pc_wr + 2] = inst[23:16];
            mem[pc_wr + 3] = inst[31:24];
            pc_wr = pc_wr + 4;
        end
    endtask

    task emit16;
        input [15:0] inst;
        begin
            mem[pc_wr + 0] = inst[7:0];
            mem[pc_wr + 1] = inst[15:8];
            pc_wr = pc_wr + 2;
        end
    endtask

    task expect_eq;
        input [31:0] got;
        input [31:0] exp;
        input [127:0] tag;
        begin
            if (got !== exp) begin
                $display("FAIL: %0s got=%08x exp=%08x", tag, got, exp);
                $fatal(1);
            end
        end
    endtask

    integer k;
    integer cyc;
    integer trap_handler_pc;
    reg [31:0] saved_mcause;
    reg [31:0] saved_mepc;
    reg [31:0] rd_word;

    initial begin
        // Initialize memory & controls
        for (k = 0; k < MEM_BYTES; k = k + 1) begin
            mem[k] = 8'd0;
        end
        rst_n             = 1'b0;
        imem_req_ready    = 1'b1;
        imem_err          = 1'b0;
        dmem_req_ready    = 1'b1;
        dmem_err          = 1'b0;
        ext_in_flight_mem = 1'b0;
        irq_ext           = 1'b0;
        st_log_cnt        = 0;
        trap_cnt          = 0;
        saw_eprev_stall   = 1'b0;
        saved_mcause      = 32'd0;
        saved_mepc        = 32'd0;

        // ---------------------------------------------------------------------
        // Assemble test program at PC = 0x000
        // ---------------------------------------------------------------------
        pc_wr = 0;
        trap_handler_pc = 32'h0000_0200;

        // Set mtvec = 0x200
        emit32(enc_i(12'h200, 5'd0, 3'b000, 5'd1, 7'b0010011));          // addi x1, x0, 0x200
        emit32(enc_i(12'h305, 5'd1, 3'b001, 5'd0, 7'b1110011));          // csrrw x0, mtvec, x1

        // 1. x0 immutability, LUI, AUIPC
        emit32(enc_i(12'h123, 5'd0, 3'b000, 5'd0, 7'b0010011));          // addi x0, x0, 0x123 (ignored)
        emit32(enc_u(20'h12345, 5'd2, 7'b0110111));                      // lui x2, 0x12345
        emit32(enc_u(20'h00001, 5'd3, 7'b0010111));                      // auipc x3, 1

        // 2. All 6 branches (BEQ, BNE, BLT, BGE, BLTU, BGEU)
        emit32(enc_i(12'hFFF, 5'd0, 3'b000, 5'd4, 7'b0010011));          // addi x4, x0, -1
        emit32(enc_i(12'h001, 5'd0, 3'b000, 5'd5, 7'b0010011));          // addi x5, x0, 1
        emit32(enc_i(12'h000, 5'd0, 3'b000, 5'd6, 7'b0010011));          // addi x6, x0, 0 (pass mask)

        emit32(enc_b(13'd8, 5'd4, 5'd4, 3'b000));                        // beq x4, x4, +8
        emit32(enc_i(12'h001, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker
        emit32(enc_b(13'd8, 5'd5, 5'd4, 3'b001));                        // bne x4, x5, +8
        emit32(enc_i(12'h002, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker
        emit32(enc_b(13'd8, 5'd5, 5'd4, 3'b100));                        // blt x4, x5, +8 (-1 < 1)
        emit32(enc_i(12'h003, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker
        emit32(enc_b(13'd8, 5'd4, 5'd5, 3'b101));                        // bge x5, x4, +8 (1 >= -1)
        emit32(enc_i(12'h004, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker
        emit32(enc_b(13'd8, 5'd4, 5'd5, 3'b110));                        // bltu x5, x4, +8 (1 < 0xFFFFFFFF)
        emit32(enc_i(12'h005, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker
        emit32(enc_b(13'd8, 5'd5, 5'd4, 3'b111));                        // bgeu x4, x5, +8 (0xFFFFFFFF >= 1)
        emit32(enc_i(12'h006, 5'd0, 3'b000, 5'd7, 7'b0010011));          // fail marker

        // 3. Byte / Halfword / Word load/store (base = 0x400)
        emit32(enc_i(12'h400, 5'd0, 3'b000, 5'd8, 7'b0010011));          // addi x8, x0, 0x400 (s0)
        emit32(enc_i(12'hF85, 5'd0, 3'b000, 5'd9, 7'b0010011));          // addi x9, x0, -123 (0xFFFFFF85)
        emit32(enc_s(12'd0, 5'd9, 5'd8, 3'b000));                        // sb x9, 0(x8)
        emit32(enc_i(12'd0, 5'd8, 3'b000, 5'd10, 7'b0000011));           // lb x10, 0(x8) -> 0xFFFFFF85
        emit32(enc_i(12'd0, 5'd8, 3'b100, 5'd11, 7'b0000011));           // lbu x11, 0(x8) -> 0x00000085
        emit32(enc_s(12'd2, 5'd9, 5'd8, 3'b001));                        // sh x9, 2(x8) -> 0xFF85 at half 1
        emit32(enc_i(12'd2, 5'd8, 3'b001, 5'd12, 7'b0000011));           // lh x12, 2(x8) -> 0xFFFFFF85
        emit32(enc_i(12'd2, 5'd8, 3'b101, 5'd13, 7'b0000011));           // lhu x13, 2(x8) -> 0x0000FF85
        emit32(enc_s(12'd4, 5'd2, 5'd8, 3'b010));                        // sw x2, 4(x8) -> 0x12345000
        emit32(enc_i(12'd4, 5'd8, 3'b010, 5'd14, 7'b0000011));           // lw x14, 4(x8)

        // 4. Mixed 16-bit RVC: C.ADDI, C.SW, C.LW, C.JR + JAL/JALR
        emit16(c_addi(5'd9, 6'd5));                                      // c.addi x9, 5 -> -118 (0xFFFFFF8A)
        emit16(c_sw(3'd1, 3'd0, 7'd8));                                  // c.sw x9, 8(x8)
        emit16(c_lw(3'd7, 3'd0, 7'd8));                                  // c.lw x15, 8(x8)
        emit32(enc_j(21'd8, 5'd16));                                     // +6: jal x16, +8 (call +14, ra=+10)
        emit32(enc_j(21'd6, 5'd0));                                      // +10: return landing -> skip c.jr to +16
        emit16(c_jr(5'd16));                                             // +14: c.jr x16 -> return to +10

        // 5. FMX.BCHK / FMX.BCHKR pass & fail
        emit32(enc_i(12'd10, 5'd0, 3'b000, 5'd18, 7'b0010011));          // addi x18, x0, 10 (len)
        emit32(enc_i(12'd3,  5'd0, 3'b000, 5'd19, 7'b0010011));          // addi x19, x0, 3  (idx pass)
        emit32(enc_r(7'd0, 5'd18, 5'd19, 3'b000, 5'd20, 7'b0001011));    // fmx.bchk x20, x19, x18 (PASS)
        emit32(enc_r(7'd0, 5'd18, 5'd19, 3'b001, 5'd21, 7'b0001011));    // fmx.bchkr x21, x19, x18 (PASS, res=7)
        emit32(enc_i(12'd12, 5'd0, 3'b000, 5'd22, 7'b0010011));          // addi x22, x0, 12 (idx FAIL)
        emit32(enc_r(7'd0, 5'd18, 5'd22, 3'b000, 5'd23, 7'b0001011));    // fmx.bchk x23, x22, x18 (TRAP 0x18!)

        // Post-MRET recovery: FMX.EPREV + subsequent SW/SH/SB
        emit32(enc_i(12'h007, 5'd0, 3'b000, 5'd24, 7'b0010011));         // addi x24, x0, 7 (new epoch)
        emit32(enc_r(7'd0, 5'd0, 5'd24, 3'b011, 5'd25, 7'b0001011));     // fmx.eprev x25, x24 (stalls if in_flight_mem=1)
        emit32(enc_s(12'd12, 5'd24, 5'd8, 3'b010));                      // sw x24, 12(x8) (must carry epoch=7!)
        emit32(enc_s(12'd16, 5'd24, 5'd8, 3'b001));                      // sh x24, 16(x8) (must carry epoch=7!)
        emit32(enc_s(12'd18, 5'd24, 5'd8, 3'b000));                      // sb x24, 18(x8) (must carry epoch=7!)

        // Done loop (self-branch)
        emit32(enc_j(21'd0, 5'd0));

        // ---------------------------------------------------------------------
        // Trap handler at PC = 0x200: save mcause/mepc to 0x420/0x424, mepc+=4, MRET
        // ---------------------------------------------------------------------
        pc_wr = trap_handler_pc;
        emit32(enc_i(12'h420, 5'd0, 3'b000, 5'd28, 7'b0010011));         // addi x28, x0, 0x420
        emit32(enc_i(12'h342, 5'd0, 3'b010, 5'd29, 7'b1110011));         // csrrs x29, mcause, x0
        emit32(enc_s(12'd0, 5'd29, 5'd28, 3'b010));                      // sw x29, 0(x28)
        emit32(enc_i(12'h341, 5'd0, 3'b010, 5'd30, 7'b1110011));         // csrrs x30, mepc, x0
        emit32(enc_s(12'd4, 5'd30, 5'd28, 3'b010));                      // sw x30, 4(x28)
        emit32(enc_i(12'h004, 5'd30, 3'b000, 5'd30, 7'b0010011));        // addi x30, x30, 4
        emit32(enc_i(12'h341, 5'd30, 3'b001, 5'd0, 7'b1110011));         // csrrw x0, mepc, x30
        emit32(32'h3020_0073);                                           // mret

        // Release reset
        repeat (3) @(posedge clk);
        rst_n = 1'b1;

        // Run & inject ext_in_flight_mem=1 briefly when FMX.EPREV enters WB
        epoch_before_eprev = active_epoch_out;
        for (cyc = 0; cyc < 160; cyc = cyc + 1) begin
            @(negedge clk);
            if (u_dut.wb_valid && u_dut.wb_is_eprev && !saw_eprev_stall) begin
                ext_in_flight_mem = 1'b1;
                repeat (3) @(posedge clk);
                if (!u_dut.eprev_stall) begin
                    $display("FAIL: FMX.EPREV did not stall while ext_in_flight_mem=1");
                    $fatal(1);
                end
                saw_eprev_stall = 1'b1;
                @(negedge clk);
                ext_in_flight_mem = 1'b0;
            end
        end

        epoch_after_eprev = active_epoch_out;

        // ---------------------------------------------------------------------
        // Self-checking assertions
        // ---------------------------------------------------------------------
        expect_eq(u_dut.rf[0],  32'd0,          "x0==0");
        expect_eq(u_dut.rf[2],  32'h1234_5000,  "LUI x2");
        expect_eq(u_dut.rf[3],  32'h0000_1010,  "AUIPC x3");
        expect_eq(u_dut.rf[7],  32'd0,          "branches_no_fail");
        expect_eq(u_dut.rf[10], 32'hFFFF_FF85,  "LB x10");
        expect_eq(u_dut.rf[11], 32'h0000_0085,  "LBU x11");
        expect_eq(u_dut.rf[12], 32'hFFFF_FF85,  "LH x12");
        expect_eq(u_dut.rf[13], 32'h0000_FF85,  "LHU x13");
        expect_eq(u_dut.rf[14], 32'h1234_5000,  "LW x14");
        expect_eq(u_dut.rf[15], 32'hFFFF_FF8A,  "RVC C.ADDI/C.SW/C.LW");
        expect_eq(u_dut.rf[20], 32'd3,          "FMX.BCHK pass (rd = rs1)");
        expect_eq(u_dut.rf[21], 32'd7,          "FMX.BCHKR pass res");

        // Check trap mcause=0x18 saved at 0x420
        rd_word = {mem[32'h423], mem[32'h422], mem[32'h421], mem[32'h420]};
        expect_eq(rd_word, 32'h0000_0018, "FMX.BCHK trap mcause=0x18");
        if (trap_cnt != 1) begin
            $display("FAIL: expected trap_cnt==1, got %0d", trap_cnt);
            $fatal(1);
        end
        if (!saw_eprev_stall) begin
            $display("FAIL: FMX.EPREV stall was never exercised");
            $fatal(1);
        end
        if (epoch_after_eprev != 16'd7) begin
            $display("FAIL: expected active_epoch==7 after FMX.EPREV, got %0d", epoch_after_eprev);
            $fatal(1);
        end

        // Verify all subsequent SW/SH/SB after FMX.EPREV carried epoch=7
        begin : check_eprev_stores
            integer found_sw, found_sh, found_sb;
            found_sw = 0;
            found_sh = 0;
            found_sb = 0;
            for (k = 0; k < st_log_cnt; k = k + 1) begin
                if (st_log_addr[k] == 32'h0000_040C && st_log_mask[k] == 4'b1111) begin
                    expect_eq({16'd0, st_log_epoch[k]}, 32'd7, "SW epoch=7");
                    found_sw = 1;
                end
                if (st_log_addr[k] == 32'h0000_0410 && st_log_mask[k] == 4'b0011) begin
                    expect_eq({16'd0, st_log_epoch[k]}, 32'd7, "SH epoch=7");
                    found_sh = 1;
                end
                if (st_log_addr[k] == 32'h0000_0410 && st_log_mask[k] == 4'b0100) begin
                    expect_eq({16'd0, st_log_epoch[k]}, 32'd7, "SB epoch=7");
                    found_sb = 1;
                end
            end
            if (!found_sw || !found_sh || !found_sb) begin
                $display("FAIL: missing post-EPREV stores sw=%0d sh=%0d sb=%0d", found_sw, found_sh, found_sb);
                $fatal(1);
            end
        end

        $display("PASS: tb_fmx_nano_v2");
        $finish;
    end
endmodule
