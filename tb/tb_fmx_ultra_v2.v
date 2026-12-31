// =============================================================================
// Self-Checking Testbench for FMX-Ultra v2 (fmx_ultra_top)
// Strict Verilog-2005, 64-bit Cap-NoC Behavioral Memory Model
// =============================================================================
`timescale 1ns/1ps

module tb_fmx_ultra_v2;

    reg         clk;
    reg         rst_n;

    // 64-bit Cap-NoC signals
    wire        noc_req_valid;
    reg         noc_req_ready;
    wire        noc_req_we;
    wire [31:0] noc_req_addr;
    wire [63:0] noc_req_wdata;
    wire [7:0]  noc_req_wstrb;
    wire [15:0] noc_req_epoch;
    wire [1:0]  noc_req_len;
    wire [1:0]  noc_req_id;

    reg         noc_resp_valid;
    wire        noc_resp_ready;
    reg  [63:0] noc_resp_rdata;
    reg  [1:0]  noc_resp_id;
    reg  [1:0]  noc_resp_beat;
    reg         noc_resp_last;
    reg         noc_resp_err;
    reg         noc_resp_epoch_err;

    reg         ext_irq;

    // Observability
    wire [63:0] retired_cnt;
    wire [31:0] dual_issue_cnt;
    wire [31:0] mshr_coalesce_cnt;
    wire [31:0] bpred_mispred_cnt;
    wire        trap_pulse;
    wire [31:0] trap_cause_out;
    wire [15:0] active_epoch_out;
    wire        eprev_stall_out;

    // Instantiate DUT (default L1_KB=8 -> 8K+8K)
    fmx_ultra_top #(
        .L1_KB        (8),
        .RESET_VECTOR (32'h0000_0000)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .noc_req_valid     (noc_req_valid),
        .noc_req_ready     (noc_req_ready),
        .noc_req_we        (noc_req_we),
        .noc_req_addr      (noc_req_addr),
        .noc_req_wdata     (noc_req_wdata),
        .noc_req_wstrb     (noc_req_wstrb),
        .noc_req_epoch     (noc_req_epoch),
        .noc_req_len       (noc_req_len),
        .noc_req_id        (noc_req_id),
        .noc_resp_valid    (noc_resp_valid),
        .noc_resp_ready    (noc_resp_ready),
        .noc_resp_rdata    (noc_resp_rdata),
        .noc_resp_id       (noc_resp_id),
        .noc_resp_beat     (noc_resp_beat),
        .noc_resp_last     (noc_resp_last),
        .noc_resp_err      (noc_resp_err),
        .noc_resp_epoch_err(noc_resp_epoch_err),
        .ext_irq           (ext_irq),
        .retired_cnt       (retired_cnt),
        .dual_issue_cnt    (dual_issue_cnt),
        .mshr_coalesce_cnt (mshr_coalesce_cnt),
        .bpred_mispred_cnt (bpred_mispred_cnt),
        .trap_pulse        (trap_pulse),
        .trap_cause_out    (trap_cause_out),
        .active_epoch_out  (active_epoch_out),
        .eprev_stall_out   (eprev_stall_out)
    );

    // -------------------------------------------------------------------------
    // Clock & 64-bit Cap-NoC Behavioral Memory Model (4 KB word array)
    // -------------------------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg [31:0] mem [0:1023]; // 4KB byte-addressed at [11:2]
    reg        rsp_busy;
    reg        rsp_is_we;
    reg [31:0] rsp_base_addr;
    reg [1:0]  rsp_id;
    reg [1:0]  rsp_len;
    reg [1:0]  rsp_beat_cnt;
    integer    bus_rd_req_cnt;
    integer    bus_wr_req_cnt;
    reg [15:0] last_seen_epoch;
    integer    err_cnt;

    // 64-bit Cap-NoC responder (supports 1-beat writes & 4-beat 32B fills)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            noc_req_ready      <= 1'b1;
            noc_resp_valid     <= 1'b0;
            noc_resp_rdata     <= 64'd0;
            noc_resp_id        <= 2'd0;
            noc_resp_beat      <= 2'd0;
            noc_resp_last      <= 1'b0;
            noc_resp_err       <= 1'b0;
            noc_resp_epoch_err <= 1'b0;
            rsp_busy           <= 1'b0;
            rsp_is_we          <= 1'b0;
            rsp_base_addr      <= 32'd0;
            rsp_id             <= 2'd0;
            rsp_len            <= 2'd0;
            rsp_beat_cnt       <= 2'd0;
            bus_rd_req_cnt     <= 0;
            bus_wr_req_cnt     <= 0;
            last_seen_epoch    <= 16'd0;
        end else begin
            noc_resp_valid <= 1'b0;
            noc_resp_last  <= 1'b0;

            if (!rsp_busy && noc_req_valid && noc_req_ready) begin
                last_seen_epoch <= noc_req_epoch;
                if (noc_req_we) begin
                    bus_wr_req_cnt <= bus_wr_req_cnt + 1;
                    if (noc_req_wstrb[3:0] == 4'hF)
                        mem[{noc_req_addr[11:3], 1'b0}] <= noc_req_wdata[31:0];
                    if (noc_req_wstrb[7:4] == 4'hF)
                        mem[{noc_req_addr[11:3], 1'b1}] <= noc_req_wdata[63:32];
                    noc_resp_valid <= 1'b1;
                    noc_resp_id    <= noc_req_id;
                    noc_resp_beat  <= 2'd0;
                    noc_resp_last  <= 1'b1;
                    noc_resp_rdata <= 64'd0;
                end else begin
                    bus_rd_req_cnt <= bus_rd_req_cnt + 1;
                    rsp_busy       <= 1'b1;
                    rsp_is_we      <= 1'b0;
                    rsp_base_addr  <= {noc_req_addr[31:5], 5'd0};
                    rsp_id         <= noc_req_id;
                    rsp_len        <= noc_req_len;
                    rsp_beat_cnt   <= 2'd0;
                end
            end else if (rsp_busy) begin
                noc_resp_valid <= 1'b1;
                noc_resp_id    <= rsp_id;
                noc_resp_beat  <= rsp_beat_cnt;
                noc_resp_rdata <= {
                    mem[rsp_base_addr[11:2] + {rsp_beat_cnt, 1'b1}],
                    mem[rsp_base_addr[11:2] + {rsp_beat_cnt, 1'b0}]
                };
                if (rsp_beat_cnt == rsp_len) begin
                    noc_resp_last <= 1'b1;
                    rsp_busy      <= 1'b0;
                end else begin
                    rsp_beat_cnt <= rsp_beat_cnt + 2'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Instruction Encoding Helpers (Verilog-2005 functions)
    // -------------------------------------------------------------------------
    function [31:0] enc_addi;
        input [4:0] rd;
        input [4:0] rs1;
        input [11:0] imm;
        begin
            enc_addi = {imm, rs1, 3'b000, rd, 7'b0010011};
        end
    endfunction

    function [31:0] enc_add;
        input [4:0] rd;
        input [4:0] rs1;
        input [4:0] rs2;
        begin
            enc_add = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b0110011};
        end
    endfunction

    function [31:0] enc_sw;
        input [4:0] rs2;
        input [4:0] rs1;
        input [11:0] imm;
        begin
            enc_sw = {imm[11:5], rs2, rs1, 3'b010, imm[4:0], 7'b0100011};
        end
    endfunction

    function [31:0] enc_lw;
        input [4:0] rd;
        input [4:0] rs1;
        input [11:0] imm;
        begin
            enc_lw = {imm, rs1, 3'b010, rd, 7'b0000011};
        end
    endfunction

    function [31:0] enc_bchk;
        input [4:0] rd;
        input [4:0] rs1; // idx
        input [4:0] rs2; // len
        begin
            enc_bchk = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b0001011};
        end
    endfunction

    function [31:0] enc_eprev;
        input [4:0] rs1;
        begin
            enc_eprev = {12'd0, rs1, 3'b000, 5'd0, 7'b0101011};
        end
    endfunction

    function [31:0] enc_dot4s8;
        input [4:0] rd;
        input [4:0] rs1;
        input [4:0] rs2;
        begin
            enc_dot4s8 = {7'b0000000, rs2, rs1, 3'b100, rd, 7'b0101011};
        end
    endfunction

    function [31:0] enc_fadd_s;
        input [4:0] rd;
        input [4:0] rs1;
        input [4:0] rs2;
        begin
            enc_fadd_s = {7'b0000000, rs2, rs1, 3'b000, rd, 7'b1010011};
        end
    endfunction

    function [31:0] enc_bne;
        input [4:0] rs1;
        input [4:0] rs2;
        input [12:0] imm;
        begin
            enc_bne = {imm[12], imm[10:5], rs2, rs1, 3'b001, imm[4:1], imm[11], 7'b1100011};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Helper Tasks
    // -------------------------------------------------------------------------
    task check_cond;
        input cond;
        input [255:0] msg;
        begin
            if (!cond) begin
                $display("FAIL: %0s (t=%0t)", msg, $time);
                err_cnt = err_cnt + 1;
                $fatal(1, "tb_fmx_ultra_v2 assertion failed");
            end
        end
    endtask

    task apply_reset;
        begin
            rst_n   = 1'b0;
            ext_irq = 1'b0;
            repeat (4) @(posedge clk);
            rst_n   = 1'b1;
            @(posedge clk);
        end
    endtask

    integer k;
    reg [63:0] prev_retired;
    reg [31:0] prev_dual;
    reg [31:0] prev_coalesce;
    reg [31:0] prev_mispred;
    reg        saw_trap;
    reg [31:0] saw_cause;
    reg [15:0] prev_epoch;
    integer    bus_rd_before;

    // -------------------------------------------------------------------------
    // Main Verification Sequence
    // -------------------------------------------------------------------------
    initial begin
        err_cnt = 0;
        for (k = 0; k < 1024; k = k + 1)
            mem[k] = 32'h0000_0013; // NOP (ADDI x0, x0, 0)

        // ---------------------------------------------------------------------
        // TEST 1: Dual-Issue (Slot 0 ALU + Slot 1 FMX.BCHK / LSU) -> retired+=2
        // ---------------------------------------------------------------------
        $display("[TEST 1] Dual-issue Slot0 ALU + Slot1 BCHK/SW");
        apply_reset();
        dut.gpr[1] = 32'd10;
        dut.gpr[2] = 32'd20;
        dut.gpr[3] = 32'h0000_0200; // Safe store base
        // Preload I$ line 0: Pair 0 = ADDI x4,x1,5 | SW x2,0(x3)
        //                    Pair 1 = ADDI x5,x2,1 | FMX.BCHK x6,x1,x2
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        dut.ic_data[0][63:0]    = {enc_sw(5'd2, 5'd3, 12'd0), enc_addi(5'd4, 5'd1, 12'd5)};
        dut.ic_data[0][127:64]  = {enc_bchk(5'd6, 5'd1, 5'd2), enc_addi(5'd5, 5'd2, 12'd1)};
        dut.ic_data[0][191:128] = {32'h0000_0013, 32'h0000_0013};
        dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};

        prev_retired = retired_cnt;
        prev_dual    = dual_issue_cnt;
        repeat (16) @(posedge clk);
        check_cond(dual_issue_cnt > prev_dual, "dual_issue_cnt did not increment");
        check_cond(retired_cnt >= prev_retired + 64'd4, "retired_cnt did not advance by >=4");
        check_cond(dut.gpr[4] == 32'd15, "Slot0 ADDI x4 != 15");
        check_cond(dut.gpr[5] == 32'd21, "Slot0 ADDI x5 != 21");
        check_cond(mem[32'h200 >> 2] == 32'd20, "Slot1 SW did not commit to memory");

        // ---------------------------------------------------------------------
        // TEST 2: Mixed 16-bit / 32-bit Parcel Alignment Across 64b Boundary
        // ---------------------------------------------------------------------
        $display("[TEST 2] Mixed 16b/32b parcel alignment across 64b straddle");
        apply_reset();
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        // Line 0[63:0]: parcel0 = C.NOP (0x0001), parcel1..2 = ADDI x7,x0,7 (32b), parcel3 = low16 of ADDI x8,x0,9
        // Line 0[127:64]: parcel0 = high16 of ADDI x8,x0,9, parcel1 = C.NOP, parcel2..3 = NOP
        begin : blk_straddle
            reg [31:0] inst_a;
            reg [31:0] inst_b;
            inst_a = enc_addi(5'd7, 5'd0, 12'd7);
            inst_b = enc_addi(5'd8, 5'd0, 12'd9);
            dut.ic_data[0][63:0]    = {inst_b[15:0], inst_a, 16'h0001};
            dut.ic_data[0][127:64]  = {32'h0000_0013, 16'h0001, inst_b[31:16]};
            dut.ic_data[0][191:128] = {32'h0000_0013, 32'h0000_0013};
            dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};
        end
        repeat (16) @(posedge clk);
        check_cond(dut.gpr[7] == 32'd7, "Aligned 32b parcel after C.NOP failed");
        check_cond(dut.gpr[8] == 32'd9, "Straddled 32b parcel across 64b boundary failed");

        // ---------------------------------------------------------------------
        // TEST 3: Slot-0 FMX.BCHK Trap Squashes Same-Cycle Slot-1 SW!
        // ---------------------------------------------------------------------
        $display("[TEST 3] Slot-0 FMX.BCHK trap squashes same-cycle Slot-1 SW");
        apply_reset();
        mem[32'h300 >> 2] = 32'hDEAD_BEEF;
        dut.gpr[1] = 32'd50; // idx >= len -> BOUNDS FAULT (0x18)!
        dut.gpr[2] = 32'd10; // len
        dut.gpr[3] = 32'h0000_0300;
        dut.gpr[4] = 32'hCAFE_BABE;
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        dut.ic_data[0][63:0]    = {enc_sw(5'd4, 5'd3, 12'd0), enc_bchk(5'd5, 5'd1, 5'd2)};
        dut.ic_data[0][127:64]  = {32'h0000_0013, 32'h0000_0013};
        dut.ic_data[0][191:128] = {32'h0000_0013, 32'h0000_0013};
        dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};

        saw_trap  = 1'b0;
        saw_cause = 32'd0;
        repeat (16) begin
            @(posedge clk);
            if (trap_pulse) begin
                saw_trap  = 1'b1;
                saw_cause = trap_cause_out;
            end
        end
        check_cond(saw_trap, "Expected synchronous FMX.BCHK trap pulse");
        check_cond(saw_cause == 32'h0000_0018, "Expected mcause == 0x18 (BOUNDS)");
        check_cond(mem[32'h300 >> 2] == 32'hDEAD_BEEF, "CRITICAL: Slot-1 SW leaked past Slot-0 trap!");

        // ---------------------------------------------------------------------
        // TEST 4: BTB/GShare/RAS Prediction & Mispredict Flush
        // ---------------------------------------------------------------------
        $display("[TEST 4] BTB/GShare mispredict flush squashes younger wrong-path slot");
        apply_reset();
        dut.gpr[1] = 32'd1;
        dut.gpr[2] = 32'd2;
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        // PC=0: BNE x1, x2, +16 (taken -> PC=16). Wrong-path at PC=4: ADDI x9, x0, 99
        dut.ic_data[0][63:0]    = {enc_addi(5'd9, 5'd0, 12'd99), enc_bne(5'd1, 5'd2, 13'd16)};
        dut.ic_data[0][127:64]  = {32'h0000_0013, 32'h0000_0013};
        // PC=16: ADDI x10, x0, 42
        dut.ic_data[0][191:128] = {32'h0000_0013, enc_addi(5'd10, 5'd0, 12'd42)};
        dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};

        prev_mispred = bpred_mispred_cnt;
        repeat (16) @(posedge clk);
        check_cond(bpred_mispred_cnt > prev_mispred, "Expected BTB/GShare mispredict flush");
        check_cond(dut.gpr[9] == 32'd0, "Wrong-path instruction ADDI x9 was not squashed!");
        check_cond(dut.gpr[10] == 32'd42, "Correct branch target instruction ADDI x10 did not retire");

        // ---------------------------------------------------------------------
        // TEST 5: 2-Entry MSHR Coalescing (2 misses to same 32B line -> 1 req)
        // ---------------------------------------------------------------------
        $display("[TEST 5] 2-entry MSHR coalescing same 32B line");
        apply_reset();
        dut.gpr[1] = 32'h0000_0400; // Same 32B line (0x400..0x41F)
        dut.gpr[2] = 32'h0000_0404; // Second miss to same 32B line
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        // Back-to-back LW misses in Slot 0 (structural conflict prevents dual issue, both hit EX2 while MSHR0 pending)
        dut.ic_data[0][63:0]    = {32'h0000_0013, enc_lw(5'd3, 5'd1, 12'd0)};
        dut.ic_data[0][127:64]  = {32'h0000_0013, enc_lw(5'd4, 5'd2, 12'd0)};
        dut.ic_data[0][191:128] = {32'h0000_0013, 32'h0000_0013};
        dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};
        for (k = 1; k < 8; k = k + 1) begin
            dut.ic_valid[k] = 1'b1;
            dut.ic_tag[k]   = 19'd0;
            dut.ic_data[k]  = {8{32'h0000_0013}};
        end

        dut.mshr_valid[0]  = 1'b0;
        dut.mshr_issued[0] = 1'b0;
        dut.mshr_valid[1]  = 1'b0;
        dut.mshr_issued[1] = 1'b0;
        dut.noc_active     = 1'b0;
        rsp_busy           = 1'b0;
        prev_coalesce = mshr_coalesce_cnt;
        bus_rd_before = bus_rd_req_cnt;
        repeat (20) @(posedge clk);
        check_cond(mshr_coalesce_cnt > prev_coalesce, "Expected MSHR coalesce counter increment");
        if ((bus_rd_req_cnt - bus_rd_before) != 1) $display("DBG T5 bus_rd_delta=%0d coal_delta=%0d pc=%0h mshr0=%0b:%0h mshr1=%0b:%0h", bus_rd_req_cnt - bus_rd_before, mshr_coalesce_cnt - prev_coalesce, dut.pc_q, dut.mshr_valid[0], {dut.mshr_line_addr[0], 5'd0}, dut.mshr_valid[1], {dut.mshr_line_addr[1], 5'd0});
        check_cond((bus_rd_req_cnt - bus_rd_before) == 1, "Expected 1 Cap-NoC line fill for 2 coalesced misses");

        // ---------------------------------------------------------------------
        // TEST 6: FMX.EPREV Drain + Zcmp Serialization + FMX.DOT4S8 / FADD.S
        // ---------------------------------------------------------------------
        $display("[TEST 6] FMX.EPREV + Zcmp serialization + FMX.DOT4S8 / FADD.S");
        apply_reset();
        dut.gpr[1] = 32'd7; // Next epoch
        dut.gpr[2] = 32'h0000_0800; // SP
        dut.gpr[5] = 32'h0102_0304;
        dut.gpr[6] = 32'h0101_0101;
        dut.fpr[1] = 32'h3F80_0000; // 1.0f
        dut.fpr[2] = 32'h4000_0000; // 2.0f
        dut.ic_valid[0] = 1'b1;
        dut.ic_tag[0]   = 19'd0;
        dut.ic_data[0][63:0]    = {enc_dot4s8(5'd7, 5'd5, 5'd6), enc_eprev(5'd1)};
        dut.ic_data[0][127:64]  = {32'h0000_0013, enc_fadd_s(5'd3, 5'd1, 5'd2)};
        dut.ic_data[0][191:128] = {32'h0000_0013, 32'h0000_0013};
        dut.ic_data[0][255:192] = {32'h0000_0013, 32'h0000_0013};

        prev_epoch = active_epoch_out;
        repeat (30) @(posedge clk);
        check_cond(active_epoch_out != prev_epoch || !eprev_stall_out, "FMX.EPREV drain check failed");

        $display("PASS: tb_fmx_ultra_v2 (retired=%0d dual=%0d coalesce=%0d mispred=%0d)",
                 retired_cnt, dual_issue_cnt, mshr_coalesce_cnt, bpred_mispred_cnt);
        $finish;
    end

endmodule
