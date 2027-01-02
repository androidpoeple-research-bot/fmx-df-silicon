`timescale 1ns/1ps
// =============================================================================
// FMX-C320 (fmx_ultra_top) Generic Bare-Metal / Difftest / GLS Runner
// Strict Verilog-2005 — works identically for RTL and Gate-Level Netlist (GLS)
//
// Plusargs:
//   +HEX=<file>        : Byte-per-line hex image loaded at 0x0000_0000 (64 KiB)
//   +EXP_SIG=<hex32>   : Expected TOHOST (0x0000_FFF0) signature (optional)
//   +MAX_CYC=<int>     : Maximum simulation cycles (default 100000)
//   +VCD=<file>        : Optional VCD waveform dump for workload power analysis
//   +DUMP_REGS=<file>  : Optional architectural x0..x31 dump (RTL mode only, define NO_HIER_REGS for GLS)
// =============================================================================

module tb_fmx_c320_runner;
    reg         clk;
    reg         rst_n;

    // 64-bit Cap-NoC Master Interface
    wire        noc_req_valid;
    reg         noc_req_ready;
    wire        noc_req_we;
    wire [31:0] noc_req_addr;
    wire [63:0] noc_req_wdata;
    wire [7:0]  noc_req_wstrb;
    wire [15:0] noc_req_epoch;
    wire [3:0]  noc_req_cap_id;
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

    // Observability outputs
    wire [63:0] retired_cnt;
    wire [31:0] dual_issue_cnt;
    wire [31:0] mshr_coalesce_cnt;
    wire [31:0] bpred_mispred_cnt;
    wire        trap_pulse;
    wire [31:0] trap_cause_out;
    wire [15:0] active_epoch_out;
    wire        eprev_stall_out;

    localparam integer MEM_BYTES   = 65536;
    localparam [31:0]  TOHOST_ADDR = 32'h0000_FFF0;

    // 64 KiB byte-addressable backing memory for I$/D$ refills and write-through stores
    reg [7:0] mem [0:MEM_BYTES-1];

    fmx_ultra_top #(
        .L1_KB        (8),
        .RESET_VECTOR (32'h0000_0000)
    ) u_dut (
        .clk                (clk),
        .rst_n              (rst_n),
        .noc_req_valid      (noc_req_valid),
        .noc_req_ready      (noc_req_ready),
        .noc_req_we         (noc_req_we),
        .noc_req_addr       (noc_req_addr),
        .noc_req_wdata      (noc_req_wdata),
        .noc_req_wstrb      (noc_req_wstrb),
        .noc_req_epoch      (noc_req_epoch),
        .noc_req_cap_id     (noc_req_cap_id),
        .noc_req_len        (noc_req_len),
        .noc_req_id         (noc_req_id),
        .noc_resp_valid     (noc_resp_valid),
        .noc_resp_ready     (noc_resp_ready),
        .noc_resp_rdata     (noc_resp_rdata),
        .noc_resp_id        (noc_resp_id),
        .noc_resp_beat      (noc_resp_beat),
        .noc_resp_last      (noc_resp_last),
        .noc_resp_err       (noc_resp_err),
        .noc_resp_epoch_err (noc_resp_epoch_err),
        .ext_irq            (1'b0),
        .retired_cnt        (retired_cnt),
        .dual_issue_cnt     (dual_issue_cnt),
        .mshr_coalesce_cnt  (mshr_coalesce_cnt),
        .bpred_mispred_cnt  (bpred_mispred_cnt),
        .trap_pulse         (trap_pulse),
        .trap_cause_out     (trap_cause_out),
        .active_epoch_out   (active_epoch_out),
        .eprev_stall_out    (eprev_stall_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg        rsp_busy;
    reg [15:0] rsp_base_addr;
    reg [1:0]  rsp_id;
    reg [1:0]  rsp_len;
    reg [1:0]  rsp_beat_cnt;

    reg        tohost_hit;
    reg [31:0] tohost_val;
    integer    cyc;
    integer    max_cyc;
    integer    i;
    integer    fd;
    reg        has_exp;
    reg [31:0] exp_sig;
    reg [1023:0] hex_path;
    reg [1023:0] vcd_path;
    reg [1023:0] reg_path;

    wire [15:0] wr_base = {noc_req_addr[15:3], 3'b000};
    wire [15:0] rd_beat_addr = rsp_base_addr + {11'd0, rsp_beat_cnt, 3'b000};

    // 64-bit Cap-NoC responder (supports 1-beat writes & 1/4-beat reads)
    always @(posedge clk) begin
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
            rsp_base_addr      <= 16'd0;
            rsp_id             <= 2'd0;
            rsp_len            <= 2'd0;
            rsp_beat_cnt       <= 2'd0;
            tohost_hit         <= 1'b0;
            tohost_val         <= 32'd0;
        end else begin
            noc_resp_valid <= 1'b0;
            noc_resp_last  <= 1'b0;

            if (!rsp_busy && noc_req_valid && noc_req_ready) begin
                if (noc_req_we) begin
                    if (({noc_req_addr[31:3], 3'b000} == TOHOST_ADDR) && (noc_req_wstrb[3:0] != 4'b0000)) begin
                        tohost_hit <= 1'b1;
                        tohost_val <= noc_req_wdata[31:0];
                    end else begin
                        if (noc_req_wstrb[0]) mem[wr_base + 16'd0] <= noc_req_wdata[7:0];
                        if (noc_req_wstrb[1]) mem[wr_base + 16'd1] <= noc_req_wdata[15:8];
                        if (noc_req_wstrb[2]) mem[wr_base + 16'd2] <= noc_req_wdata[23:16];
                        if (noc_req_wstrb[3]) mem[wr_base + 16'd3] <= noc_req_wdata[31:24];
                        if (noc_req_wstrb[4]) mem[wr_base + 16'd4] <= noc_req_wdata[39:32];
                        if (noc_req_wstrb[5]) mem[wr_base + 16'd5] <= noc_req_wdata[47:40];
                        if (noc_req_wstrb[6]) mem[wr_base + 16'd6] <= noc_req_wdata[55:48];
                        if (noc_req_wstrb[7]) mem[wr_base + 16'd7] <= noc_req_wdata[63:56];
                    end
                    noc_resp_valid <= 1'b1;
                    noc_resp_id    <= noc_req_id;
                    noc_resp_beat  <= 2'd0;
                    noc_resp_last  <= 1'b1;
                    noc_resp_rdata <= 64'd0;
                end else begin
                    rsp_busy      <= 1'b1;
                    rsp_base_addr <= (noc_req_len == 2'd0) ? {noc_req_addr[15:3], 3'b000}
                                                           : {noc_req_addr[15:5], 5'b00000};
                    rsp_id        <= noc_req_id;
                    rsp_len       <= noc_req_len;
                    rsp_beat_cnt  <= 2'd0;
                end
            end else if (rsp_busy) begin
                noc_resp_valid <= 1'b1;
                noc_resp_id    <= rsp_id;
                noc_resp_beat  <= rsp_beat_cnt;
                noc_resp_rdata <= {
                    mem[rd_beat_addr + 16'd7],
                    mem[rd_beat_addr + 16'd6],
                    mem[rd_beat_addr + 16'd5],
                    mem[rd_beat_addr + 16'd4],
                    mem[rd_beat_addr + 16'd3],
                    mem[rd_beat_addr + 16'd2],
                    mem[rd_beat_addr + 16'd1],
                    mem[rd_beat_addr + 16'd0]
                };
                if (noc_resp_ready) begin
                    if (rsp_beat_cnt == rsp_len) begin
                        noc_resp_last <= 1'b1;
                        rsp_busy      <= 1'b0;
                    end else begin
                        rsp_beat_cnt <= rsp_beat_cnt + 2'd1;
                    end
                end
            end
        end
    end

    initial begin
        for (i = 0; i < MEM_BYTES; i = i + 1)
            mem[i] = 8'h00;

        max_cyc = 100000;
        has_exp = 1'b0;
        exp_sig = 32'd0;

        if (!$value$plusargs("HEX=%s", hex_path)) begin
            $display("FAIL: tb_fmx_c320_runner requires +HEX=<path>");
            $fatal(1, "Missing +HEX plusarg");
        end
        $readmemh(hex_path, mem);

        if ($value$plusargs("MAX_CYC=%d", max_cyc)) begin end
        if ($value$plusargs("EXP_SIG=%h", exp_sig)) has_exp = 1'b1;

        if ($value$plusargs("VCD=%s", vcd_path)) begin
            $dumpfile(vcd_path);
            $dumpvars(0, u_dut);
        end

        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        cyc = 0;
        while (!tohost_hit && cyc < max_cyc) begin
            @(posedge clk);
            cyc = cyc + 1;
        end

        if (!tohost_hit) begin
            $display("FAIL: tb_fmx_c320_runner timeout after %0d cycles (retired=%0d dual=%0d)",
                     cyc, retired_cnt[31:0], dual_issue_cnt);
            $fatal(1, "Simulation timeout");
        end

        // Allow 2 drain cycles so final retired count settles
        repeat (2) @(posedge clk);

`ifndef NO_HIER_REGS
        if ($value$plusargs("DUMP_REGS=%s", reg_path)) begin
            fd = $fopen(reg_path, "w");
            if (fd != 0) begin
                $fwrite(fd, "TOHOST 0x%08x\n", tohost_val);
                $fwrite(fd, "CYCLES %0d\n", cyc);
                $fwrite(fd, "RETIRED %0d\n", retired_cnt[31:0]);
                $fwrite(fd, "x0 0x00000000\n");
                for (i = 1; i < 32; i = i + 1) begin
                    $fwrite(fd, "x%0d 0x%08x\n", i, u_dut.gpr[i]);
                end
                $fclose(fd);
            end
        end
`endif

        $display("RUNNER_STATS: tohost=0x%08x cycles=%0d retired=%0d epoch=%0d",
                 tohost_val, cyc, retired_cnt[31:0], active_epoch_out);

        if (has_exp && (tohost_val !== exp_sig)) begin
            $display("FAIL: tb_fmx_c320_runner signature mismatch got=0x%08x exp=0x%08x",
                     tohost_val, exp_sig);
            $fatal(1, "Signature mismatch");
        end

        $display("PASS: tb_fmx_c320_runner (tohost=0x%08x cycles=%0d retired=%0d)",
                 tohost_val, cyc, retired_cnt[31:0]);
        $finish(0);
    end

endmodule
