`timescale 1ns/1ps
// =============================================================================
// FMX-C210 (fmx_pro_top) Generic Bare-Metal / Difftest / GLS Runner
// Strict Verilog-2005 — works identically for RTL and Gate-Level Netlist (GLS)
//
// Plusargs:
//   +HEX=<file>        : Byte-per-line hex image loaded at 0x0000_0000 (64 KiB)
//   +EXP_SIG=<hex32>   : Expected TOHOST (0x0000_FFF0) signature (optional)
//   +MAX_CYC=<int>     : Maximum simulation cycles (default 100000)
//   +VCD=<file>        : Optional VCD waveform dump for workload power analysis
//   +DUMP_REGS=<file>  : Optional architectural x0..x31 dump (RTL mode only, define NO_HIER_REGS for GLS)
// =============================================================================

module tb_fmx_c210_runner;
    reg         clk;
    reg         rst_n;

    // 0-wait-state split I-TCM interface
    wire        itcm_req;
    wire [31:0] itcm_addr;
    wire [31:0] itcm_rdata;
    wire        itcm_fault;

    // 0-wait-state split D-TCM interface (epoch-tagged)
    wire        dtcm_req;
    wire        dtcm_we;
    wire [3:0]  dtcm_be;
    wire [31:0] dtcm_addr;
    wire [31:0] dtcm_wdata;
    wire [15:0] dtcm_epoch;
    wire [31:0] dtcm_rdata;
    wire        dtcm_fault;

    // 64-bit Cap-NoC bridge
    wire        noc_req_valid;
    wire        noc_req_we;
    wire [31:0] noc_req_addr;
    wire [63:0] noc_req_wdata;
    wire [7:0]  noc_req_be;
    wire [15:0] noc_req_epoch;
    wire [3:0]  noc_req_cap_id;
    reg         noc_req_ready;
    reg         noc_resp_valid;
    reg  [63:0] noc_resp_rdata;
    reg         noc_resp_err;
    reg  [15:0] noc_resp_epoch;

    // Observability outputs
    wire [31:0] dbg_pc;
    wire [15:0] dbg_active_epoch;
    wire        dbg_trap_taken;
    wire [31:0] dbg_trap_cause;
    wire        dbg_inst_retired;
    wire        dbg_zcmp_active;
    wire [63:0] dbg_dsp_acc;

    localparam integer MEM_BYTES   = 65536;
    localparam [31:0]  TOHOST_ADDR = 32'h0000_FFF0;

    // 64 KiB unified byte-addressable I-TCM + D-TCM + Cap-NoC backing memory
    reg [7:0] mem [0:MEM_BYTES-1];

    wire [15:0] if_a0 = itcm_addr[15:0];
    wire [15:0] if_a1 = itcm_addr[15:0] + 16'd1;
    wire [15:0] if_a2 = itcm_addr[15:0] + 16'd2;
    wire [15:0] if_a3 = itcm_addr[15:0] + 16'd3;
    assign itcm_rdata = {mem[if_a3], mem[if_a2], mem[if_a1], mem[if_a0]};
    assign itcm_fault = 1'b0;

    wire [15:0] dm_base = {dtcm_addr[15:2], 2'b00};
    assign dtcm_rdata = {mem[dm_base + 16'd3], mem[dm_base + 16'd2],
                         mem[dm_base + 16'd1], mem[dm_base + 16'd0]};
    assign dtcm_fault = 1'b0;

`ifndef NO_HIER_REGS
    fmx_pro_top #(
        .RESET_VEC (32'h0000_0000),
        .ITCM_BASE (32'h0000_0000),
        .ITCM_SIZE (32'h0001_0000),
        .DTCM_BASE (32'h0000_0000),
        .DTCM_SIZE (32'h0001_0000)
    ) u_dut (
`else
    fmx_pro_top u_dut (
`endif
        .clk              (clk),
        .rst_n            (rst_n),
        .ext_irq          (1'b0),
        .ext_irq_cause    (32'd0),
        .itcm_req         (itcm_req),
        .itcm_addr        (itcm_addr),
        .itcm_rdata       (itcm_rdata),
        .itcm_fault       (itcm_fault),
        .dtcm_req         (dtcm_req),
        .dtcm_we          (dtcm_we),
        .dtcm_be          (dtcm_be),
        .dtcm_addr        (dtcm_addr),
        .dtcm_wdata       (dtcm_wdata),
        .dtcm_epoch       (dtcm_epoch),
        .dtcm_rdata       (dtcm_rdata),
        .dtcm_fault       (dtcm_fault),
        .noc_req_valid    (noc_req_valid),
        .noc_req_we       (noc_req_we),
        .noc_req_addr     (noc_req_addr),
        .noc_req_wdata    (noc_req_wdata),
        .noc_req_be       (noc_req_be),
        .noc_req_epoch    (noc_req_epoch),
        .noc_req_cap_id   (noc_req_cap_id),
        .noc_req_ready    (noc_req_ready),
        .noc_resp_valid   (noc_resp_valid),
        .noc_resp_rdata   (noc_resp_rdata),
        .noc_resp_err     (noc_resp_err),
        .noc_resp_epoch   (noc_resp_epoch),
        .dbg_pc           (dbg_pc),
        .dbg_active_epoch (dbg_active_epoch),
        .dbg_trap_taken   (dbg_trap_taken),
        .dbg_trap_cause   (dbg_trap_cause),
        .dbg_inst_retired (dbg_inst_retired),
        .dbg_zcmp_active  (dbg_zcmp_active),
        .dbg_dsp_acc      (dbg_dsp_acc)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    reg        tohost_hit;
    reg [31:0] tohost_val;
    integer    retired_cnt;
    integer    cyc;
    integer    max_cyc;
    integer    i;
    integer    fd;
    reg        has_exp;
    reg [31:0] exp_sig;
    reg [1023:0] hex_path;
    reg [1023:0] vcd_path;
    reg [1023:0] reg_path;

    // Unified D-TCM & 64-bit Cap-NoC write/response handler (1-cycle NoC latency)
    always @(posedge clk) begin
        if (!rst_n) begin
            tohost_hit     <= 1'b0;
            tohost_val     <= 32'd0;
            retired_cnt    <= 0;
            noc_req_ready  <= 1'b1;
            noc_resp_valid <= 1'b0;
            noc_resp_rdata <= 64'd0;
            noc_resp_err   <= 1'b0;
            noc_resp_epoch <= 16'd0;
        end else begin
            if (dbg_inst_retired)
                retired_cnt <= retired_cnt + 1;

            // D-TCM synchronous writes
            if (dtcm_req && dtcm_we) begin
                if (dtcm_addr == TOHOST_ADDR) begin
                    tohost_hit <= 1'b1;
                    tohost_val <= dtcm_wdata;
                end else begin
                    if (dtcm_be[0]) mem[dm_base + 16'd0] <= dtcm_wdata[7:0];
                    if (dtcm_be[1]) mem[dm_base + 16'd1] <= dtcm_wdata[15:8];
                    if (dtcm_be[2]) mem[dm_base + 16'd2] <= dtcm_wdata[23:16];
                    if (dtcm_be[3]) mem[dm_base + 16'd3] <= dtcm_wdata[31:24];
                end
            end

            // 64-bit Cap-NoC responder (shares the same 64 KiB backing array)
            noc_resp_valid <= 1'b0;
            if (noc_req_valid && noc_req_ready && !noc_resp_valid) begin
                noc_resp_valid <= 1'b1;
                noc_resp_err   <= 1'b0;
                noc_resp_epoch <= noc_req_epoch;
                if (noc_req_we) begin
                    if ({noc_req_addr[31:3], 3'b000} == TOHOST_ADDR && (noc_req_be[3:0] != 4'b0000)) begin
                        tohost_hit <= 1'b1;
                        tohost_val <= noc_req_wdata[31:0];
                    end else begin
                        if (noc_req_be[0]) mem[{noc_req_addr[15:3], 3'b000} + 16'd0] <= noc_req_wdata[7:0];
                        if (noc_req_be[1]) mem[{noc_req_addr[15:3], 3'b000} + 16'd1] <= noc_req_wdata[15:8];
                        if (noc_req_be[2]) mem[{noc_req_addr[15:3], 3'b000} + 16'd2] <= noc_req_wdata[23:16];
                        if (noc_req_be[3]) mem[{noc_req_addr[15:3], 3'b000} + 16'd3] <= noc_req_wdata[31:24];
                        if (noc_req_be[4]) mem[{noc_req_addr[15:3], 3'b000} + 16'd4] <= noc_req_wdata[39:32];
                        if (noc_req_be[5]) mem[{noc_req_addr[15:3], 3'b000} + 16'd5] <= noc_req_wdata[47:40];
                        if (noc_req_be[6]) mem[{noc_req_addr[15:3], 3'b000} + 16'd6] <= noc_req_wdata[55:48];
                        if (noc_req_be[7]) mem[{noc_req_addr[15:3], 3'b000} + 16'd7] <= noc_req_wdata[63:56];
                    end
                    noc_resp_rdata <= 64'd0;
                end else begin
                    noc_resp_rdata <= {
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd7],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd6],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd5],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd4],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd3],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd2],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd1],
                        mem[{noc_req_addr[15:3], 3'b000} + 16'd0]
                    };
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
            $display("FAIL: tb_fmx_c210_runner requires +HEX=<path>");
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
            $display("FAIL: tb_fmx_c210_runner timeout after %0d cycles (pc=0x%08x retired=%0d)",
                     cyc, dbg_pc, retired_cnt);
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
                $fwrite(fd, "RETIRED %0d\n", retired_cnt);
                $fwrite(fd, "x0 0x00000000\n");
                for (i = 1; i < 32; i = i + 1) begin
                    $fwrite(fd, "x%0d 0x%08x\n", i, u_dut.gpr[i]);
                end
                $fclose(fd);
            end
        end
`endif

        $display("RUNNER_STATS: tohost=0x%08x cycles=%0d retired=%0d epoch=%0d",
                 tohost_val, cyc, retired_cnt, dbg_active_epoch);

        if (has_exp && (tohost_val !== exp_sig)) begin
            $display("FAIL: tb_fmx_c210_runner signature mismatch got=0x%08x exp=0x%08x",
                     tohost_val, exp_sig);
            $fatal(1, "Signature mismatch");
        end

        $display("PASS: tb_fmx_c210_runner (tohost=0x%08x cycles=%0d retired=%0d)",
                 tohost_val, cyc, retired_cnt);
        $finish(0);
    end

endmodule
