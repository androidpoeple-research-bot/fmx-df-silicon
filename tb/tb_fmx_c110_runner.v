`timescale 1ns/1ps
// =============================================================================
// FMX-C110 (fmx_nano_top) Generic Bare-Metal / Difftest / GLS Runner
// Strict Verilog-2005 — works identically for RTL and Gate-Level Netlist (GLS)
//
// Plusargs:
//   +HEX=<file>        : Byte-per-line hex image loaded at 0x0000_0000 (64 KiB)
//   +EXP_SIG=<hex32>   : Expected TOHOST (0x0000_FFF0) signature (optional)
//   +MAX_CYC=<int>     : Maximum simulation cycles (default 100000)
//   +VCD=<file>        : Optional VCD waveform dump for workload power analysis
//   +DUMP_REGS=<file>  : Optional architectural x0..x31 dump (RTL mode only, define NO_HIER_REGS for GLS)
// =============================================================================

module tb_fmx_c110_runner;
    reg         clk;
    reg         rst_n;

    wire        imem_req_valid;
    wire [31:0] imem_req_addr;
    wire [31:0] imem_rdata;
    wire        imem_rvalid;

    wire        dmem_req_valid;
    wire        dmem_req_we;
    wire [31:0] dmem_req_addr;
    wire [31:0] dmem_req_wdata;
    wire [3:0]  dmem_req_wmask;
    wire [15:0] dmem_req_epoch;
    wire [3:0]  dmem_req_cap_id;
    wire [31:0] dmem_rdata;
    wire        dmem_rvalid;

    wire [31:0] cur_pc;
    wire [15:0] active_epoch_out;
    wire        trap_out;
    wire [31:0] retired_cnt_out;
    wire [31:0] cycle_cnt_out;

    localparam integer MEM_BYTES   = 65536;
    localparam [31:0]  TOHOST_ADDR = 32'h0000_FFF0;

    reg [7:0] mem [0:MEM_BYTES-1];

    wire [15:0] if_a0 = imem_req_addr[15:0];
    wire [15:0] if_a1 = imem_req_addr[15:0] + 16'd1;
    wire [15:0] if_a2 = imem_req_addr[15:0] + 16'd2;
    wire [15:0] if_a3 = imem_req_addr[15:0] + 16'd3;
    assign imem_rdata  = {mem[if_a3], mem[if_a2], mem[if_a1], mem[if_a0]};
    assign imem_rvalid = imem_req_valid;

    wire [15:0] dm_base = {dmem_req_addr[15:2], 2'b00};
    assign dmem_rdata  = {mem[dm_base + 16'd3], mem[dm_base + 16'd2],
                          mem[dm_base + 16'd1], mem[dm_base]};
    assign dmem_rvalid = dmem_req_valid;

    fmx_nano_top u_dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .imem_req_valid    (imem_req_valid),
        .imem_req_addr     (imem_req_addr),
        .imem_req_ready    (1'b1),
        .imem_rdata        (imem_rdata),
        .imem_rvalid       (imem_rvalid),
        .imem_err          (1'b0),
        .dmem_req_valid    (dmem_req_valid),
        .dmem_req_we       (dmem_req_we),
        .dmem_req_addr     (dmem_req_addr),
        .dmem_req_wdata    (dmem_req_wdata),
        .dmem_req_wmask    (dmem_req_wmask),
        .dmem_req_epoch    (dmem_req_epoch),
        .dmem_req_cap_id   (dmem_req_cap_id),
        .dmem_req_ready    (1'b1),
        .dmem_rdata        (dmem_rdata),
        .dmem_rvalid       (dmem_rvalid),
        .dmem_err          (1'b0),
        .ext_in_flight_mem (1'b0),
        .irq_ext           (1'b0),
        .cur_pc            (cur_pc),
        .active_epoch_out  (active_epoch_out),
        .trap_out          (trap_out),
        .retired_cnt_out   (retired_cnt_out),
        .cycle_cnt_out     (cycle_cnt_out)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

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

    always @(posedge clk) begin
        if (!rst_n) begin
            tohost_hit <= 1'b0;
            tohost_val <= 32'd0;
        end else if (dmem_req_valid && dmem_req_we) begin
            if (dmem_req_addr == TOHOST_ADDR) begin
                tohost_hit <= 1'b1;
                tohost_val <= dmem_req_wdata;
            end else begin
                if (dmem_req_wmask[0]) mem[dm_base + 16'd0] <= dmem_req_wdata[7:0];
                if (dmem_req_wmask[1]) mem[dm_base + 16'd1] <= dmem_req_wdata[15:8];
                if (dmem_req_wmask[2]) mem[dm_base + 16'd2] <= dmem_req_wdata[23:16];
                if (dmem_req_wmask[3]) mem[dm_base + 16'd3] <= dmem_req_wdata[31:24];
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
            $display("FAIL: tb_fmx_c110_runner requires +HEX=<path>");
            $finish(1);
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
            $display("FAIL: tb_fmx_c110_runner timeout after %0d cycles (pc=0x%08x retired=%0d)",
                     cyc, cur_pc, retired_cnt_out);
            $finish(1);
        end

        // Allow 2 drain cycles so final retired count settles
        repeat (2) @(posedge clk);

`ifndef NO_HIER_REGS
        if ($value$plusargs("DUMP_REGS=%s", reg_path)) begin
            fd = $fopen(reg_path, "w");
            if (fd != 0) begin
                $fwrite(fd, "TOHOST 0x%08x\n", tohost_val);
                $fwrite(fd, "CYCLES %0d\n", cyc);
                $fwrite(fd, "RETIRED %0d\n", retired_cnt_out);
                $fwrite(fd, "x0 0x00000000\n");
                for (i = 1; i < 32; i = i + 1) begin
                    $fwrite(fd, "x%0d 0x%08x\n", i, u_dut.rf[i]);
                end
                $fclose(fd);
            end
        end
`endif

        $display("RUNNER_STATS: tohost=0x%08x cycles=%0d retired=%0d epoch=%0d",
                 tohost_val, cyc, retired_cnt_out, active_epoch_out);

        if (has_exp && (tohost_val !== exp_sig)) begin
            $display("FAIL: tb_fmx_c110_runner signature mismatch got=0x%08x exp=0x%08x",
                     tohost_val, exp_sig);
            $finish(1);
        end

        $display("PASS: tb_fmx_c110_runner (tohost=0x%08x cycles=%0d retired=%0d)",
                 tohost_val, cyc, retired_cnt_out);
        $finish(0);
    end

endmodule
