`timescale 1ns/1ps
// Formal BMC harness for FMX-Nano v2 (rtl/v2/fmx_nano_top.v)
// Verifies:
//   1. active_epoch_out is never 0 after reset
//   2. Every dmem request carries dmem_req_epoch == active_epoch_out (non-zero)
//   3. Every dmem request carries dmem_req_cap_id bound to internal mcap_id_q
//   4. rf[0] remains hardwired to 32'd0
// Strict Verilog-2005 (compatible with yosys/sby).

module fmx_nano_v2_formal (
    input  wire        clk,
    input  wire        imem_req_ready,
    input  wire [31:0] imem_rdata,
    input  wire        imem_rvalid,
    input  wire        imem_err,
    input  wire        dmem_req_ready,
    input  wire [31:0] dmem_rdata,
    input  wire        dmem_rvalid,
    input  wire        dmem_err,
    input  wire        ext_in_flight_mem,
    input  wire        irq_ext
);

    reg        rst_n;
    reg [1:0]  init_cnt;
    initial begin
        rst_n    = 1'b0;
        init_cnt = 2'd0;
    end

    always @(posedge clk) begin
        if (init_cnt < 2'd2) begin
            init_cnt <= init_cnt + 2'd1;
            rst_n    <= 1'b0;
        end else begin
            rst_n    <= 1'b1;
        end
    end

    wire        imem_req_valid;
    wire [31:0] imem_req_addr;
    wire        dmem_req_valid;
    wire        dmem_req_we;
    wire [31:0] dmem_req_addr;
    wire [31:0] dmem_req_wdata;
    wire [3:0]  dmem_req_wmask;
    wire [15:0] dmem_req_epoch;
    wire [3:0]  dmem_req_cap_id;
    wire [31:0] cur_pc;
    wire [15:0] active_epoch_out;
    wire        trap_out;
    wire [31:0] retired_cnt_out;
    wire [31:0] cycle_cnt_out;

    fmx_nano_top u_dut (
        .clk              (clk),
        .rst_n            (rst_n),
        .imem_req_valid   (imem_req_valid),
        .imem_req_addr    (imem_req_addr),
        .imem_req_ready   (imem_req_ready),
        .imem_rdata       (imem_rdata),
        .imem_rvalid      (imem_rvalid),
        .imem_err         (imem_err),
        .dmem_req_valid   (dmem_req_valid),
        .dmem_req_we      (dmem_req_we),
        .dmem_req_addr    (dmem_req_addr),
        .dmem_req_wdata   (dmem_req_wdata),
        .dmem_req_wmask   (dmem_req_wmask),
        .dmem_req_epoch   (dmem_req_epoch),
        .dmem_req_cap_id  (dmem_req_cap_id),
        .dmem_req_ready   (dmem_req_ready),
        .dmem_rdata       (dmem_rdata),
        .dmem_rvalid      (dmem_rvalid),
        .dmem_err         (dmem_err),
        .ext_in_flight_mem(ext_in_flight_mem),
        .irq_ext          (irq_ext),
        .cur_pc           (cur_pc),
        .active_epoch_out (active_epoch_out),
        .trap_out         (trap_out),
        .retired_cnt_out  (retired_cnt_out),
        .cycle_cnt_out    (cycle_cnt_out)
    );

    always @(posedge clk) begin
        if (rst_n) begin
            assert(active_epoch_out != 16'd0);
            assert(u_dut.rf[0] == 32'd0);
            if (dmem_req_valid) begin
                assert(dmem_req_epoch == active_epoch_out);
                assert(dmem_req_epoch != 16'd0);
                assert(dmem_req_cap_id == u_dut.mcap_id_q);
            end
        end
    end

endmodule
