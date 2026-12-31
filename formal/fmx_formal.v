// Self-contained formal verification harness for fmx_nano (SymbiYosys BMC)
// Proves core FMX-DF hardware safety invariants without modifying rtl/fmx_df_family.v.

module fmx_formal (
    input  wire        clk,
    input  wire        fetch_valid0,
    input  wire [31:0] fetch_inst0,
    input  wire        fetch_valid1,
    input  wire [31:0] fetch_inst1,
    input  wire [15:0] arena_limit,
    input  wire [7:0]  irq_lines,
    input  wire [7:0]  irq_mask,
    input  wire        bus_req_ready,
    input  wire        bus_resp_valid,
    input  wire [4:0]  bus_resp_rd,
    input  wire [31:0] bus_resp_rdata,
    input  wire        bus_st_ready
);
    wire        fetch_ready;
    wire        irq_ack;
    wire        bus_req_valid;
    wire [15:0] bus_req_addr;
    wire [4:0]  bus_req_rd;
    wire        bus_st_valid;
    wire [15:0] bus_st_addr;
    wire [31:0] bus_st_wdata;
    wire        trap_oob;
    wire [31:0] retired_cnt;
    wire [31:0] cycle_cnt;

    // Synchronous reset generator: hold active-low reset on cycle 0, release thereafter.
    reg f_past_valid;
    reg rst_n_reg;
    initial begin
        f_past_valid = 1'b0;
        rst_n_reg    = 1'b0;
    end
    always @(posedge clk) begin
        f_past_valid <= 1'b1;
        rst_n_reg    <= 1'b1;
    end
    wire rst_n = f_past_valid ? rst_n_reg : 1'b0;

    fmx_nano u_dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .fetch_valid0   (fetch_valid0),
        .fetch_inst0    (fetch_inst0),
        .fetch_valid1   (fetch_valid1),
        .fetch_inst1    (fetch_inst1),
        .fetch_ready    (fetch_ready),
        .arena_limit    (arena_limit),
        .irq_lines      (irq_lines),
        .irq_mask       (irq_mask),
        .irq_ack        (irq_ack),
        .bus_req_valid  (bus_req_valid),
        .bus_req_ready  (bus_req_ready),
        .bus_req_addr   (bus_req_addr),
        .bus_req_rd     (bus_req_rd),
        .bus_resp_valid (bus_resp_valid),
        .bus_resp_rd    (bus_resp_rd),
        .bus_resp_rdata (bus_resp_rdata),
        .bus_st_valid   (bus_st_valid),
        .bus_st_ready   (bus_st_ready),
        .bus_st_addr    (bus_st_addr),
        .bus_st_wdata   (bus_st_wdata),
        .trap_oob       (trap_oob),
        .retired_cnt    (retired_cnt),
        .cycle_cnt      (cycle_cnt)
    );

`ifdef FORMAL
    always @(posedge clk) begin
        // CSR assumption: arena_limit is non-zero and held constant after reset.
        assume (arena_limit != 16'd0);
        if (f_past_valid) begin
            assume ($stable(arena_limit));
        end

        // 1. Clean post-reset state on the first active cycle after reset release.
        if (f_past_valid && !$past(rst_n)) begin
            assert (trap_oob      == 1'b0);
            assert (bus_req_valid == 1'b0);
            assert (bus_st_valid  == 1'b0);
            assert (irq_ack       == 1'b0);
            assert (retired_cnt   == 32'd0);
            assert (cycle_cnt     == 32'd0);
        end

        // 2. Trap monotonicity: once trap_oob fires, it latches until reset.
        if (f_past_valid && $past(rst_n) && $past(trap_oob)) begin
            assert (trap_oob == 1'b1);
        end

        // 3. Valid-ready load bus handshake stability.
        if (f_past_valid && $past(rst_n) && $past(bus_req_valid && !bus_req_ready)) begin
            assert (bus_req_valid == 1'b1);
            assert (bus_req_addr  == $past(bus_req_addr));
            assert (bus_req_rd    == $past(bus_req_rd));
        end

        // 4. Arena bounds safety: no load or store request is ever emitted out of bounds.
        if (rst_n && bus_req_valid) begin
            assert (bus_req_addr < arena_limit);
        end
        if (rst_n && bus_st_valid) begin
            assert (bus_st_addr < arena_limit);
        end
    end
`endif
endmodule
