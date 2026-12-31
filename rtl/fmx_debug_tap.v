// Lightweight JTAG/DTM-style Hardware Debug Module for FMX-DF Processor Family
// Supports: halt_req, resume_req, single_step, 2 hardware address breakpoints,
//           and an abstract 32-bit CSR/register read-write command interface.
// Synthesizable Verilog-2005 RTL

module fmx_debug_tap (
    input  wire        clk,
    input  wire        rst_n,
    // Run Control
    input  wire        halt_req,
    input  wire        resume_req,
    input  wire        single_step,
    // Hardware Address Breakpoints (external pin config; ORed with CSR config)
    input  wire [15:0] bp0_addr,
    input  wire        bp0_en,
    input  wire [15:0] bp1_addr,
    input  wire        bp1_en,
    // Address Probe (fetch/bus address monitored for breakpoint hit)
    input  wire        probe_valid,
    input  wire [15:0] probe_addr,
    // Abstract 32-bit CSR/Register Command Interface
    input  wire        dbg_cmd_valid,
    input  wire        dbg_cmd_write,
    input  wire [15:0] dbg_cmd_addr,
    input  wire [31:0] dbg_cmd_wdata,
    output reg  [31:0] dbg_cmd_rdata,
    output reg         dbg_cmd_ready,
    // Downstream CSR Access Port (forwarded to fmx_precise_exc)
    output reg         csr_req_valid,
    output reg         csr_req_write,
    output reg  [11:0] csr_req_addr,
    output reg  [31:0] csr_req_wdata,
    input  wire [31:0] csr_req_rdata,
    input  wire        csr_req_ready,
    // Status & Control Outputs
    output reg         halted,
    output wire        core_halt,
    output reg         step_pulse,
    output reg         bp_hit,
    output reg  [1:0]  bp_hit_id,
    output reg  [15:0] bp_hit_addr
);
    // Local Debug Register Map (dbg_cmd_addr[15:12] == 4'hF)
    localparam [15:0] DBG_REG_DCSR     = 16'hF000;
    localparam [15:0] DBG_REG_BP0_ADDR = 16'hF004;
    localparam [15:0] DBG_REG_BP0_EN   = 16'hF008;
    localparam [15:0] DBG_REG_BP1_ADDR = 16'hF00C;
    localparam [15:0] DBG_REG_BP1_EN   = 16'hF010;
    localparam [15:0] DBG_REG_BP_HIT   = 16'hF014;
    localparam [15:0] DBG_REG_SCRATCH  = 16'hF018;

    reg [15:0] bp0_addr_reg;
    reg        bp0_en_reg;
    reg [15:0] bp1_addr_reg;
    reg        bp1_en_reg;
    reg [31:0] scratch_reg;
    reg        bp_hit_latched;
    reg        csr_wait;
    reg        single_step_d;

    wire        bp0_eff_en   = bp0_en | bp0_en_reg;
    wire [15:0] bp0_eff_addr = bp0_en ? bp0_addr : bp0_addr_reg;
    wire        bp1_eff_en   = bp1_en | bp1_en_reg;
    wire [15:0] bp1_eff_addr = bp1_en ? bp1_addr : bp1_addr_reg;

    wire bp0_match = bp0_eff_en && probe_valid && (probe_addr == bp0_eff_addr);
    wire bp1_match = bp1_eff_en && probe_valid && (probe_addr == bp1_eff_addr);
    wire any_bp_match = bp0_match || bp1_match;

    assign core_halt = halted && !step_pulse;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            halted         <= 1'b0;
            step_pulse     <= 1'b0;
            single_step_d  <= 1'b0;
            bp_hit         <= 1'b0;
            bp_hit_id      <= 2'b00;
            bp_hit_addr    <= 16'd0;
            bp_hit_latched <= 1'b0;
            bp0_addr_reg   <= 16'd0;
            bp0_en_reg     <= 1'b0;
            bp1_addr_reg   <= 16'd0;
            bp1_en_reg     <= 1'b0;
            scratch_reg    <= 32'd0;
            dbg_cmd_rdata  <= 32'd0;
            dbg_cmd_ready  <= 1'b0;
            csr_req_valid  <= 1'b0;
            csr_req_write  <= 1'b0;
            csr_req_addr   <= 12'd0;
            csr_req_wdata  <= 32'd0;
            csr_wait       <= 1'b0;
        end else begin
            // Single-cycle defaults
            step_pulse    <= 1'b0;
            bp_hit        <= 1'b0;
            dbg_cmd_ready <= 1'b0;
            csr_req_valid <= 1'b0;
            single_step_d <= single_step;

            // Run control & hardware breakpoint logic
            if (halt_req && !halted) begin
                halted <= 1'b1;
            end else if (any_bp_match && !halted) begin
                halted         <= 1'b1;
                bp_hit         <= 1'b1;
                bp_hit_latched <= 1'b1;
                bp_hit_id      <= {bp1_match, bp0_match};
                bp_hit_addr    <= probe_addr;
            end else if (halted) begin
                if (resume_req) begin
                    halted         <= 1'b0;
                    bp_hit_latched <= 1'b0;
                end else if (single_step && !single_step_d) begin
                    step_pulse <= 1'b1;
                end
            end

            // Abstract 32-bit CSR/Register command handling
            if (csr_wait) begin
                if (csr_req_ready) begin
                    dbg_cmd_rdata <= csr_req_rdata;
                    dbg_cmd_ready <= 1'b1;
                    csr_wait      <= 1'b0;
                end
            end else if (dbg_cmd_valid) begin
                if (dbg_cmd_addr[15:12] == 4'hF) begin
                    dbg_cmd_ready <= 1'b1;
                    if (dbg_cmd_write) begin
                        case (dbg_cmd_addr)
                            DBG_REG_DCSR: begin
                                if (dbg_cmd_wdata[2]) bp_hit_latched <= 1'b0;
                            end
                            DBG_REG_BP0_ADDR: bp0_addr_reg <= dbg_cmd_wdata[15:0];
                            DBG_REG_BP0_EN:   bp0_en_reg   <= dbg_cmd_wdata[0];
                            DBG_REG_BP1_ADDR: bp1_addr_reg <= dbg_cmd_wdata[15:0];
                            DBG_REG_BP1_EN:   bp1_en_reg   <= dbg_cmd_wdata[0];
                            DBG_REG_SCRATCH:  scratch_reg  <= dbg_cmd_wdata;
                            default: begin end
                        endcase
                        dbg_cmd_rdata <= dbg_cmd_wdata;
                    end else begin
                        case (dbg_cmd_addr)
                            DBG_REG_DCSR:     dbg_cmd_rdata <= {27'd0, bp1_en_reg, bp0_en_reg, bp_hit_latched, halted, 1'b0};
                            DBG_REG_BP0_ADDR: dbg_cmd_rdata <= {16'd0, bp0_addr_reg};
                            DBG_REG_BP0_EN:   dbg_cmd_rdata <= {31'd0, bp0_en_reg};
                            DBG_REG_BP1_ADDR: dbg_cmd_rdata <= {16'd0, bp1_addr_reg};
                            DBG_REG_BP1_EN:   dbg_cmd_rdata <= {31'd0, bp1_en_reg};
                            DBG_REG_BP_HIT:   dbg_cmd_rdata <= {14'd0, bp_hit_id, bp_hit_addr};
                            DBG_REG_SCRATCH:  dbg_cmd_rdata <= scratch_reg;
                            default:          dbg_cmd_rdata <= 32'd0;
                        endcase
                    end
                end else begin
                    // Forward to fmx_precise_exc CSR interface
                    csr_req_valid <= 1'b1;
                    csr_req_write <= dbg_cmd_write;
                    csr_req_addr  <= dbg_cmd_addr[11:0];
                    csr_req_wdata <= dbg_cmd_wdata;
                    csr_wait      <= 1'b1;
                end
            end
        end
    end
endmodule
