// Precise Exception & RISC-V-Inspired CSR Trap Controller for FMX-DF Processor Family
// Implements: mstatus, mtvec, mepc, mcause, mtval, mcycle, minstret
// Deterministic priority: (1) Arena OOB fault > (2) HW Breakpoint hit > (3) NVIC-lite IRQ
// Supports mret return handling and CSR read/write port.
// Synthesizable Verilog-2005 RTL

module fmx_precise_exc (
    input  wire        clk,
    input  wire        rst_n,
    // Exception & Interrupt Event Inputs
    input  wire        trap_oob,
    input  wire [15:0] oob_addr,
    input  wire        bp_hit,
    input  wire [15:0] bp_addr,
    input  wire        irq_ack,
    // Execution Context & Counters
    input  wire [31:0] exc_pc,
    input  wire [31:0] core_cycle_cnt,
    input  wire [31:0] core_retired_cnt,
    // Return from Trap
    input  wire        mret,
    // CSR Read/Write Interface (from fmx_debug_tap or system control)
    input  wire        csr_req_valid,
    input  wire        csr_req_write,
    input  wire [11:0] csr_req_addr,
    input  wire [31:0] csr_req_wdata,
    output reg  [31:0] csr_req_rdata,
    output reg         csr_req_ready,
    // Trap Control & Status Outputs
    output reg         trap_taken,
    output reg  [31:0] trap_pc,
    output reg         trap_ret_valid,
    output reg         in_trap,
    output wire [31:0] mstatus_out,
    output wire [31:0] mtvec_out,
    output wire [31:0] mepc_out,
    output wire [31:0] mcause_out,
    output wire [31:0] mtval_out
);
    // Standard RISC-V Machine-Mode CSR Addresses
    localparam [11:0] CSR_MSTATUS  = 12'h300;
    localparam [11:0] CSR_MTVEC    = 12'h305;
    localparam [11:0] CSR_MEPC     = 12'h341;
    localparam [11:0] CSR_MCAUSE   = 12'h342;
    localparam [11:0] CSR_MTVAL    = 12'h343;
    localparam [11:0] CSR_MCYCLE   = 12'hB00;
    localparam [11:0] CSR_MINSTRET = 12'hB02;

    // Trap Cause Codes
    localparam [31:0] CAUSE_OOB_FAULT  = 32'h0000_0005; // Arena out-of-bounds access fault
    localparam [31:0] CAUSE_BREAKPOINT = 32'h0000_0003; // Hardware breakpoint hit
    localparam [31:0] CAUSE_EXT_IRQ    = 32'h8000_000B; // Machine external interrupt (NVIC-lite)

    // Machine-Mode CSRs
    reg [31:0] mstatus;
    reg [31:0] mtvec;
    reg [31:0] mepc;
    reg [31:0] mcause;
    reg [31:0] mtval;
    reg [31:0] mcycle;
    reg [31:0] minstret;

    // Edge-detection registers for trap inputs
    reg trap_oob_d;
    reg bp_hit_d;
    reg irq_ack_d;

    wire oob_rise = trap_oob && !trap_oob_d;
    wire bp_rise  = bp_hit   && !bp_hit_d;
    wire irq_rise = irq_ack  && !irq_ack_d;
    wire irq_en   = mstatus[3]; // MIE

    assign mstatus_out = mstatus;
    assign mtvec_out   = mtvec;
    assign mepc_out    = mepc;
    assign mcause_out  = mcause;
    assign mtval_out   = mtval;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // MPP=2'b11 (M-mode), MPIE=1'b1, MIE=1'b1
            mstatus        <= 32'h0000_1888;
            mtvec          <= 32'h0000_0100;
            mepc           <= 32'd0;
            mcause         <= 32'd0;
            mtval          <= 32'd0;
            mcycle         <= 32'd0;
            minstret       <= 32'd0;
            trap_oob_d     <= 1'b0;
            bp_hit_d       <= 1'b0;
            irq_ack_d      <= 1'b0;
            trap_taken     <= 1'b0;
            trap_pc        <= 32'd0;
            trap_ret_valid <= 1'b0;
            in_trap        <= 1'b0;
            csr_req_rdata  <= 32'd0;
            csr_req_ready  <= 1'b0;
        end else begin
            // Mirror core performance counters
            mcycle   <= core_cycle_cnt;
            minstret <= core_retired_cnt;

            // Update edge detectors
            trap_oob_d <= trap_oob;
            bp_hit_d   <= bp_hit;
            irq_ack_d  <= irq_ack;

            // Single-cycle pulse defaults
            trap_taken     <= 1'b0;
            trap_ret_valid <= 1'b0;
            csr_req_ready  <= 1'b0;

            // Deterministic priority trap entry vs. mret
            if (oob_rise) begin
                mepc       <= exc_pc;
                mcause     <= CAUSE_OOB_FAULT;
                mtval      <= {16'd0, oob_addr};
                mstatus[7] <= mstatus[3]; // MPIE <= MIE
                mstatus[3] <= 1'b0;       // MIE  <= 0
                in_trap    <= 1'b1;
                trap_taken <= 1'b1;
                trap_pc    <= {mtvec[31:2], 2'b00};
            end else if (bp_rise) begin
                mepc       <= exc_pc;
                mcause     <= CAUSE_BREAKPOINT;
                mtval      <= {16'd0, bp_addr};
                mstatus[7] <= mstatus[3];
                mstatus[3] <= 1'b0;
                in_trap    <= 1'b1;
                trap_taken <= 1'b1;
                trap_pc    <= {mtvec[31:2], 2'b00};
            end else if (irq_rise && irq_en) begin
                mepc       <= exc_pc;
                mcause     <= CAUSE_EXT_IRQ;
                mtval      <= 32'd0;
                mstatus[7] <= mstatus[3];
                mstatus[3] <= 1'b0;
                in_trap    <= 1'b1;
                trap_taken <= 1'b1;
                trap_pc    <= {mtvec[31:2], 2'b00};
            end else if (mret) begin
                mstatus[3]     <= mstatus[7]; // MIE  <= MPIE
                mstatus[7]     <= 1'b1;       // MPIE <= 1
                in_trap        <= 1'b0;
                trap_ret_valid <= 1'b1;
                trap_pc        <= mepc;
            end

            // CSR Read/Write interface
            if (csr_req_valid) begin
                csr_req_ready <= 1'b1;
                if (csr_req_write) begin
                    case (csr_req_addr)
                        CSR_MSTATUS: mstatus <= {19'd0, 2'b11, 3'd0, csr_req_wdata[7], 3'd0, csr_req_wdata[3], 3'd0};
                        CSR_MTVEC:   mtvec   <= {csr_req_wdata[31:2], 2'b00};
                        CSR_MEPC:    mepc    <= csr_req_wdata;
                        CSR_MCAUSE:  mcause  <= csr_req_wdata;
                        CSR_MTVAL:   mtval   <= csr_req_wdata;
                        default: begin end
                    endcase
                    csr_req_rdata <= csr_req_wdata;
                end else begin
                    case (csr_req_addr)
                        CSR_MSTATUS:  csr_req_rdata <= mstatus;
                        CSR_MTVEC:    csr_req_rdata <= mtvec;
                        CSR_MEPC:     csr_req_rdata <= mepc;
                        CSR_MCAUSE:   csr_req_rdata <= mcause;
                        CSR_MTVAL:    csr_req_rdata <= mtval;
                        CSR_MCYCLE:   csr_req_rdata <= mcycle;
                        CSR_MINSTRET: csr_req_rdata <= minstret;
                        default:      csr_req_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule
