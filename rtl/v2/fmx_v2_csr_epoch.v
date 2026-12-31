`timescale 1ns/1ps
// FMX-DF CPU Family v2 — M-mode CSR File & Atomic Epoch Drain/Advance Controller
// Strict Verilog-2005 (zero SystemVerilog constructs)
module fmx_v2_csr_epoch (
    input  wire        clk,
    input  wire        rst_n,
    // Commit-stage trap / mret interface (trap_taken STRICTLY beats csr_wr_en)
    input  wire        trap_taken,
    input  wire [31:0] trap_pc,
    input  wire [31:0] trap_cause,  // 0x18=BOUNDS, 0x19=EPOCH_MISMATCH, 0x1A=EPOCH_REVOKED, 0x1B=ZCMP_FAULT
    input  wire [31:0] trap_val,
    input  wire        mret_taken,
    input  wire        inst_retired,
    // CSR read/write (12-bit addr: 0x300 mstatus, 0x305 mtvec, 0x341 mepc, 0x342 mcause, 0x343 mtval, 0xB00 mcycle, 0xB02 minstret, 0x7C0 mepoch_active, 0x7C2 mtrap_fmx)
    input  wire        csr_wr_en,
    input  wire [11:0] csr_addr,
    input  wire [31:0] csr_wdata,
    output wire [31:0] csr_rdata,
    // Atomic FMX.EPREV drain & advance interface
    input  wire        eprev_req,       // Core executes FMX.EPREV
    input  wire [15:0] eprev_next,      // Next epoch[15:0] (if 0, hardware auto-increments skipping 0)
    input  wire        in_flight_mem,   // 1 if any LSU/MSHR/Cap-NoC transaction is still in flight
    output wire        eprev_stall,     // 1 while waiting for in_flight_mem == 0
    output wire        eprev_done,      // 1-cycle pulse when epoch advances cleanly
    output wire [15:0] active_epoch,    // Driven atomically onto EVERY LSU/Cap-NoC read & write
    output wire [31:0] mtvec_out,
    output wire [31:0] mepc_out,
    output wire        mie_out
);

    localparam [11:0] CSR_MSTATUS       = 12'h300;
    localparam [11:0] CSR_MTVEC         = 12'h305;
    localparam [11:0] CSR_MEPC          = 12'h341;
    localparam [11:0] CSR_MCAUSE        = 12'h342;
    localparam [11:0] CSR_MTVAL         = 12'h343;
    localparam [11:0] CSR_MEPOCH_ACTIVE = 12'h7C0;
    localparam [11:0] CSR_MTRAP_FMX     = 12'h7C2;
    localparam [11:0] CSR_MCYCLE        = 12'hB00;
    localparam [11:0] CSR_MINSTRET      = 12'hB02;

    reg [31:0] mstatus_q;
    reg [31:0] mtvec_q;
    reg [31:0] mepc_q;
    reg [31:0] mcause_q;
    reg [31:0] mtval_q;
    reg [31:0] mcycle_q;
    reg [31:0] minstret_q;
    reg [15:0] epoch_q;
    reg [31:0] mtrap_fmx_q;
    reg        eprev_done_q;

    // Next epoch computation: never allows 16'd0 (wraps 0xFFFF -> 0x0001)
    wire [15:0] epoch_auto_next = (epoch_q == 16'hFFFF) ? 16'd1 : (epoch_q + 16'd1);
    wire [15:0] epoch_target    = (eprev_next == 16'd0) ? epoch_auto_next : eprev_next;
    wire        is_fmx_trap     = (trap_cause >= 32'h0000_0018) && (trap_cause <= 32'h0000_001B);

    assign eprev_stall  = eprev_req && in_flight_mem;
    assign eprev_done   = eprev_done_q;
    assign active_epoch = epoch_q;
    assign mtvec_out    = mtvec_q;
    assign mepc_out     = mepc_q;
    assign mie_out      = mstatus_q[3];

    // CSR Read Mux (combinational)
    reg [31:0] rdata_r;
    always @(*) begin
        case (csr_addr)
            CSR_MSTATUS:       rdata_r = mstatus_q;
            CSR_MTVEC:         rdata_r = mtvec_q;
            CSR_MEPC:          rdata_r = mepc_q;
            CSR_MCAUSE:        rdata_r = mcause_q;
            CSR_MTVAL:         rdata_r = mtval_q;
            CSR_MEPOCH_ACTIVE: rdata_r = {16'd0, epoch_q};
            CSR_MTRAP_FMX:     rdata_r = mtrap_fmx_q;
            CSR_MCYCLE:        rdata_r = mcycle_q;
            CSR_MINSTRET:      rdata_r = minstret_q;
            default:           rdata_r = 32'd0;
        endcase
    end
    assign csr_rdata = rdata_r;

    // Sequential State Update
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mstatus_q    <= 32'h0000_1800; // MPP = M (2'b11), MIE = 0, MPIE = 0
            mtvec_q      <= 32'h0000_0000;
            mepc_q       <= 32'h0000_0000;
            mcause_q     <= 32'h0000_0000;
            mtval_q      <= 32'h0000_0000;
            mcycle_q     <= 32'h0000_0000;
            minstret_q   <= 32'h0000_0000;
            epoch_q      <= 16'd1;         // Epoch 0 is reserved/invalid
            mtrap_fmx_q  <= 32'h0000_0000;
            eprev_done_q <= 1'b0;
        end else begin
            // Default: free-running counters & single-cycle pulse clear
            mcycle_q     <= mcycle_q + 32'd1;
            eprev_done_q <= 1'b0;
            if (inst_retired) begin
                minstret_q <= minstret_q + 32'd1;
            end

            // Priority 1: trap_taken STRICTLY overrides csr_wr_en and mret_taken
            if (trap_taken) begin
                mepc_q           <= {trap_pc[31:1], 1'b0}; // IALIGN=16
                mcause_q         <= trap_cause;
                mtval_q          <= trap_val;
                mstatus_q[7]     <= mstatus_q[3];          // MPIE <= MIE
                mstatus_q[3]     <= 1'b0;                  // MIE  <= 0
                mstatus_q[12:11] <= 2'b11;                 // MPP  <= M
                if (is_fmx_trap) begin
                    mtrap_fmx_q <= {trap_cause[15:0], epoch_q};
                end
            end else begin
                // Priority 2: mret_taken
                if (mret_taken) begin
                    mstatus_q[3]     <= mstatus_q[7];      // MIE  <= MPIE
                    mstatus_q[7]     <= 1'b1;              // MPIE <= 1
                    mstatus_q[12:11] <= 2'b11;             // MPP  <= M
                end else if (csr_wr_en) begin
                    // Priority 3: Software CSR write
                    case (csr_addr)
                        CSR_MSTATUS: begin
                            mstatus_q[3]     <= csr_wdata[3];
                            mstatus_q[7]     <= csr_wdata[7];
                            mstatus_q[12:11] <= 2'b11; // M-mode only
                        end
                        CSR_MTVEC: begin
                            mtvec_q <= csr_wdata;
                        end
                        CSR_MEPC: begin
                            mepc_q <= {csr_wdata[31:1], 1'b0};
                        end
                        CSR_MCAUSE: begin
                            mcause_q <= csr_wdata;
                        end
                        CSR_MTVAL: begin
                            mtval_q <= csr_wdata;
                        end
                        CSR_MEPOCH_ACTIVE: begin
                            epoch_q <= (csr_wdata[15:0] == 16'd0) ? 16'd1 : csr_wdata[15:0];
                        end
                        CSR_MTRAP_FMX: begin
                            mtrap_fmx_q <= csr_wdata;
                        end
                        CSR_MCYCLE: begin
                            mcycle_q <= csr_wdata;
                        end
                        CSR_MINSTRET: begin
                            minstret_q <= csr_wdata;
                        end
                        default: begin
                            // Ignore unimplemented CSR writes
                        end
                    endcase
                end

                // Atomic FMX.EPREV drain & advance (advances ONLY when in_flight_mem == 0)
                if (eprev_req && !in_flight_mem) begin
                    epoch_q      <= epoch_target;
                    eprev_done_q <= 1'b1;
                end
            end
        end
    end

endmodule
