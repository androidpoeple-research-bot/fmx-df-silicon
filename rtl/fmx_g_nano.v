`timescale 1ns/1ps

// FMX-G Nano: Synthesizable Verilog-2005 Compute-First SIMT/SIMD GPU Compute Unit
// Architecture:
//   - Non-OoO, throughput-first SIMT with round-robin warp scheduler + scoreboard
//   - Scalar/Vector split with LANES-wide lockstep SIMD VALU
//   - Explicit EXEC_MASK predicated branch divergence (zero reconvergence stack)
//   - LANES-bank interleaved Shared Memory (scratchpad) for conflict-free access
//   - Hardware Arena bounds checking on every VLD_SHM / VST_SHM lane access

module fmx_g_nano #(
    parameter LANES      = 8,
    parameter NUM_WARPS  = 4,
    parameter SHM_WORDS  = 1024,
    parameter IMEM_DEPTH = 256,
    parameter REG_COUNT  = 16,
    parameter DATA_W     = 32,
    parameter ADDR_W     = 16,
    parameter IMEM_AW    = 8
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // Control / MMIO interface
    input  wire                   start,
    output reg                    busy,
    output reg                    done,
    input  wire [ADDR_W-1:0]      arena_limit,
    output reg                    oob_sticky,
    output reg  [LANES-1:0]       lane_oob_mask,

    // Instruction memory program loader
    input  wire                   imem_wr_en,
    input  wire [IMEM_AW-1:0]     imem_wr_addr,
    input  wire [31:0]            imem_wr_data,

    // Host DMA port for Shared Memory
    input  wire                   shm_ext_wr_en,
    input  wire                   shm_ext_rd_en,
    input  wire [ADDR_W-1:0]      shm_ext_addr,
    input  wire [DATA_W-1:0]      shm_ext_wdata,
    output reg  [DATA_W-1:0]      shm_ext_rdata,

    // Performance counters
    output reg  [31:0]            perf_cycles,
    output reg  [31:0]            perf_alu_ops
);

    // -------------------------------------------------------------------------
    // Helper function: ceiling log2
    // -------------------------------------------------------------------------
    function integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            clog2 = 0;
            while (v > 0) begin
                clog2 = clog2 + 1;
                v = v >> 1;
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Helper function: 4x signed INT8 dot-product -> signed INT32
    // -------------------------------------------------------------------------
    function signed [31:0] dot4_s8;
        input [31:0] a;
        input [31:0] b;
        reg signed [7:0]  a0, a1, a2, a3;
        reg signed [7:0]  b0, b1, b2, b3;
        reg signed [15:0] p0, p1, p2, p3;
        begin
            a0 = a[7:0];   b0 = b[7:0];
            a1 = a[15:8];  b1 = b[15:8];
            a2 = a[23:16]; b2 = b[23:16];
            a3 = a[31:24]; b3 = b[31:24];
            p0 = a0 * b0;
            p1 = a1 * b1;
            p2 = a2 * b2;
            p3 = a3 * b3;
            dot4_s8 = {{16{p0[15]}}, p0} + {{16{p1[15]}}, p1}
                    + {{16{p2[15]}}, p2} + {{16{p3[15]}}, p3};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Derived geometry
    // -------------------------------------------------------------------------
    localparam BANK_DEPTH = SHM_WORDS / LANES;
    localparam BANK_ID_W  = (LANES > 1) ? clog2(LANES) : 1;
    localparam BANK_ROW_W = (BANK_DEPTH > 1) ? clog2(BANK_DEPTH) : 1;
    localparam SHM_AW     = BANK_ID_W + BANK_ROW_W;
    localparam WARP_ID_W  = (NUM_WARPS > 1) ? clog2(NUM_WARPS) : 1;

    // -------------------------------------------------------------------------
    // Opcode encoding: {opcode[31:28], vd[27:24], vs1[23:20], vs2[19:16], imm16[15:0]}
    // -------------------------------------------------------------------------
    localparam [3:0] OP_VNOP      = 4'h0;
    localparam [3:0] OP_VADD      = 4'h1;
    localparam [3:0] OP_VSUB      = 4'h2;
    localparam [3:0] OP_VAND      = 4'h3;
    localparam [3:0] OP_VOR       = 4'h4;
    localparam [3:0] OP_VXOR      = 4'h5;
    localparam [3:0] OP_VMUL      = 4'h6;
    localparam [3:0] OP_VMAC      = 4'h7;
    localparam [3:0] OP_VDOT4     = 4'h8;
    localparam [3:0] OP_VLD_SHM   = 4'h9;
    localparam [3:0] OP_VST_SHM   = 4'hA;
    localparam [3:0] OP_S_SETMASK = 4'hB;
    localparam [3:0] OP_VBARRIER  = 4'hC;
    localparam [3:0] OP_VHALT     = 4'hD;

    // -------------------------------------------------------------------------
    // Architectural state
    // -------------------------------------------------------------------------
    // Instruction memory
    reg [31:0] imem [0:IMEM_DEPTH-1];

    // Vector register file: NUM_WARPS * REG_COUNT entries, each LANES*DATA_W bits
    reg [LANES*DATA_W-1:0] vrf [0:NUM_WARPS*REG_COUNT-1];

    // LANES-bank interleaved Shared Memory (scratchpad)
    // Bank index = addr[BANK_ID_W-1:0], row index = addr[SHM_AW-1:BANK_ID_W]
    reg [DATA_W-1:0] shm_bank [0:LANES-1][0:BANK_DEPTH-1];

    // Per-warp control & scoreboard state
    reg [IMEM_AW-1:0]   warp_pc        [0:NUM_WARPS-1];
    reg [LANES-1:0]     warp_exec_mask [0:NUM_WARPS-1];
    reg [NUM_WARPS-1:0] warp_halt;
    reg [NUM_WARPS-1:0] warp_barrier;
    reg [WARP_ID_W-1:0] rr_ptr;

    // -------------------------------------------------------------------------
    // Round-robin ready-warp arbiter
    // -------------------------------------------------------------------------
    wire [NUM_WARPS-1:0] warp_ready = (~warp_halt) & (~warp_barrier);
    reg  [WARP_ID_W-1:0] sel_warp;
    reg                  sel_valid;
    integer              k;
    integer              cand;

    always @(*) begin
        sel_valid = 1'b0;
        sel_warp  = {WARP_ID_W{1'b0}};
        for (k = 0; k < NUM_WARPS; k = k + 1) begin
            cand = rr_ptr + k;
            if (cand >= NUM_WARPS) begin
                cand = cand - NUM_WARPS;
            end
            if (!sel_valid && warp_ready[cand]) begin
                sel_valid = 1'b1;
                sel_warp  = cand[WARP_ID_W-1:0];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Instruction decode for selected warp
    // -------------------------------------------------------------------------
    wire [31:0] cur_instr = imem[warp_pc[sel_warp]];
    wire [3:0]  dec_op    = cur_instr[31:28];
    wire [3:0]  dec_vd    = cur_instr[27:24];
    wire [3:0]  dec_vs1   = cur_instr[23:20];
    wire [3:0]  dec_vs2   = cur_instr[19:16];
    wire [15:0] dec_imm16 = cur_instr[15:0];

    // Address-mode flags inside imm16 for VLD_SHM / VST_SHM:
    //   imm16[15]   = 1 -> add lane index l (conflict-free contiguous bank access)
    //   imm16[14]   = 1 -> add sel_warp * LANES (per-warp slice offset)
    //   imm16[13:0] = unsigned base offset
    wire        mem_lane_stride = dec_imm16[15];
    wire        mem_warp_stride = dec_imm16[14];
    wire [ADDR_W-1:0] mem_base_off = {{(ADDR_W-14){1'b0}}, dec_imm16[13:0]};

    // Selected warp register indices
    wire [31:0] vrf_idx_d = (sel_warp * REG_COUNT) + dec_vd;
    wire [31:0] vrf_idx_1 = (sel_warp * REG_COUNT) + dec_vs1;
    wire [31:0] vrf_idx_2 = (sel_warp * REG_COUNT) + dec_vs2;

    wire [LANES*DATA_W-1:0] vec_d   = vrf[vrf_idx_d];
    wire [LANES*DATA_W-1:0] vec_s1  = vrf[vrf_idx_1];
    wire [LANES*DATA_W-1:0] vec_s2  = vrf[vrf_idx_2];
    wire [LANES-1:0]        cur_mask = warp_exec_mask[sel_warp];

    // Host DMA address decomposition
    wire [BANK_ID_W-1:0]  ext_bank_id  = shm_ext_addr[BANK_ID_W-1:0];
    wire [BANK_ROW_W-1:0] ext_bank_row = shm_ext_addr[SHM_AW-1:BANK_ID_W];
    wire                  ext_in_range = (shm_ext_addr < SHM_WORDS);

    // -------------------------------------------------------------------------
    // Sequential control, execution, bank-interleaved SHM & Arena bounds check
    // -------------------------------------------------------------------------
    integer w;
    integer r;
    integer b;
    integer l;
    integer active_lane_cnt;
    reg [ADDR_W-1:0]     lane_addr;
    reg [BANK_ID_W-1:0]  lane_bank;
    reg [BANK_ROW_W-1:0] lane_row;
    reg [DATA_W-1:0]     lane_s1;
    reg [DATA_W-1:0]     lane_s2;
    reg [DATA_W-1:0]     lane_d;
    reg [DATA_W-1:0]     lane_res;
    reg [LANES-1:0]      step_oob;
    reg [NUM_WARPS-1:0]  next_barrier;
    reg [NUM_WARPS-1:0]  next_halt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy          <= 1'b0;
            done          <= 1'b0;
            oob_sticky    <= 1'b0;
            lane_oob_mask <= {LANES{1'b0}};
            shm_ext_rdata <= {DATA_W{1'b0}};
            perf_cycles   <= 32'd0;
            perf_alu_ops  <= 32'd0;
            warp_halt     <= {NUM_WARPS{1'b0}};
            warp_barrier  <= {NUM_WARPS{1'b0}};
            rr_ptr        <= {WARP_ID_W{1'b0}};

            for (w = 0; w < NUM_WARPS; w = w + 1) begin
                warp_pc[w]        <= {IMEM_AW{1'b0}};
                warp_exec_mask[w] <= {LANES{1'b1}};
                for (r = 0; r < REG_COUNT; r = r + 1) begin
                    vrf[w * REG_COUNT + r] <= {(LANES*DATA_W){1'b0}};
                end
            end

            for (b = 0; b < LANES; b = b + 1) begin
                for (r = 0; r < BANK_DEPTH; r = r + 1) begin
                    shm_bank[b][r] <= {DATA_W{1'b0}};
                end
            end
        end else begin
            // Program loader write port
            if (imem_wr_en) begin
                imem[imem_wr_addr] <= imem_wr_data;
            end

            // Host DMA port (active when core is idle or explicitly accessed)
            if (shm_ext_wr_en && ext_in_range) begin
                shm_bank[ext_bank_id][ext_bank_row] <= shm_ext_wdata;
            end
            if (shm_ext_rd_en) begin
                if (ext_in_range) begin
                    shm_ext_rdata <= shm_bank[ext_bank_id][ext_bank_row];
                end else begin
                    shm_ext_rdata <= {DATA_W{1'b0}};
                end
            end

            // Start pulse launches all warps from PC=0 with full EXEC_MASK
            if (start && !busy) begin
                busy          <= 1'b1;
                done          <= 1'b0;
                oob_sticky    <= 1'b0;
                lane_oob_mask <= {LANES{1'b0}};
                perf_cycles   <= 32'd0;
                perf_alu_ops  <= 32'd0;
                warp_halt     <= {NUM_WARPS{1'b0}};
                warp_barrier  <= {NUM_WARPS{1'b0}};
                rr_ptr        <= {WARP_ID_W{1'b0}};
                for (w = 0; w < NUM_WARPS; w = w + 1) begin
                    warp_pc[w]        <= {IMEM_AW{1'b0}};
                    warp_exec_mask[w] <= {LANES{1'b1}};
                end
            end else if (busy) begin
                perf_cycles <= perf_cycles + 32'd1;

                if (warp_halt == {NUM_WARPS{1'b1}}) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end else if (sel_valid) begin
                    // Advance round-robin pointer
                    if (sel_warp == (NUM_WARPS - 1)) begin
                        rr_ptr <= {WARP_ID_W{1'b0}};
                    end else begin
                        rr_ptr <= sel_warp + 1'b1;
                    end

                    active_lane_cnt = 0;
                    step_oob        = {LANES{1'b0}};

                    case (dec_op)
                        OP_VNOP: begin
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VADD, OP_VSUB, OP_VAND, OP_VOR, OP_VXOR,
                        OP_VMUL, OP_VMAC, OP_VDOT4: begin
                            for (l = 0; l < LANES; l = l + 1) begin
                                if (cur_mask[l]) begin
                                    lane_s1 = vec_s1[l*DATA_W +: DATA_W];
                                    lane_s2 = vec_s2[l*DATA_W +: DATA_W];
                                    lane_d  = vec_d[l*DATA_W +: DATA_W];
                                    case (dec_op)
                                        OP_VADD:  lane_res = lane_s1 + lane_s2;
                                        OP_VSUB:  lane_res = lane_s1 - lane_s2;
                                        OP_VAND:  lane_res = lane_s1 & lane_s2;
                                        OP_VOR:   lane_res = lane_s1 | lane_s2;
                                        OP_VXOR:  lane_res = lane_s1 ^ lane_s2;
                                        OP_VMUL:  lane_res = lane_s1 * lane_s2;
                                        OP_VMAC:  lane_res = lane_d + (lane_s1 * lane_s2);
                                        OP_VDOT4: lane_res = lane_d + dot4_s8(lane_s1, lane_s2);
                                        default:  lane_res = lane_d;
                                    endcase
                                    vrf[vrf_idx_d][l*DATA_W +: DATA_W] <= lane_res;
                                    active_lane_cnt = active_lane_cnt + 1;
                                end
                            end
                            perf_alu_ops      <= perf_alu_ops + active_lane_cnt;
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VLD_SHM: begin
                            for (l = 0; l < LANES; l = l + 1) begin
                                if (cur_mask[l]) begin
                                    lane_s1   = vec_s1[l*DATA_W +: DATA_W];
                                    lane_addr = lane_s1[ADDR_W-1:0] + mem_base_off
                                              + (mem_warp_stride ? (sel_warp * LANES) : 0)
                                              + (mem_lane_stride ? l : 0);
                                    if ((lane_addr < arena_limit) && (lane_addr < SHM_WORDS)) begin
                                        lane_bank = lane_addr[BANK_ID_W-1:0];
                                        lane_row  = lane_addr[SHM_AW-1:BANK_ID_W];
                                        vrf[vrf_idx_d][l*DATA_W +: DATA_W] <= shm_bank[lane_bank][lane_row];
                                    end else begin
                                        vrf[vrf_idx_d][l*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
                                        step_oob[l] = 1'b1;
                                    end
                                end
                            end
                            if (|step_oob) begin
                                oob_sticky    <= 1'b1;
                                lane_oob_mask <= lane_oob_mask | step_oob;
                            end
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VST_SHM: begin
                            for (l = 0; l < LANES; l = l + 1) begin
                                if (cur_mask[l]) begin
                                    lane_s1   = vec_s1[l*DATA_W +: DATA_W];
                                    lane_s2   = vec_s2[l*DATA_W +: DATA_W];
                                    lane_addr = lane_s1[ADDR_W-1:0] + mem_base_off
                                              + (mem_warp_stride ? (sel_warp * LANES) : 0)
                                              + (mem_lane_stride ? l : 0);
                                    if ((lane_addr < arena_limit) && (lane_addr < SHM_WORDS)) begin
                                        lane_bank = lane_addr[BANK_ID_W-1:0];
                                        lane_row  = lane_addr[SHM_AW-1:BANK_ID_W];
                                        shm_bank[lane_bank][lane_row] <= lane_s2;
                                    end else begin
                                        // Masked out-of-bounds store: memory is never corrupted
                                        step_oob[l] = 1'b1;
                                    end
                                end
                            end
                            if (|step_oob) begin
                                oob_sticky    <= 1'b1;
                                lane_oob_mask <= lane_oob_mask | step_oob;
                            end
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_S_SETMASK: begin
                            warp_exec_mask[sel_warp] <= dec_imm16[LANES-1:0];
                            warp_pc[sel_warp]        <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VBARRIER: begin
                            next_barrier = warp_barrier;
                            next_barrier[sel_warp] = 1'b1;
                            if ((next_barrier | warp_halt) == {NUM_WARPS{1'b1}}) begin
                                // All active warps reached barrier: release all and advance PCs
                                warp_barrier <= {NUM_WARPS{1'b0}};
                                for (w = 0; w < NUM_WARPS; w = w + 1) begin
                                    if (next_barrier[w]) begin
                                        warp_pc[w] <= warp_pc[w] + 1'b1;
                                    end
                                end
                            end else begin
                                warp_barrier[sel_warp] <= 1'b1;
                            end
                        end

                        OP_VHALT: begin
                            next_halt = warp_halt;
                            next_halt[sel_warp] = 1'b1;
                            warp_halt <= next_halt;
                            if (next_halt == {NUM_WARPS{1'b1}}) begin
                                busy <= 1'b0;
                                done <= 1'b1;
                            end
                        end

                        default: begin
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end
                    endcase
                end
            end
        end
    end

endmodule
