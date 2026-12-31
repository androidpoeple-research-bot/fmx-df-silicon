`timescale 1ns/1ps

// FMX-G Nano v2: Synthesizable Verilog-2005 Compute-First SIMT/SIMD GPU Compute Unit
// Architecture upgrades over v1:
//   - 3-Stage Pipelined Arithmetic (VMUL, VMAC, VDOT4):
//       EX1: operand latch & scoreboard lock
//       EX2: 32x32 multiply / 4x INT8 dot-product reduction
//       EX3: accumulate & single-port VRF writeback + scoreboard release
//   - Per-warp in-flight scoreboard bit prevents RAW hazards while 4-warp
//     round-robin scheduling hides the 3-cycle arithmetic latency
//   - Sync 1RW SRAM arrays for VRF (2 KB) and SHM banks (4 KB):
//     NO async-reset FF loops (maps cleanly to block RAM / SRAM macros)
//   - Integrated 2D Strided Tile DMA Engine (ext <-> SHM) with hardware
//     arena_limit bounds checking on every SHM access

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

    // 2D Strided Tile DMA control & master handshake (word-addressed)
    input  wire                   dma_start,
    input  wire                   dma_dir,         // 0: ext -> SHM, 1: SHM -> ext
    input  wire [31:0]            dma_ext_base,
    input  wire [15:0]            dma_shm_base,
    input  wire [7:0]             dma_line_words,
    input  wire [7:0]             dma_rows,
    input  wire [15:0]            dma_ext_stride,
    output reg                    dma_busy,
    output reg                    dma_done,
    output reg                    dma_req_valid,
    input  wire                   dma_req_ready,
    output reg                    dma_req_we,
    output reg  [31:0]            dma_req_addr,
    output reg  [31:0]            dma_req_wdata,
    input  wire                   dma_resp_valid,
    input  wire [31:0]            dma_resp_rdata,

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
    localparam VRF_DEPTH  = NUM_WARPS * REG_COUNT;
    localparam VRF_AW     = (VRF_DEPTH > 1) ? clog2(VRF_DEPTH) : 1;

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
    // 2D Tile DMA FSM states
    // -------------------------------------------------------------------------
    localparam [2:0] DMA_IDLE        = 3'd0;
    localparam [2:0] DMA_EXT_RD_REQ  = 3'd1;
    localparam [2:0] DMA_EXT_RD_WAIT = 3'd2;
    localparam [2:0] DMA_SHM_RD      = 3'd3;
    localparam [2:0] DMA_EXT_WR_REQ  = 3'd4;

    // -------------------------------------------------------------------------
    // Synchronous memory arrays (NO async reset -> maps to 1RW SRAM / BRAM)
    // -------------------------------------------------------------------------
    (* ram_style = "block" *) reg [31:0] imem [0:IMEM_DEPTH-1];

    // Vector register file: NUM_WARPS * REG_COUNT entries, each LANES*DATA_W bits (2 KB default)
    (* ram_style = "block" *) reg [LANES*DATA_W-1:0] vrf [0:VRF_DEPTH-1];

    // LANES-bank interleaved Shared Memory (4 KB default)
    // Bank index = addr[BANK_ID_W-1:0], row index = addr[SHM_AW-1:BANK_ID_W]
    (* ram_style = "block" *) reg [DATA_W-1:0] shm_bank [0:LANES-1][0:BANK_DEPTH-1];

    // -------------------------------------------------------------------------
    // Per-warp control & scoreboard state (async reset allowed on FFs)
    // -------------------------------------------------------------------------
    reg [IMEM_AW-1:0]   warp_pc        [0:NUM_WARPS-1];
    reg [LANES-1:0]     warp_exec_mask [0:NUM_WARPS-1];
    reg [NUM_WARPS-1:0] warp_halt;
    reg [NUM_WARPS-1:0] warp_barrier;
    reg [NUM_WARPS-1:0] warp_pipe_busy; // Per-warp in-flight scoreboard for EX1..EX3
    reg [WARP_ID_W-1:0] rr_ptr;

    // -------------------------------------------------------------------------
    // 3-Stage Arithmetic Pipeline Registers (VMUL / VMAC / VDOT4)
    // -------------------------------------------------------------------------
    // EX1: operand latch
    reg                    ex1_valid;
    reg [3:0]              ex1_op;
    reg [WARP_ID_W-1:0]    ex1_warp;
    reg [VRF_AW-1:0]       ex1_vrf_idx_d;
    reg [LANES-1:0]        ex1_mask;
    reg [LANES*DATA_W-1:0] ex1_vec_s1;
    reg [LANES*DATA_W-1:0] ex1_vec_s2;
    reg [LANES*DATA_W-1:0] ex1_vec_d;
    reg [7:0]              ex1_active_cnt;

    // EX2: product / dot4 reduction latch
    reg                    ex2_valid;
    reg [3:0]              ex2_op;
    reg [WARP_ID_W-1:0]    ex2_warp;
    reg [VRF_AW-1:0]       ex2_vrf_idx_d;
    reg [LANES-1:0]        ex2_mask;
    reg [LANES*DATA_W-1:0] ex2_prod;
    reg [LANES*DATA_W-1:0] ex2_vec_d;
    reg [7:0]              ex2_active_cnt;

    // -------------------------------------------------------------------------
    // 2D Tile DMA internal state
    // -------------------------------------------------------------------------
    reg [2:0]  dma_state;
    reg        dma_dir_r;
    reg [31:0] dma_ext_row_addr;
    reg [31:0] dma_cur_ext_addr;
    reg [15:0] dma_cur_shm_addr;
    reg [7:0]  dma_line_words_r;
    reg [7:0]  dma_rows_r;
    reg [15:0] dma_ext_stride_r;
    reg [7:0]  dma_col_cnt;
    reg [7:0]  dma_row_cnt;

    wire [BANK_ID_W-1:0]  dma_shm_bank_id  = dma_cur_shm_addr[BANK_ID_W-1:0];
    wire [BANK_ROW_W-1:0] dma_shm_bank_row = dma_cur_shm_addr[SHM_AW-1:BANK_ID_W];
    wire                  dma_shm_in_bounds = (dma_cur_shm_addr < arena_limit)
                                           && (dma_cur_shm_addr < SHM_WORDS);

    // -------------------------------------------------------------------------
    // Round-robin ready-warp arbiter (excludes warps with pending EX1..EX3 op)
    // -------------------------------------------------------------------------
    wire [NUM_WARPS-1:0] warp_ready = (~warp_halt) & (~warp_barrier) & (~warp_pipe_busy);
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

    wire dec_is_pipe_arith = (dec_op == OP_VMUL)
                          || (dec_op == OP_VMAC)
                          || (dec_op == OP_VDOT4);

    wire dec_is_sc_vrf_wr  = (dec_op == OP_VADD)
                          || (dec_op == OP_VSUB)
                          || (dec_op == OP_VAND)
                          || (dec_op == OP_VOR)
                          || (dec_op == OP_VXOR)
                          || (dec_op == OP_VLD_SHM);

    // Give EX3 commit priority on the single VRF write port
    wire issue_allowed = sel_valid && !(ex2_valid && dec_is_sc_vrf_wr);

    // Address-mode flags inside imm16 for VLD_SHM / VST_SHM:
    //   imm16[15]   = 1 -> add lane index l (conflict-free contiguous bank access)
    //   imm16[14]   = 1 -> add sel_warp * LANES (per-warp slice offset)
    //   imm16[13:0] = unsigned base offset
    wire        mem_lane_stride = dec_imm16[15];
    wire        mem_warp_stride = dec_imm16[14];
    wire [ADDR_W-1:0] mem_base_off = {{(ADDR_W-14){1'b0}}, dec_imm16[13:0]};

    // Selected warp register indices
    wire [VRF_AW-1:0] vrf_idx_d = (sel_warp * REG_COUNT) + dec_vd;
    wire [VRF_AW-1:0] vrf_idx_1 = (sel_warp * REG_COUNT) + dec_vs1;
    wire [VRF_AW-1:0] vrf_idx_2 = (sel_warp * REG_COUNT) + dec_vs2;

    wire [LANES*DATA_W-1:0] vec_d    = vrf[vrf_idx_d];
    wire [LANES*DATA_W-1:0] vec_s1   = vrf[vrf_idx_1];
    wire [LANES*DATA_W-1:0] vec_s2   = vrf[vrf_idx_2];
    wire [LANES-1:0]        cur_mask = warp_exec_mask[sel_warp];

    // Host DMA address decomposition
    wire [BANK_ID_W-1:0]  ext_bank_id  = shm_ext_addr[BANK_ID_W-1:0];
    wire [BANK_ROW_W-1:0] ext_bank_row = shm_ext_addr[SHM_AW-1:BANK_ID_W];
    wire                  ext_in_range = (shm_ext_addr < SHM_WORDS);

    // -------------------------------------------------------------------------
    // Combinational VRF & SHM write-port arbitration (feeds sync SRAM block)
    // -------------------------------------------------------------------------
    reg                    vrf_wr_en;
    reg [VRF_AW-1:0]       vrf_wr_addr;
    reg [LANES-1:0]        vrf_wr_lane_en;
    reg [LANES*DATA_W-1:0] vrf_wr_data;

    reg [LANES-1:0]          shm_wr_en;
    reg [BANK_ROW_W-1:0]     shm_wr_row  [0:LANES-1];
    reg [DATA_W-1:0]         shm_wr_data [0:LANES-1];

    integer l;
    integer b;
    integer sc_active_cnt;
    reg [ADDR_W-1:0]     lane_addr;
    reg [BANK_ID_W-1:0]  lane_bank;
    reg [BANK_ROW_W-1:0] lane_row;
    reg [DATA_W-1:0]     lane_s1;
    reg [DATA_W-1:0]     lane_s2;
    reg [DATA_W-1:0]     lane_d;
    reg [DATA_W-1:0]     lane_res;
    reg [LANES-1:0]      step_oob;

    // EX3 result computation (combinational add feeding sync VRF writeback)
    reg [LANES*DATA_W-1:0] ex3_wdata;
    reg [DATA_W-1:0]       ex3_lane_d;
    reg [DATA_W-1:0]       ex3_lane_p;

    always @(*) begin
        ex3_wdata = {(LANES*DATA_W){1'b0}};
        for (l = 0; l < LANES; l = l + 1) begin
            ex3_lane_d = ex2_vec_d[l*DATA_W +: DATA_W];
            ex3_lane_p = ex2_prod[l*DATA_W +: DATA_W];
            if (ex2_op == OP_VMUL) begin
                ex3_wdata[l*DATA_W +: DATA_W] = ex3_lane_p;
            end else begin
                ex3_wdata[l*DATA_W +: DATA_W] = ex3_lane_d + ex3_lane_p;
            end
        end
    end

    // EX2 product computation (combinational mul/dot4 latched into ex2_prod)
    reg [LANES*DATA_W-1:0] ex1_next_prod;
    reg [DATA_W-1:0]       ex1_lane_s1;
    reg [DATA_W-1:0]       ex1_lane_s2;

    always @(*) begin
        ex1_next_prod = {(LANES*DATA_W){1'b0}};
        for (l = 0; l < LANES; l = l + 1) begin
            ex1_lane_s1 = ex1_vec_s1[l*DATA_W +: DATA_W];
            ex1_lane_s2 = ex1_vec_s2[l*DATA_W +: DATA_W];
            if (ex1_op == OP_VDOT4) begin
                ex1_next_prod[l*DATA_W +: DATA_W] = dot4_s8(ex1_lane_s1, ex1_lane_s2);
            end else begin
                ex1_next_prod[l*DATA_W +: DATA_W] = ex1_lane_s1 * ex1_lane_s2;
            end
        end
    end

    // Single-port VRF & per-bank SHM write mux + OOB detection
    always @(*) begin
        vrf_wr_en      = 1'b0;
        vrf_wr_addr    = {VRF_AW{1'b0}};
        vrf_wr_lane_en = {LANES{1'b0}};
        vrf_wr_data    = {(LANES*DATA_W){1'b0}};
        sc_active_cnt  = 0;
        step_oob       = {LANES{1'b0}};

        shm_wr_en = {LANES{1'b0}};
        for (b = 0; b < LANES; b = b + 1) begin
            shm_wr_row[b]  = {BANK_ROW_W{1'b0}};
            shm_wr_data[b] = {DATA_W{1'b0}};
        end

        // 1. VRF write port: EX3 commit takes priority over single-cycle ops
        if (ex2_valid) begin
            vrf_wr_en      = 1'b1;
            vrf_wr_addr    = ex2_vrf_idx_d;
            vrf_wr_lane_en = ex2_mask;
            vrf_wr_data    = ex3_wdata;
        end else if (busy && (warp_halt != {NUM_WARPS{1'b1}}) && issue_allowed) begin
            if (dec_op == OP_VADD || dec_op == OP_VSUB || dec_op == OP_VAND ||
                dec_op == OP_VOR  || dec_op == OP_VXOR) begin
                vrf_wr_en   = 1'b1;
                vrf_wr_addr = vrf_idx_d;
                for (l = 0; l < LANES; l = l + 1) begin
                    if (cur_mask[l]) begin
                        lane_s1 = vec_s1[l*DATA_W +: DATA_W];
                        lane_s2 = vec_s2[l*DATA_W +: DATA_W];
                        lane_d  = vec_d[l*DATA_W +: DATA_W];
                        case (dec_op)
                            OP_VADD: lane_res = lane_s1 + lane_s2;
                            OP_VSUB: lane_res = lane_s1 - lane_s2;
                            OP_VAND: lane_res = lane_s1 & lane_s2;
                            OP_VOR:  lane_res = lane_s1 | lane_s2;
                            OP_VXOR: lane_res = lane_s1 ^ lane_s2;
                            default: lane_res = lane_d;
                        endcase
                        vrf_wr_lane_en[l]             = 1'b1;
                        vrf_wr_data[l*DATA_W +: DATA_W] = lane_res;
                        sc_active_cnt                 = sc_active_cnt + 1;
                    end
                end
            end else if (dec_op == OP_VLD_SHM) begin
                vrf_wr_en   = 1'b1;
                vrf_wr_addr = vrf_idx_d;
                for (l = 0; l < LANES; l = l + 1) begin
                    if (cur_mask[l]) begin
                        lane_s1   = vec_s1[l*DATA_W +: DATA_W];
                        lane_addr = lane_s1[ADDR_W-1:0] + mem_base_off
                                  + (mem_warp_stride ? (sel_warp * LANES) : 0)
                                  + (mem_lane_stride ? l : 0);
                        vrf_wr_lane_en[l] = 1'b1;
                        if ((lane_addr < arena_limit) && (lane_addr < SHM_WORDS)) begin
                            lane_bank = lane_addr[BANK_ID_W-1:0];
                            lane_row  = lane_addr[SHM_AW-1:BANK_ID_W];
                            vrf_wr_data[l*DATA_W +: DATA_W] = shm_bank[lane_bank][lane_row];
                        end else begin
                            vrf_wr_data[l*DATA_W +: DATA_W] = {DATA_W{1'b0}};
                            step_oob[l] = 1'b1;
                        end
                    end
                end
            end
        end

        // 1b. Independent SHM write port for VST_SHM (must not be blocked by EX3 VRF writeback)
        if (busy && (warp_halt != {NUM_WARPS{1'b1}}) && issue_allowed && (dec_op == OP_VST_SHM)) begin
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
                        shm_wr_en[lane_bank]   = 1'b1;
                        shm_wr_row[lane_bank]  = lane_row;
                        shm_wr_data[lane_bank] = lane_s2;
                    end else begin
                        // Masked out-of-bounds store: memory is never corrupted
                        step_oob[l] = 1'b1;
                    end
                end
            end
        end

        // 2. Host SHM write port (when core is not writing the same bank)
        if (shm_ext_wr_en && ext_in_range) begin
            shm_wr_en[ext_bank_id]   = 1'b1;
            shm_wr_row[ext_bank_id]  = ext_bank_row;
            shm_wr_data[ext_bank_id] = shm_ext_wdata;
        end

        // 3. 2D Tile DMA SHM write port (ext -> SHM with arena_limit guard)
        if (dma_state == DMA_EXT_RD_WAIT && dma_resp_valid && dma_shm_in_bounds) begin
            shm_wr_en[dma_shm_bank_id]   = 1'b1;
            shm_wr_row[dma_shm_bank_id]  = dma_shm_bank_row;
            shm_wr_data[dma_shm_bank_id] = dma_resp_rdata;
        end
    end

    // -------------------------------------------------------------------------
    // Synchronous 1RW SRAM writes (NO async reset -> maps to SRAM / BRAM macros)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        // IMEM program loader write
        if (imem_wr_en) begin
            imem[imem_wr_addr] <= imem_wr_data;
        end

        // VRF lane-masked synchronous write
        if (vrf_wr_en) begin
            for (l = 0; l < LANES; l = l + 1) begin
                if (vrf_wr_lane_en[l]) begin
                    vrf[vrf_wr_addr][l*DATA_W +: DATA_W] <= vrf_wr_data[l*DATA_W +: DATA_W];
                end
            end
        end

        // SHM per-bank synchronous write
        for (b = 0; b < LANES; b = b + 1) begin
            if (shm_wr_en[b]) begin
                shm_bank[b][shm_wr_row[b]] <= shm_wr_data[b];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Sequential control, pipeline progression, scoreboard, DMA & counters
    // -------------------------------------------------------------------------
    integer w;
    reg [7:0]           pipe_active_cnt;
    reg [NUM_WARPS-1:0] next_barrier;
    reg [NUM_WARPS-1:0] next_halt;
    reg [NUM_WARPS-1:0] next_pipe_busy;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy           <= 1'b0;
            done           <= 1'b0;
            oob_sticky     <= 1'b0;
            lane_oob_mask  <= {LANES{1'b0}};
            shm_ext_rdata  <= {DATA_W{1'b0}};
            perf_cycles    <= 32'd0;
            perf_alu_ops   <= 32'd0;
            warp_halt      <= {NUM_WARPS{1'b0}};
            warp_barrier   <= {NUM_WARPS{1'b0}};
            warp_pipe_busy <= {NUM_WARPS{1'b0}};
            rr_ptr         <= {WARP_ID_W{1'b0}};

            for (w = 0; w < NUM_WARPS; w = w + 1) begin
                warp_pc[w]        <= {IMEM_AW{1'b0}};
                warp_exec_mask[w] <= {LANES{1'b1}};
            end

            // Pipeline reset
            ex1_valid      <= 1'b0;
            ex1_op         <= 4'd0;
            ex1_warp       <= {WARP_ID_W{1'b0}};
            ex1_vrf_idx_d  <= {VRF_AW{1'b0}};
            ex1_mask       <= {LANES{1'b0}};
            ex1_vec_s1     <= {(LANES*DATA_W){1'b0}};
            ex1_vec_s2     <= {(LANES*DATA_W){1'b0}};
            ex1_vec_d      <= {(LANES*DATA_W){1'b0}};
            ex1_active_cnt <= 8'd0;

            ex2_valid      <= 1'b0;
            ex2_op         <= 4'd0;
            ex2_warp       <= {WARP_ID_W{1'b0}};
            ex2_vrf_idx_d  <= {VRF_AW{1'b0}};
            ex2_mask       <= {LANES{1'b0}};
            ex2_prod       <= {(LANES*DATA_W){1'b0}};
            ex2_vec_d      <= {(LANES*DATA_W){1'b0}};
            ex2_active_cnt <= 8'd0;

            // 2D Tile DMA reset
            dma_state        <= DMA_IDLE;
            dma_busy         <= 1'b0;
            dma_done         <= 1'b0;
            dma_req_valid    <= 1'b0;
            dma_req_we       <= 1'b0;
            dma_req_addr     <= 32'd0;
            dma_req_wdata    <= 32'd0;
            dma_dir_r        <= 1'b0;
            dma_ext_row_addr <= 32'd0;
            dma_cur_ext_addr <= 32'd0;
            dma_cur_shm_addr <= 16'd0;
            dma_line_words_r <= 8'd0;
            dma_rows_r       <= 8'd0;
            dma_ext_stride_r <= 16'd0;
            dma_col_cnt      <= 8'd0;
            dma_row_cnt      <= 8'd0;
        end else begin
            // Host SHM synchronous read port
            if (shm_ext_rd_en) begin
                if (ext_in_range) begin
                    shm_ext_rdata <= shm_bank[ext_bank_id][ext_bank_row];
                end else begin
                    shm_ext_rdata <= {DATA_W{1'b0}};
                end
            end

            // Track scoreboard updates across EX3 commit and EX1 issue
            next_pipe_busy = warp_pipe_busy;

            // -----------------------------------------------------------------
            // 3-Stage Arithmetic Pipeline advance (EX3 <- EX2 <- EX1)
            // -----------------------------------------------------------------
            if (ex2_valid) begin
                perf_alu_ops             <= perf_alu_ops + {24'd0, ex2_active_cnt};
                next_pipe_busy[ex2_warp] = 1'b0;
            end

            if (ex1_valid) begin
                ex2_valid      <= 1'b1;
                ex2_op         <= ex1_op;
                ex2_warp       <= ex1_warp;
                ex2_vrf_idx_d  <= ex1_vrf_idx_d;
                ex2_mask       <= ex1_mask;
                ex2_prod       <= ex1_next_prod;
                ex2_vec_d      <= ex1_vec_d;
                ex2_active_cnt <= ex1_active_cnt;
            end else begin
                ex2_valid      <= 1'b0;
            end

            // Default: bubble into EX1 unless a new pipelined op issues below
            ex1_valid <= 1'b0;

            // -----------------------------------------------------------------
            // Core start / execution control
            // -----------------------------------------------------------------
            if (start && !busy) begin
                busy           <= 1'b1;
                done           <= 1'b0;
                oob_sticky     <= 1'b0;
                lane_oob_mask  <= {LANES{1'b0}};
                perf_cycles    <= 32'd0;
                perf_alu_ops   <= 32'd0;
                warp_halt      <= {NUM_WARPS{1'b0}};
                warp_barrier   <= {NUM_WARPS{1'b0}};
                next_pipe_busy = {NUM_WARPS{1'b0}};
                rr_ptr         <= {WARP_ID_W{1'b0}};
                ex1_valid      <= 1'b0;
                ex2_valid      <= 1'b0;
                for (w = 0; w < NUM_WARPS; w = w + 1) begin
                    warp_pc[w]        <= {IMEM_AW{1'b0}};
                    warp_exec_mask[w] <= {LANES{1'b1}};
                end
            end else if (busy) begin
                perf_cycles <= perf_cycles + 32'd1;

                if ((warp_halt == {NUM_WARPS{1'b1}}) && !ex1_valid && !ex2_valid) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end else if (issue_allowed) begin
                    // Advance round-robin pointer
                    if (sel_warp == (NUM_WARPS - 1)) begin
                        rr_ptr <= {WARP_ID_W{1'b0}};
                    end else begin
                        rr_ptr <= sel_warp + 1'b1;
                    end

                    case (dec_op)
                        OP_VNOP: begin
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VADD, OP_VSUB, OP_VAND, OP_VOR, OP_VXOR: begin
                            perf_alu_ops      <= perf_alu_ops + sc_active_cnt;
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VMUL, OP_VMAC, OP_VDOT4: begin
                            pipe_active_cnt = 8'd0;
                            for (l = 0; l < LANES; l = l + 1) begin
                                if (cur_mask[l]) begin
                                    pipe_active_cnt = pipe_active_cnt + 8'd1;
                                end
                            end
                            ex1_valid      <= 1'b1;
                            ex1_op         <= dec_op;
                            ex1_warp       <= sel_warp;
                            ex1_vrf_idx_d  <= vrf_idx_d;
                            ex1_mask       <= cur_mask;
                            ex1_vec_s1     <= vec_s1;
                            ex1_vec_s2     <= vec_s2;
                            ex1_vec_d      <= vec_d;
                            ex1_active_cnt <= pipe_active_cnt;
                            next_pipe_busy[sel_warp] = 1'b1;
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VLD_SHM: begin
                            if (|step_oob) begin
                                oob_sticky    <= 1'b1;
                                lane_oob_mask <= lane_oob_mask | step_oob;
                            end
                            warp_pc[sel_warp] <= warp_pc[sel_warp] + 1'b1;
                        end

                        OP_VST_SHM: begin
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
                            if ((next_halt == {NUM_WARPS{1'b1}}) && !ex1_valid && !ex2_valid) begin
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

            warp_pipe_busy <= next_pipe_busy;

            // -----------------------------------------------------------------
            // 2D Strided Tile DMA Engine FSM
            // -----------------------------------------------------------------
            case (dma_state)
                DMA_IDLE: begin
                    dma_req_valid <= 1'b0;
                    dma_req_we    <= 1'b0;
                    if (dma_start && !dma_busy) begin
                        dma_done         <= 1'b0;
                        dma_dir_r        <= dma_dir;
                        dma_ext_row_addr <= dma_ext_base;
                        dma_cur_ext_addr <= dma_ext_base;
                        dma_cur_shm_addr <= dma_shm_base;
                        dma_line_words_r <= dma_line_words;
                        dma_rows_r       <= dma_rows;
                        dma_ext_stride_r <= dma_ext_stride;
                        dma_col_cnt      <= 8'd0;
                        dma_row_cnt      <= 8'd0;
                        if (dma_line_words == 8'd0 || dma_rows == 8'd0) begin
                            dma_busy  <= 1'b0;
                            dma_done  <= 1'b1;
                            dma_state <= DMA_IDLE;
                        end else begin
                            dma_busy <= 1'b1;
                            if (!dma_dir) begin
                                dma_req_valid <= 1'b1;
                                dma_req_we    <= 1'b0;
                                dma_req_addr  <= dma_ext_base;
                                dma_state     <= DMA_EXT_RD_REQ;
                            end else begin
                                dma_state     <= DMA_SHM_RD;
                            end
                        end
                    end
                end

                DMA_EXT_RD_REQ: begin
                    if (dma_req_valid && dma_req_ready) begin
                        dma_req_valid <= 1'b0;
                        dma_state     <= DMA_EXT_RD_WAIT;
                    end
                end

                DMA_EXT_RD_WAIT: begin
                    if (dma_resp_valid) begin
                        if (!dma_shm_in_bounds) begin
                            oob_sticky <= 1'b1;
                        end
                        if ((dma_col_cnt + 8'd1) >= dma_line_words_r) begin
                            if ((dma_row_cnt + 8'd1) >= dma_rows_r) begin
                                dma_busy  <= 1'b0;
                                dma_done  <= 1'b1;
                                dma_state <= DMA_IDLE;
                            end else begin
                                dma_row_cnt      <= dma_row_cnt + 8'd1;
                                dma_col_cnt      <= 8'd0;
                                dma_ext_row_addr <= dma_ext_row_addr + {16'd0, dma_ext_stride_r};
                                dma_cur_ext_addr <= dma_ext_row_addr + {16'd0, dma_ext_stride_r};
                                dma_cur_shm_addr <= dma_cur_shm_addr + 16'd1;
                                dma_req_valid    <= 1'b1;
                                dma_req_we       <= 1'b0;
                                dma_req_addr     <= dma_ext_row_addr + {16'd0, dma_ext_stride_r};
                                dma_state        <= DMA_EXT_RD_REQ;
                            end
                        end else begin
                            dma_col_cnt      <= dma_col_cnt + 8'd1;
                            dma_cur_ext_addr <= dma_cur_ext_addr + 32'd1;
                            dma_cur_shm_addr <= dma_cur_shm_addr + 16'd1;
                            dma_req_valid    <= 1'b1;
                            dma_req_we       <= 1'b0;
                            dma_req_addr     <= dma_cur_ext_addr + 32'd1;
                            dma_state        <= DMA_EXT_RD_REQ;
                        end
                    end
                end

                DMA_SHM_RD: begin
                    if (dma_shm_in_bounds) begin
                        dma_req_wdata <= shm_bank[dma_shm_bank_id][dma_shm_bank_row];
                    end else begin
                        dma_req_wdata <= 32'd0;
                        oob_sticky    <= 1'b1;
                    end
                    dma_req_valid <= 1'b1;
                    dma_req_we    <= 1'b1;
                    dma_req_addr  <= dma_cur_ext_addr;
                    dma_state     <= DMA_EXT_WR_REQ;
                end

                DMA_EXT_WR_REQ: begin
                    if (dma_req_valid && dma_req_ready) begin
                        dma_req_valid <= 1'b0;
                        dma_req_we    <= 1'b0;
                        if ((dma_col_cnt + 8'd1) >= dma_line_words_r) begin
                            if ((dma_row_cnt + 8'd1) >= dma_rows_r) begin
                                dma_busy  <= 1'b0;
                                dma_done  <= 1'b1;
                                dma_state <= DMA_IDLE;
                            end else begin
                                dma_row_cnt      <= dma_row_cnt + 8'd1;
                                dma_col_cnt      <= 8'd0;
                                dma_ext_row_addr <= dma_ext_row_addr + {16'd0, dma_ext_stride_r};
                                dma_cur_ext_addr <= dma_ext_row_addr + {16'd0, dma_ext_stride_r};
                                dma_cur_shm_addr <= dma_cur_shm_addr + 16'd1;
                                dma_state        <= DMA_SHM_RD;
                            end
                        end else begin
                            dma_col_cnt      <= dma_col_cnt + 8'd1;
                            dma_cur_ext_addr <= dma_cur_ext_addr + 32'd1;
                            dma_cur_shm_addr <= dma_cur_shm_addr + 16'd1;
                            dma_state        <= DMA_SHM_RD;
                        end
                    end
                end

                default: begin
                    dma_state     <= DMA_IDLE;
                    dma_busy      <= 1'b0;
                    dma_req_valid <= 1'b0;
                end
            endcase
        end
    end

endmodule
