`timescale 1ns/1ps

// FMX-G216: 16-Lane SIMT Compute/Shader GPU Core (Strict Verilog-2005)
// Features:
//   - 16 parallel 32-bit SIMT lanes
//   - ALU ops: VADD, VSUB, VMUL, VMAC (FMA), VMIN, VMAX, VSHL, VSHR,
//              VAND, VOR, VXOR, VSETLT (predicate), VLERP (Q0.8 fixed-point lerp)
//   - 4-deep SIMT divergence / predication stack (SIMT_PUSH_MASK, SIMT_ELSE, SIMT_POP)
//   - Shared local SRAM backed by OpenRAM-compatible fmx_sram_1rw_256x32 macro
//   - Cap-NoC DMA master with atomic epoch[15:0] + cap_id[3:0]
//   - MMIO control/status slave + internal 64-word micro-instruction program RAM

module fmx_g216_gpu #(
    parameter LANES      = 16,
    parameter DATA_W     = 32,
    parameter REG_COUNT  = 16,
    parameter IMEM_DEPTH = 64,
    parameter STACK_DEPTH = 4
) (
    input  wire        clk,
    input  wire        rst_n,

    // MMIO control/status slave
    input  wire        mmio_valid,
    input  wire        mmio_we,
    input  wire [11:0] mmio_addr,
    input  wire [31:0] mmio_wdata,
    output reg  [31:0] mmio_rdata,
    output wire        mmio_ready,

    // Cap-NoC DMA master (word-addressed) with atomic epoch + cap_id
    output reg         noc_req_valid,
    input  wire        noc_req_ready,
    output reg         noc_req_we,
    output reg  [31:0] noc_req_addr,
    output reg  [31:0] noc_req_wdata,
    output reg  [15:0] noc_req_epoch,
    output reg  [3:0]  noc_req_cap_id,
    input  wire        noc_resp_valid,
    input  wire [31:0] noc_resp_rdata,
    input  wire        noc_resp_err,

    // Status outputs
    output reg         busy,
    output reg         done,
    output reg         cap_fault_sticky
);

    // -------------------------------------------------------------------------
    // Instruction encoding:
    //   {opcode[31:27], vd[26:23], vs1[22:19], vs2[18:15], imm15[14:0]}
    // -------------------------------------------------------------------------
    localparam [4:0] OP_VNOP           = 5'h00;
    localparam [4:0] OP_VADD           = 5'h01;
    localparam [4:0] OP_VSUB           = 5'h02;
    localparam [4:0] OP_VMUL           = 5'h03;
    localparam [4:0] OP_VMAC           = 5'h04;
    localparam [4:0] OP_VMIN           = 5'h05;
    localparam [4:0] OP_VMAX           = 5'h06;
    localparam [4:0] OP_VSHL           = 5'h07;
    localparam [4:0] OP_VSHR           = 5'h08;
    localparam [4:0] OP_VAND           = 5'h09;
    localparam [4:0] OP_VOR            = 5'h0A;
    localparam [4:0] OP_VXOR           = 5'h0B;
    localparam [4:0] OP_VSETLT         = 5'h0C;
    localparam [4:0] OP_VLERP          = 5'h0D;
    localparam [4:0] OP_SIMT_PUSH_MASK = 5'h10;
    localparam [4:0] OP_SIMT_ELSE      = 5'h11;
    localparam [4:0] OP_SIMT_POP       = 5'h12;
    localparam [4:0] OP_VLD_SHM        = 5'h14;
    localparam [4:0] OP_VST_SHM        = 5'h15;
    localparam [4:0] OP_VHALT          = 5'h1F;

    // -------------------------------------------------------------------------
    // Core FSM states
    // -------------------------------------------------------------------------
    localparam [2:0] ST_IDLE        = 3'd0;
    localparam [2:0] ST_EXEC        = 3'd1;
    localparam [2:0] ST_VLD_REQ     = 3'd2;
    localparam [2:0] ST_VLD_WAIT    = 3'd3;
    localparam [2:0] ST_VST_RUN     = 3'd4;

    // -------------------------------------------------------------------------
    // Cap-NoC DMA FSM states
    // -------------------------------------------------------------------------
    localparam [2:0] DMA_IDLE       = 3'd0;
    localparam [2:0] DMA_RD_REQ     = 3'd1;
    localparam [2:0] DMA_RD_WAIT    = 3'd2;
    localparam [2:0] DMA_WR_SHM_RD  = 3'd3;
    localparam [2:0] DMA_WR_SHM_WAIT = 3'd4;
    localparam [2:0] DMA_WR_REQ     = 3'd5;

    // -------------------------------------------------------------------------
    // Helper function: Q0.8 fixed-point linear interpolation
    //   result = a + (((b - a) * t) >>> 8), where t in [0..255]
    // -------------------------------------------------------------------------
    function [31:0] fn_vlerp_q8;
        input [31:0] a;
        input [31:0] b;
        input [7:0]  t;
        reg signed [32:0] diff;
        reg signed [41:0] prod;
        reg signed [41:0] scaled;
        begin
            diff   = $signed({b[31], b}) - $signed({a[31], a});
            prod   = diff * $signed({1'b0, t});
            scaled = prod >>> 8;
            fn_vlerp_q8 = a + scaled[31:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Internal 64-word micro-instruction program RAM
    // -------------------------------------------------------------------------
    reg [31:0] imem [0:IMEM_DEPTH-1];

    // -------------------------------------------------------------------------
    // 16-lane Vector Register File (REG_COUNT x 16 x 32-bit)
    // -------------------------------------------------------------------------
    reg [DATA_W-1:0] vrf [0:REG_COUNT-1][0:LANES-1];

    // -------------------------------------------------------------------------
    // Control / SIMT stack / DMA configuration state
    // -------------------------------------------------------------------------
    reg [2:0]        core_state;
    reg [5:0]        pc;
    reg [LANES-1:0]  exec_mask;
    reg [LANES-1:0]  pred_mask;
    reg [LANES-1:0]  mask_stack [0:STACK_DEPTH-1];
    reg [LANES-1:0]  else_stack [0:STACK_DEPTH-1];
    reg [2:0]        stack_ptr;

    reg [3:0]        mem_lane_idx;
    reg [3:0]        mem_reg_idx;
    reg [7:0]        mem_base_addr;

    reg [15:0]       cfg_epoch;
    reg [3:0]        cfg_cap_id;
    reg [31:0]       dma_ext_base;
    reg [7:0]        dma_shm_base;
    reg [7:0]        dma_len;

    reg [2:0]        dma_state;
    reg              dma_busy;
    reg              dma_dir;
    reg [31:0]       dma_cur_ext;
    reg [7:0]        dma_cur_shm;
    reg [7:0]        dma_rem;

    reg [7:0]        host_shm_addr;
    reg              host_shm_rd_pending;
    reg              host_shm_rd_wait;
    reg              host_shm_wr_pending;
    reg [31:0]       host_shm_wdata;
    reg [31:0]       host_shm_rdata;

    reg [31:0]       perf_cycles;
    reg [31:0]       perf_ops;

    reg              start_pulse;
    reg              dma_start_pulse;

    // -------------------------------------------------------------------------
    // Instruction decode
    // -------------------------------------------------------------------------
    wire [31:0] cur_instr = imem[pc];
    wire [4:0]  dec_op    = cur_instr[31:27];
    wire [3:0]  dec_vd    = cur_instr[26:23];
    wire [3:0]  dec_vs1   = cur_instr[22:19];
    wire [3:0]  dec_vs2   = cur_instr[18:15];
    wire [14:0] dec_imm15 = cur_instr[14:0];

    // -------------------------------------------------------------------------
    // Shared Local SRAM (1 KiB fmx_sram_1rw_256x32 OpenRAM macro)
    // -------------------------------------------------------------------------
    reg         shm_ce;
    reg         shm_we;
    reg  [3:0]  shm_wmask;
    reg  [7:0]  shm_addr;
    reg  [31:0] shm_wdata;
    wire [31:0] shm_rdata;

    fmx_sram_1rw_256x32 u_shm_sram (
        .clk   (clk),
        .ce    (shm_ce),
        .we    (shm_we),
        .wmask (shm_wmask),
        .addr  (shm_addr),
        .wdata (shm_wdata),
        .rdata (shm_rdata)
    );

    // -------------------------------------------------------------------------
    // Single-port SRAM arbitration (Core > DMA > Host MMIO)
    // -------------------------------------------------------------------------
    always @(*) begin
        shm_ce    = 1'b0;
        shm_we    = 1'b0;
        shm_wmask = 4'hF;
        shm_addr  = 8'd0;
        shm_wdata = 32'd0;

        if (core_state == ST_VLD_REQ) begin
            shm_ce   = 1'b1;
            shm_we   = 1'b0;
            shm_addr = mem_base_addr + {4'd0, mem_lane_idx};
        end else if (core_state == ST_VST_RUN) begin
            if (exec_mask[mem_lane_idx]) begin
                shm_ce    = 1'b1;
                shm_we    = 1'b1;
                shm_wmask = 4'hF;
                shm_addr  = mem_base_addr + {4'd0, mem_lane_idx};
                shm_wdata = vrf[mem_reg_idx][mem_lane_idx];
            end
        end else if (dma_state == DMA_RD_WAIT && noc_resp_valid && !noc_resp_err) begin
            shm_ce    = 1'b1;
            shm_we    = 1'b1;
            shm_wmask = 4'hF;
            shm_addr  = dma_cur_shm;
            shm_wdata = noc_resp_rdata;
        end else if (dma_state == DMA_WR_SHM_RD) begin
            shm_ce   = 1'b1;
            shm_we   = 1'b0;
            shm_addr = dma_cur_shm;
        end else if (host_shm_wr_pending) begin
            shm_ce    = 1'b1;
            shm_we    = 1'b1;
            shm_wmask = 4'hF;
            shm_addr  = host_shm_addr;
            shm_wdata = host_shm_wdata;
        end else if (host_shm_rd_pending) begin
            shm_ce   = 1'b1;
            shm_we   = 1'b0;
            shm_addr = host_shm_addr;
        end
    end

    // MMIO ready immediately (single-cycle register interface)
    assign mmio_ready = 1'b1;

    // -------------------------------------------------------------------------
    // Combinational 16-lane ALU outputs
    // -------------------------------------------------------------------------
    reg [DATA_W-1:0] alu_res [0:LANES-1];
    reg [LANES-1:0]  alu_pred_next;
    integer l;
    reg [31:0] s1, s2, vd_cur;

    always @(*) begin
        alu_pred_next = pred_mask;
        for (l = 0; l < LANES; l = l + 1) begin
            s1     = vrf[dec_vs1][l];
            s2     = vrf[dec_vs2][l];
            vd_cur = vrf[dec_vd][l];
            case (dec_op)
                OP_VADD:  alu_res[l] = s1 + s2;
                OP_VSUB:  alu_res[l] = s1 - s2;
                OP_VMUL:  alu_res[l] = s1 * s2;
                OP_VMAC:  alu_res[l] = vd_cur + (s1 * s2);
                OP_VMIN:  alu_res[l] = ($signed(s1) < $signed(s2)) ? s1 : s2;
                OP_VMAX:  alu_res[l] = ($signed(s1) > $signed(s2)) ? s1 : s2;
                OP_VSHL:  alu_res[l] = s1 << s2[4:0];
                OP_VSHR:  alu_res[l] = s1 >> s2[4:0];
                OP_VAND:  alu_res[l] = s1 & s2;
                OP_VOR:   alu_res[l] = s1 | s2;
                OP_VXOR:  alu_res[l] = s1 ^ s2;
                OP_VLERP: alu_res[l] = fn_vlerp_q8(s1, s2, dec_imm15[7:0]);
                default:  alu_res[l] = vd_cur;
            endcase
            if (dec_op == OP_VSETLT && exec_mask[l]) begin
                alu_pred_next[l] = ($signed(s1) < $signed(s2));
            end
        end
    end

    // -------------------------------------------------------------------------
    // MMIO read mux
    // -------------------------------------------------------------------------
    always @(*) begin
        mmio_rdata = 32'd0;
        if (mmio_valid && !mmio_we) begin
            if (mmio_addr[11:8] == 4'h1) begin
                mmio_rdata = imem[mmio_addr[7:2]];
            end else begin
                case (mmio_addr[7:0])
                    8'h00: mmio_rdata = {28'd0, cap_fault_sticky, dma_busy, done, busy};
                    8'h04: mmio_rdata = {12'd0, stack_ptr, 1'b0, exec_mask};
                    8'h08: mmio_rdata = {16'd0, pred_mask};
                    8'h0C: mmio_rdata = {12'd0, cfg_cap_id, cfg_epoch};
                    8'h10: mmio_rdata = dma_ext_base;
                    8'h14: mmio_rdata = {16'd0, dma_len, dma_shm_base};
                    8'h18: mmio_rdata = perf_cycles;
                    8'h1C: mmio_rdata = perf_ops;
                    8'h20: mmio_rdata = {24'd0, host_shm_addr};
                    8'h24: mmio_rdata = host_shm_rdata;
                    default: mmio_rdata = 32'd0;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Sequential control, execution, SIMT stack, DMA & MMIO writes
    // -------------------------------------------------------------------------
    integer r_i;
    integer l_i;
    integer s_i;
    reg [7:0] active_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            core_state          <= ST_IDLE;
            pc                  <= 6'd0;
            exec_mask           <= {LANES{1'b1}};
            pred_mask           <= {LANES{1'b0}};
            stack_ptr           <= 3'd0;
            mem_lane_idx        <= 4'd0;
            mem_reg_idx         <= 4'd0;
            mem_base_addr       <= 8'd0;
            cfg_epoch           <= 16'd0;
            cfg_cap_id          <= 4'd0;
            dma_ext_base        <= 32'd0;
            dma_shm_base        <= 8'd0;
            dma_len             <= 8'd0;
            dma_state           <= DMA_IDLE;
            dma_busy            <= 1'b0;
            dma_dir             <= 1'b0;
            dma_cur_ext         <= 32'd0;
            dma_cur_shm         <= 8'd0;
            dma_rem             <= 8'd0;
            host_shm_addr       <= 8'd0;
            host_shm_rd_pending <= 1'b0;
            host_shm_wr_pending <= 1'b0;
            host_shm_wdata      <= 32'd0;
            host_shm_rdata      <= 32'd0;
            perf_cycles         <= 32'd0;
            perf_ops            <= 32'd0;
            start_pulse         <= 1'b0;
            dma_start_pulse     <= 1'b0;
            busy                <= 1'b0;
            done                <= 1'b0;
            cap_fault_sticky    <= 1'b0;
            noc_req_valid       <= 1'b0;
            noc_req_we          <= 1'b0;
            noc_req_addr        <= 32'd0;
            noc_req_wdata       <= 32'd0;
            noc_req_epoch       <= 16'd0;
            noc_req_cap_id      <= 4'd0;

            for (s_i = 0; s_i < STACK_DEPTH; s_i = s_i + 1) begin
                mask_stack[s_i] <= {LANES{1'b0}};
                else_stack[s_i] <= {LANES{1'b0}};
            end
            for (r_i = 0; r_i < REG_COUNT; r_i = r_i + 1) begin
                for (l_i = 0; l_i < LANES; l_i = l_i + 1) begin
                    vrf[r_i][l_i] <= {DATA_W{1'b0}};
                end
            end
        end else begin
            start_pulse     <= 1'b0;
            dma_start_pulse <= 1'b0;

            // Clear host SRAM request flags once serviced (lowest priority)
            if (host_shm_wr_pending && (core_state != ST_VLD_REQ) &&
                (core_state != ST_VST_RUN) &&
                !(dma_state == DMA_RD_WAIT && noc_resp_valid && !noc_resp_err) &&
                (dma_state != DMA_WR_SHM_RD)) begin
                host_shm_wr_pending <= 1'b0;
                host_shm_addr       <= host_shm_addr + 8'd1;
            end
            if (host_shm_rd_wait) begin
                host_shm_rd_wait <= 1'b0;
                host_shm_rdata   <= shm_rdata;
                host_shm_addr    <= host_shm_addr + 8'd1;
            end else if (host_shm_rd_pending && (core_state != ST_VLD_REQ) &&
                (core_state != ST_VST_RUN) &&
                !(dma_state == DMA_RD_WAIT && noc_resp_valid && !noc_resp_err) &&
                (dma_state != DMA_WR_SHM_RD)) begin
                host_shm_rd_pending <= 1'b0;
                host_shm_rd_wait    <= 1'b1;
            end

            // MMIO writes
            if (mmio_valid && mmio_we) begin
                if (mmio_addr[11:8] == 4'h1) begin
                    imem[mmio_addr[7:2]] <= mmio_wdata;
                end else begin
                    case (mmio_addr[7:0])
                        8'h00: begin
                            if (mmio_wdata[0]) start_pulse     <= 1'b1;
                            if (mmio_wdata[1]) dma_start_pulse <= 1'b1;
                            dma_dir <= mmio_wdata[2];
                            if (mmio_wdata[3]) begin
                                done             <= 1'b0;
                                cap_fault_sticky <= 1'b0;
                            end
                        end
                        8'h0C: begin
                            cfg_epoch  <= mmio_wdata[15:0];
                            cfg_cap_id <= mmio_wdata[19:16];
                        end
                        8'h10: dma_ext_base <= mmio_wdata;
                        8'h14: begin
                            dma_shm_base <= mmio_wdata[7:0];
                            dma_len      <= mmio_wdata[15:8];
                        end
                        8'h20: begin
                            host_shm_addr <= mmio_wdata[7:0];
                        end
                        8'h24: begin
                            host_shm_wdata      <= mmio_wdata;
                            host_shm_wr_pending <= 1'b1;
                        end
                        default: ;
                    endcase
                end
            end

            // Core SIMT execution FSM
            case (core_state)
                ST_IDLE: begin
                    if (start_pulse) begin
                        core_state  <= ST_EXEC;
                        busy        <= 1'b1;
                        done        <= 1'b0;
                        pc          <= 6'd0;
                        exec_mask   <= {LANES{1'b1}};
                        pred_mask   <= {LANES{1'b0}};
                        stack_ptr   <= 3'd0;
                        perf_cycles <= 32'd0;
                        perf_ops    <= 32'd0;
                    end
                end

                ST_EXEC: begin
                    perf_cycles <= perf_cycles + 32'd1;
                    case (dec_op)
                        OP_VNOP: begin
                            pc <= pc + 6'd1;
                        end

                        OP_VADD, OP_VSUB, OP_VMUL, OP_VMAC,
                        OP_VMIN, OP_VMAX, OP_VSHL, OP_VSHR,
                        OP_VAND, OP_VOR,  OP_VXOR, OP_VLERP: begin
                            active_cnt = 8'd0;
                            for (l_i = 0; l_i < LANES; l_i = l_i + 1) begin
                                if (exec_mask[l_i]) begin
                                    vrf[dec_vd][l_i] <= alu_res[l_i];
                                    active_cnt = active_cnt + 8'd1;
                                end
                            end
                            perf_ops <= perf_ops + {24'd0, active_cnt};
                            pc       <= pc + 6'd1;
                        end

                        OP_VSETLT: begin
                            pred_mask <= alu_pred_next;
                            pc        <= pc + 6'd1;
                        end

                        OP_SIMT_PUSH_MASK: begin
                            if (stack_ptr < STACK_DEPTH) begin
                                mask_stack[stack_ptr[1:0]] <= exec_mask;
                                else_stack[stack_ptr[1:0]] <= exec_mask & (~pred_mask);
                                stack_ptr                  <= stack_ptr + 3'd1;
                            end
                            exec_mask <= exec_mask & pred_mask;
                            pc        <= pc + 6'd1;
                        end

                        OP_SIMT_ELSE: begin
                            if (stack_ptr > 3'd0) begin
                                exec_mask <= else_stack[stack_ptr[1:0] - 2'd1];
                            end
                            pc <= pc + 6'd1;
                        end

                        OP_SIMT_POP: begin
                            if (stack_ptr > 3'd0) begin
                                exec_mask <= mask_stack[stack_ptr[1:0] - 2'd1];
                                stack_ptr <= stack_ptr - 3'd1;
                            end
                            pc <= pc + 6'd1;
                        end

                        OP_VLD_SHM: begin
                            mem_lane_idx  <= 4'd0;
                            mem_reg_idx   <= dec_vd;
                            mem_base_addr <= dec_imm15[7:0];
                            core_state    <= ST_VLD_REQ;
                        end

                        OP_VST_SHM: begin
                            mem_lane_idx  <= 4'd0;
                            mem_reg_idx   <= dec_vs1;
                            mem_base_addr <= dec_imm15[7:0];
                            core_state    <= ST_VST_RUN;
                        end

                        OP_VHALT: begin
                            busy       <= 1'b0;
                            done       <= 1'b1;
                            core_state <= ST_IDLE;
                        end

                        default: begin
                            pc <= pc + 6'd1;
                        end
                    endcase
                end

                ST_VLD_REQ: begin
                    perf_cycles <= perf_cycles + 32'd1;
                    core_state  <= ST_VLD_WAIT;
                end

                ST_VLD_WAIT: begin
                    perf_cycles <= perf_cycles + 32'd1;
                    if (exec_mask[mem_lane_idx]) begin
                        vrf[mem_reg_idx][mem_lane_idx] <= shm_rdata;
                    end
                    if (mem_lane_idx == 4'd15) begin
                        pc         <= pc + 6'd1;
                        core_state <= ST_EXEC;
                    end else begin
                        mem_lane_idx <= mem_lane_idx + 4'd1;
                        core_state   <= ST_VLD_REQ;
                    end
                end

                ST_VST_RUN: begin
                    perf_cycles <= perf_cycles + 32'd1;
                    if (mem_lane_idx == 4'd15) begin
                        pc         <= pc + 6'd1;
                        core_state <= ST_EXEC;
                    end else begin
                        mem_lane_idx <= mem_lane_idx + 4'd1;
                    end
                end

                default: core_state <= ST_IDLE;
            endcase

            // Cap-NoC DMA Master FSM (atomic epoch[15:0] + cap_id[3:0])
            case (dma_state)
                DMA_IDLE: begin
                    noc_req_valid <= 1'b0;
                    noc_req_we    <= 1'b0;
                    if (dma_start_pulse && !dma_busy) begin
                        dma_cur_ext    <= dma_ext_base;
                        dma_cur_shm    <= dma_shm_base;
                        dma_rem        <= dma_len;
                        noc_req_epoch  <= cfg_epoch;
                        noc_req_cap_id <= cfg_cap_id;
                        if (dma_len == 8'd0) begin
                            dma_busy  <= 1'b0;
                            dma_state <= DMA_IDLE;
                        end else begin
                            dma_busy <= 1'b1;
                            if (!dma_dir) begin
                                noc_req_valid <= 1'b1;
                                noc_req_we    <= 1'b0;
                                noc_req_addr  <= dma_ext_base;
                                dma_state     <= DMA_RD_REQ;
                            end else begin
                                dma_state     <= DMA_WR_SHM_RD;
                            end
                        end
                    end
                end

                DMA_RD_REQ: begin
                    if (noc_req_valid && noc_req_ready) begin
                        noc_req_valid <= 1'b0;
                        dma_state     <= DMA_RD_WAIT;
                    end
                end

                DMA_RD_WAIT: begin
                    if (noc_resp_valid) begin
                        if (noc_resp_err) begin
                            cap_fault_sticky <= 1'b1;
                            dma_busy         <= 1'b0;
                            dma_state        <= DMA_IDLE;
                        end else if (dma_rem == 8'd1) begin
                            dma_rem   <= 8'd0;
                            dma_busy  <= 1'b0;
                            dma_state <= DMA_IDLE;
                        end else begin
                            dma_rem       <= dma_rem - 8'd1;
                            dma_cur_ext   <= dma_cur_ext + 32'd1;
                            dma_cur_shm   <= dma_cur_shm + 8'd1;
                            noc_req_valid <= 1'b1;
                            noc_req_we    <= 1'b0;
                            noc_req_addr  <= dma_cur_ext + 32'd1;
                            dma_state     <= DMA_RD_REQ;
                        end
                    end
                end

                DMA_WR_SHM_RD: begin
                    // Issue synchronous SRAM read when core is not using SHM
                    if ((core_state != ST_VLD_REQ) && (core_state != ST_VST_RUN)) begin
                        dma_state <= DMA_WR_SHM_WAIT;
                    end
                end

                DMA_WR_SHM_WAIT: begin
                    // Capture 1-cycle synchronous SRAM readback data
                    noc_req_valid <= 1'b1;
                    noc_req_we    <= 1'b1;
                    noc_req_addr  <= dma_cur_ext;
                    noc_req_wdata <= shm_rdata;
                    dma_state     <= DMA_WR_REQ;
                end

                DMA_WR_REQ: begin
                    if (noc_req_valid && noc_req_ready) begin
                        noc_req_valid <= 1'b0;
                        noc_req_we    <= 1'b0;
                        if (noc_resp_err) begin
                            cap_fault_sticky <= 1'b1;
                            dma_busy         <= 1'b0;
                            dma_state        <= DMA_IDLE;
                        end else if (dma_rem == 8'd1) begin
                            dma_rem   <= 8'd0;
                            dma_busy  <= 1'b0;
                            dma_state <= DMA_IDLE;
                        end else begin
                            dma_rem     <= dma_rem - 8'd1;
                            dma_cur_ext <= dma_cur_ext + 32'd1;
                            dma_cur_shm <= dma_cur_shm + 8'd1;
                            dma_state   <= DMA_WR_SHM_RD;
                        end
                    end
                end

                default: dma_state <= DMA_IDLE;
            endcase
        end
    end

endmodule
