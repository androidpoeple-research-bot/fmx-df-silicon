`timescale 1ns/1ps
// FMX-DF CPU Family v2 — Slot-0 Serialized Zcmp (cm.push / cm.pop / cm.popret / cm.popretz) FSM
// Strict Verilog-2005 (zero SystemVerilog constructs)
module fmx_v2_zcmp_fsm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start_valid, // 1 when Slot 0 decodes cm.push/cm.pop/cm.popret/cm.popretz
    input  wire [15:0] zcmp_inst,   // Raw 16-bit Zcmp instruction
    input  wire [31:0] zcmp_pc,     // Anchored PC for restartable mepc
    input  wire [31:0] sp_in,       // Current x2 (sp)
    input  wire        mem_ack,     // Current micro-op memory transfer completed without fault
    input  wire        fault_or_irq,// Fault or interrupt aborts sequence cleanly WITHOUT committing sp
    output wire        active,      // 1 while FSM owns Slot 0 (blocks Slot 1)
    output wire        uop_mem_en,
    output wire        uop_mem_we,  // 1=store (cm.push), 0=load (cm.pop*)
    output wire [31:0] uop_mem_addr,
    output wire [4:0]  uop_reg_idx, // Register index to store/load (x1=ra, x8..x9, x18..x27)
    output wire        sp_commit_en,// Asserted ONLY on terminal micro-op when !fault_or_irq
    output wire [31:0] sp_commit_val,
    output wire        a0_zero_en,  // Asserted on terminal micro-op for cm.popretz
    output wire        ras_pop_ok,  // Asserted ONLY on terminal micro-op of cm.popret/popretz after ra load fault-free
    output wire        done
);

    localparam ST_IDLE = 1'b0;
    localparam ST_RUN  = 1'b1;

    reg        state_q;
    reg [31:0] pc_q;
    reg [31:0] sp_base_q;
    reg        is_push_q;
    reg        is_popret_q;
    reg        is_popretz_q;
    reg [3:0]  total_regs_q; // 1..12 registers
    reg [5:0]  sp_adj_q;     // 16, 32, or 48 bytes (16B aligned)
    reg [3:0]  idx_q;        // Current micro-op register index (0 .. total_regs_q-1)

    // Decode incoming instruction (locked 16'b1011_1000_xxxx_xx10 encoding)
    wire [1:0] dec_subop  = zcmp_inst[7:6]; // 00:push, 01:pop, 10:popret, 11:popretz
    wire [3:0] dec_rlist  = zcmp_inst[5:2];
    wire [3:0] dec_nregs  = (dec_rlist < 4'd4) ? 4'd1 : (dec_rlist - 4'd3); // 1..12
    wire [5:0] dec_sp_adj = (dec_nregs <= 4'd4) ? 6'd16 :
                            (dec_nregs <= 4'd8) ? 6'd32 : 6'd48;

    // Register index mapping for current micro-op step
    reg [4:0] reg_idx_r;
    always @(*) begin
        case (idx_q)
            4'd0:  reg_idx_r = 5'd1;  // ra (x1)
            4'd1:  reg_idx_r = 5'd8;  // s0 (x8)
            4'd2:  reg_idx_r = 5'd9;  // s1 (x9)
            4'd3:  reg_idx_r = 5'd18; // s2 (x18)
            4'd4:  reg_idx_r = 5'd19; // s3 (x19)
            4'd5:  reg_idx_r = 5'd20; // s4 (x20)
            4'd6:  reg_idx_r = 5'd21; // s5 (x21)
            4'd7:  reg_idx_r = 5'd22; // s6 (x22)
            4'd8:  reg_idx_r = 5'd23; // s7 (x23)
            4'd9:  reg_idx_r = 5'd24; // s8 (x24)
            4'd10: reg_idx_r = 5'd25; // s9 (x25)
            4'd11: reg_idx_r = 5'd26; // s10 (x26)
            default: reg_idx_r = 5'd27; // s11 (x27)
        endcase
    end

    // Symmetric memory address generation:
    //   cm.push: stores ra at sp_base - 4, s0 at sp_base - 8, ...
    //   cm.pop*: loads ra from (sp_base + sp_adj) - 4, s0 from (sp_base + sp_adj) - 8, ...
    wire [31:0] frame_top  = is_push_q ? sp_base_q : (sp_base_q + {26'd0, sp_adj_q});
    wire [31:0] byte_off   = {26'd0, idx_q, 2'b00} + 32'd4;
    wire [31:0] mem_addr_w = frame_top - byte_off;

    wire is_last_uop       = ((idx_q + 4'd1) == total_regs_q);
    wire terminal_ok       = (state_q == ST_RUN) && mem_ack && !fault_or_irq && is_last_uop;

    assign active        = (state_q == ST_RUN);
    assign uop_mem_en    = (state_q == ST_RUN) && !fault_or_irq;
    assign uop_mem_we    = is_push_q;
    assign uop_mem_addr  = mem_addr_w;
    assign uop_reg_idx   = reg_idx_r;

    assign sp_commit_en  = terminal_ok;
    assign sp_commit_val = is_push_q ? (sp_base_q - {26'd0, sp_adj_q})
                                     : (sp_base_q + {26'd0, sp_adj_q});
    assign a0_zero_en    = terminal_ok && is_popretz_q;
    assign ras_pop_ok    = terminal_ok && (is_popret_q || is_popretz_q);
    assign done          = terminal_ok;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_q      <= ST_IDLE;
            pc_q         <= 32'd0;
            sp_base_q    <= 32'd0;
            is_push_q    <= 1'b0;
            is_popret_q  <= 1'b0;
            is_popretz_q <= 1'b0;
            total_regs_q <= 4'd1;
            sp_adj_q     <= 6'd16;
            idx_q        <= 4'd0;
        end else begin
            case (state_q)
                ST_IDLE: begin
                    if (start_valid && !fault_or_irq) begin
                        state_q      <= ST_RUN;
                        pc_q         <= zcmp_pc; // Restartable mepc anchor
                        sp_base_q    <= sp_in;
                        is_push_q    <= (dec_subop == 2'b00);
                        is_popret_q  <= (dec_subop == 2'b10);
                        is_popretz_q <= (dec_subop == 2'b11);
                        total_regs_q <= dec_nregs;
                        sp_adj_q     <= dec_sp_adj;
                        idx_q        <= 4'd0;
                    end
                end

                ST_RUN: begin
                    if (fault_or_irq) begin
                        // Abort cleanly WITHOUT committing sp; pc_q stays anchored
                        state_q <= ST_IDLE;
                        idx_q   <= 4'd0;
                    end else if (mem_ack) begin
                        if (is_last_uop) begin
                            state_q <= ST_IDLE;
                            idx_q   <= 4'd0;
                        end else begin
                            idx_q <= idx_q + 4'd1;
                        end
                    end
                end

                default: begin
                    state_q <= ST_IDLE;
                end
            endcase
        end
    end

endmodule
