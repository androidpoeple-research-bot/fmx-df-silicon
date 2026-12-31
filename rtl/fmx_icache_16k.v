// FMX-Ultra 16KB Direct-Mapped Instruction Cache (Strict Verilog-2005)
// Geometry: 256 lines x 64B (16 x 32-bit words) = 16KB data array
// Addressing (32-bit byte PC):
//   [1:0]   : byte offset (ignored; word-aligned)
//   [5:2]   : word offset within 64B line (0..15)
//   [13:6]  : line index (0..255)
//   [31:14] : tag (18 bits)
// Features:
//   - Clean synchronous SRAM array style for straightforward macro replacement
//   - Dual-issue fetch aligned to 8-byte boundaries (fetch_inst0/fetch_inst1)
//   - branch_flush + branch_pc redirect (aborts stale in-flight refill)
//   - 128-bit / 4-beat 64B burst refill interface on miss

module fmx_icache_16k (
    input  wire         clk,
    input  wire         rst_n,
    // Boot / Redirect Control
    input  wire [31:0]  boot_pc,
    input  wire         branch_flush,
    input  wire [31:0]  branch_pc,
    // Dual-Issue Fetch Interface to fmx_ultra
    input  wire         fetch_ready,
    output wire         fetch_valid0,
    output wire [31:0]  fetch_inst0,
    output wire         fetch_pred0,
    output wire         fetch_valid1,
    output wire [31:0]  fetch_inst1,
    // 128-bit / 4-beat Burst Refill Bus
    output reg          imem_req_valid,
    input  wire         imem_req_ready,
    output reg  [31:0]  imem_req_addr,
    input  wire         imem_resp_valid,
    input  wire [127:0] imem_resp_data,
    input  wire         imem_resp_last,
    // Telemetry
    output reg  [31:0]  icache_hit_cnt,
    output reg  [31:0]  icache_miss_cnt
);
    localparam ST_IDLE    = 2'd0;
    localparam ST_REQ     = 2'd1;
    localparam ST_REFILL  = 2'd2;

    // Synchronous SRAM-style arrays (macro-replacement friendly)
    reg [511:0] data_sram [0:255];
    reg [17:0]  tag_sram  [0:255];
    reg         valid_arr [0:255];

    // Registered fetch PC (kept 8-byte aligned for dual fetch)
    reg [31:0]  pc_reg;
    reg [1:0]   state;
    reg [17:0]  miss_tag;
    reg [7:0]   miss_idx;
    reg [1:0]   refill_beat;
    reg [511:0] refill_buf;
    reg         refill_discard;

    // Synchronous read pipeline output registers (1-cycle SRAM view)
    reg [511:0] rd_line_q;
    reg [17:0]  rd_tag_q;
    reg         rd_valid_q;
    reg [31:0]  rd_pc_q;
    reg         rd_en_q;

    // Current lookup decomposition
    wire [17:0] lookup_tag  = pc_reg[31:14];
    wire [7:0]  lookup_idx  = pc_reg[13:6];

    // Registered hit evaluation
    wire [17:0] q_tag       = rd_pc_q[31:14];
    wire [3:0]  q_word_idx  = rd_pc_q[5:2];
    wire [2:0]  q_pair_idx  = rd_pc_q[5:3]; // 8-byte aligned pair index (0..7)
    wire        q_pc_match  = (rd_pc_q[31:3] == pc_reg[31:3]);
    wire        cache_hit   = rd_en_q && q_pc_match && rd_valid_q && (rd_tag_q == q_tag)
                              && (state == ST_IDLE) && !branch_flush;

    // Extract 8-byte aligned instruction pair from 512-bit cache line
    reg [31:0] inst0_mux;
    reg [31:0] inst1_mux;
    always @(*) begin
        case (q_pair_idx)
            3'd0: begin inst0_mux = rd_line_q[ 31:  0]; inst1_mux = rd_line_q[ 63: 32]; end
            3'd1: begin inst0_mux = rd_line_q[ 95: 64]; inst1_mux = rd_line_q[127: 96]; end
            3'd2: begin inst0_mux = rd_line_q[159:128]; inst1_mux = rd_line_q[191:160]; end
            3'd3: begin inst0_mux = rd_line_q[223:192]; inst1_mux = rd_line_q[255:224]; end
            3'd4: begin inst0_mux = rd_line_q[287:256]; inst1_mux = rd_line_q[319:288]; end
            3'd5: begin inst0_mux = rd_line_q[351:320]; inst1_mux = rd_line_q[383:352]; end
            3'd6: begin inst0_mux = rd_line_q[415:384]; inst1_mux = rd_line_q[447:416]; end
            3'd7: begin inst0_mux = rd_line_q[479:448]; inst1_mux = rd_line_q[511:480]; end
            default: begin inst0_mux = 32'd0; inst1_mux = 32'd0; end
        endcase
    end

    // Note: if pc_reg happens to be unaligned (+4), expose only inst0 at q_word_idx
    wire is_aligned8 = (q_word_idx[0] == 1'b0);

    assign fetch_valid0 = cache_hit;
    assign fetch_inst0  = is_aligned8 ? inst0_mux : inst1_mux;
    assign fetch_pred0  = 1'b0; // Default static not-taken; external BHT can override
    assign fetch_valid1 = cache_hit && is_aligned8;
    assign fetch_inst1  = inst1_mux;

    // Next-PC on hit
    wire [31:0] next_pc_hit = is_aligned8 ? (pc_reg + 32'd8) : (pc_reg + 32'd4);

    // Full 512-bit line assembled on the final beat
    reg [511:0] refill_line_final;
    always @(*) begin
        refill_line_final = refill_buf;
        case (refill_beat)
            2'd0: refill_line_final[127:  0] = imem_resp_data;
            2'd1: refill_line_final[255:128] = imem_resp_data;
            2'd2: refill_line_final[383:256] = imem_resp_data;
            2'd3: refill_line_final[511:384] = imem_resp_data;
            default: refill_line_final = refill_buf;
        endcase
    end

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc_reg          <= boot_pc;
            state           <= ST_IDLE;
            miss_tag        <= 18'd0;
            miss_idx        <= 8'd0;
            refill_beat     <= 2'd0;
            refill_buf      <= 512'd0;
            refill_discard  <= 1'b0;
            imem_req_valid  <= 1'b0;
            imem_req_addr   <= 32'd0;
            rd_line_q       <= 512'd0;
            rd_tag_q        <= 18'd0;
            rd_valid_q      <= 1'b0;
            rd_pc_q         <= 32'd0;
            rd_en_q         <= 1'b0;
            icache_hit_cnt  <= 32'd0;
            icache_miss_cnt <= 32'd0;
            for (i = 0; i < 256; i = i + 1) begin
                valid_arr[i] <= 1'b0;
                tag_sram[i]  <= 18'd0;
            end
        end else begin
            // Synchronous SRAM read port (samples current lookup_idx)
            rd_line_q  <= data_sram[lookup_idx];
            rd_tag_q   <= tag_sram[lookup_idx];
            rd_valid_q <= valid_arr[lookup_idx];
            rd_pc_q    <= pc_reg;
            rd_en_q    <= 1'b1;

            // Handle branch redirect at highest priority
            if (branch_flush) begin
                pc_reg  <= {branch_pc[31:3], 3'b000};
                rd_en_q <= 1'b0;
                if (state == ST_REQ) begin
                    if (imem_req_valid && !imem_req_ready) begin
                        // Request not yet accepted by bus: cancel cleanly
                        imem_req_valid <= 1'b0;
                        state          <= ST_IDLE;
                        refill_discard <= 1'b0;
                    end else if (imem_req_valid && imem_req_ready) begin
                        // Already accepted: drain beats and discard
                        imem_req_valid <= 1'b0;
                        state          <= ST_REFILL;
                        refill_discard <= 1'b1;
                        refill_beat    <= 2'd0;
                    end
                end else if (state == ST_REFILL) begin
                    // Drain remaining beats without installing into wrong path
                    refill_discard <= 1'b1;
                end
            end else begin
                case (state)
                    ST_IDLE: begin
                        if (cache_hit) begin
                            if (fetch_ready) begin
                                pc_reg         <= next_pc_hit;
                                icache_hit_cnt <= icache_hit_cnt + 32'd1;
                                rd_en_q        <= 1'b0;
                            end
                        end else if (rd_en_q && q_pc_match) begin
                            // Cache miss detected
                            state           <= ST_REQ;
                            miss_tag        <= lookup_tag;
                            miss_idx        <= lookup_idx;
                            imem_req_valid  <= 1'b1;
                            imem_req_addr   <= {lookup_tag, lookup_idx, 6'b000000};
                            refill_beat     <= 2'd0;
                            refill_buf      <= 512'd0;
                            refill_discard  <= 1'b0;
                            icache_miss_cnt <= icache_miss_cnt + 32'd1;
                            rd_en_q         <= 1'b0;
                        end
                    end

                    ST_REQ: begin
                        if (imem_req_valid && imem_req_ready) begin
                            imem_req_valid <= 1'b0;
                            state          <= ST_REFILL;
                        end
                    end

                    ST_REFILL: begin
                        if (imem_resp_valid) begin
                            refill_buf <= refill_line_final;
                            if (imem_resp_last || (refill_beat == 2'd3)) begin
                                // Commit line if not discarded by branch_flush
                                if (!refill_discard) begin
                                    data_sram[miss_idx] <= refill_line_final;
                                    tag_sram[miss_idx]  <= miss_tag;
                                    valid_arr[miss_idx] <= 1'b1;
                                end
                                state          <= ST_IDLE;
                                refill_beat    <= 2'd0;
                                refill_discard <= 1'b0;
                                rd_en_q        <= 1'b0;
                            end else begin
                                refill_beat <= refill_beat + 2'd1;
                            end
                        end
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end
endmodule
