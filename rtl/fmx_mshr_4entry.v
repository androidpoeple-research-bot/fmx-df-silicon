// FMX-Ultra 4-Entry MSHR + 4-Entry Store Buffer with Store-to-Load Forwarding (Strict Verilog-2005)
// Features:
//   - Up to 4 concurrent outstanding 64B (16-word) memory misses overlapped via 128-bit/4-beat bus
//   - 4-entry FIFO Store Buffer draining to a 128-bit write bus with 16-bit byte strobes
//   - Store-to-Load Forwarding: newest-to-oldest exact word-address match bypasses pending store data
//     directly back to core without stalling on downstream memory read
//   - Burst-fill coherence overlay: any pending store targeting a returning 64B line overlays its word

module fmx_mshr_4entry (
    input  wire         clk,
    input  wire         rst_n,
    // Core Load Request Interface (matches fmx_ultra bus_req_*)
    input  wire         core_req_valid,
    output wire         core_req_ready,
    input  wire [15:0]  core_req_addr,
    input  wire         core_req_is_dma,
    input  wire [4:0]   core_req_rd,
    input  wire [3:0]   core_req_woff,
    // Core Load Response Interface (matches fmx_ultra bus_resp_*)
    output reg          core_resp_valid,
    output reg          core_resp_is_dma,
    output reg  [15:0]  core_resp_base,
    output reg  [3:0]   core_resp_woff,
    output reg  [4:0]   core_resp_rd,
    output reg  [31:0]  core_resp_w0,  output reg  [31:0]  core_resp_w1,
    output reg  [31:0]  core_resp_w2,  output reg  [31:0]  core_resp_w3,
    output reg  [31:0]  core_resp_w4,  output reg  [31:0]  core_resp_w5,
    output reg  [31:0]  core_resp_w6,  output reg  [31:0]  core_resp_w7,
    output reg  [31:0]  core_resp_w8,  output reg  [31:0]  core_resp_w9,
    output reg  [31:0]  core_resp_w10, output reg  [31:0]  core_resp_w11,
    output reg  [31:0]  core_resp_w12, output reg  [31:0]  core_resp_w13,
    output reg  [31:0]  core_resp_w14, output reg  [31:0]  core_resp_w15,
    // Core Store Port (matches fmx_ultra bus_st_*)
    input  wire         core_st_valid,
    output wire         core_st_ready,
    input  wire [15:0]  core_st_addr,
    input  wire [31:0]  core_st_wdata,
    // Downstream 128-bit Burst Read Channel
    output reg          dmem_rd_req_valid,
    input  wire         dmem_rd_req_ready,
    output reg  [15:0]  dmem_rd_req_addr,
    output reg  [1:0]   dmem_rd_req_id,
    input  wire         dmem_rd_resp_valid,
    input  wire [1:0]   dmem_rd_resp_id,
    input  wire [127:0] dmem_rd_resp_data,
    input  wire         dmem_rd_resp_last,
    // Downstream 128-bit Write Channel (byte-strobed single-word flush)
    output reg          dmem_wr_req_valid,
    input  wire         dmem_wr_req_ready,
    output reg  [15:0]  dmem_wr_req_addr,
    output reg  [127:0] dmem_wr_req_data,
    output reg  [15:0]  dmem_wr_req_strb,
    // Telemetry
    output wire [2:0]   mshr_busy_cnt,
    output reg  [31:0]  mshr_fwd_hit_cnt,
    output reg  [31:0]  mshr_stall_cnt
);
    // -------------------------------------------------------------------------
    // 4-Entry MSHR State
    // -------------------------------------------------------------------------
    reg         mshr_valid   [0:3];
    reg         mshr_issued  [0:3];
    reg         mshr_done    [0:3];
    reg         mshr_is_dma  [0:3];
    reg [15:0]  mshr_base    [0:3];
    reg [3:0]   mshr_woff    [0:3];
    reg [4:0]   mshr_rd      [0:3];
    reg [1:0]   mshr_beat    [0:3];
    reg [511:0] mshr_data    [0:3];

    // -------------------------------------------------------------------------
    // 4-Entry Store Buffer State (ordered FIFO via head/tail + age)
    // -------------------------------------------------------------------------
    reg         sb_valid [0:3];
    reg [15:0]  sb_addr  [0:3];
    reg [31:0]  sb_data  [0:3];
    reg [1:0]   sb_head;
    reg [1:0]   sb_tail;
    reg [2:0]   sb_count;

    assign core_st_ready = (sb_count < 3'd4);

    // Count active MSHRs
    assign mshr_busy_cnt = {2'b00, mshr_valid[0]} + {2'b00, mshr_valid[1]}
                         + {2'b00, mshr_valid[2]} + {2'b00, mshr_valid[3]};

    // Find first free MSHR slot
    reg       has_free_mshr;
    reg [1:0] free_mshr_idx;
    always @(*) begin
        has_free_mshr = 1'b0;
        free_mshr_idx = 2'd0;
        if      (!mshr_valid[0]) begin has_free_mshr = 1'b1; free_mshr_idx = 2'd0; end
        else if (!mshr_valid[1]) begin has_free_mshr = 1'b1; free_mshr_idx = 2'd1; end
        else if (!mshr_valid[2]) begin has_free_mshr = 1'b1; free_mshr_idx = 2'd2; end
        else if (!mshr_valid[3]) begin has_free_mshr = 1'b1; free_mshr_idx = 2'd3; end
    end

    // Store-to-Load Forwarding lookup (search newest to oldest)
    wire [15:0] req_word_addr = core_req_addr + {12'd0, core_req_woff};
    reg         st_fwd_hit;
    reg [31:0]  st_fwd_data;
    reg [1:0]   chk_idx;
    integer     k;
    always @(*) begin
        st_fwd_hit  = 1'b0;
        st_fwd_data = 32'd0;
        if (!core_req_is_dma) begin
            // Traverse from newest (sb_tail - 1) down to oldest (sb_head)
            for (k = 0; k < 4; k = k + 1) begin
                chk_idx = sb_tail - 2'd1 - k[1:0];
                if (!st_fwd_hit && sb_valid[chk_idx] && (sb_addr[chk_idx] == req_word_addr)) begin
                    st_fwd_hit  = 1'b1;
                    st_fwd_data = sb_data[chk_idx];
                end
            end
        end
    end

    // Select a completed MSHR entry to return to core
    reg       has_done_mshr;
    reg [1:0] done_mshr_idx;
    always @(*) begin
        has_done_mshr = 1'b0;
        done_mshr_idx = 2'd0;
        if      (mshr_valid[0] && mshr_done[0]) begin has_done_mshr = 1'b1; done_mshr_idx = 2'd0; end
        else if (mshr_valid[1] && mshr_done[1]) begin has_done_mshr = 1'b1; done_mshr_idx = 2'd1; end
        else if (mshr_valid[2] && mshr_done[2]) begin has_done_mshr = 1'b1; done_mshr_idx = 2'd2; end
        else if (mshr_valid[3] && mshr_done[3]) begin has_done_mshr = 1'b1; done_mshr_idx = 2'd3; end
    end

    // Core can issue a load if forwarding hits (and no completed MSHR wins the resp port) OR an MSHR is free
    wire fwd_can_fire = core_req_valid && st_fwd_hit && !has_done_mshr;
    assign core_req_ready = fwd_can_fire || (has_free_mshr && !st_fwd_hit);

    // Find an allocated MSHR entry waiting to issue downstream read
    reg       has_unissued;
    reg [1:0] unissued_idx;
    always @(*) begin
        has_unissued = 1'b0;
        unissued_idx = 2'd0;
        if      (mshr_valid[0] && !mshr_issued[0] && !mshr_done[0]) begin has_unissued = 1'b1; unissued_idx = 2'd0; end
        else if (mshr_valid[1] && !mshr_issued[1] && !mshr_done[1]) begin has_unissued = 1'b1; unissued_idx = 2'd1; end
        else if (mshr_valid[2] && !mshr_issued[2] && !mshr_done[2]) begin has_unissued = 1'b1; unissued_idx = 2'd2; end
        else if (mshr_valid[3] && !mshr_issued[3] && !mshr_done[3]) begin has_unissued = 1'b1; unissued_idx = 2'd3; end
    end

    // Helper: overlay pending store buffer words (oldest -> newest) onto a 512-bit line
    reg [511:0] coh_line;
    reg [1:0]   ov_idx;
    reg [15:0]  ov_base;
    reg [15:0]  ov_diff;
    integer     m;
    always @(*) begin
        ov_base  = mshr_base[done_mshr_idx];
        coh_line = mshr_data[done_mshr_idx];
        for (m = 0; m < 4; m = m + 1) begin
            ov_idx  = sb_head + m[1:0];
            ov_diff = sb_addr[ov_idx] - ov_base;
            if (sb_valid[ov_idx] && (ov_diff[15:4] == 12'd0)) begin
                case (ov_diff[3:0])
                    4'd0:  coh_line[ 31:  0] = sb_data[ov_idx];
                    4'd1:  coh_line[ 63: 32] = sb_data[ov_idx];
                    4'd2:  coh_line[ 95: 64] = sb_data[ov_idx];
                    4'd3:  coh_line[127: 96] = sb_data[ov_idx];
                    4'd4:  coh_line[159:128] = sb_data[ov_idx];
                    4'd5:  coh_line[191:160] = sb_data[ov_idx];
                    4'd6:  coh_line[223:192] = sb_data[ov_idx];
                    4'd7:  coh_line[255:224] = sb_data[ov_idx];
                    4'd8:  coh_line[287:256] = sb_data[ov_idx];
                    4'd9:  coh_line[319:288] = sb_data[ov_idx];
                    4'd10: coh_line[351:320] = sb_data[ov_idx];
                    4'd11: coh_line[383:352] = sb_data[ov_idx];
                    4'd12: coh_line[415:384] = sb_data[ov_idx];
                    4'd13: coh_line[447:416] = sb_data[ov_idx];
                    4'd14: coh_line[479:448] = sb_data[ov_idx];
                    4'd15: coh_line[511:480] = sb_data[ov_idx];
                    default: ;
                endcase
            end
        end
    end

    integer i;
    reg [1:0]  wr_lane;
    reg [1:0]  r_id;
    reg [1:0]  r_beat;
    reg        sb_push;
    reg        sb_pop;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 4; i = i + 1) begin
                mshr_valid[i]  <= 1'b0;
                mshr_issued[i] <= 1'b0;
                mshr_done[i]   <= 1'b0;
                mshr_is_dma[i] <= 1'b0;
                mshr_base[i]   <= 16'd0;
                mshr_woff[i]   <= 4'd0;
                mshr_rd[i]     <= 5'd0;
                mshr_beat[i]   <= 2'd0;
                mshr_data[i]   <= 512'd0;
                sb_valid[i]    <= 1'b0;
                sb_addr[i]     <= 16'd0;
                sb_data[i]     <= 32'd0;
            end
            sb_head           <= 2'd0;
            sb_tail           <= 2'd0;
            sb_count          <= 3'd0;
            core_resp_valid   <= 1'b0;
            core_resp_is_dma  <= 1'b0;
            core_resp_base    <= 16'd0;
            core_resp_woff    <= 4'd0;
            core_resp_rd      <= 5'd0;
            core_resp_w0      <= 32'd0; core_resp_w1  <= 32'd0;
            core_resp_w2      <= 32'd0; core_resp_w3  <= 32'd0;
            core_resp_w4      <= 32'd0; core_resp_w5  <= 32'd0;
            core_resp_w6      <= 32'd0; core_resp_w7  <= 32'd0;
            core_resp_w8      <= 32'd0; core_resp_w9  <= 32'd0;
            core_resp_w10     <= 32'd0; core_resp_w11 <= 32'd0;
            core_resp_w12     <= 32'd0; core_resp_w13 <= 32'd0;
            core_resp_w14     <= 32'd0; core_resp_w15 <= 32'd0;
            dmem_rd_req_valid <= 1'b0;
            dmem_rd_req_addr  <= 16'd0;
            dmem_rd_req_id    <= 2'd0;
            dmem_wr_req_valid <= 1'b0;
            dmem_wr_req_addr  <= 16'd0;
            dmem_wr_req_data  <= 128'd0;
            dmem_wr_req_strb  <= 16'd0;
            mshr_fwd_hit_cnt  <= 32'd0;
            mshr_stall_cnt    <= 32'd0;
        end else begin
            core_resp_valid <= 1'b0;

            // Stall telemetry
            if (core_req_valid && !core_req_ready) begin
                mshr_stall_cnt <= mshr_stall_cnt + 32'd1;
            end

            // 1. Downstream read request handshake
            if (dmem_rd_req_valid && dmem_rd_req_ready) begin
                dmem_rd_req_valid <= 1'b0;
            end else if (!dmem_rd_req_valid && has_unissued) begin
                dmem_rd_req_valid        <= 1'b1;
                dmem_rd_req_addr         <= mshr_base[unissued_idx];
                dmem_rd_req_id           <= unissued_idx;
                mshr_issued[unissued_idx] <= 1'b1;
            end

            // 2. Downstream 128-bit read response beat capture (supports out-of-order / interleaved IDs)
            if (dmem_rd_resp_valid) begin
                r_id   = dmem_rd_resp_id;
                r_beat = mshr_beat[r_id];
                if (mshr_valid[r_id]) begin
                    case (r_beat)
                        2'd0: mshr_data[r_id][127:  0] <= dmem_rd_resp_data;
                        2'd1: mshr_data[r_id][255:128] <= dmem_rd_resp_data;
                        2'd2: mshr_data[r_id][383:256] <= dmem_rd_resp_data;
                        2'd3: mshr_data[r_id][511:384] <= dmem_rd_resp_data;
                        default: ;
                    endcase
                    if (dmem_rd_resp_last || (r_beat == 2'd3)) begin
                        mshr_done[r_id] <= 1'b1;
                        mshr_beat[r_id] <= 2'd0;
                    end else begin
                        mshr_beat[r_id] <= r_beat + 2'd1;
                    end
                end
            end

            // 3. Core response arbitration: completed MSHR first, then Store-to-Load Forwarding hit
            if (has_done_mshr) begin
                core_resp_valid  <= 1'b1;
                core_resp_is_dma <= mshr_is_dma[done_mshr_idx];
                core_resp_base   <= mshr_base[done_mshr_idx];
                core_resp_woff   <= mshr_woff[done_mshr_idx];
                core_resp_rd     <= mshr_rd[done_mshr_idx];
                core_resp_w0     <= coh_line[ 31:  0];
                core_resp_w1     <= coh_line[ 63: 32];
                core_resp_w2     <= coh_line[ 95: 64];
                core_resp_w3     <= coh_line[127: 96];
                core_resp_w4     <= coh_line[159:128];
                core_resp_w5     <= coh_line[191:160];
                core_resp_w6     <= coh_line[223:192];
                core_resp_w7     <= coh_line[255:224];
                core_resp_w8     <= coh_line[287:256];
                core_resp_w9     <= coh_line[319:288];
                core_resp_w10    <= coh_line[351:320];
                core_resp_w11    <= coh_line[383:352];
                core_resp_w12    <= coh_line[415:384];
                core_resp_w13    <= coh_line[447:416];
                core_resp_w14    <= coh_line[479:448];
                core_resp_w15    <= coh_line[511:480];
                mshr_valid[done_mshr_idx]  <= 1'b0;
                mshr_issued[done_mshr_idx] <= 1'b0;
                mshr_done[done_mshr_idx]   <= 1'b0;
            end else if (fwd_can_fire) begin
                core_resp_valid  <= 1'b1;
                core_resp_is_dma <= 1'b0;
                core_resp_base   <= {core_req_addr[15:4], 4'b0000};
                core_resp_woff   <= core_req_woff;
                core_resp_rd     <= core_req_rd;
                // Place forwarded word into every lane for guaranteed woff-independent bypass
                core_resp_w0     <= st_fwd_data;
                core_resp_w1     <= st_fwd_data;
                core_resp_w2     <= st_fwd_data;
                core_resp_w3     <= st_fwd_data;
                core_resp_w4     <= st_fwd_data;
                core_resp_w5     <= st_fwd_data;
                core_resp_w6     <= st_fwd_data;
                core_resp_w7     <= st_fwd_data;
                core_resp_w8     <= st_fwd_data;
                core_resp_w9     <= st_fwd_data;
                core_resp_w10    <= st_fwd_data;
                core_resp_w11    <= st_fwd_data;
                core_resp_w12    <= st_fwd_data;
                core_resp_w13    <= st_fwd_data;
                core_resp_w14    <= st_fwd_data;
                core_resp_w15    <= st_fwd_data;
                mshr_fwd_hit_cnt <= mshr_fwd_hit_cnt + 32'd1;
            end

            // 4. Allocate new MSHR entry on miss
            if (core_req_valid && core_req_ready && !st_fwd_hit) begin
                mshr_valid[free_mshr_idx]  <= 1'b1;
                mshr_issued[free_mshr_idx] <= 1'b0;
                mshr_done[free_mshr_idx]   <= 1'b0;
                mshr_is_dma[free_mshr_idx] <= core_req_is_dma;
                mshr_base[free_mshr_idx]   <= {core_req_addr[15:4], 4'b0000};
                mshr_woff[free_mshr_idx]   <= core_req_woff;
                mshr_rd[free_mshr_idx]     <= core_req_rd;
                mshr_beat[free_mshr_idx]   <= 2'd0;
            end

            // 5. Store Buffer enqueue & downstream 128-bit write drain
            sb_push = core_st_valid && core_st_ready;
            sb_pop  = dmem_wr_req_valid && dmem_wr_req_ready;

            if (sb_pop) begin
                dmem_wr_req_valid <= 1'b0;
                sb_valid[sb_head] <= 1'b0;
                sb_head           <= sb_head + 2'd1;
            end else if (!dmem_wr_req_valid && sb_valid[sb_head]) begin
                wr_lane = sb_addr[sb_head][1:0];
                dmem_wr_req_valid <= 1'b1;
                dmem_wr_req_addr  <= {sb_addr[sb_head][15:2], 2'b00};
                dmem_wr_req_data  <= 128'd0;
                dmem_wr_req_strb  <= 16'd0;
                case (wr_lane)
                    2'd0: begin dmem_wr_req_data[ 31:  0] <= sb_data[sb_head]; dmem_wr_req_strb <= 16'h000F; end
                    2'd1: begin dmem_wr_req_data[ 63: 32] <= sb_data[sb_head]; dmem_wr_req_strb <= 16'h00F0; end
                    2'd2: begin dmem_wr_req_data[ 95: 64] <= sb_data[sb_head]; dmem_wr_req_strb <= 16'h0F00; end
                    2'd3: begin dmem_wr_req_data[127: 96] <= sb_data[sb_head]; dmem_wr_req_strb <= 16'hF000; end
                    default: ;
                endcase
            end

            if (sb_push) begin
                sb_valid[sb_tail] <= 1'b1;
                sb_addr[sb_tail]  <= core_st_addr;
                sb_data[sb_tail]  <= core_st_wdata;
                sb_tail           <= sb_tail + 2'd1;
            end

            if (sb_push && !sb_pop)      sb_count <= sb_count + 3'd1;
            else if (!sb_push && sb_pop) sb_count <= sb_count - 3'd1;
        end
    end
endmodule
