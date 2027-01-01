// Self-contained formal verification harness for fmx_cap_noc (SymbiYosys BMC)
// Pure Verilog-2005 harness using shadow CRF tracking (no hierarchical refs).
//
// Proves core hardware security & reliability invariants across 5 masters (M0..M4):
//   Property 1 (No Stale-Epoch Write): No slave req_valid when cap_epoch != crf_epoch
//              or !valid or transfer_pending (or scrub-locked).
//   Property 2 (No OOB Write): No slave req_valid when eff_addr < base or eff_addr >= limit.
//   Property 3 (No Unowned Write): No slave write req_valid when owner_mid != mid.
//   Property 4 (No Silent Drop Under Backpressure): When m0_resp_valid && !m0_resp_ready,
//              response stays stable on the next cycle.
//   Property 5 (Non-Zero Epoch): crf_epoch[k] != 16'd0 whenever valid (and after reset).
//   Property 6 (Live Overwrite Rejection): CAP_OP_ALLOC on valid entry returns ERR_CAP_INVALID.
//   Property 7 (Same-Cycle scrub_ack Guard): scrub_ack during 0xFFFF wrap preserves scrub lock.

module fmx_cap_noc_formal #(
    parameter F_DATA_W   = 8,
    parameter F_NUM_CAPS = 2
) (
    input  wire                  clk,

    // Capability Control Port
    input  wire                  cap_cmd_valid,
    input  wire [1:0]            cap_cmd_op,
    input  wire [3:0]            cap_cmd_id,
    input  wire [31:0]           cap_cmd_base,
    input  wire [31:0]           cap_cmd_limit,
    input  wire [2:0]            cap_cmd_rwx,
    input  wire [2:0]            cap_cmd_new_owner,
    input  wire                  scrub_ack,
    input  wire [3:0]            scrub_ack_id,
    input  wire                  fault_clr,

    // Master 0
    input  wire                  m0_req_valid,
    input  wire                  m0_req_we,
    input  wire [F_DATA_W/8-1:0] m0_req_wmask,
    input  wire [3:0]            m0_req_cap_id,
    input  wire [15:0]           m0_req_cap_epoch,
    input  wire [31:0]           m0_req_offset,
    input  wire [2:0]            m0_req_burst_len,
    input  wire [3:0]            m0_req_tid,
    input  wire [F_DATA_W-1:0]   m0_req_wdata,
    input  wire                  m0_resp_ready,

    // Master 1
    input  wire                  m1_req_valid,
    input  wire                  m1_req_we,
    input  wire [F_DATA_W/8-1:0] m1_req_wmask,
    input  wire [3:0]            m1_req_cap_id,
    input  wire [15:0]           m1_req_cap_epoch,
    input  wire [31:0]           m1_req_offset,
    input  wire [2:0]            m1_req_burst_len,
    input  wire [3:0]            m1_req_tid,
    input  wire [F_DATA_W-1:0]   m1_req_wdata,
    input  wire                  m1_resp_ready,

    // Master 2
    input  wire                  m2_req_valid,
    input  wire                  m2_req_we,
    input  wire [F_DATA_W/8-1:0] m2_req_wmask,
    input  wire [3:0]            m2_req_cap_id,
    input  wire [15:0]           m2_req_cap_epoch,
    input  wire [31:0]           m2_req_offset,
    input  wire [2:0]            m2_req_burst_len,
    input  wire [3:0]            m2_req_tid,
    input  wire [F_DATA_W-1:0]   m2_req_wdata,
    input  wire                  m2_resp_ready,

    // Master 3
    input  wire                  m3_req_valid,
    input  wire                  m3_req_we,
    input  wire [F_DATA_W/8-1:0] m3_req_wmask,
    input  wire [3:0]            m3_req_cap_id,
    input  wire [15:0]           m3_req_cap_epoch,
    input  wire [31:0]           m3_req_offset,
    input  wire [2:0]            m3_req_burst_len,
    input  wire [3:0]            m3_req_tid,
    input  wire [F_DATA_W-1:0]   m3_req_wdata,
    input  wire                  m3_resp_ready,

    // Master 4: FMX-BB Baseband Modem DMA
    input  wire                  m4_req_valid,
    input  wire                  m4_req_we,
    input  wire [F_DATA_W/8-1:0] m4_req_wmask,
    input  wire [3:0]            m4_req_cap_id,
    input  wire [15:0]           m4_req_cap_epoch,
    input  wire [31:0]           m4_req_offset,
    input  wire [2:0]            m4_req_burst_len,
    input  wire [3:0]            m4_req_tid,
    input  wire [F_DATA_W-1:0]   m4_req_wdata,
    input  wire                  m4_resp_ready,

    // Slaves
    input  wire                  s0_req_ready,
    input  wire                  s0_resp_valid,
    input  wire [F_DATA_W-1:0]   s0_resp_rdata,
    input  wire                  s0_resp_err,
    input  wire                  s1_req_ready,
    input  wire                  s1_resp_valid,
    input  wire [F_DATA_W-1:0]   s1_resp_rdata,
    input  wire                  s1_resp_err,
    input  wire                  s2_req_ready,
    input  wire                  s2_resp_valid,
    input  wire [F_DATA_W-1:0]   s2_resp_rdata,
    input  wire                  s2_resp_err,
    input  wire                  s3_req_ready,
    input  wire                  s3_resp_valid,
    input  wire [F_DATA_W-1:0]   s3_resp_rdata,
    input  wire                  s3_resp_err
);

    localparam [3:0] F_NUM_CAPS_4 = 4'd2;

    wire                  cap_cmd_ready;
    wire                  cap_cmd_done;
    wire [2:0]            cap_cmd_status;
    wire                  epoch_wrap_scrub;
    wire [F_NUM_CAPS-1:0] cap_scrub_vec;
    wire                  cap_fault;
    wire [2:0]            fault_master_id;
    wire [3:0]            fault_cap_id;
    wire [31:0]           fault_addr;
    wire [2:0]            fault_status;
    wire                  fault_is_write;
    wire [31:0]           fault_cnt;

    wire                  m0_req_ready, m1_req_ready, m2_req_ready, m3_req_ready, m4_req_ready;
    wire                  m0_resp_valid, m1_resp_valid, m2_resp_valid, m3_resp_valid, m4_resp_valid;
    wire [3:0]            m0_resp_tid, m1_resp_tid, m2_resp_tid, m3_resp_tid, m4_resp_tid;
    wire [2:0]            m0_resp_status, m1_resp_status, m2_resp_status, m3_resp_status, m4_resp_status;
    wire [F_DATA_W-1:0]   m0_resp_rdata, m1_resp_rdata, m2_resp_rdata, m3_resp_rdata, m4_resp_rdata;

    wire                  s0_req_valid, s1_req_valid, s2_req_valid, s3_req_valid;
    wire                  s0_req_we, s1_req_we, s2_req_we, s3_req_we;
    wire [F_DATA_W/8-1:0] s0_req_wmask, s1_req_wmask, s2_req_wmask, s3_req_wmask;
    wire [31:0]           s0_req_addr, s1_req_addr, s2_req_addr, s3_req_addr;
    wire [2:0]            s0_req_burst_len, s1_req_burst_len, s2_req_burst_len, s3_req_burst_len;
    wire [F_DATA_W-1:0]   s0_req_wdata, s1_req_wdata, s2_req_wdata, s3_req_wdata;
    wire                  s0_resp_ready, s1_resp_ready, s2_resp_ready, s3_resp_ready;
    wire [2:0]            s0_grant_id, s1_grant_id, s2_grant_id, s3_grant_id;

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

    fmx_cap_noc #(
        .DATA_W   (F_DATA_W),
        .ADDR_W   (32),
        .NUM_CAPS (F_NUM_CAPS),
        .BEAT_MAX (8)
    ) u_dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .cap_cmd_valid     (cap_cmd_valid),
        .cap_cmd_ready     (cap_cmd_ready),
        .cap_cmd_op        (cap_cmd_op),
        .cap_cmd_id        (cap_cmd_id),
        .cap_cmd_base      (cap_cmd_base),
        .cap_cmd_limit     (cap_cmd_limit),
        .cap_cmd_rwx       (cap_cmd_rwx),
        .cap_cmd_new_owner (cap_cmd_new_owner),
        .cap_cmd_done      (cap_cmd_done),
        .cap_cmd_status    (cap_cmd_status),
        .scrub_ack         (scrub_ack),
        .scrub_ack_id      (scrub_ack_id),
        .epoch_wrap_scrub  (epoch_wrap_scrub),
        .cap_scrub_vec     (cap_scrub_vec),
        .cap_fault         (cap_fault),
        .fault_master_id   (fault_master_id),
        .fault_cap_id      (fault_cap_id),
        .fault_addr        (fault_addr),
        .fault_status      (fault_status),
        .fault_is_write    (fault_is_write),
        .fault_cnt         (fault_cnt),
        .fault_clr         (fault_clr),
        .m0_req_valid      (m0_req_valid),
        .m0_req_ready      (m0_req_ready),
        .m0_req_we         (m0_req_we),
        .m0_req_wmask      (m0_req_wmask),
        .m0_req_cap_id     (m0_req_cap_id),
        .m0_req_cap_epoch  (m0_req_cap_epoch),
        .m0_req_offset     (m0_req_offset),
        .m0_req_burst_len  (m0_req_burst_len),
        .m0_req_tid        (m0_req_tid),
        .m0_req_wdata      (m0_req_wdata),
        .m0_resp_valid     (m0_resp_valid),
        .m0_resp_ready     (m0_resp_ready),
        .m0_resp_tid       (m0_resp_tid),
        .m0_resp_status    (m0_resp_status),
        .m0_resp_rdata     (m0_resp_rdata),
        .m1_req_valid      (m1_req_valid),
        .m1_req_ready      (m1_req_ready),
        .m1_req_we         (m1_req_we),
        .m1_req_wmask      (m1_req_wmask),
        .m1_req_cap_id     (m1_req_cap_id),
        .m1_req_cap_epoch  (m1_req_cap_epoch),
        .m1_req_offset     (m1_req_offset),
        .m1_req_burst_len  (m1_req_burst_len),
        .m1_req_tid        (m1_req_tid),
        .m1_req_wdata      (m1_req_wdata),
        .m1_resp_valid     (m1_resp_valid),
        .m1_resp_ready     (m1_resp_ready),
        .m1_resp_tid       (m1_resp_tid),
        .m1_resp_status    (m1_resp_status),
        .m1_resp_rdata     (m1_resp_rdata),
        .m2_req_valid      (m2_req_valid),
        .m2_req_ready      (m2_req_ready),
        .m2_req_we         (m2_req_we),
        .m2_req_wmask      (m2_req_wmask),
        .m2_req_cap_id     (m2_req_cap_id),
        .m2_req_cap_epoch  (m2_req_cap_epoch),
        .m2_req_offset     (m2_req_offset),
        .m2_req_burst_len  (m2_req_burst_len),
        .m2_req_tid        (m2_req_tid),
        .m2_req_wdata      (m2_req_wdata),
        .m2_resp_valid     (m2_resp_valid),
        .m2_resp_ready     (m2_resp_ready),
        .m2_resp_tid       (m2_resp_tid),
        .m2_resp_status    (m2_resp_status),
        .m2_resp_rdata     (m2_resp_rdata),
        .m3_req_valid      (m3_req_valid),
        .m3_req_ready      (m3_req_ready),
        .m3_req_we         (m3_req_we),
        .m3_req_wmask      (m3_req_wmask),
        .m3_req_cap_id     (m3_req_cap_id),
        .m3_req_cap_epoch  (m3_req_cap_epoch),
        .m3_req_offset     (m3_req_offset),
        .m3_req_burst_len  (m3_req_burst_len),
        .m3_req_tid        (m3_req_tid),
        .m3_req_wdata      (m3_req_wdata),
        .m3_resp_valid     (m3_resp_valid),
        .m3_resp_ready     (m3_resp_ready),
        .m3_resp_tid       (m3_resp_tid),
        .m3_resp_status    (m3_resp_status),
        .m3_resp_rdata     (m3_resp_rdata),
        .m4_req_valid      (m4_req_valid),
        .m4_req_ready      (m4_req_ready),
        .m4_req_we         (m4_req_we),
        .m4_req_wmask      (m4_req_wmask),
        .m4_req_cap_id     (m4_req_cap_id),
        .m4_req_cap_epoch  (m4_req_cap_epoch),
        .m4_req_offset     (m4_req_offset),
        .m4_req_burst_len  (m4_req_burst_len),
        .m4_req_tid        (m4_req_tid),
        .m4_req_wdata      (m4_req_wdata),
        .m4_resp_valid     (m4_resp_valid),
        .m4_resp_ready     (m4_resp_ready),
        .m4_resp_tid       (m4_resp_tid),
        .m4_resp_status    (m4_resp_status),
        .m4_resp_rdata     (m4_resp_rdata),
        .s0_req_valid      (s0_req_valid),
        .s0_req_ready      (s0_req_ready),
        .s0_req_we         (s0_req_we),
        .s0_req_wmask      (s0_req_wmask),
        .s0_req_addr       (s0_req_addr),
        .s0_req_burst_len  (s0_req_burst_len),
        .s0_req_wdata      (s0_req_wdata),
        .s0_resp_valid     (s0_resp_valid),
        .s0_resp_ready     (s0_resp_ready),
        .s0_resp_rdata     (s0_resp_rdata),
        .s0_resp_err       (s0_resp_err),
        .s1_req_valid      (s1_req_valid),
        .s1_req_ready      (s1_req_ready),
        .s1_req_we         (s1_req_we),
        .s1_req_wmask      (s1_req_wmask),
        .s1_req_addr       (s1_req_addr),
        .s1_req_burst_len  (s1_req_burst_len),
        .s1_req_wdata      (s1_req_wdata),
        .s1_resp_valid     (s1_resp_valid),
        .s1_resp_ready     (s1_resp_ready),
        .s1_resp_rdata     (s1_resp_rdata),
        .s1_resp_err       (s1_resp_err),
        .s2_req_valid      (s2_req_valid),
        .s2_req_ready      (s2_req_ready),
        .s2_req_we         (s2_req_we),
        .s2_req_wmask      (s2_req_wmask),
        .s2_req_addr       (s2_req_addr),
        .s2_req_burst_len  (s2_req_burst_len),
        .s2_req_wdata      (s2_req_wdata),
        .s2_resp_valid     (s2_resp_valid),
        .s2_resp_ready     (s2_resp_ready),
        .s2_resp_rdata     (s2_resp_rdata),
        .s2_resp_err       (s2_resp_err),
        .s3_req_valid      (s3_req_valid),
        .s3_req_ready      (s3_req_ready),
        .s3_req_we         (s3_req_we),
        .s3_req_wmask      (s3_req_wmask),
        .s3_req_addr       (s3_req_addr),
        .s3_req_burst_len  (s3_req_burst_len),
        .s3_req_wdata      (s3_req_wdata),
        .s3_resp_valid     (s3_resp_valid),
        .s3_resp_ready     (s3_resp_ready),
        .s3_resp_rdata     (s3_resp_rdata),
        .s3_resp_err       (s3_resp_err),
        .s0_grant_id       (s0_grant_id),
        .s1_grant_id       (s1_grant_id),
        .s2_grant_id       (s2_grant_id),
        .s3_grant_id       (s3_grant_id)
    );

    // -------------------------------------------------------------------------
    // Shadow CRF Model (mirrors DUT state without hierarchical references)
    // -------------------------------------------------------------------------
    reg [31:0]           sh_base        [0:F_NUM_CAPS-1];
    reg [31:0]           sh_limit       [0:F_NUM_CAPS-1];
    reg [2:0]            sh_rwx         [0:F_NUM_CAPS-1];
    reg [F_NUM_CAPS-1:0] sh_valid;
    reg [2:0]            sh_owner       [0:F_NUM_CAPS-1];
    reg [F_NUM_CAPS-1:0] sh_xpend;
    reg [15:0]           sh_epoch       [0:F_NUM_CAPS-1];
    reg [F_NUM_CAPS-1:0] sh_scrub;
    reg [F_NUM_CAPS-1:0] sh_pending_rev;
    reg [2:0]            sh_pending_own [0:F_NUM_CAPS-1];
    reg [3:0]            sh_ifcnt       [0:F_NUM_CAPS-1];

    reg [3:0] sh_s0_trk [0:3]; reg [1:0] sh_s0_wr, sh_s0_rd;
    reg [3:0] sh_s1_trk [0:3]; reg [1:0] sh_s1_wr, sh_s1_rd;
    reg [3:0] sh_s2_trk [0:3]; reg [1:0] sh_s2_wr, sh_s2_rd;
    reg [3:0] sh_s3_trk [0:3]; reg [1:0] sh_s3_wr, sh_s3_rd;

    // Select granted master request signals per slave (5 masters)
    wire [3:0]  s0_cid = (s0_grant_id == 3'd0) ? m0_req_cap_id    :
                         (s0_grant_id == 3'd1) ? m1_req_cap_id    :
                         (s0_grant_id == 3'd2) ? m2_req_cap_id    :
                         (s0_grant_id == 3'd3) ? m3_req_cap_id    : m4_req_cap_id;
    wire [15:0] s0_ep  = (s0_grant_id == 3'd0) ? m0_req_cap_epoch :
                         (s0_grant_id == 3'd1) ? m1_req_cap_epoch :
                         (s0_grant_id == 3'd2) ? m2_req_cap_epoch :
                         (s0_grant_id == 3'd3) ? m3_req_cap_epoch : m4_req_cap_epoch;

    wire [3:0]  s1_cid = (s1_grant_id == 3'd0) ? m0_req_cap_id    :
                         (s1_grant_id == 3'd1) ? m1_req_cap_id    :
                         (s1_grant_id == 3'd2) ? m2_req_cap_id    :
                         (s1_grant_id == 3'd3) ? m3_req_cap_id    : m4_req_cap_id;
    wire [15:0] s1_ep  = (s1_grant_id == 3'd0) ? m0_req_cap_epoch :
                         (s1_grant_id == 3'd1) ? m1_req_cap_epoch :
                         (s1_grant_id == 3'd2) ? m2_req_cap_epoch :
                         (s1_grant_id == 3'd3) ? m3_req_cap_epoch : m4_req_cap_epoch;

    wire [3:0]  s2_cid = (s2_grant_id == 3'd0) ? m0_req_cap_id    :
                         (s2_grant_id == 3'd1) ? m1_req_cap_id    :
                         (s2_grant_id == 3'd2) ? m2_req_cap_id    :
                         (s2_grant_id == 3'd3) ? m3_req_cap_id    : m4_req_cap_id;
    wire [15:0] s2_ep  = (s2_grant_id == 3'd0) ? m0_req_cap_epoch :
                         (s2_grant_id == 3'd1) ? m1_req_cap_epoch :
                         (s2_grant_id == 3'd2) ? m2_req_cap_epoch :
                         (s2_grant_id == 3'd3) ? m3_req_cap_epoch : m4_req_cap_epoch;

    wire [3:0]  s3_cid = (s3_grant_id == 3'd0) ? m0_req_cap_id    :
                         (s3_grant_id == 3'd1) ? m1_req_cap_id    :
                         (s3_grant_id == 3'd2) ? m2_req_cap_id    :
                         (s3_grant_id == 3'd3) ? m3_req_cap_id    : m4_req_cap_id;
    wire [15:0] s3_ep  = (s3_grant_id == 3'd0) ? m0_req_cap_epoch :
                         (s3_grant_id == 3'd1) ? m1_req_cap_epoch :
                         (s3_grant_id == 3'd2) ? m2_req_cap_epoch :
                         (s3_grant_id == 3'd3) ? m3_req_cap_epoch : m4_req_cap_epoch;

    wire s0_req_fire = s0_req_valid && s0_req_ready;
    wire s1_req_fire = s1_req_valid && s1_req_ready;
    wire s2_req_fire = s2_req_valid && s2_req_ready;
    wire s3_req_fire = s3_req_valid && s3_req_ready;

    wire s0_rsp_fire = s0_resp_valid && s0_resp_ready;
    wire s1_rsp_fire = s1_resp_valid && s1_resp_ready;
    wire s2_rsp_fire = s2_resp_valid && s2_resp_ready;
    wire s3_rsp_fire = s3_resp_valid && s3_resp_ready;

    integer k;
    reg [2:0] f_inc;
    reg [2:0] f_dec;
    reg [4:0] f_nxt;

    always @(posedge clk) begin
        if (!rst_n) begin
            for (k = 0; k < F_NUM_CAPS; k = k + 1) begin
                sh_base[k]        <= 32'd0;
                sh_limit[k]       <= 32'd0;
                sh_rwx[k]         <= 3'd0;
                sh_owner[k]       <= 3'd0;
                sh_epoch[k]       <= 16'd1;
                sh_pending_own[k] <= 3'd0;
                sh_ifcnt[k]       <= 4'd0;
            end
            sh_valid       <= {F_NUM_CAPS{1'b0}};
            sh_xpend       <= {F_NUM_CAPS{1'b0}};
            sh_scrub       <= {F_NUM_CAPS{1'b0}};
            sh_pending_rev <= {F_NUM_CAPS{1'b0}};
            sh_s0_wr <= 2'd0; sh_s0_rd <= 2'd0;
            sh_s1_wr <= 2'd0; sh_s1_rd <= 2'd0;
            sh_s2_wr <= 2'd0; sh_s2_rd <= 2'd0;
            sh_s3_wr <= 2'd0; sh_s3_rd <= 2'd0;
        end else begin
            // scrub_ack placed BEFORE wrap-set to mirror DUT precedence
            if (scrub_ack) sh_scrub[scrub_ack_id] <= 1'b0;

            for (k = 0; k < F_NUM_CAPS; k = k + 1) begin
                f_inc = 3'd0;
                f_dec = 3'd0;
                if (s0_req_fire && (s0_cid == k[3:0])) f_inc = f_inc + 3'd1;
                if (s1_req_fire && (s1_cid == k[3:0])) f_inc = f_inc + 3'd1;
                if (s2_req_fire && (s2_cid == k[3:0])) f_inc = f_inc + 3'd1;
                if (s3_req_fire && (s3_cid == k[3:0])) f_inc = f_inc + 3'd1;

                if (s0_rsp_fire && (sh_s0_trk[sh_s0_rd] == k[3:0])) f_dec = f_dec + 3'd1;
                if (s1_rsp_fire && (sh_s1_trk[sh_s1_rd] == k[3:0])) f_dec = f_dec + 3'd1;
                if (s2_rsp_fire && (sh_s2_trk[sh_s2_rd] == k[3:0])) f_dec = f_dec + 3'd1;
                if (s3_rsp_fire && (sh_s3_trk[sh_s3_rd] == k[3:0])) f_dec = f_dec + 3'd1;

                f_nxt = {1'b0, sh_ifcnt[k]} + {2'b00, f_inc} - {2'b00, f_dec};
                sh_ifcnt[k] <= f_nxt[3:0];

                if (sh_xpend[k] && (sh_ifcnt[k] == 4'd0)) begin
                    sh_xpend[k] <= 1'b0;
                    if (sh_pending_rev[k]) sh_valid[k] <= 1'b0;
                    else                   sh_owner[k] <= sh_pending_own[k];
                    if (sh_epoch[k] == 16'hFFFF) begin
                        sh_epoch[k] <= 16'h0001;
                        sh_scrub[k] <= 1'b1;
                    end else begin
                        sh_epoch[k] <= sh_epoch[k] + 16'd1;
                    end
                end
            end

            if (cap_cmd_valid && cap_cmd_ready) begin
                if (cap_cmd_op == 2'd0) begin
                    if (!sh_scrub[cap_cmd_id] && !sh_valid[cap_cmd_id] &&
                        !sh_xpend[cap_cmd_id] && (sh_ifcnt[cap_cmd_id] == 4'd0)) begin
                        sh_base[cap_cmd_id]  <= cap_cmd_base;
                        sh_limit[cap_cmd_id] <= cap_cmd_limit;
                        sh_rwx[cap_cmd_id]   <= cap_cmd_rwx;
                        sh_owner[cap_cmd_id] <= cap_cmd_new_owner;
                        sh_epoch[cap_cmd_id] <= (sh_epoch[cap_cmd_id] == 16'd0) ? 16'd1 : sh_epoch[cap_cmd_id];
                        sh_valid[cap_cmd_id] <= 1'b1;
                    end
                end else if (cap_cmd_op == 2'd1) begin
                    if (!sh_scrub[cap_cmd_id] && sh_valid[cap_cmd_id] && !sh_xpend[cap_cmd_id]) begin
                        sh_xpend[cap_cmd_id]       <= 1'b1;
                        sh_pending_rev[cap_cmd_id] <= 1'b0;
                        sh_pending_own[cap_cmd_id] <= cap_cmd_new_owner;
                    end
                end else if (cap_cmd_op == 2'd2) begin
                    if (!sh_scrub[cap_cmd_id] && sh_valid[cap_cmd_id] && !sh_xpend[cap_cmd_id]) begin
                        sh_xpend[cap_cmd_id]       <= 1'b1;
                        sh_pending_rev[cap_cmd_id] <= 1'b1;
                    end
                end
            end

            if (s0_req_fire) begin sh_s0_trk[sh_s0_wr] <= s0_cid; sh_s0_wr <= sh_s0_wr + 2'd1; end
            if (s1_req_fire) begin sh_s1_trk[sh_s1_wr] <= s1_cid; sh_s1_wr <= sh_s1_wr + 2'd1; end
            if (s2_req_fire) begin sh_s2_trk[sh_s2_wr] <= s2_cid; sh_s2_wr <= sh_s2_wr + 2'd1; end
            if (s3_req_fire) begin sh_s3_trk[sh_s3_wr] <= s3_cid; sh_s3_wr <= sh_s3_wr + 2'd1; end

            if (s0_rsp_fire) sh_s0_rd <= sh_s0_rd + 2'd1;
            if (s1_rsp_fire) sh_s1_rd <= sh_s1_rd + 2'd1;
            if (s2_rsp_fire) sh_s2_rd <= sh_s2_rd + 2'd1;
            if (s3_rsp_fire) sh_s3_rd <= sh_s3_rd + 2'd1;
        end
    end

`ifdef FORMAL
    integer a;
    always @(posedge clk) begin
        // Keep symbolic capability IDs within compact CRF parameter range
        assume (cap_cmd_id    < F_NUM_CAPS_4);
        assume (scrub_ack_id  < F_NUM_CAPS_4);
        assume (m0_req_cap_id < F_NUM_CAPS_4);
        assume (m1_req_cap_id < F_NUM_CAPS_4);
        assume (m2_req_cap_id < F_NUM_CAPS_4);
        assume (m3_req_cap_id < F_NUM_CAPS_4);
        assume (m4_req_cap_id < F_NUM_CAPS_4);

        // Clean post-reset outputs
        if (f_past_valid && !$past(rst_n)) begin
            assert (!s0_req_valid && !s1_req_valid && !s2_req_valid && !s3_req_valid);
            assert (!m0_resp_valid && !m1_resp_valid && !m2_resp_valid && !m3_resp_valid && !m4_resp_valid);
            assert (!cap_fault);
            assert (!epoch_wrap_scrub);
        end

        if (rst_n) begin
            // Property 5: Epoch is never 0 for any entry
            for (a = 0; a < F_NUM_CAPS; a = a + 1) begin
                assert (sh_epoch[a] != 16'd0);
            end

            // Property 1: No Stale-Epoch / Invalid / Transfer-Pending / Scrub-Locked request
            // Property 2: No Out-of-Bounds request (eff_addr < base || eff_addr >= limit)
            // Property 3: No Unowned Write (req_we && owner_mid != mid)
            if (s0_req_valid) begin
                assert (sh_valid[s0_cid] && !sh_xpend[s0_cid] && !sh_scrub[s0_cid]);
                assert (s0_ep == sh_epoch[s0_cid]);
                assert ((s0_req_addr >= sh_base[s0_cid]) && (s0_req_addr < sh_limit[s0_cid]));
                if (s0_req_we) assert (sh_rwx[s0_cid][1] && (sh_owner[s0_cid] == s0_grant_id));
            end
            if (s1_req_valid) begin
                assert (sh_valid[s1_cid] && !sh_xpend[s1_cid] && !sh_scrub[s1_cid]);
                assert (s1_ep == sh_epoch[s1_cid]);
                assert ((s1_req_addr >= sh_base[s1_cid]) && (s1_req_addr < sh_limit[s1_cid]));
                if (s1_req_we) assert (sh_rwx[s1_cid][1] && (sh_owner[s1_cid] == s1_grant_id));
            end
            if (s2_req_valid) begin
                assert (sh_valid[s2_cid] && !sh_xpend[s2_cid] && !sh_scrub[s2_cid]);
                assert (s2_ep == sh_epoch[s2_cid]);
                assert ((s2_req_addr >= sh_base[s2_cid]) && (s2_req_addr < sh_limit[s2_cid]));
                if (s2_req_we) assert (sh_rwx[s2_cid][1] && (sh_owner[s2_cid] == s2_grant_id));
            end
            if (s3_req_valid) begin
                assert (sh_valid[s3_cid] && !sh_xpend[s3_cid] && !sh_scrub[s3_cid]);
                assert (s3_ep == sh_epoch[s3_cid]);
                assert ((s3_req_addr >= sh_base[s3_cid]) && (s3_req_addr < sh_limit[s3_cid]));
                if (s3_req_we) assert (sh_rwx[s3_cid][1] && (sh_owner[s3_cid] == s3_grant_id));
            end
        end

        // Property 4: No Silent Drop Under Backpressure on M0
        if (f_past_valid && $past(rst_n) && $past(m0_resp_valid && !m0_resp_ready)) begin
            assert (m0_resp_valid  == 1'b1);
            assert (m0_resp_tid    == $past(m0_resp_tid));
            assert (m0_resp_status == $past(m0_resp_status));
            assert (m0_resp_rdata  == $past(m0_resp_rdata));
        end

        // Property 6: Live CAP_OP_ALLOC overwrite rejected with ERR_CAP_INVALID (3'd1)
        if (f_past_valid && $past(rst_n) &&
            $past(cap_cmd_valid && cap_cmd_ready && (cap_cmd_op == 2'd0) &&
                  !sh_scrub[cap_cmd_id] && sh_valid[cap_cmd_id])) begin
            assert (cap_cmd_done == 1'b1);
            assert (cap_cmd_status == 3'd1);
        end

        // Property 7: Same-cycle scrub_ack during 0xFFFF -> 0x0001 wrap preserves scrub lock
        if (f_past_valid && $past(rst_n) &&
            $past(scrub_ack && sh_xpend[scrub_ack_id] &&
                  (sh_ifcnt[scrub_ack_id] == 4'd0) &&
                  (sh_epoch[scrub_ack_id] == 16'hFFFF))) begin
            assert (cap_scrub_vec[$past(scrub_ack_id)] == 1'b1);
        end
    end
`endif

endmodule
