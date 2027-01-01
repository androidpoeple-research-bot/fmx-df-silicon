// Self-Checking Testbench for fmx_cap_noc (Pure Verilog-2005, 5-Master x 4-Slave)
// Tests:
//   (a) Post-reset crf_epoch == 16'd1 & full 32-bit reachability across S0/S1/S2/S3
//   (b) Zero-copy Fermix using(arena) CAP_XFER handoff M0 -> M2 with in-flight drain
//   (c) Stale-epoch ABA/TOCTOU rejection (status == ERR_CAP_EPOCH)
//   (d) Out-of-bounds & permission violation blocking (never asserts slave req_valid)
//   (e) Concurrent S0+S3 responses to same master with resp_ready backpressure
//   (f) 16-bit epoch wrap 0xFFFF -> 0x0001 scrub lock, same-cycle scrub_ack survival & release
//   (g) 64B (8-beat x 64b) burst acceptance
//   (h) CAP_OP_ALLOC rejects silent live overwrite (ERR_CAP_INVALID)
//   (i) HoL fairness under continuous error injection on M0
//   (j) M4 baseband DMA authorized access + cross-owner fault isolation (fault_master_id == 3'd4)

`timescale 1ns/1ps

module tb_fmx_cap_noc;

    localparam DATA_W   = 64;
    localparam ADDR_W   = 32;
    localparam NUM_CAPS = 16;
    localparam BEAT_MAX = 8;
    localparam STRB_W   = DATA_W / 8;

    localparam [1:0] CAP_OP_ALLOC  = 2'd0;
    localparam [1:0] CAP_OP_XFER   = 2'd1;
    localparam [1:0] CAP_OP_REVOKE = 2'd2;

    localparam [2:0] STATUS_OK       = 3'd0;
    localparam [2:0] ERR_CAP_INVALID = 3'd1;
    localparam [2:0] ERR_CAP_EPOCH   = 3'd2;
    localparam [2:0] ERR_CAP_BOUNDS  = 3'd3;
    localparam [2:0] ERR_CAP_PERM    = 3'd4;
    localparam [2:0] ERR_UNMAPPED    = 3'd5;
    localparam [2:0] ERR_SLAVE       = 3'd6;
    localparam [2:0] ERR_CAP_SCRUB   = 3'd7;

    reg                  clk;
    reg                  rst_n;

    reg                  cap_cmd_valid;
    wire                 cap_cmd_ready;
    reg  [1:0]           cap_cmd_op;
    reg  [3:0]           cap_cmd_id;
    reg  [ADDR_W-1:0]    cap_cmd_base;
    reg  [ADDR_W-1:0]    cap_cmd_limit;
    reg  [2:0]           cap_cmd_rwx;
    reg  [2:0]           cap_cmd_new_owner;
    wire                 cap_cmd_done;
    wire [2:0]           cap_cmd_status;

    reg                  scrub_ack;
    reg  [3:0]           scrub_ack_id;
    wire                 epoch_wrap_scrub;
    wire [NUM_CAPS-1:0]  cap_scrub_vec;

    wire                 cap_fault;
    wire [2:0]           fault_master_id;
    wire [3:0]           fault_cap_id;
    wire [ADDR_W-1:0]    fault_addr;
    wire [2:0]           fault_status;
    wire                 fault_is_write;
    wire [31:0]          fault_cnt;
    reg                  fault_clr;

    // Master 0
    reg                  m0_req_valid;
    wire                 m0_req_ready;
    reg                  m0_req_we;
    reg  [STRB_W-1:0]    m0_req_wmask;
    reg  [3:0]           m0_req_cap_id;
    reg  [15:0]          m0_req_cap_epoch;
    reg  [ADDR_W-1:0]    m0_req_offset;
    reg  [2:0]           m0_req_burst_len;
    reg  [3:0]           m0_req_tid;
    reg  [DATA_W-1:0]    m0_req_wdata;
    wire                 m0_resp_valid;
    reg                  m0_resp_ready;
    wire [3:0]           m0_resp_tid;
    wire [2:0]           m0_resp_status;
    wire [DATA_W-1:0]    m0_resp_rdata;

    // Master 1
    reg                  m1_req_valid;
    wire                 m1_req_ready;
    reg                  m1_req_we;
    reg  [STRB_W-1:0]    m1_req_wmask;
    reg  [3:0]           m1_req_cap_id;
    reg  [15:0]          m1_req_cap_epoch;
    reg  [ADDR_W-1:0]    m1_req_offset;
    reg  [2:0]           m1_req_burst_len;
    reg  [3:0]           m1_req_tid;
    reg  [DATA_W-1:0]    m1_req_wdata;
    wire                 m1_resp_valid;
    reg                  m1_resp_ready;
    wire [3:0]           m1_resp_tid;
    wire [2:0]           m1_resp_status;
    wire [DATA_W-1:0]    m1_resp_rdata;

    // Master 2
    reg                  m2_req_valid;
    wire                 m2_req_ready;
    reg                  m2_req_we;
    reg  [STRB_W-1:0]    m2_req_wmask;
    reg  [3:0]           m2_req_cap_id;
    reg  [15:0]          m2_req_cap_epoch;
    reg  [ADDR_W-1:0]    m2_req_offset;
    reg  [2:0]           m2_req_burst_len;
    reg  [3:0]           m2_req_tid;
    reg  [DATA_W-1:0]    m2_req_wdata;
    wire                 m2_resp_valid;
    reg                  m2_resp_ready;
    wire [3:0]           m2_resp_tid;
    wire [2:0]           m2_resp_status;
    wire [DATA_W-1:0]    m2_resp_rdata;

    // Master 3
    reg                  m3_req_valid;
    wire                 m3_req_ready;
    reg                  m3_req_we;
    reg  [STRB_W-1:0]    m3_req_wmask;
    reg  [3:0]           m3_req_cap_id;
    reg  [15:0]          m3_req_cap_epoch;
    reg  [ADDR_W-1:0]    m3_req_offset;
    reg  [2:0]           m3_req_burst_len;
    reg  [3:0]           m3_req_tid;
    reg  [DATA_W-1:0]    m3_req_wdata;
    wire                 m3_resp_valid;
    reg                  m3_resp_ready;
    wire [3:0]           m3_resp_tid;
    wire [2:0]           m3_resp_status;
    wire [DATA_W-1:0]    m3_resp_rdata;

    // Master 4: FMX-BB Baseband Modem DMA
    reg                  m4_req_valid;
    wire                 m4_req_ready;
    reg                  m4_req_we;
    reg  [STRB_W-1:0]    m4_req_wmask;
    reg  [3:0]           m4_req_cap_id;
    reg  [15:0]          m4_req_cap_epoch;
    reg  [ADDR_W-1:0]    m4_req_offset;
    reg  [2:0]           m4_req_burst_len;
    reg  [3:0]           m4_req_tid;
    reg  [DATA_W-1:0]    m4_req_wdata;
    wire                 m4_resp_valid;
    reg                  m4_resp_ready;
    wire [3:0]           m4_resp_tid;
    wire [2:0]           m4_resp_status;
    wire [DATA_W-1:0]    m4_resp_rdata;

    // Slaves
    wire                 s0_req_valid, s1_req_valid, s2_req_valid, s3_req_valid;
    reg                  s0_req_ready, s1_req_ready, s2_req_ready, s3_req_ready;
    wire                 s0_req_we,    s1_req_we,    s2_req_we,    s3_req_we;
    wire [STRB_W-1:0]    s0_req_wmask, s1_req_wmask, s2_req_wmask, s3_req_wmask;
    wire [ADDR_W-1:0]    s0_req_addr,  s1_req_addr,  s2_req_addr,  s3_req_addr;
    wire [2:0]           s0_req_burst_len, s1_req_burst_len, s2_req_burst_len, s3_req_burst_len;
    wire [DATA_W-1:0]    s0_req_wdata, s1_req_wdata, s2_req_wdata, s3_req_wdata;
    reg                  s0_resp_valid, s1_resp_valid, s2_resp_valid, s3_resp_valid;
    wire                 s0_resp_ready, s1_resp_ready, s2_resp_ready, s3_resp_ready;
    reg  [DATA_W-1:0]    s0_resp_rdata, s1_resp_rdata, s2_resp_rdata, s3_resp_rdata;
    reg                  s0_resp_err,   s1_resp_err,   s2_resp_err,   s3_resp_err;

    wire [2:0]           s0_grant_id, s1_grant_id, s2_grant_id, s3_grant_id;

    fmx_cap_noc #(
        .DATA_W   (DATA_W),
        .ADDR_W   (ADDR_W),
        .NUM_CAPS (NUM_CAPS),
        .BEAT_MAX (BEAT_MAX)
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

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer err_cnt;
    integer seen_s0_resp;
    integer seen_s3_resp;
    integer seen_hol_ok;
    integer i;

    task tick;
        begin
            @(posedge clk);
            #1;
        end
    endtask

    task clear_inputs;
        begin
            cap_cmd_valid     = 1'b0;
            cap_cmd_op        = 2'd0;
            cap_cmd_id        = 4'd0;
            cap_cmd_base      = 32'd0;
            cap_cmd_limit     = 32'd0;
            cap_cmd_rwx       = 3'd0;
            cap_cmd_new_owner = 3'd0;
            scrub_ack         = 1'b0;
            scrub_ack_id      = 4'd0;
            fault_clr         = 1'b0;

            m0_req_valid = 1'b0; m0_req_we = 1'b0; m0_req_wmask = 8'hFF; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd1; m0_req_offset = 32'd0; m0_req_burst_len = 3'd0; m0_req_tid = 4'd0; m0_req_wdata = 64'd0; m0_resp_ready = 1'b1;
            m1_req_valid = 1'b0; m1_req_we = 1'b0; m1_req_wmask = 8'hFF; m1_req_cap_id = 4'd0; m1_req_cap_epoch = 16'd1; m1_req_offset = 32'd0; m1_req_burst_len = 3'd0; m1_req_tid = 4'd0; m1_req_wdata = 64'd0; m1_resp_ready = 1'b1;
            m2_req_valid = 1'b0; m2_req_we = 1'b0; m2_req_wmask = 8'hFF; m2_req_cap_id = 4'd0; m2_req_cap_epoch = 16'd1; m2_req_offset = 32'd0; m2_req_burst_len = 3'd0; m2_req_tid = 4'd0; m2_req_wdata = 64'd0; m2_resp_ready = 1'b1;
            m3_req_valid = 1'b0; m3_req_we = 1'b0; m3_req_wmask = 8'hFF; m3_req_cap_id = 4'd0; m3_req_cap_epoch = 16'd1; m3_req_offset = 32'd0; m3_req_burst_len = 3'd0; m3_req_tid = 4'd0; m3_req_wdata = 64'd0; m3_resp_ready = 1'b1;
            m4_req_valid = 1'b0; m4_req_we = 1'b0; m4_req_wmask = 8'hFF; m4_req_cap_id = 4'd0; m4_req_cap_epoch = 16'd1; m4_req_offset = 32'd0; m4_req_burst_len = 3'd0; m4_req_tid = 4'd0; m4_req_wdata = 64'd0; m4_resp_ready = 1'b1;

            s0_req_ready = 1'b1; s0_resp_valid = 1'b0; s0_resp_rdata = 64'd0; s0_resp_err = 1'b0;
            s1_req_ready = 1'b1; s1_resp_valid = 1'b0; s1_resp_rdata = 64'd0; s1_resp_err = 1'b0;
            s2_req_ready = 1'b1; s2_resp_valid = 1'b0; s2_resp_rdata = 64'd0; s2_resp_err = 1'b0;
            s3_req_ready = 1'b1; s3_resp_valid = 1'b0; s3_resp_rdata = 64'd0; s3_resp_err = 1'b0;
        end
    endtask

    task cap_alloc;
        input [3:0]  cid;
        input [31:0] base;
        input [31:0] limit;
        input [2:0]  rwx;
        input [2:0]  owner;
        begin
            cap_cmd_valid     = 1'b1;
            cap_cmd_op        = CAP_OP_ALLOC;
            cap_cmd_id        = cid;
            cap_cmd_base      = base;
            cap_cmd_limit     = limit;
            cap_cmd_rwx       = rwx;
            cap_cmd_new_owner = owner;
            tick;
            cap_cmd_valid     = 1'b0;
            if (!cap_cmd_done || (cap_cmd_status != STATUS_OK)) begin
                $display("FAIL: cap_alloc cid=%0d status=%0d", cid, cap_cmd_status);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task cap_xfer;
        input [3:0] cid;
        input [2:0] new_owner;
        begin
            cap_cmd_valid     = 1'b1;
            cap_cmd_op        = CAP_OP_XFER;
            cap_cmd_id        = cid;
            cap_cmd_new_owner = new_owner;
            tick;
            cap_cmd_valid     = 1'b0;
            if (!cap_cmd_done || (cap_cmd_status != STATUS_OK)) begin
                $display("FAIL: cap_xfer cid=%0d status=%0d", cid, cap_cmd_status);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task wait_m0_resp;
        input [2:0]  exp_stat;
        input [3:0]  exp_tid;
        input [63:0] exp_data;
        input        chk_data;
        integer      to;
        begin
            to = 0;
            while (!m0_resp_valid && to < 20) begin
                tick;
                to = to + 1;
            end
            if (!m0_resp_valid) begin
                $display("FAIL: timeout waiting for m0_resp");
                err_cnt = err_cnt + 1;
            end else begin
                if (m0_resp_status != exp_stat) begin
                    $display("FAIL: m0_resp_status=%0d exp=%0d", m0_resp_status, exp_stat);
                    err_cnt = err_cnt + 1;
                end
                if (m0_resp_tid != exp_tid) begin
                    $display("FAIL: m0_resp_tid=%0d exp=%0d", m0_resp_tid, exp_tid);
                    err_cnt = err_cnt + 1;
                end
                if (chk_data && (m0_resp_rdata != exp_data)) begin
                    $display("FAIL: m0_resp_rdata=%h exp=%h", m0_resp_rdata, exp_data);
                    err_cnt = err_cnt + 1;
                end
            end
            tick;
        end
    endtask

    initial begin
        err_cnt = 0;
        clear_inputs;
        rst_n = 1'b0;
        tick;
        tick;
        rst_n = 1'b1;
        tick;

        // (a0) Verify post-reset crf_epoch == 16'd1 for all entries
        for (i = 0; i < NUM_CAPS; i = i + 1) begin
            if (u_dut.crf_epoch[i] !== 16'd1) begin
                $display("FAIL: (a0) post-reset crf_epoch[%0d]=%0d exp=1", i, u_dut.crf_epoch[i]);
                err_cnt = err_cnt + 1;
            end
        end

        // Allocate canonical capabilities covering S0, S1, S2, S3
        cap_alloc(4'd0, 32'h0000_0000, 32'h0004_0000, 3'b011, 3'd0); // S0 SRAM (RW, M0)
        cap_alloc(4'd1, 32'h1000_0000, 32'h1010_0000, 3'b011, 3'd0); // S1 PSRAM (RW, M0)
        cap_alloc(4'd2, 32'h4000_0000, 32'h4001_0000, 3'b011, 3'd0); // S2 Periph (RW, M0)
        cap_alloc(4'd3, 32'h5000_0000, 32'h5009_0000, 3'b011, 3'd0); // S3 GPU/BB (RW, M0)

        // (h) Verify CAP_OP_ALLOC rejects silent live overwrite with ERR_CAP_INVALID
        cap_cmd_valid     = 1'b1;
        cap_cmd_op        = CAP_OP_ALLOC;
        cap_cmd_id        = 4'd0;
        cap_cmd_base      = 32'h0001_0000;
        cap_cmd_limit     = 32'h0002_0000;
        cap_cmd_rwx       = 3'b011;
        cap_cmd_new_owner = 3'd1;
        tick;
        cap_cmd_valid     = 1'b0;
        if (!cap_cmd_done || (cap_cmd_status != ERR_CAP_INVALID)) begin
            $display("FAIL: (h) live CAP_OP_ALLOC overwrite not rejected (done=%b stat=%0d)", cap_cmd_done, cap_cmd_status);
            err_cnt = err_cnt + 1;
        end

        // (a) Full 32-bit reachability across S0/S1/S2/S3 via cap_id translation (epoch=1)
        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0100; m0_req_tid = 4'd1; m0_req_wdata = 64'h1111_2222_3333_4444;
        #1;
        if (!s0_req_valid || s0_req_addr != 32'h0000_0100) begin
            $display("FAIL: (a) S0 translation addr=%h valid=%b", s0_req_addr, s0_req_valid);
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        s0_resp_valid = 1'b1; s0_resp_rdata = 64'hA0A0_0000_0000_0001; tick; s0_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd1, 64'hA0A0_0000_0000_0001, 1'b1);

        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd1; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0002_0000; m0_req_tid = 4'd2;
        #1;
        if (!s1_req_valid || s1_req_addr != 32'h1002_0000) begin
            $display("FAIL: (a) S1 translation addr=%h valid=%b", s1_req_addr, s1_req_valid);
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        s1_resp_valid = 1'b1; s1_resp_rdata = 64'hB1B1_0000_0000_0002; tick; s1_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd2, 64'hB1B1_0000_0000_0002, 1'b1);

        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd2; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0020; m0_req_tid = 4'd3;
        #1;
        if (!s2_req_valid || s2_req_addr != 32'h4000_0020) begin
            $display("FAIL: (a) S2 translation addr=%h valid=%b", s2_req_addr, s2_req_valid);
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        s2_resp_valid = 1'b1; s2_resp_rdata = 64'hC2C2_0000_0000_0003; tick; s2_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd3, 64'hC2C2_0000_0000_0003, 1'b1);

        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd3; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0008_0010; m0_req_tid = 4'd4;
        #1;
        if (!s3_req_valid || s3_req_addr != 32'h5008_0010) begin
            $display("FAIL: (a) S3 translation addr=%h valid=%b", s3_req_addr, s3_req_valid);
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        s3_resp_valid = 1'b1; s3_resp_rdata = 64'hD3D3_0000_0000_0004; tick; s3_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd4, 64'hD3D3_0000_0000_0004, 1'b1);

        // (b) Zero-copy Fermix using(arena) CAP_XFER handoff M0 -> M2 with in-flight drain
        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0200; m0_req_tid = 4'd5;
        #1;
        if (!s0_req_valid) begin $display("FAIL: (b) in-flight req not issued"); err_cnt = err_cnt + 1; end
        tick; m0_req_valid = 1'b0;

        cap_xfer(4'd0, 3'd2);

        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0208; m0_req_tid = 4'd6;
        #1;
        if (s0_req_valid) begin
            $display("FAIL: (b) admission allowed during transfer_pending drain");
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        wait_m0_resp(ERR_CAP_INVALID, 4'd6, 64'd0, 1'b0);

        s0_resp_valid = 1'b1; s0_resp_rdata = 64'h5555_6666_7777_8888; tick; s0_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd5, 64'h5555_6666_7777_8888, 1'b1);
        tick; // allow atomic flip & epoch increment (1 -> 2)

        // (c) Stale-epoch ABA/TOCTOU rejection (M2 tries epoch 1 after XFER bumped to epoch 2)
        m2_req_valid = 1'b1; m2_req_we = 1'b1; m2_req_cap_id = 4'd0; m2_req_cap_epoch = 16'd1;
        m2_req_offset = 32'h0000_0200; m2_req_tid = 4'd7;
        #1;
        if (s0_req_valid) begin
            $display("FAIL: (c) stale epoch reached slave");
            err_cnt = err_cnt + 1;
        end
        tick; m2_req_valid = 1'b0;
        tick;
        if (!m2_resp_valid || (m2_resp_status != ERR_CAP_EPOCH)) begin
            $display("FAIL: (c) expected ERR_CAP_EPOCH got valid=%b stat=%0d", m2_resp_valid, m2_resp_status);
            err_cnt = err_cnt + 1;
        end
        tick;

        // M2 with fresh epoch 2 succeeds as new owner
        m2_req_valid = 1'b1; m2_req_we = 1'b1; m2_req_cap_id = 4'd0; m2_req_cap_epoch = 16'd2;
        m2_req_offset = 32'h0000_0200; m2_req_tid = 4'd8;
        #1;
        if (!s0_req_valid) begin
            $display("FAIL: (b) M2 fresh epoch 2 blocked");
            err_cnt = err_cnt + 1;
        end
        tick; m2_req_valid = 1'b0;
        s0_resp_valid = 1'b1; s0_resp_rdata = 64'hCAFE_BABE_0000_0008; tick; s0_resp_valid = 1'b0;
        tick; tick;

        // (d) Out-of-bounds & permission violation blocking (never asserts slave req_valid)
        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd2;
        m0_req_offset = 32'h0000_0000; m0_req_tid = 4'd9;
        #1;
        if (s0_req_valid) begin
            $display("FAIL: (d) unowned write asserted s0_req_valid");
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        wait_m0_resp(ERR_CAP_PERM, 4'd9, 64'd0, 1'b0);

        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd1; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0010_0000; m0_req_tid = 4'd10;
        #1;
        if (s1_req_valid) begin
            $display("FAIL: (d) OOB write asserted s1_req_valid");
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        wait_m0_resp(ERR_CAP_BOUNDS, 4'd10, 64'd0, 1'b0);

        // (e) Concurrent S0+S3 responses to M0 with resp_ready backpressure (ZERO drops)
        cap_xfer(4'd0, 3'd0); tick; tick; // epoch becomes 3
        m0_req_valid = 1'b1; m0_req_we = 1'b0; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd3;
        m0_req_offset = 32'h0000_0040; m0_req_tid = 4'd11;
        tick; m0_req_valid = 1'b0;

        m0_req_valid = 1'b1; m0_req_we = 1'b0; m0_req_cap_id = 4'd3; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0040; m0_req_tid = 4'd12;
        tick; m0_req_valid = 1'b0;

        m0_resp_ready = 1'b0;
        s0_resp_valid = 1'b1; s0_resp_rdata = 64'h0000_0000_5050_0000;
        s3_resp_valid = 1'b1; s3_resp_rdata = 64'h0000_0000_5353_0003;
        tick;
        s0_resp_valid = 1'b0;
        s3_resp_valid = 1'b0;
        tick;
        if (!m0_resp_valid) begin
            $display("FAIL: (e) m0_resp_valid dropped under backpressure");
            err_cnt = err_cnt + 1;
        end
        m0_resp_ready = 1'b1;
        seen_s0_resp = 0;
        seen_s3_resp = 0;
        repeat (6) begin
            if (m0_resp_valid && m0_resp_ready) begin
                if (m0_resp_tid == 4'd11) seen_s0_resp = seen_s0_resp + 1;
                if (m0_resp_tid == 4'd12) seen_s3_resp = seen_s3_resp + 1;
            end
            tick;
        end
        if ((seen_s0_resp != 1) || (seen_s3_resp != 1)) begin
            $display("FAIL: (e) concurrent S0+S3 responses dropped/duplicated s0=%0d s3=%0d", seen_s0_resp, seen_s3_resp);
            err_cnt = err_cnt + 1;
        end

        // (f) 16-bit epoch wrap 0xFFFF -> 0x0001 scrub lock + same-cycle scrub_ack survival
        cap_alloc(4'd4, 32'h0001_0000, 32'h0002_0000, 3'b011, 3'd0);
        u_dut.crf_epoch[4] = 16'hFFFF;
        cap_xfer(4'd4, 3'd1);
        // Assert scrub_ack on the EXACT cycle the wrap completes
        scrub_ack    = 1'b1;
        scrub_ack_id = 4'd4;
        tick;
        scrub_ack    = 1'b0;
        if (!epoch_wrap_scrub || !cap_scrub_vec[4]) begin
            $display("FAIL: (f) same-cycle scrub_ack cleared wrap scrub lock!");
            err_cnt = err_cnt + 1;
        end
        if (u_dut.crf_epoch[4] !== 16'h0001) begin
            $display("FAIL: (f) wrapped crf_epoch[4]=0x%04X exp=0x0001", u_dut.crf_epoch[4]);
            err_cnt = err_cnt + 1;
        end
        // Verify reuse blocked while scrub lock is active
        m1_req_valid = 1'b1; m1_req_we = 1'b1; m1_req_cap_id = 4'd4; m1_req_cap_epoch = 16'd1;
        m1_req_offset = 32'h0000_0000; m1_req_tid = 4'd13;
        #1;
        if (s0_req_valid) begin
            $display("FAIL: (f) scrub-locked cap reached slave");
            err_cnt = err_cnt + 1;
        end
        tick; m1_req_valid = 1'b0;
        tick;
        if (!m1_resp_valid || (m1_resp_status != ERR_CAP_SCRUB)) begin
            $display("FAIL: (f) expected ERR_CAP_SCRUB got valid=%b stat=%0d", m1_resp_valid, m1_resp_status);
            err_cnt = err_cnt + 1;
        end
        // Subsequent scrub_ack releases lock cleanly
        scrub_ack = 1'b1; scrub_ack_id = 4'd4; tick; scrub_ack = 1'b0; tick;
        if (cap_scrub_vec[4]) begin
            $display("FAIL: (f) scrub_ack did not clear cap_scrub_vec[4]");
            err_cnt = err_cnt + 1;
        end

        // (g) 64B (8-beat x 64b) burst acceptance
        m0_req_valid = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd1; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0000_0000; m0_req_burst_len = 3'd7;
        m0_req_tid = 4'd14;
        #1;
        if (!s1_req_valid || (s1_req_burst_len != 3'd7)) begin
            $display("FAIL: (g) 64B burst rejected valid=%b len=%0d", s1_req_valid, s1_req_burst_len);
            err_cnt = err_cnt + 1;
        end
        tick; m0_req_valid = 1'b0;
        s1_resp_valid = 1'b1; s1_resp_rdata = 64'h0000_0000_0000_0064; tick; s1_resp_valid = 1'b0;
        wait_m0_resp(STATUS_OK, 4'd14, 64'h0000_0000_0000_0064, 1'b1);

        // (i) HoL fairness: continuous error injection on M0 must NOT starve S0 response pop
        // Queue a valid S0 read for M0
        m0_req_valid = 1'b1; m0_req_we = 1'b0; m0_req_cap_id = 4'd0; m0_req_cap_epoch = 16'd3;
        m0_req_offset = 32'h0000_0080; m0_req_burst_len = 3'd0; m0_req_tid = 4'd15;
        tick; m0_req_valid = 1'b0;
        // Return S0 response into FIFO while M0 continuously injects unmapped/OOB errors
        s0_resp_valid = 1'b1; s0_resp_rdata = 64'hFACE_FEED_1234_5678;
        m0_req_valid  = 1'b1; m0_req_we = 1'b1; m0_req_cap_id = 4'd1; m0_req_cap_epoch = 16'd1;
        m0_req_offset = 32'h0010_0000; m0_req_tid = 4'd1; // OOB error every cycle
        tick;
        s0_resp_valid = 1'b0;
        seen_hol_ok = 0;
        repeat (6) begin
            if (m0_resp_valid && m0_resp_ready && (m0_resp_status == STATUS_OK) && (m0_resp_tid == 4'd15)) begin
                seen_hol_ok = seen_hol_ok + 1;
            end
            tick;
        end
        m0_req_valid = 1'b0;
        if (seen_hol_ok != 1) begin
            $display("FAIL: (i) HoL starvation detected, seen_hol_ok=%0d exp=1", seen_hol_ok);
            err_cnt = err_cnt + 1;
        end
        tick; tick;

        // (j) M4 baseband DMA authorized access + cross-owner fault isolation (fault_master_id == 3'd4)
        cap_alloc(4'd5, 32'h5008_0000, 32'h5009_0000, 3'b011, 3'd4); // BB DMA cap owned by M4
        m4_req_valid = 1'b1; m4_req_we = 1'b1; m4_req_cap_id = 4'd5; m4_req_cap_epoch = 16'd1;
        m4_req_offset = 32'h0000_0010; m4_req_burst_len = 3'd0; m4_req_tid = 4'd2;
        m4_req_wdata = 64'hBB00_1122_3344_5566;
        #1;
        if (!s3_req_valid || (s3_grant_id != 3'd4) || (s3_req_addr != 32'h5008_0010)) begin
            $display("FAIL: (j) M4 authorized BB write failed valid=%b gid=%0d addr=%h", s3_req_valid, s3_grant_id, s3_req_addr);
            err_cnt = err_cnt + 1;
        end
        tick; m4_req_valid = 1'b0;
        s3_resp_valid = 1'b1; s3_resp_rdata = 64'hBBAA_0000_0000_0002; tick; s3_resp_valid = 1'b0;
        tick;
        if (!m4_resp_valid || (m4_resp_status != STATUS_OK) || (m4_resp_tid != 4'd2)) begin
            $display("FAIL: (j) M4 response failed valid=%b stat=%0d tid=%0d", m4_resp_valid, m4_resp_status, m4_resp_tid);
            err_cnt = err_cnt + 1;
        end
        tick;

        // Cross-owner fault: M4 attempts write to cap 0 owned by M0
        fault_clr = 1'b1; tick; fault_clr = 1'b0;
        m4_req_valid = 1'b1; m4_req_we = 1'b1; m4_req_cap_id = 4'd0; m4_req_cap_epoch = 16'd3;
        m4_req_offset = 32'h0000_0000; m4_req_tid = 4'd3;
        #1;
        if (s0_req_valid) begin
            $display("FAIL: (j) M4 cross-owner write asserted s0_req_valid");
            err_cnt = err_cnt + 1;
        end
        tick; m4_req_valid = 1'b0;
        tick;
        if (!cap_fault || (fault_master_id != 3'd4) || (fault_status != ERR_CAP_PERM)) begin
            $display("FAIL: (j) expected fault_master_id=4 ERR_CAP_PERM got fault=%b mid=%0d stat=%0d",
                     cap_fault, fault_master_id, fault_status);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("PASS: tb_fmx_cap_noc");
        end else begin
            $display("FAIL: tb_fmx_cap_noc errors=%0d", err_cnt);
            $fatal(1);
        end
        $finish;
    end

endmodule
