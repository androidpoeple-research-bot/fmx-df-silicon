// FMX SoC v2: 5-Master x 4-Slave 64-bit Pipelined Capability-Token NoC
// Pure Synthesizable Verilog-2005 RTL (zero latches, zero combinational loops)
//
// Masters:
//   M0: FMX-Ultra Host CPU
//   M1: FMX-Pro Realtime / Baseband DSP
//   M2: FMX-G GPU DMA
//   M3: FMX-Nano Security / PMU
//   M4: FMX-BB Baseband Modem DMA (isolated master domain)
//
// Canonical Memory Map:
//   S0: 0x0000_0000 .. 0x000F_FFFF (256KB SRAM window)
//   S1: 0x1000_0000 .. 0x3FFF_FFFF (OPI PSRAM 0x1xxx / QSPI XIP 0x2xxx)
//   S2: 0x4000_0000 .. 0x400F_FFFF (Peripherals / CSR)
//   S3: 0x5000_0000 .. 0x500F_FFFF (GPU 0x5000_0000, BB 0x5008_0000)
//
// Key Security & Reliability Features:
//   - Centralized 16-entry Capability Register File (CRF), reset epoch = 1
//   - In-band cap_id + cap_epoch validation on every request
//   - Overflow-safe bounds checking: eff_addr >= base && eff_addr < limit
//     && (eff_addr + beat_bytes) <= limit
//   - Permission checking: write requires rwx[1] && (owner_mid == mid); read requires rwx[0]
//   - CAP_OP_ALLOC rejects silent live overwrite (crf_valid already set)
//   - Atomic CAP_XFER / CAP_REVOKE with immediate transfer_pending admission block,
//     in-flight drain, epoch increment, and 16-bit epoch-wrap scrub lock (0xFFFF -> 0x0001)
//     with scrub_ack race guard (same-cycle wrap-set takes precedence)
//   - Credit-keyed per-slave request tracker & response FIFOs (depth 4 per slave)
//   - 5-way round-robin request arbitration (rr_arb5) and 4-way response arbitration
//     with per-master HoL fairness toggle (err_prio_q)

`timescale 1ns/1ps

module fmx_cap_noc #(
    parameter DATA_W   = 64,
    parameter ADDR_W   = 32,
    parameter NUM_CAPS = 16,
    parameter BEAT_MAX = 8
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Capability Control Port (CAP_ALLOC / CAP_XFER / CAP_REVOKE)
    input  wire                  cap_cmd_valid,
    output wire                  cap_cmd_ready,
    input  wire [1:0]            cap_cmd_op,
    input  wire [3:0]            cap_cmd_id,
    input  wire [ADDR_W-1:0]     cap_cmd_base,
    input  wire [ADDR_W-1:0]     cap_cmd_limit,
    input  wire [2:0]            cap_cmd_rwx,
    input  wire [2:0]            cap_cmd_new_owner,
    output reg                   cap_cmd_done,
    output reg  [2:0]            cap_cmd_status,

    // Epoch-wrap scrub release handshake
    input  wire                  scrub_ack,
    input  wire [3:0]            scrub_ack_id,
    output wire                  epoch_wrap_scrub,
    output wire [NUM_CAPS-1:0]   cap_scrub_vec,

    // Fault telemetry
    output reg                   cap_fault,
    output reg  [2:0]            fault_master_id,
    output reg  [3:0]            fault_cap_id,
    output reg  [ADDR_W-1:0]     fault_addr,
    output reg  [2:0]            fault_status,
    output reg                   fault_is_write,
    output reg  [31:0]           fault_cnt,
    input  wire                  fault_clr,

    // Master 0: FMX-Ultra Host CPU
    input  wire                  m0_req_valid,
    output wire                  m0_req_ready,
    input  wire                  m0_req_we,
    input  wire [DATA_W/8-1:0]   m0_req_wmask,
    input  wire [3:0]            m0_req_cap_id,
    input  wire [15:0]           m0_req_cap_epoch,
    input  wire [ADDR_W-1:0]     m0_req_offset,
    input  wire [2:0]            m0_req_burst_len,
    input  wire [3:0]            m0_req_tid,
    input  wire [DATA_W-1:0]     m0_req_wdata,
    output reg                   m0_resp_valid,
    input  wire                  m0_resp_ready,
    output reg  [3:0]            m0_resp_tid,
    output reg  [2:0]            m0_resp_status,
    output reg  [DATA_W-1:0]     m0_resp_rdata,

    // Master 1: FMX-Pro Realtime / DSP
    input  wire                  m1_req_valid,
    output wire                  m1_req_ready,
    input  wire                  m1_req_we,
    input  wire [DATA_W/8-1:0]   m1_req_wmask,
    input  wire [3:0]            m1_req_cap_id,
    input  wire [15:0]           m1_req_cap_epoch,
    input  wire [ADDR_W-1:0]     m1_req_offset,
    input  wire [2:0]            m1_req_burst_len,
    input  wire [3:0]            m1_req_tid,
    input  wire [DATA_W-1:0]     m1_req_wdata,
    output reg                   m1_resp_valid,
    input  wire                  m1_resp_ready,
    output reg  [3:0]            m1_resp_tid,
    output reg  [2:0]            m1_resp_status,
    output reg  [DATA_W-1:0]     m1_resp_rdata,

    // Master 2: FMX-G GPU DMA
    input  wire                  m2_req_valid,
    output wire                  m2_req_ready,
    input  wire                  m2_req_we,
    input  wire [DATA_W/8-1:0]   m2_req_wmask,
    input  wire [3:0]            m2_req_cap_id,
    input  wire [15:0]           m2_req_cap_epoch,
    input  wire [ADDR_W-1:0]     m2_req_offset,
    input  wire [2:0]            m2_req_burst_len,
    input  wire [3:0]            m2_req_tid,
    input  wire [DATA_W-1:0]     m2_req_wdata,
    output reg                   m2_resp_valid,
    input  wire                  m2_resp_ready,
    output reg  [3:0]            m2_resp_tid,
    output reg  [2:0]            m2_resp_status,
    output reg  [DATA_W-1:0]     m2_resp_rdata,

    // Master 3: FMX-Nano Security / PMU
    input  wire                  m3_req_valid,
    output wire                  m3_req_ready,
    input  wire                  m3_req_we,
    input  wire [DATA_W/8-1:0]   m3_req_wmask,
    input  wire [3:0]            m3_req_cap_id,
    input  wire [15:0]           m3_req_cap_epoch,
    input  wire [ADDR_W-1:0]     m3_req_offset,
    input  wire [2:0]            m3_req_burst_len,
    input  wire [3:0]            m3_req_tid,
    input  wire [DATA_W-1:0]     m3_req_wdata,
    output reg                   m3_resp_valid,
    input  wire                  m3_resp_ready,
    output reg  [3:0]            m3_resp_tid,
    output reg  [2:0]            m3_resp_status,
    output reg  [DATA_W-1:0]     m3_resp_rdata,

    // Master 4: FMX-BB Baseband Modem DMA
    input  wire                  m4_req_valid,
    output wire                  m4_req_ready,
    input  wire                  m4_req_we,
    input  wire [DATA_W/8-1:0]   m4_req_wmask,
    input  wire [3:0]            m4_req_cap_id,
    input  wire [15:0]           m4_req_cap_epoch,
    input  wire [ADDR_W-1:0]     m4_req_offset,
    input  wire [2:0]            m4_req_burst_len,
    input  wire [3:0]            m4_req_tid,
    input  wire [DATA_W-1:0]     m4_req_wdata,
    output reg                   m4_resp_valid,
    input  wire                  m4_resp_ready,
    output reg  [3:0]            m4_resp_tid,
    output reg  [2:0]            m4_resp_status,
    output reg  [DATA_W-1:0]     m4_resp_rdata,

    // Slave 0: 0x0000_0000 .. 0x000F_FFFF (256KB SRAM window)
    output wire                  s0_req_valid,
    input  wire                  s0_req_ready,
    output wire                  s0_req_we,
    output wire [DATA_W/8-1:0]   s0_req_wmask,
    output wire [ADDR_W-1:0]     s0_req_addr,
    output wire [2:0]            s0_req_burst_len,
    output wire [DATA_W-1:0]     s0_req_wdata,
    input  wire                  s0_resp_valid,
    output wire                  s0_resp_ready,
    input  wire [DATA_W-1:0]     s0_resp_rdata,
    input  wire                  s0_resp_err,

    // Slave 1: 0x1000_0000 .. 0x3FFF_FFFF (OPI PSRAM / QSPI)
    output wire                  s1_req_valid,
    input  wire                  s1_req_ready,
    output wire                  s1_req_we,
    output wire [DATA_W/8-1:0]   s1_req_wmask,
    output wire [ADDR_W-1:0]     s1_req_addr,
    output wire [2:0]            s1_req_burst_len,
    output wire [DATA_W-1:0]     s1_req_wdata,
    input  wire                  s1_resp_valid,
    output wire                  s1_resp_ready,
    input  wire [DATA_W-1:0]     s1_resp_rdata,
    input  wire                  s1_resp_err,

    // Slave 2: 0x4000_0000 .. 0x400F_FFFF (Peripherals / CSR)
    output wire                  s2_req_valid,
    input  wire                  s2_req_ready,
    output wire                  s2_req_we,
    output wire [DATA_W/8-1:0]   s2_req_wmask,
    output wire [ADDR_W-1:0]     s2_req_addr,
    output wire [2:0]            s2_req_burst_len,
    output wire [DATA_W-1:0]     s2_req_wdata,
    input  wire                  s2_resp_valid,
    output wire                  s2_resp_ready,
    input  wire [DATA_W-1:0]     s2_resp_rdata,
    input  wire                  s2_resp_err,

    // Slave 3: 0x5000_0000 .. 0x500F_FFFF (GPU 0x5000_0000, BB 0x5008_0000)
    output wire                  s3_req_valid,
    input  wire                  s3_req_ready,
    output wire                  s3_req_we,
    output wire [DATA_W/8-1:0]   s3_req_wmask,
    output wire [ADDR_W-1:0]     s3_req_addr,
    output wire [2:0]            s3_req_burst_len,
    output wire [DATA_W-1:0]     s3_req_wdata,
    input  wire                  s3_resp_valid,
    output wire                  s3_resp_ready,
    input  wire [DATA_W-1:0]     s3_resp_rdata,
    input  wire                  s3_resp_err,

    // Per-slave round-robin grant observability (3-bit for M0..M4)
    output wire [2:0]            s0_grant_id,
    output wire [2:0]            s1_grant_id,
    output wire [2:0]            s2_grant_id,
    output wire [2:0]            s3_grant_id
);

    // -------------------------------------------------------------------------
    // Local Parameters & Constants
    // -------------------------------------------------------------------------
    localparam STRB_W     = DATA_W / 8;
    localparam FIFO_DEPTH = 4;
    localparam TRK_W      = 11;             // {mid[2:0], tid[3:0], cap_id[3:0]}
    localparam RSP_W      = 10 + DATA_W;    // {mid[2:0], tid[3:0], status[2:0], rdata[DATA_W-1:0]}

    // Capability Control Operations
    localparam [1:0] CAP_OP_ALLOC  = 2'd0;
    localparam [1:0] CAP_OP_XFER   = 2'd1;
    localparam [1:0] CAP_OP_REVOKE = 2'd2;

    // Response / Fault Status Codes
    localparam [2:0] STATUS_OK              = 3'd0;
    localparam [2:0] ERR_CAP_INVALID        = 3'd1;
    localparam [2:0] ERR_CAP_EPOCH          = 3'd2;
    localparam [2:0] ERR_CAP_BOUNDS         = 3'd3;
    localparam [2:0] ERR_CAP_PERM           = 3'd4;
    localparam [2:0] ERR_UNMAPPED           = 3'd5;
    localparam [2:0] ERR_SLAVE              = 3'd6;
    localparam [2:0] ERR_CAP_SCRUB          = 3'd7;

    localparam [DATA_W-1:0] FAULT_MAGIC     = 32'hDEAD_FA11;

    // -------------------------------------------------------------------------
    // Helper Functions (pure Verilog-2005)
    // -------------------------------------------------------------------------
    function [3:0] decode_slave_oh;
        input [ADDR_W-1:0] addr;
        begin
            if (addr[31:20] == 12'h000) begin
                decode_slave_oh = 4'b0001; // S0: 0x0000_0000 .. 0x000F_FFFF
            end else if ((addr >= 32'h1000_0000) && (addr <= 32'h3FFF_FFFF)) begin
                decode_slave_oh = 4'b0010; // S1: 0x1000_0000 .. 0x3FFF_FFFF
            end else if (addr[31:20] == 12'h400) begin
                decode_slave_oh = 4'b0100; // S2: 0x4000_0000 .. 0x400F_FFFF
            end else if (addr[31:20] == 12'h500) begin
                decode_slave_oh = 4'b1000; // S3: 0x5000_0000 .. 0x500F_FFFF
            end else begin
                decode_slave_oh = 4'b0000; // Unmapped
            end
        end
    endfunction

    function [1:0] oh_to_id;
        input [3:0] oh;
        begin
            case (oh)
                4'b0001: oh_to_id = 2'd0;
                4'b0010: oh_to_id = 2'd1;
                4'b0100: oh_to_id = 2'd2;
                4'b1000: oh_to_id = 2'd3;
                default: oh_to_id = 2'd0;
            endcase
        end
    endfunction

    function [2:0] oh_to_id5;
        input [4:0] oh;
        begin
            case (oh)
                5'b00001: oh_to_id5 = 3'd0;
                5'b00010: oh_to_id5 = 3'd1;
                5'b00100: oh_to_id5 = 3'd2;
                5'b01000: oh_to_id5 = 3'd3;
                5'b10000: oh_to_id5 = 3'd4;
                default:  oh_to_id5 = 3'd0;
            endcase
        end
    endfunction

    function [3:0] rr_arb4;
        input [3:0] req;
        input [1:0] ptr;
        reg [3:0] g;
        begin
            g = 4'b0000;
            case (ptr)
                2'd0: begin
                    if      (req[0]) g = 4'b0001;
                    else if (req[1]) g = 4'b0010;
                    else if (req[2]) g = 4'b0100;
                    else if (req[3]) g = 4'b1000;
                end
                2'd1: begin
                    if      (req[1]) g = 4'b0010;
                    else if (req[2]) g = 4'b0100;
                    else if (req[3]) g = 4'b1000;
                    else if (req[0]) g = 4'b0001;
                end
                2'd2: begin
                    if      (req[2]) g = 4'b0100;
                    else if (req[3]) g = 4'b1000;
                    else if (req[0]) g = 4'b0001;
                    else if (req[1]) g = 4'b0010;
                end
                default: begin
                    if      (req[3]) g = 4'b1000;
                    else if (req[0]) g = 4'b0001;
                    else if (req[1]) g = 4'b0010;
                    else if (req[2]) g = 4'b0100;
                end
            endcase
            rr_arb4 = g;
        end
    endfunction

    function [4:0] rr_arb5;
        input [4:0] req;
        input [2:0] ptr;
        reg [4:0] g;
        begin
            g = 5'b00000;
            case (ptr)
                3'd0: begin
                    if      (req[0]) g = 5'b00001;
                    else if (req[1]) g = 5'b00010;
                    else if (req[2]) g = 5'b00100;
                    else if (req[3]) g = 5'b01000;
                    else if (req[4]) g = 5'b10000;
                end
                3'd1: begin
                    if      (req[1]) g = 5'b00010;
                    else if (req[2]) g = 5'b00100;
                    else if (req[3]) g = 5'b01000;
                    else if (req[4]) g = 5'b10000;
                    else if (req[0]) g = 5'b00001;
                end
                3'd2: begin
                    if      (req[2]) g = 5'b00100;
                    else if (req[3]) g = 5'b01000;
                    else if (req[4]) g = 5'b10000;
                    else if (req[0]) g = 5'b00001;
                    else if (req[1]) g = 5'b00010;
                end
                3'd3: begin
                    if      (req[3]) g = 5'b01000;
                    else if (req[4]) g = 5'b10000;
                    else if (req[0]) g = 5'b00001;
                    else if (req[1]) g = 5'b00010;
                    else if (req[2]) g = 5'b00100;
                end
                default: begin
                    if      (req[4]) g = 5'b10000;
                    else if (req[0]) g = 5'b00001;
                    else if (req[1]) g = 5'b00010;
                    else if (req[2]) g = 5'b00100;
                    else if (req[3]) g = 5'b01000;
                end
            endcase
            rr_arb5 = g;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Centralized 16-entry Capability Register File (CRF)
    // -------------------------------------------------------------------------
    reg [ADDR_W-1:0]   crf_base              [0:NUM_CAPS-1];
    reg [ADDR_W-1:0]   crf_limit             [0:NUM_CAPS-1];
    reg [2:0]          crf_rwx               [0:NUM_CAPS-1];
    reg [NUM_CAPS-1:0] crf_valid;
    reg [2:0]          crf_owner_mid         [0:NUM_CAPS-1];
    reg [NUM_CAPS-1:0] crf_transfer_pending;
    reg [15:0]         crf_epoch             [0:NUM_CAPS-1];
    reg [3:0]          crf_in_flight_cnt     [0:NUM_CAPS-1];
    reg [NUM_CAPS-1:0] crf_epoch_wrap_scrub;
    reg [NUM_CAPS-1:0] crf_pending_is_revoke;
    reg [2:0]          crf_pending_new_owner [0:NUM_CAPS-1];

    assign cap_scrub_vec    = crf_epoch_wrap_scrub;
    assign epoch_wrap_scrub = |crf_epoch_wrap_scrub;

    // Capability command ready whenever no other command stalls it
    assign cap_cmd_ready = 1'b1;

    // -------------------------------------------------------------------------
    // Per-Master Capability Lookup, Address Translation & Security Checks
    // -------------------------------------------------------------------------
    wire [ADDR_W-1:0] m0_base  = crf_base[m0_req_cap_id];
    wire [ADDR_W-1:0] m0_limit = crf_limit[m0_req_cap_id];
    wire [2:0]        m0_rwx   = crf_rwx[m0_req_cap_id];
    wire              m0_valid = crf_valid[m0_req_cap_id];
    wire [2:0]        m0_owner = crf_owner_mid[m0_req_cap_id];
    wire              m0_xpend = crf_transfer_pending[m0_req_cap_id];
    wire [15:0]       m0_epoch = crf_epoch[m0_req_cap_id];
    wire [3:0]        m0_ifcnt = crf_in_flight_cnt[m0_req_cap_id];
    wire              m0_scrub = crf_epoch_wrap_scrub[m0_req_cap_id];

    wire [ADDR_W-1:0] m1_base  = crf_base[m1_req_cap_id];
    wire [ADDR_W-1:0] m1_limit = crf_limit[m1_req_cap_id];
    wire [2:0]        m1_rwx   = crf_rwx[m1_req_cap_id];
    wire              m1_valid = crf_valid[m1_req_cap_id];
    wire [2:0]        m1_owner = crf_owner_mid[m1_req_cap_id];
    wire              m1_xpend = crf_transfer_pending[m1_req_cap_id];
    wire [15:0]       m1_epoch = crf_epoch[m1_req_cap_id];
    wire [3:0]        m1_ifcnt = crf_in_flight_cnt[m1_req_cap_id];
    wire              m1_scrub = crf_epoch_wrap_scrub[m1_req_cap_id];

    wire [ADDR_W-1:0] m2_base  = crf_base[m2_req_cap_id];
    wire [ADDR_W-1:0] m2_limit = crf_limit[m2_req_cap_id];
    wire [2:0]        m2_rwx   = crf_rwx[m2_req_cap_id];
    wire              m2_valid = crf_valid[m2_req_cap_id];
    wire [2:0]        m2_owner = crf_owner_mid[m2_req_cap_id];
    wire              m2_xpend = crf_transfer_pending[m2_req_cap_id];
    wire [15:0]       m2_epoch = crf_epoch[m2_req_cap_id];
    wire [3:0]        m2_ifcnt = crf_in_flight_cnt[m2_req_cap_id];
    wire              m2_scrub = crf_epoch_wrap_scrub[m2_req_cap_id];

    wire [ADDR_W-1:0] m3_base  = crf_base[m3_req_cap_id];
    wire [ADDR_W-1:0] m3_limit = crf_limit[m3_req_cap_id];
    wire [2:0]        m3_rwx   = crf_rwx[m3_req_cap_id];
    wire              m3_valid = crf_valid[m3_req_cap_id];
    wire [2:0]        m3_owner = crf_owner_mid[m3_req_cap_id];
    wire              m3_xpend = crf_transfer_pending[m3_req_cap_id];
    wire [15:0]       m3_epoch = crf_epoch[m3_req_cap_id];
    wire [3:0]        m3_ifcnt = crf_in_flight_cnt[m3_req_cap_id];
    wire              m3_scrub = crf_epoch_wrap_scrub[m3_req_cap_id];

    wire [ADDR_W-1:0] m4_base  = crf_base[m4_req_cap_id];
    wire [ADDR_W-1:0] m4_limit = crf_limit[m4_req_cap_id];
    wire [2:0]        m4_rwx   = crf_rwx[m4_req_cap_id];
    wire              m4_valid = crf_valid[m4_req_cap_id];
    wire [2:0]        m4_owner = crf_owner_mid[m4_req_cap_id];
    wire              m4_xpend = crf_transfer_pending[m4_req_cap_id];
    wire [15:0]       m4_epoch = crf_epoch[m4_req_cap_id];
    wire [3:0]        m4_ifcnt = crf_in_flight_cnt[m4_req_cap_id];
    wire              m4_scrub = crf_epoch_wrap_scrub[m4_req_cap_id];

    // Effective address calculation (33-bit to detect wraparound overflow)
    wire [ADDR_W:0] m0_eff_ext = {1'b0, m0_base} + {1'b0, m0_req_offset};
    wire [ADDR_W:0] m1_eff_ext = {1'b0, m1_base} + {1'b0, m1_req_offset};
    wire [ADDR_W:0] m2_eff_ext = {1'b0, m2_base} + {1'b0, m2_req_offset};
    wire [ADDR_W:0] m3_eff_ext = {1'b0, m3_base} + {1'b0, m3_req_offset};
    wire [ADDR_W:0] m4_eff_ext = {1'b0, m4_base} + {1'b0, m4_req_offset};

    wire [ADDR_W-1:0] m0_eff_addr = m0_eff_ext[ADDR_W-1:0];
    wire [ADDR_W-1:0] m1_eff_addr = m1_eff_ext[ADDR_W-1:0];
    wire [ADDR_W-1:0] m2_eff_addr = m2_eff_ext[ADDR_W-1:0];
    wire [ADDR_W-1:0] m3_eff_addr = m3_eff_ext[ADDR_W-1:0];
    wire [ADDR_W-1:0] m4_eff_addr = m4_eff_ext[ADDR_W-1:0];

    // Beat byte span: (burst_len + 1) * STRB_W (max 64B for DATA_W=64, BEAT_MAX=8)
    wire [ADDR_W-1:0] m0_beat_bytes = ({28'd0, ({1'b0, m0_req_burst_len} + 4'd1)}) * STRB_W;
    wire [ADDR_W-1:0] m1_beat_bytes = ({28'd0, ({1'b0, m1_req_burst_len} + 4'd1)}) * STRB_W;
    wire [ADDR_W-1:0] m2_beat_bytes = ({28'd0, ({1'b0, m2_req_burst_len} + 4'd1)}) * STRB_W;
    wire [ADDR_W-1:0] m3_beat_bytes = ({28'd0, ({1'b0, m3_req_burst_len} + 4'd1)}) * STRB_W;
    wire [ADDR_W-1:0] m4_beat_bytes = ({28'd0, ({1'b0, m4_req_burst_len} + 4'd1)}) * STRB_W;

    wire [ADDR_W:0] m0_end_ext = {1'b0, m0_eff_addr} + {1'b0, m0_beat_bytes};
    wire [ADDR_W:0] m1_end_ext = {1'b0, m1_eff_addr} + {1'b0, m1_beat_bytes};
    wire [ADDR_W:0] m2_end_ext = {1'b0, m2_eff_addr} + {1'b0, m2_beat_bytes};
    wire [ADDR_W:0] m3_end_ext = {1'b0, m3_eff_addr} + {1'b0, m3_beat_bytes};
    wire [ADDR_W:0] m4_end_ext = {1'b0, m4_eff_addr} + {1'b0, m4_beat_bytes};

    wire m0_burst_ok = ({1'b0, m0_req_burst_len} < BEAT_MAX);
    wire m1_burst_ok = ({1'b0, m1_req_burst_len} < BEAT_MAX);
    wire m2_burst_ok = ({1'b0, m2_req_burst_len} < BEAT_MAX);
    wire m3_burst_ok = ({1'b0, m3_req_burst_len} < BEAT_MAX);
    wire m4_burst_ok = ({1'b0, m4_req_burst_len} < BEAT_MAX);

    wire [3:0] m0_dec = decode_slave_oh(m0_eff_addr);
    wire [3:0] m1_dec = decode_slave_oh(m1_eff_addr);
    wire [3:0] m2_dec = decode_slave_oh(m2_eff_addr);
    wire [3:0] m3_dec = decode_slave_oh(m3_eff_addr);
    wire [3:0] m4_dec = decode_slave_oh(m4_eff_addr);

    // Individual capability checks
    wire m0_cap_active = m0_valid && !m0_xpend && !m0_scrub;
    wire m1_cap_active = m1_valid && !m1_xpend && !m1_scrub;
    wire m2_cap_active = m2_valid && !m2_xpend && !m2_scrub;
    wire m3_cap_active = m3_valid && !m3_xpend && !m3_scrub;
    wire m4_cap_active = m4_valid && !m4_xpend && !m4_scrub;

    wire m0_epoch_ok = (m0_req_cap_epoch == m0_epoch);
    wire m1_epoch_ok = (m1_req_cap_epoch == m1_epoch);
    wire m2_epoch_ok = (m2_req_cap_epoch == m2_epoch);
    wire m3_epoch_ok = (m3_req_cap_epoch == m3_epoch);
    wire m4_epoch_ok = (m4_req_cap_epoch == m4_epoch);

    wire m0_bounds_ok = !m0_eff_ext[ADDR_W] && !m0_end_ext[ADDR_W] &&
                        m0_burst_ok &&
                        (m0_eff_addr >= m0_base) &&
                        (m0_eff_addr < m0_limit) &&
                        (m0_end_ext <= {1'b0, m0_limit});
    wire m1_bounds_ok = !m1_eff_ext[ADDR_W] && !m1_end_ext[ADDR_W] &&
                        m1_burst_ok &&
                        (m1_eff_addr >= m1_base) &&
                        (m1_eff_addr < m1_limit) &&
                        (m1_end_ext <= {1'b0, m1_limit});
    wire m2_bounds_ok = !m2_eff_ext[ADDR_W] && !m2_end_ext[ADDR_W] &&
                        m2_burst_ok &&
                        (m2_eff_addr >= m2_base) &&
                        (m2_eff_addr < m2_limit) &&
                        (m2_end_ext <= {1'b0, m2_limit});
    wire m3_bounds_ok = !m3_eff_ext[ADDR_W] && !m3_end_ext[ADDR_W] &&
                        m3_burst_ok &&
                        (m3_eff_addr >= m3_base) &&
                        (m3_eff_addr < m3_limit) &&
                        (m3_end_ext <= {1'b0, m3_limit});
    wire m4_bounds_ok = !m4_eff_ext[ADDR_W] && !m4_end_ext[ADDR_W] &&
                        m4_burst_ok &&
                        (m4_eff_addr >= m4_base) &&
                        (m4_eff_addr < m4_limit) &&
                        (m4_end_ext <= {1'b0, m4_limit});

    wire m0_perm_ok = m0_req_we ? (m0_rwx[1] && (m0_owner == 3'd0)) : m0_rwx[0];
    wire m1_perm_ok = m1_req_we ? (m1_rwx[1] && (m1_owner == 3'd1)) : m1_rwx[0];
    wire m2_perm_ok = m2_req_we ? (m2_rwx[1] && (m2_owner == 3'd2)) : m2_rwx[0];
    wire m3_perm_ok = m3_req_we ? (m3_rwx[1] && (m3_owner == 3'd3)) : m3_rwx[0];
    wire m4_perm_ok = m4_req_we ? (m4_rwx[1] && (m4_owner == 3'd4)) : m4_rwx[0];

    // Classify status per master
    wire [2:0] m0_err_code = m0_scrub      ? ERR_CAP_SCRUB   :
                             !m0_cap_active? ERR_CAP_INVALID :
                             !m0_epoch_ok  ? ERR_CAP_EPOCH   :
                             !m0_bounds_ok ? ERR_CAP_BOUNDS  :
                             !m0_perm_ok   ? ERR_CAP_PERM    :
                             (m0_dec == 4'b0000) ? ERR_UNMAPPED :
                             STATUS_OK;

    wire [2:0] m1_err_code = m1_scrub      ? ERR_CAP_SCRUB   :
                             !m1_cap_active? ERR_CAP_INVALID :
                             !m1_epoch_ok  ? ERR_CAP_EPOCH   :
                             !m1_bounds_ok ? ERR_CAP_BOUNDS  :
                             !m1_perm_ok   ? ERR_CAP_PERM    :
                             (m1_dec == 4'b0000) ? ERR_UNMAPPED :
                             STATUS_OK;

    wire [2:0] m2_err_code = m2_scrub      ? ERR_CAP_SCRUB   :
                             !m2_cap_active? ERR_CAP_INVALID :
                             !m2_epoch_ok  ? ERR_CAP_EPOCH   :
                             !m2_bounds_ok ? ERR_CAP_BOUNDS  :
                             !m2_perm_ok   ? ERR_CAP_PERM    :
                             (m2_dec == 4'b0000) ? ERR_UNMAPPED :
                             STATUS_OK;

    wire [2:0] m3_err_code = m3_scrub      ? ERR_CAP_SCRUB   :
                             !m3_cap_active? ERR_CAP_INVALID :
                             !m3_epoch_ok  ? ERR_CAP_EPOCH   :
                             !m3_bounds_ok ? ERR_CAP_BOUNDS  :
                             !m3_perm_ok   ? ERR_CAP_PERM    :
                             (m3_dec == 4'b0000) ? ERR_UNMAPPED :
                             STATUS_OK;

    wire [2:0] m4_err_code = m4_scrub      ? ERR_CAP_SCRUB   :
                             !m4_cap_active? ERR_CAP_INVALID :
                             !m4_epoch_ok  ? ERR_CAP_EPOCH   :
                             !m4_bounds_ok ? ERR_CAP_BOUNDS  :
                             !m4_perm_ok   ? ERR_CAP_PERM    :
                             (m4_dec == 4'b0000) ? ERR_UNMAPPED :
                             STATUS_OK;

    // Gate admission when in_flight_cnt reaches max (15) to avoid counter overflow
    wire m0_cnt_ok = (m0_ifcnt != 4'd15);
    wire m1_cnt_ok = (m1_ifcnt != 4'd15);
    wire m2_cnt_ok = (m2_ifcnt != 4'd15);
    wire m3_cnt_ok = (m3_ifcnt != 4'd15);
    wire m4_cnt_ok = (m4_ifcnt != 4'd15);

    wire m0_admit_ok = m0_req_valid && (m0_err_code == STATUS_OK) && m0_cnt_ok;
    wire m1_admit_ok = m1_req_valid && (m1_err_code == STATUS_OK) && m1_cnt_ok;
    wire m2_admit_ok = m2_req_valid && (m2_err_code == STATUS_OK) && m2_cnt_ok;
    wire m3_admit_ok = m3_req_valid && (m3_err_code == STATUS_OK) && m3_cnt_ok;
    wire m4_admit_ok = m4_req_valid && (m4_err_code == STATUS_OK) && m4_cnt_ok;

    wire m0_req_err = m0_req_valid && (m0_err_code != STATUS_OK);
    wire m1_req_err = m1_req_valid && (m1_err_code != STATUS_OK);
    wire m2_req_err = m2_req_valid && (m2_err_code != STATUS_OK);
    wire m3_req_err = m3_req_valid && (m3_err_code != STATUS_OK);
    wire m4_req_err = m4_req_valid && (m4_err_code != STATUS_OK);

    // -------------------------------------------------------------------------
    // Per-Slave Request Tracker FIFOs (depth 4) & Response FIFOs (depth 4)
    // -------------------------------------------------------------------------
    // Tracker entry: {mid[2:0], tid[3:0], cap_id[3:0]}
    reg [TRK_W-1:0] s0_trk_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s0_trk_wr, s0_trk_rd;
    reg [2:0]       s0_trk_cnt;

    reg [TRK_W-1:0] s1_trk_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s1_trk_wr, s1_trk_rd;
    reg [2:0]       s1_trk_cnt;

    reg [TRK_W-1:0] s2_trk_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s2_trk_wr, s2_trk_rd;
    reg [2:0]       s2_trk_cnt;

    reg [TRK_W-1:0] s3_trk_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s3_trk_wr, s3_trk_rd;
    reg [2:0]       s3_trk_cnt;

    wire s0_trk_full  = (s0_trk_cnt == 3'd4);
    wire s1_trk_full  = (s1_trk_cnt == 3'd4);
    wire s2_trk_full  = (s2_trk_cnt == 3'd4);
    wire s3_trk_full  = (s3_trk_cnt == 3'd4);

    wire s0_trk_empty = (s0_trk_cnt == 3'd0);
    wire s1_trk_empty = (s1_trk_cnt == 3'd0);
    wire s2_trk_empty = (s2_trk_cnt == 3'd0);
    wire s3_trk_empty = (s3_trk_cnt == 3'd0);

    // Response FIFO entry: {mid[2:0], tid[3:0], status[2:0], rdata[DATA_W-1:0]}
    reg [RSP_W-1:0] s0_rsp_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s0_rsp_wr, s0_rsp_rd;
    reg [2:0]       s0_rsp_cnt;

    reg [RSP_W-1:0] s1_rsp_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s1_rsp_wr, s1_rsp_rd;
    reg [2:0]       s1_rsp_cnt;

    reg [RSP_W-1:0] s2_rsp_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s2_rsp_wr, s2_rsp_rd;
    reg [2:0]       s2_rsp_cnt;

    reg [RSP_W-1:0] s3_rsp_mem [0:FIFO_DEPTH-1];
    reg [1:0]       s3_rsp_wr, s3_rsp_rd;
    reg [2:0]       s3_rsp_cnt;

    wire s0_rsp_full  = (s0_rsp_cnt == 3'd4);
    wire s1_rsp_full  = (s1_rsp_cnt == 3'd4);
    wire s2_rsp_full  = (s2_rsp_cnt == 3'd4);
    wire s3_rsp_full  = (s3_rsp_cnt == 3'd4);

    wire s0_rsp_empty = (s0_rsp_cnt == 3'd0);
    wire s1_rsp_empty = (s1_rsp_cnt == 3'd0);
    wire s2_rsp_empty = (s2_rsp_cnt == 3'd0);
    wire s3_rsp_empty = (s3_rsp_cnt == 3'd0);

    // Credit-keyed backpressure to slaves (strictly registered full flag, no comb loop)
    assign s0_resp_ready = !s0_rsp_full && !s0_trk_empty;
    assign s1_resp_ready = !s1_rsp_full && !s1_trk_empty;
    assign s2_resp_ready = !s2_rsp_full && !s2_trk_empty;
    assign s3_resp_ready = !s3_rsp_full && !s3_trk_empty;

    // -------------------------------------------------------------------------
    // Per-Slave 5-Way Round-Robin Request Arbitration (gated by tracker credit)
    // -------------------------------------------------------------------------
    reg [2:0] rr_ptr_s0, rr_ptr_s1, rr_ptr_s2, rr_ptr_s3;

    wire [4:0] s0_req_vec = {m4_admit_ok && m4_dec[0], m3_admit_ok && m3_dec[0],
                             m2_admit_ok && m2_dec[0], m1_admit_ok && m1_dec[0],
                             m0_admit_ok && m0_dec[0]};
    wire [4:0] s1_req_vec = {m4_admit_ok && m4_dec[1], m3_admit_ok && m3_dec[1],
                             m2_admit_ok && m2_dec[1], m1_admit_ok && m1_dec[1],
                             m0_admit_ok && m0_dec[1]};
    wire [4:0] s2_req_vec = {m4_admit_ok && m4_dec[2], m3_admit_ok && m3_dec[2],
                             m2_admit_ok && m2_dec[2], m1_admit_ok && m1_dec[2],
                             m0_admit_ok && m0_dec[2]};
    wire [4:0] s3_req_vec = {m4_admit_ok && m4_dec[3], m3_admit_ok && m3_dec[3],
                             m2_admit_ok && m2_dec[3], m1_admit_ok && m1_dec[3],
                             m0_admit_ok && m0_dec[3]};

    wire [4:0] s0_gnt_oh = s0_trk_full ? 5'b00000 : rr_arb5(s0_req_vec, rr_ptr_s0);
    wire [4:0] s1_gnt_oh = s1_trk_full ? 5'b00000 : rr_arb5(s1_req_vec, rr_ptr_s1);
    wire [4:0] s2_gnt_oh = s2_trk_full ? 5'b00000 : rr_arb5(s2_req_vec, rr_ptr_s2);
    wire [4:0] s3_gnt_oh = s3_trk_full ? 5'b00000 : rr_arb5(s3_req_vec, rr_ptr_s3);

    assign s0_grant_id = oh_to_id5(s0_gnt_oh);
    assign s1_grant_id = oh_to_id5(s1_gnt_oh);
    assign s2_grant_id = oh_to_id5(s2_gnt_oh);
    assign s3_grant_id = oh_to_id5(s3_gnt_oh);

    // Slave 0 forward path
    assign s0_req_valid     = |s0_gnt_oh;
    assign s0_req_we        = (s0_gnt_oh[0] & m0_req_we) | (s0_gnt_oh[1] & m1_req_we) |
                              (s0_gnt_oh[2] & m2_req_we) | (s0_gnt_oh[3] & m3_req_we) |
                              (s0_gnt_oh[4] & m4_req_we);
    assign s0_req_wmask     = ({STRB_W{s0_gnt_oh[0]}} & m0_req_wmask) |
                              ({STRB_W{s0_gnt_oh[1]}} & m1_req_wmask) |
                              ({STRB_W{s0_gnt_oh[2]}} & m2_req_wmask) |
                              ({STRB_W{s0_gnt_oh[3]}} & m3_req_wmask) |
                              ({STRB_W{s0_gnt_oh[4]}} & m4_req_wmask);
    assign s0_req_addr      = ({ADDR_W{s0_gnt_oh[0]}} & m0_eff_addr) |
                              ({ADDR_W{s0_gnt_oh[1]}} & m1_eff_addr) |
                              ({ADDR_W{s0_gnt_oh[2]}} & m2_eff_addr) |
                              ({ADDR_W{s0_gnt_oh[3]}} & m3_eff_addr) |
                              ({ADDR_W{s0_gnt_oh[4]}} & m4_eff_addr);
    assign s0_req_burst_len = ({3{s0_gnt_oh[0]}} & m0_req_burst_len) |
                              ({3{s0_gnt_oh[1]}} & m1_req_burst_len) |
                              ({3{s0_gnt_oh[2]}} & m2_req_burst_len) |
                              ({3{s0_gnt_oh[3]}} & m3_req_burst_len) |
                              ({3{s0_gnt_oh[4]}} & m4_req_burst_len);
    assign s0_req_wdata     = ({DATA_W{s0_gnt_oh[0]}} & m0_req_wdata) |
                              ({DATA_W{s0_gnt_oh[1]}} & m1_req_wdata) |
                              ({DATA_W{s0_gnt_oh[2]}} & m2_req_wdata) |
                              ({DATA_W{s0_gnt_oh[3]}} & m3_req_wdata) |
                              ({DATA_W{s0_gnt_oh[4]}} & m4_req_wdata);

    // Slave 1 forward path
    assign s1_req_valid     = |s1_gnt_oh;
    assign s1_req_we        = (s1_gnt_oh[0] & m0_req_we) | (s1_gnt_oh[1] & m1_req_we) |
                              (s1_gnt_oh[2] & m2_req_we) | (s1_gnt_oh[3] & m3_req_we) |
                              (s1_gnt_oh[4] & m4_req_we);
    assign s1_req_wmask     = ({STRB_W{s1_gnt_oh[0]}} & m0_req_wmask) |
                              ({STRB_W{s1_gnt_oh[1]}} & m1_req_wmask) |
                              ({STRB_W{s1_gnt_oh[2]}} & m2_req_wmask) |
                              ({STRB_W{s1_gnt_oh[3]}} & m3_req_wmask) |
                              ({STRB_W{s1_gnt_oh[4]}} & m4_req_wmask);
    assign s1_req_addr      = ({ADDR_W{s1_gnt_oh[0]}} & m0_eff_addr) |
                              ({ADDR_W{s1_gnt_oh[1]}} & m1_eff_addr) |
                              ({ADDR_W{s1_gnt_oh[2]}} & m2_eff_addr) |
                              ({ADDR_W{s1_gnt_oh[3]}} & m3_eff_addr) |
                              ({ADDR_W{s1_gnt_oh[4]}} & m4_eff_addr);
    assign s1_req_burst_len = ({3{s1_gnt_oh[0]}} & m0_req_burst_len) |
                              ({3{s1_gnt_oh[1]}} & m1_req_burst_len) |
                              ({3{s1_gnt_oh[2]}} & m2_req_burst_len) |
                              ({3{s1_gnt_oh[3]}} & m3_req_burst_len) |
                              ({3{s1_gnt_oh[4]}} & m4_req_burst_len);
    assign s1_req_wdata     = ({DATA_W{s1_gnt_oh[0]}} & m0_req_wdata) |
                              ({DATA_W{s1_gnt_oh[1]}} & m1_req_wdata) |
                              ({DATA_W{s1_gnt_oh[2]}} & m2_req_wdata) |
                              ({DATA_W{s1_gnt_oh[3]}} & m3_req_wdata) |
                              ({DATA_W{s1_gnt_oh[4]}} & m4_req_wdata);

    // Slave 2 forward path
    assign s2_req_valid     = |s2_gnt_oh;
    assign s2_req_we        = (s2_gnt_oh[0] & m0_req_we) | (s2_gnt_oh[1] & m1_req_we) |
                              (s2_gnt_oh[2] & m2_req_we) | (s2_gnt_oh[3] & m3_req_we) |
                              (s2_gnt_oh[4] & m4_req_we);
    assign s2_req_wmask     = ({STRB_W{s2_gnt_oh[0]}} & m0_req_wmask) |
                              ({STRB_W{s2_gnt_oh[1]}} & m1_req_wmask) |
                              ({STRB_W{s2_gnt_oh[2]}} & m2_req_wmask) |
                              ({STRB_W{s2_gnt_oh[3]}} & m3_req_wmask) |
                              ({STRB_W{s2_gnt_oh[4]}} & m4_req_wmask);
    assign s2_req_addr      = ({ADDR_W{s2_gnt_oh[0]}} & m0_eff_addr) |
                              ({ADDR_W{s2_gnt_oh[1]}} & m1_eff_addr) |
                              ({ADDR_W{s2_gnt_oh[2]}} & m2_eff_addr) |
                              ({ADDR_W{s2_gnt_oh[3]}} & m3_eff_addr) |
                              ({ADDR_W{s2_gnt_oh[4]}} & m4_eff_addr);
    assign s2_req_burst_len = ({3{s2_gnt_oh[0]}} & m0_req_burst_len) |
                              ({3{s2_gnt_oh[1]}} & m1_req_burst_len) |
                              ({3{s2_gnt_oh[2]}} & m2_req_burst_len) |
                              ({3{s2_gnt_oh[3]}} & m3_req_burst_len) |
                              ({3{s2_gnt_oh[4]}} & m4_req_burst_len);
    assign s2_req_wdata     = ({DATA_W{s2_gnt_oh[0]}} & m0_req_wdata) |
                              ({DATA_W{s2_gnt_oh[1]}} & m1_req_wdata) |
                              ({DATA_W{s2_gnt_oh[2]}} & m2_req_wdata) |
                              ({DATA_W{s2_gnt_oh[3]}} & m3_req_wdata) |
                              ({DATA_W{s2_gnt_oh[4]}} & m4_req_wdata);

    // Slave 3 forward path
    assign s3_req_valid     = |s3_gnt_oh;
    assign s3_req_we        = (s3_gnt_oh[0] & m0_req_we) | (s3_gnt_oh[1] & m1_req_we) |
                              (s3_gnt_oh[2] & m2_req_we) | (s3_gnt_oh[3] & m3_req_we) |
                              (s3_gnt_oh[4] & m4_req_we);
    assign s3_req_wmask     = ({STRB_W{s3_gnt_oh[0]}} & m0_req_wmask) |
                              ({STRB_W{s3_gnt_oh[1]}} & m1_req_wmask) |
                              ({STRB_W{s3_gnt_oh[2]}} & m2_req_wmask) |
                              ({STRB_W{s3_gnt_oh[3]}} & m3_req_wmask) |
                              ({STRB_W{s3_gnt_oh[4]}} & m4_req_wmask);
    assign s3_req_addr      = ({ADDR_W{s3_gnt_oh[0]}} & m0_eff_addr) |
                              ({ADDR_W{s3_gnt_oh[1]}} & m1_eff_addr) |
                              ({ADDR_W{s3_gnt_oh[2]}} & m2_eff_addr) |
                              ({ADDR_W{s3_gnt_oh[3]}} & m3_eff_addr) |
                              ({ADDR_W{s3_gnt_oh[4]}} & m4_eff_addr);
    assign s3_req_burst_len = ({3{s3_gnt_oh[0]}} & m0_req_burst_len) |
                              ({3{s3_gnt_oh[1]}} & m1_req_burst_len) |
                              ({3{s3_gnt_oh[2]}} & m2_req_burst_len) |
                              ({3{s3_gnt_oh[3]}} & m3_req_burst_len) |
                              ({3{s3_gnt_oh[4]}} & m4_req_burst_len);
    assign s3_req_wdata     = ({DATA_W{s3_gnt_oh[0]}} & m0_req_wdata) |
                              ({DATA_W{s3_gnt_oh[1]}} & m1_req_wdata) |
                              ({DATA_W{s3_gnt_oh[2]}} & m2_req_wdata) |
                              ({DATA_W{s3_gnt_oh[3]}} & m3_req_wdata) |
                              ({DATA_W{s3_gnt_oh[4]}} & m4_req_wdata);

    // Granted tid / cap_id per slave (for tracker FIFO push)
    wire [3:0] s0_gnt_tid    = ({4{s0_gnt_oh[0]}} & m0_req_tid) | ({4{s0_gnt_oh[1]}} & m1_req_tid) |
                               ({4{s0_gnt_oh[2]}} & m2_req_tid) | ({4{s0_gnt_oh[3]}} & m3_req_tid) |
                               ({4{s0_gnt_oh[4]}} & m4_req_tid);
    wire [3:0] s0_gnt_cap_id = ({4{s0_gnt_oh[0]}} & m0_req_cap_id) | ({4{s0_gnt_oh[1]}} & m1_req_cap_id) |
                               ({4{s0_gnt_oh[2]}} & m2_req_cap_id) | ({4{s0_gnt_oh[3]}} & m3_req_cap_id) |
                               ({4{s0_gnt_oh[4]}} & m4_req_cap_id);

    wire [3:0] s1_gnt_tid    = ({4{s1_gnt_oh[0]}} & m0_req_tid) | ({4{s1_gnt_oh[1]}} & m1_req_tid) |
                               ({4{s1_gnt_oh[2]}} & m2_req_tid) | ({4{s1_gnt_oh[3]}} & m3_req_tid) |
                               ({4{s1_gnt_oh[4]}} & m4_req_tid);
    wire [3:0] s1_gnt_cap_id = ({4{s1_gnt_oh[0]}} & m0_req_cap_id) | ({4{s1_gnt_oh[1]}} & m1_req_cap_id) |
                               ({4{s1_gnt_oh[2]}} & m2_req_cap_id) | ({4{s1_gnt_oh[3]}} & m3_req_cap_id) |
                               ({4{s1_gnt_oh[4]}} & m4_req_cap_id);

    wire [3:0] s2_gnt_tid    = ({4{s2_gnt_oh[0]}} & m0_req_tid) | ({4{s2_gnt_oh[1]}} & m1_req_tid) |
                               ({4{s2_gnt_oh[2]}} & m2_req_tid) | ({4{s2_gnt_oh[3]}} & m3_req_tid) |
                               ({4{s2_gnt_oh[4]}} & m4_req_tid);
    wire [3:0] s2_gnt_cap_id = ({4{s2_gnt_oh[0]}} & m0_req_cap_id) | ({4{s2_gnt_oh[1]}} & m1_req_cap_id) |
                               ({4{s2_gnt_oh[2]}} & m2_req_cap_id) | ({4{s2_gnt_oh[3]}} & m3_req_cap_id) |
                               ({4{s2_gnt_oh[4]}} & m4_req_cap_id);

    wire [3:0] s3_gnt_tid    = ({4{s3_gnt_oh[0]}} & m0_req_tid) | ({4{s3_gnt_oh[1]}} & m1_req_tid) |
                               ({4{s3_gnt_oh[2]}} & m2_req_tid) | ({4{s3_gnt_oh[3]}} & m3_req_tid) |
                               ({4{s3_gnt_oh[4]}} & m4_req_tid);
    wire [3:0] s3_gnt_cap_id = ({4{s3_gnt_oh[0]}} & m0_req_cap_id) | ({4{s3_gnt_oh[1]}} & m1_req_cap_id) |
                               ({4{s3_gnt_oh[2]}} & m2_req_cap_id) | ({4{s3_gnt_oh[3]}} & m3_req_cap_id) |
                               ({4{s3_gnt_oh[4]}} & m4_req_cap_id);

    // -------------------------------------------------------------------------
    // Local Error Response Holding Registers (1 entry per master) + HoL Toggle
    // -------------------------------------------------------------------------
    reg        m0_err_valid, m1_err_valid, m2_err_valid, m3_err_valid, m4_err_valid;
    reg [3:0]  m0_err_tid,   m1_err_tid,   m2_err_tid,   m3_err_tid,   m4_err_tid;
    reg [2:0]  m0_err_stat,  m1_err_stat,  m2_err_stat,  m3_err_stat,  m4_err_stat;
    reg        m0_err_prio_q, m1_err_prio_q, m2_err_prio_q, m3_err_prio_q, m4_err_prio_q;

    // Master ready signals (errors accepted when local error slot is empty)
    assign m0_req_ready = (m0_req_err && !m0_err_valid) ||
                          (s0_gnt_oh[0] && s0_req_ready) ||
                          (s1_gnt_oh[0] && s1_req_ready) ||
                          (s2_gnt_oh[0] && s2_req_ready) ||
                          (s3_gnt_oh[0] && s3_req_ready);

    assign m1_req_ready = (m1_req_err && !m1_err_valid) ||
                          (s0_gnt_oh[1] && s0_req_ready) ||
                          (s1_gnt_oh[1] && s1_req_ready) ||
                          (s2_gnt_oh[1] && s2_req_ready) ||
                          (s3_gnt_oh[1] && s3_req_ready);

    assign m2_req_ready = (m2_req_err && !m2_err_valid) ||
                          (s0_gnt_oh[2] && s0_req_ready) ||
                          (s1_gnt_oh[2] && s1_req_ready) ||
                          (s2_gnt_oh[2] && s2_req_ready) ||
                          (s3_gnt_oh[2] && s3_req_ready);

    assign m3_req_ready = (m3_req_err && !m3_err_valid) ||
                          (s0_gnt_oh[3] && s0_req_ready) ||
                          (s1_gnt_oh[3] && s1_req_ready) ||
                          (s2_gnt_oh[3] && s2_req_ready) ||
                          (s3_gnt_oh[3] && s3_req_ready);

    assign m4_req_ready = (m4_req_err && !m4_err_valid) ||
                          (s0_gnt_oh[4] && s0_req_ready) ||
                          (s1_gnt_oh[4] && s1_req_ready) ||
                          (s2_gnt_oh[4] && s2_req_ready) ||
                          (s3_gnt_oh[4] && s3_req_ready);

    // -------------------------------------------------------------------------
    // Round-Robin Slave-to-Master Response Arbitration (HoL Starvation-Free)
    // -------------------------------------------------------------------------
    wire [RSP_W-1:0] s0_rsp_head = s0_rsp_mem[s0_rsp_rd];
    wire [RSP_W-1:0] s1_rsp_head = s1_rsp_mem[s1_rsp_rd];
    wire [RSP_W-1:0] s2_rsp_head = s2_rsp_mem[s2_rsp_rd];
    wire [RSP_W-1:0] s3_rsp_head = s3_rsp_mem[s3_rsp_rd];

    wire [2:0] s0_rsp_head_mid = s0_rsp_head[RSP_W-1:RSP_W-3];
    wire [2:0] s1_rsp_head_mid = s1_rsp_head[RSP_W-1:RSP_W-3];
    wire [2:0] s2_rsp_head_mid = s2_rsp_head[RSP_W-1:RSP_W-3];
    wire [2:0] s3_rsp_head_mid = s3_rsp_head[RSP_W-1:RSP_W-3];

    wire [3:0] s0_rsp_head_tid = s0_rsp_head[RSP_W-4:RSP_W-7];
    wire [3:0] s1_rsp_head_tid = s1_rsp_head[RSP_W-4:RSP_W-7];
    wire [3:0] s2_rsp_head_tid = s2_rsp_head[RSP_W-4:RSP_W-7];
    wire [3:0] s3_rsp_head_tid = s3_rsp_head[RSP_W-4:RSP_W-7];

    wire [2:0] s0_rsp_head_stat = s0_rsp_head[RSP_W-8:DATA_W];
    wire [2:0] s1_rsp_head_stat = s1_rsp_head[RSP_W-8:DATA_W];
    wire [2:0] s2_rsp_head_stat = s2_rsp_head[RSP_W-8:DATA_W];
    wire [2:0] s3_rsp_head_stat = s3_rsp_head[RSP_W-8:DATA_W];

    wire [DATA_W-1:0] s0_rsp_head_data = s0_rsp_head[DATA_W-1:0];
    wire [DATA_W-1:0] s1_rsp_head_data = s1_rsp_head[DATA_W-1:0];
    wire [DATA_W-1:0] s2_rsp_head_data = s2_rsp_head[DATA_W-1:0];
    wire [DATA_W-1:0] s3_rsp_head_data = s3_rsp_head[DATA_W-1:0];

    reg [1:0] rsp_rr_m0, rsp_rr_m1, rsp_rr_m2, rsp_rr_m3, rsp_rr_m4;

    wire [3:0] m0_rsp_vec = {!s3_rsp_empty && (s3_rsp_head_mid == 3'd0),
                             !s2_rsp_empty && (s2_rsp_head_mid == 3'd0),
                             !s1_rsp_empty && (s1_rsp_head_mid == 3'd0),
                             !s0_rsp_empty && (s0_rsp_head_mid == 3'd0)};
    wire [3:0] m1_rsp_vec = {!s3_rsp_empty && (s3_rsp_head_mid == 3'd1),
                             !s2_rsp_empty && (s2_rsp_head_mid == 3'd1),
                             !s1_rsp_empty && (s1_rsp_head_mid == 3'd1),
                             !s0_rsp_empty && (s0_rsp_head_mid == 3'd1)};
    wire [3:0] m2_rsp_vec = {!s3_rsp_empty && (s3_rsp_head_mid == 3'd2),
                             !s2_rsp_empty && (s2_rsp_head_mid == 3'd2),
                             !s1_rsp_empty && (s1_rsp_head_mid == 3'd2),
                             !s0_rsp_empty && (s0_rsp_head_mid == 3'd2)};
    wire [3:0] m3_rsp_vec = {!s3_rsp_empty && (s3_rsp_head_mid == 3'd3),
                             !s2_rsp_empty && (s2_rsp_head_mid == 3'd3),
                             !s1_rsp_empty && (s1_rsp_head_mid == 3'd3),
                             !s0_rsp_empty && (s0_rsp_head_mid == 3'd3)};
    wire [3:0] m4_rsp_vec = {!s3_rsp_empty && (s3_rsp_head_mid == 3'd4),
                             !s2_rsp_empty && (s2_rsp_head_mid == 3'd4),
                             !s1_rsp_empty && (s1_rsp_head_mid == 3'd4),
                             !s0_rsp_empty && (s0_rsp_head_mid == 3'd4)};

    wire m0_resp_can_load = !m0_resp_valid || m0_resp_ready;
    wire m1_resp_can_load = !m1_resp_valid || m1_resp_ready;
    wire m2_resp_can_load = !m2_resp_valid || m2_resp_ready;
    wire m3_resp_can_load = !m3_resp_valid || m3_resp_ready;
    wire m4_resp_can_load = !m4_resp_valid || m4_resp_ready;

    // 1-bit alternating priority between local error slot and slave response FIFOs
    wire m0_pick_err = m0_err_valid && (m0_err_prio_q || !(|m0_rsp_vec));
    wire m1_pick_err = m1_err_valid && (m1_err_prio_q || !(|m1_rsp_vec));
    wire m2_pick_err = m2_err_valid && (m2_err_prio_q || !(|m2_rsp_vec));
    wire m3_pick_err = m3_err_valid && (m3_err_prio_q || !(|m3_rsp_vec));
    wire m4_pick_err = m4_err_valid && (m4_err_prio_q || !(|m4_rsp_vec));

    wire m0_pick_rsp = (|m0_rsp_vec) && (!m0_err_valid || !m0_err_prio_q);
    wire m1_pick_rsp = (|m1_rsp_vec) && (!m1_err_valid || !m1_err_prio_q);
    wire m2_pick_rsp = (|m2_rsp_vec) && (!m2_err_valid || !m2_err_prio_q);
    wire m3_pick_rsp = (|m3_rsp_vec) && (!m3_err_valid || !m3_err_prio_q);
    wire m4_pick_rsp = (|m4_rsp_vec) && (!m4_err_valid || !m4_err_prio_q);

    wire [3:0] m0_rsp_gnt = (m0_resp_can_load && m0_pick_rsp) ? rr_arb4(m0_rsp_vec, rsp_rr_m0) : 4'b0000;
    wire [3:0] m1_rsp_gnt = (m1_resp_can_load && m1_pick_rsp) ? rr_arb4(m1_rsp_vec, rsp_rr_m1) : 4'b0000;
    wire [3:0] m2_rsp_gnt = (m2_resp_can_load && m2_pick_rsp) ? rr_arb4(m2_rsp_vec, rsp_rr_m2) : 4'b0000;
    wire [3:0] m3_rsp_gnt = (m3_resp_can_load && m3_pick_rsp) ? rr_arb4(m3_rsp_vec, rsp_rr_m3) : 4'b0000;
    wire [3:0] m4_rsp_gnt = (m4_resp_can_load && m4_pick_rsp) ? rr_arb4(m4_rsp_vec, rsp_rr_m4) : 4'b0000;

    // Each slave FIFO head has a unique mid, so at most one master pops each slave per cycle
    wire s0_rsp_pop = m0_rsp_gnt[0] | m1_rsp_gnt[0] | m2_rsp_gnt[0] | m3_rsp_gnt[0] | m4_rsp_gnt[0];
    wire s1_rsp_pop = m0_rsp_gnt[1] | m1_rsp_gnt[1] | m2_rsp_gnt[1] | m3_rsp_gnt[1] | m4_rsp_gnt[1];
    wire s2_rsp_pop = m0_rsp_gnt[2] | m1_rsp_gnt[2] | m2_rsp_gnt[2] | m3_rsp_gnt[2] | m4_rsp_gnt[2];
    wire s3_rsp_pop = m0_rsp_gnt[3] | m1_rsp_gnt[3] | m2_rsp_gnt[3] | m3_rsp_gnt[3] | m4_rsp_gnt[3];

    // Push signals for request tracker and response FIFOs
    wire s0_req_fire = s0_req_valid && s0_req_ready;
    wire s1_req_fire = s1_req_valid && s1_req_ready;
    wire s2_req_fire = s2_req_valid && s2_req_ready;
    wire s3_req_fire = s3_req_valid && s3_req_ready;

    wire s0_rsp_fire = s0_resp_valid && s0_resp_ready;
    wire s1_rsp_fire = s1_resp_valid && s1_resp_ready;
    wire s2_rsp_fire = s2_resp_valid && s2_resp_ready;
    wire s3_rsp_fire = s3_resp_valid && s3_resp_ready;

    wire [TRK_W-1:0] s0_trk_head = s0_trk_mem[s0_trk_rd];
    wire [TRK_W-1:0] s1_trk_head = s1_trk_mem[s1_trk_rd];
    wire [TRK_W-1:0] s2_trk_head = s2_trk_mem[s2_trk_rd];
    wire [TRK_W-1:0] s3_trk_head = s3_trk_mem[s3_trk_rd];

    wire [2:0] s0_trk_head_mid = s0_trk_head[10:8];
    wire [3:0] s0_trk_head_tid = s0_trk_head[7:4];
    wire [3:0] s0_trk_head_cid = s0_trk_head[3:0];

    wire [2:0] s1_trk_head_mid = s1_trk_head[10:8];
    wire [3:0] s1_trk_head_tid = s1_trk_head[7:4];
    wire [3:0] s1_trk_head_cid = s1_trk_head[3:0];

    wire [2:0] s2_trk_head_mid = s2_trk_head[10:8];
    wire [3:0] s2_trk_head_tid = s2_trk_head[7:4];
    wire [3:0] s2_trk_head_cid = s2_trk_head[3:0];

    wire [2:0] s3_trk_head_mid = s3_trk_head[10:8];
    wire [3:0] s3_trk_head_tid = s3_trk_head[7:4];
    wire [3:0] s3_trk_head_cid = s3_trk_head[3:0];

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    integer i;
    reg [2:0] inc_cnt;
    reg [2:0] dec_cnt;
    reg [4:0] next_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < NUM_CAPS; i = i + 1) begin
                crf_base[i]              <= {ADDR_W{1'b0}};
                crf_limit[i]             <= {ADDR_W{1'b0}};
                crf_rwx[i]               <= 3'd0;
                crf_owner_mid[i]         <= 3'd0;
                crf_epoch[i]             <= 16'd1;
                crf_in_flight_cnt[i]     <= 4'd0;
                crf_pending_new_owner[i] <= 3'd0;
            end
            crf_valid             <= {NUM_CAPS{1'b0}};
            crf_transfer_pending  <= {NUM_CAPS{1'b0}};
            crf_epoch_wrap_scrub  <= {NUM_CAPS{1'b0}};
            crf_pending_is_revoke <= {NUM_CAPS{1'b0}};

            cap_cmd_done   <= 1'b0;
            cap_cmd_status <= STATUS_OK;

            cap_fault       <= 1'b0;
            fault_master_id <= 3'd0;
            fault_cap_id    <= 4'd0;
            fault_addr      <= {ADDR_W{1'b0}};
            fault_status    <= STATUS_OK;
            fault_is_write  <= 1'b0;
            fault_cnt       <= 32'd0;

            rr_ptr_s0 <= 3'd0;
            rr_ptr_s1 <= 3'd0;
            rr_ptr_s2 <= 3'd0;
            rr_ptr_s3 <= 3'd0;

            rsp_rr_m0 <= 2'd0;
            rsp_rr_m1 <= 2'd0;
            rsp_rr_m2 <= 2'd0;
            rsp_rr_m3 <= 2'd0;
            rsp_rr_m4 <= 2'd0;

            s0_trk_wr  <= 2'd0; s0_trk_rd  <= 2'd0; s0_trk_cnt <= 3'd0;
            s1_trk_wr  <= 2'd0; s1_trk_rd  <= 2'd0; s1_trk_cnt <= 3'd0;
            s2_trk_wr  <= 2'd0; s2_trk_rd  <= 2'd0; s2_trk_cnt <= 3'd0;
            s3_trk_wr  <= 2'd0; s3_trk_rd  <= 2'd0; s3_trk_cnt <= 3'd0;

            s0_rsp_wr  <= 2'd0; s0_rsp_rd  <= 2'd0; s0_rsp_cnt <= 3'd0;
            s1_rsp_wr  <= 2'd0; s1_rsp_rd  <= 2'd0; s1_rsp_cnt <= 3'd0;
            s2_rsp_wr  <= 2'd0; s2_rsp_rd  <= 2'd0; s2_rsp_cnt <= 3'd0;
            s3_rsp_wr  <= 2'd0; s3_rsp_rd  <= 2'd0; s3_rsp_cnt <= 3'd0;

            for (i = 0; i < FIFO_DEPTH; i = i + 1) begin
                s0_trk_mem[i] <= {TRK_W{1'b0}};
                s1_trk_mem[i] <= {TRK_W{1'b0}};
                s2_trk_mem[i] <= {TRK_W{1'b0}};
                s3_trk_mem[i] <= {TRK_W{1'b0}};
                s0_rsp_mem[i] <= {RSP_W{1'b0}};
                s1_rsp_mem[i] <= {RSP_W{1'b0}};
                s2_rsp_mem[i] <= {RSP_W{1'b0}};
                s3_rsp_mem[i] <= {RSP_W{1'b0}};
            end

            m0_err_valid <= 1'b0; m0_err_tid <= 4'd0; m0_err_stat <= STATUS_OK; m0_err_prio_q <= 1'b1;
            m1_err_valid <= 1'b0; m1_err_tid <= 4'd0; m1_err_stat <= STATUS_OK; m1_err_prio_q <= 1'b1;
            m2_err_valid <= 1'b0; m2_err_tid <= 4'd0; m2_err_stat <= STATUS_OK; m2_err_prio_q <= 1'b1;
            m3_err_valid <= 1'b0; m3_err_tid <= 4'd0; m3_err_stat <= STATUS_OK; m3_err_prio_q <= 1'b1;
            m4_err_valid <= 1'b0; m4_err_tid <= 4'd0; m4_err_stat <= STATUS_OK; m4_err_prio_q <= 1'b1;

            m0_resp_valid <= 1'b0; m0_resp_tid <= 4'd0; m0_resp_status <= STATUS_OK; m0_resp_rdata <= {DATA_W{1'b0}};
            m1_resp_valid <= 1'b0; m1_resp_tid <= 4'd0; m1_resp_status <= STATUS_OK; m1_resp_rdata <= {DATA_W{1'b0}};
            m2_resp_valid <= 1'b0; m2_resp_tid <= 4'd0; m2_resp_status <= STATUS_OK; m2_resp_rdata <= {DATA_W{1'b0}};
            m3_resp_valid <= 1'b0; m3_resp_tid <= 4'd0; m3_resp_status <= STATUS_OK; m3_resp_rdata <= {DATA_W{1'b0}};
            m4_resp_valid <= 1'b0; m4_resp_tid <= 4'd0; m4_resp_status <= STATUS_OK; m4_resp_rdata <= {DATA_W{1'b0}};
        end else begin
            cap_cmd_done <= 1'b0;

            if (fault_clr) begin
                cap_fault <= 1'b0;
            end

            // 1. Scrub acknowledgment placed BEFORE wrap-set so a same-cycle
            //    0xFFFF -> 0x0001 wrap always preserves crf_epoch_wrap_scrub[i].
            if (scrub_ack) begin
                crf_epoch_wrap_scrub[scrub_ack_id] <= 1'b0;
            end

            // 2. Update per-capability in_flight_cnt from admissions and completions
            for (i = 0; i < NUM_CAPS; i = i + 1) begin
                inc_cnt = 3'd0;
                dec_cnt = 3'd0;
                if (s0_req_fire && (s0_gnt_cap_id == i[3:0])) inc_cnt = inc_cnt + 3'd1;
                if (s1_req_fire && (s1_gnt_cap_id == i[3:0])) inc_cnt = inc_cnt + 3'd1;
                if (s2_req_fire && (s2_gnt_cap_id == i[3:0])) inc_cnt = inc_cnt + 3'd1;
                if (s3_req_fire && (s3_gnt_cap_id == i[3:0])) inc_cnt = inc_cnt + 3'd1;

                if (s0_rsp_fire && (s0_trk_head_cid == i[3:0])) dec_cnt = dec_cnt + 3'd1;
                if (s1_rsp_fire && (s1_trk_head_cid == i[3:0])) dec_cnt = dec_cnt + 3'd1;
                if (s2_rsp_fire && (s2_trk_head_cid == i[3:0])) dec_cnt = dec_cnt + 3'd1;
                if (s3_rsp_fire && (s3_trk_head_cid == i[3:0])) dec_cnt = dec_cnt + 3'd1;

                next_cnt = {1'b0, crf_in_flight_cnt[i]} + {2'b00, inc_cnt} - {2'b00, dec_cnt};
                crf_in_flight_cnt[i] <= next_cnt[3:0];

                // Complete pending atomic CAP_XFER / CAP_REVOKE once drained
                if (crf_transfer_pending[i] && (crf_in_flight_cnt[i] == 4'd0)) begin
                    crf_transfer_pending[i] <= 1'b0;
                    if (crf_pending_is_revoke[i]) begin
                        crf_valid[i] <= 1'b0;
                    end else begin
                        crf_owner_mid[i] <= crf_pending_new_owner[i];
                    end
                    if (crf_epoch[i] == 16'hFFFF) begin
                        crf_epoch[i]            <= 16'h0001;
                        crf_epoch_wrap_scrub[i] <= 1'b1;
                    end else begin
                        crf_epoch[i] <= crf_epoch[i] + 16'd1;
                    end
                end
            end

            // 3. Capability Control Commands (ALLOC / XFER / REVOKE)
            if (cap_cmd_valid && cap_cmd_ready) begin
                cap_cmd_done <= 1'b1;
                case (cap_cmd_op)
                    CAP_OP_ALLOC: begin
                        if (crf_epoch_wrap_scrub[cap_cmd_id]) begin
                            cap_cmd_status <= ERR_CAP_SCRUB;
                        end else if (crf_valid[cap_cmd_id] ||
                                     crf_transfer_pending[cap_cmd_id] ||
                                     (crf_in_flight_cnt[cap_cmd_id] != 4'd0)) begin
                            cap_cmd_status <= ERR_CAP_INVALID;
                        end else begin
                            crf_base[cap_cmd_id]      <= cap_cmd_base;
                            crf_limit[cap_cmd_id]     <= cap_cmd_limit;
                            crf_rwx[cap_cmd_id]       <= cap_cmd_rwx;
                            crf_owner_mid[cap_cmd_id] <= cap_cmd_new_owner;
                            crf_epoch[cap_cmd_id]     <= (crf_epoch[cap_cmd_id] == 16'd0) ? 16'd1 : crf_epoch[cap_cmd_id];
                            crf_valid[cap_cmd_id]     <= 1'b1;
                            cap_cmd_status            <= STATUS_OK;
                        end
                    end
                    CAP_OP_XFER: begin
                        if (crf_epoch_wrap_scrub[cap_cmd_id]) begin
                            cap_cmd_status <= ERR_CAP_SCRUB;
                        end else if (!crf_valid[cap_cmd_id] || crf_transfer_pending[cap_cmd_id]) begin
                            cap_cmd_status <= ERR_CAP_INVALID;
                        end else begin
                            // Immediately block new admissions and record pending XFER
                            crf_transfer_pending[cap_cmd_id]  <= 1'b1;
                            crf_pending_is_revoke[cap_cmd_id] <= 1'b0;
                            crf_pending_new_owner[cap_cmd_id] <= cap_cmd_new_owner;
                            cap_cmd_status                    <= STATUS_OK;
                        end
                    end
                    CAP_OP_REVOKE: begin
                        if (crf_epoch_wrap_scrub[cap_cmd_id]) begin
                            cap_cmd_status <= ERR_CAP_SCRUB;
                        end else if (!crf_valid[cap_cmd_id] || crf_transfer_pending[cap_cmd_id]) begin
                            cap_cmd_status <= ERR_CAP_INVALID;
                        end else begin
                            // Immediately block new admissions and record pending REVOKE
                            crf_transfer_pending[cap_cmd_id]  <= 1'b1;
                            crf_pending_is_revoke[cap_cmd_id] <= 1'b1;
                            cap_cmd_status                    <= STATUS_OK;
                        end
                    end
                    default: begin
                        cap_cmd_status <= ERR_CAP_INVALID;
                    end
                endcase
            end

            // 4. Advance 5-way round-robin pointers & push request tracker FIFOs
            if (s0_req_fire) begin
                rr_ptr_s0             <= (s0_grant_id == 3'd4) ? 3'd0 : (s0_grant_id + 3'd1);
                s0_trk_mem[s0_trk_wr] <= {s0_grant_id, s0_gnt_tid, s0_gnt_cap_id};
                s0_trk_wr             <= s0_trk_wr + 2'd1;
            end
            if (s1_req_fire) begin
                rr_ptr_s1             <= (s1_grant_id == 3'd4) ? 3'd0 : (s1_grant_id + 3'd1);
                s1_trk_mem[s1_trk_wr] <= {s1_grant_id, s1_gnt_tid, s1_gnt_cap_id};
                s1_trk_wr             <= s1_trk_wr + 2'd1;
            end
            if (s2_req_fire) begin
                rr_ptr_s2             <= (s2_grant_id == 3'd4) ? 3'd0 : (s2_grant_id + 3'd1);
                s2_trk_mem[s2_trk_wr] <= {s2_grant_id, s2_gnt_tid, s2_gnt_cap_id};
                s2_trk_wr             <= s2_trk_wr + 2'd1;
            end
            if (s3_req_fire) begin
                rr_ptr_s3             <= (s3_grant_id == 3'd4) ? 3'd0 : (s3_grant_id + 3'd1);
                s3_trk_mem[s3_trk_wr] <= {s3_grant_id, s3_gnt_tid, s3_gnt_cap_id};
                s3_trk_wr             <= s3_trk_wr + 2'd1;
            end

            // 5. Slave response capture -> pop tracker FIFO & push response FIFO
            if (s0_rsp_fire) begin
                s0_trk_rd             <= s0_trk_rd + 2'd1;
                s0_rsp_mem[s0_rsp_wr] <= {s0_trk_head_mid, s0_trk_head_tid,
                                          s0_resp_err ? ERR_SLAVE : STATUS_OK,
                                          s0_resp_rdata};
                s0_rsp_wr             <= s0_rsp_wr + 2'd1;
            end
            if (s1_rsp_fire) begin
                s1_trk_rd             <= s1_trk_rd + 2'd1;
                s1_rsp_mem[s1_rsp_wr] <= {s1_trk_head_mid, s1_trk_head_tid,
                                          s1_resp_err ? ERR_SLAVE : STATUS_OK,
                                          s1_resp_rdata};
                s1_rsp_wr             <= s1_rsp_wr + 2'd1;
            end
            if (s2_rsp_fire) begin
                s2_trk_rd             <= s2_trk_rd + 2'd1;
                s2_rsp_mem[s2_rsp_wr] <= {s2_trk_head_mid, s2_trk_head_tid,
                                          s2_resp_err ? ERR_SLAVE : STATUS_OK,
                                          s2_resp_rdata};
                s2_rsp_wr             <= s2_rsp_wr + 2'd1;
            end
            if (s3_rsp_fire) begin
                s3_trk_rd             <= s3_trk_rd + 2'd1;
                s3_rsp_mem[s3_rsp_wr] <= {s3_trk_head_mid, s3_trk_head_tid,
                                          s3_resp_err ? ERR_SLAVE : STATUS_OK,
                                          s3_resp_rdata};
                s3_rsp_wr             <= s3_rsp_wr + 2'd1;
            end

            // Update tracker FIFO counts
            case ({s0_req_fire, s0_rsp_fire})
                2'b10:   s0_trk_cnt <= s0_trk_cnt + 3'd1;
                2'b01:   s0_trk_cnt <= s0_trk_cnt - 3'd1;
                default: s0_trk_cnt <= s0_trk_cnt;
            endcase
            case ({s1_req_fire, s1_rsp_fire})
                2'b10:   s1_trk_cnt <= s1_trk_cnt + 3'd1;
                2'b01:   s1_trk_cnt <= s1_trk_cnt - 3'd1;
                default: s1_trk_cnt <= s1_trk_cnt;
            endcase
            case ({s2_req_fire, s2_rsp_fire})
                2'b10:   s2_trk_cnt <= s2_trk_cnt + 3'd1;
                2'b01:   s2_trk_cnt <= s2_trk_cnt - 3'd1;
                default: s2_trk_cnt <= s2_trk_cnt;
            endcase
            case ({s3_req_fire, s3_rsp_fire})
                2'b10:   s3_trk_cnt <= s3_trk_cnt + 3'd1;
                2'b01:   s3_trk_cnt <= s3_trk_cnt - 3'd1;
                default: s3_trk_cnt <= s3_trk_cnt;
            endcase

            // Pop response FIFO read pointers & update counts
            if (s0_rsp_pop) s0_rsp_rd <= s0_rsp_rd + 2'd1;
            if (s1_rsp_pop) s1_rsp_rd <= s1_rsp_rd + 2'd1;
            if (s2_rsp_pop) s2_rsp_rd <= s2_rsp_rd + 2'd1;
            if (s3_rsp_pop) s3_rsp_rd <= s3_rsp_rd + 2'd1;

            case ({s0_rsp_fire, s0_rsp_pop})
                2'b10:   s0_rsp_cnt <= s0_rsp_cnt + 3'd1;
                2'b01:   s0_rsp_cnt <= s0_rsp_cnt - 3'd1;
                default: s0_rsp_cnt <= s0_rsp_cnt;
            endcase
            case ({s1_rsp_fire, s1_rsp_pop})
                2'b10:   s1_rsp_cnt <= s1_rsp_cnt + 3'd1;
                2'b01:   s1_rsp_cnt <= s1_rsp_cnt - 3'd1;
                default: s1_rsp_cnt <= s1_rsp_cnt;
            endcase
            case ({s2_rsp_fire, s2_rsp_pop})
                2'b10:   s2_rsp_cnt <= s2_rsp_cnt + 3'd1;
                2'b01:   s2_rsp_cnt <= s2_rsp_cnt - 3'd1;
                default: s2_rsp_cnt <= s2_rsp_cnt;
            endcase
            case ({s3_rsp_fire, s3_rsp_pop})
                2'b10:   s3_rsp_cnt <= s3_rsp_cnt + 3'd1;
                2'b01:   s3_rsp_cnt <= s3_rsp_cnt - 3'd1;
                default: s3_rsp_cnt <= s3_rsp_cnt;
            endcase

            // 6. Capture blocked/error requests into per-master local error slot & fault telemetry
            if ((m0_req_err && !m0_err_valid) || (m1_req_err && !m1_err_valid) ||
                (m2_req_err && !m2_err_valid) || (m3_req_err && !m3_err_valid) ||
                (m4_req_err && !m4_err_valid)) begin
                cap_fault <= 1'b1;
                fault_cnt <= fault_cnt + 32'd1;
                if (m0_req_err && !m0_err_valid) begin
                    fault_master_id <= 3'd0;
                    fault_cap_id    <= m0_req_cap_id;
                    fault_addr      <= m0_eff_addr;
                    fault_status    <= m0_err_code;
                    fault_is_write  <= m0_req_we;
                end else if (m1_req_err && !m1_err_valid) begin
                    fault_master_id <= 3'd1;
                    fault_cap_id    <= m1_req_cap_id;
                    fault_addr      <= m1_eff_addr;
                    fault_status    <= m1_err_code;
                    fault_is_write  <= m1_req_we;
                end else if (m2_req_err && !m2_err_valid) begin
                    fault_master_id <= 3'd2;
                    fault_cap_id    <= m2_req_cap_id;
                    fault_addr      <= m2_eff_addr;
                    fault_status    <= m2_err_code;
                    fault_is_write  <= m2_req_we;
                end else if (m3_req_err && !m3_err_valid) begin
                    fault_master_id <= 3'd3;
                    fault_cap_id    <= m3_req_cap_id;
                    fault_addr      <= m3_eff_addr;
                    fault_status    <= m3_err_code;
                    fault_is_write  <= m3_req_we;
                end else begin
                    fault_master_id <= 3'd4;
                    fault_cap_id    <= m4_req_cap_id;
                    fault_addr      <= m4_eff_addr;
                    fault_status    <= m4_err_code;
                    fault_is_write  <= m4_req_we;
                end
            end

            if (m0_req_err && !m0_err_valid) begin
                m0_err_valid <= 1'b1;
                m0_err_tid   <= m0_req_tid;
                m0_err_stat  <= m0_err_code;
            end
            if (m1_req_err && !m1_err_valid) begin
                m1_err_valid <= 1'b1;
                m1_err_tid   <= m1_req_tid;
                m1_err_stat  <= m1_err_code;
            end
            if (m2_req_err && !m2_err_valid) begin
                m2_err_valid <= 1'b1;
                m2_err_tid   <= m2_req_tid;
                m2_err_stat  <= m2_err_code;
            end
            if (m3_req_err && !m3_err_valid) begin
                m3_err_valid <= 1'b1;
                m3_err_tid   <= m3_req_tid;
                m3_err_stat  <= m3_err_code;
            end
            if (m4_req_err && !m4_err_valid) begin
                m4_err_valid <= 1'b1;
                m4_err_tid   <= m4_req_tid;
                m4_err_stat  <= m4_err_code;
            end

            // 7. Registered master response outputs (strict valid/ready hold + HoL fairness)
            // Master 0
            if (m0_resp_can_load) begin
                if (m0_pick_err) begin
                    m0_resp_valid  <= 1'b1;
                    m0_resp_tid    <= m0_err_tid;
                    m0_resp_status <= m0_err_stat;
                    m0_resp_rdata  <= FAULT_MAGIC;
                    m0_err_valid   <= 1'b0;
                    if (|m0_rsp_vec) m0_err_prio_q <= ~m0_err_prio_q;
                end else if (|m0_rsp_gnt) begin
                    m0_resp_valid <= 1'b1;
                    rsp_rr_m0     <= oh_to_id(m0_rsp_gnt) + 2'd1;
                    if (m0_err_valid) m0_err_prio_q <= ~m0_err_prio_q;
                    case (m0_rsp_gnt)
                        4'b0001: begin m0_resp_tid <= s0_rsp_head_tid; m0_resp_status <= s0_rsp_head_stat; m0_resp_rdata <= s0_rsp_head_data; end
                        4'b0010: begin m0_resp_tid <= s1_rsp_head_tid; m0_resp_status <= s1_rsp_head_stat; m0_resp_rdata <= s1_rsp_head_data; end
                        4'b0100: begin m0_resp_tid <= s2_rsp_head_tid; m0_resp_status <= s2_rsp_head_stat; m0_resp_rdata <= s2_rsp_head_data; end
                        default: begin m0_resp_tid <= s3_rsp_head_tid; m0_resp_status <= s3_rsp_head_stat; m0_resp_rdata <= s3_rsp_head_data; end
                    endcase
                end else begin
                    m0_resp_valid <= 1'b0;
                end
            end

            // Master 1
            if (m1_resp_can_load) begin
                if (m1_pick_err) begin
                    m1_resp_valid  <= 1'b1;
                    m1_resp_tid    <= m1_err_tid;
                    m1_resp_status <= m1_err_stat;
                    m1_resp_rdata  <= FAULT_MAGIC;
                    m1_err_valid   <= 1'b0;
                    if (|m1_rsp_vec) m1_err_prio_q <= ~m1_err_prio_q;
                end else if (|m1_rsp_gnt) begin
                    m1_resp_valid <= 1'b1;
                    rsp_rr_m1     <= oh_to_id(m1_rsp_gnt) + 2'd1;
                    if (m1_err_valid) m1_err_prio_q <= ~m1_err_prio_q;
                    case (m1_rsp_gnt)
                        4'b0001: begin m1_resp_tid <= s0_rsp_head_tid; m1_resp_status <= s0_rsp_head_stat; m1_resp_rdata <= s0_rsp_head_data; end
                        4'b0010: begin m1_resp_tid <= s1_rsp_head_tid; m1_resp_status <= s1_rsp_head_stat; m1_resp_rdata <= s1_rsp_head_data; end
                        4'b0100: begin m1_resp_tid <= s2_rsp_head_tid; m1_resp_status <= s2_rsp_head_stat; m1_resp_rdata <= s2_rsp_head_data; end
                        default: begin m1_resp_tid <= s3_rsp_head_tid; m1_resp_status <= s3_rsp_head_stat; m1_resp_rdata <= s3_rsp_head_data; end
                    endcase
                end else begin
                    m1_resp_valid <= 1'b0;
                end
            end

            // Master 2
            if (m2_resp_can_load) begin
                if (m2_pick_err) begin
                    m2_resp_valid  <= 1'b1;
                    m2_resp_tid    <= m2_err_tid;
                    m2_resp_status <= m2_err_stat;
                    m2_resp_rdata  <= FAULT_MAGIC;
                    m2_err_valid   <= 1'b0;
                    if (|m2_rsp_vec) m2_err_prio_q <= ~m2_err_prio_q;
                end else if (|m2_rsp_gnt) begin
                    m2_resp_valid <= 1'b1;
                    rsp_rr_m2     <= oh_to_id(m2_rsp_gnt) + 2'd1;
                    if (m2_err_valid) m2_err_prio_q <= ~m2_err_prio_q;
                    case (m2_rsp_gnt)
                        4'b0001: begin m2_resp_tid <= s0_rsp_head_tid; m2_resp_status <= s0_rsp_head_stat; m2_resp_rdata <= s0_rsp_head_data; end
                        4'b0010: begin m2_resp_tid <= s1_rsp_head_tid; m2_resp_status <= s1_rsp_head_stat; m2_resp_rdata <= s1_rsp_head_data; end
                        4'b0100: begin m2_resp_tid <= s2_rsp_head_tid; m2_resp_status <= s2_rsp_head_stat; m2_resp_rdata <= s2_rsp_head_data; end
                        default: begin m2_resp_tid <= s3_rsp_head_tid; m2_resp_status <= s3_rsp_head_stat; m2_resp_rdata <= s3_rsp_head_data; end
                    endcase
                end else begin
                    m2_resp_valid <= 1'b0;
                end
            end

            // Master 3
            if (m3_resp_can_load) begin
                if (m3_pick_err) begin
                    m3_resp_valid  <= 1'b1;
                    m3_resp_tid    <= m3_err_tid;
                    m3_resp_status <= m3_err_stat;
                    m3_resp_rdata  <= FAULT_MAGIC;
                    m3_err_valid   <= 1'b0;
                    if (|m3_rsp_vec) m3_err_prio_q <= ~m3_err_prio_q;
                end else if (|m3_rsp_gnt) begin
                    m3_resp_valid <= 1'b1;
                    rsp_rr_m3     <= oh_to_id(m3_rsp_gnt) + 2'd1;
                    if (m3_err_valid) m3_err_prio_q <= ~m3_err_prio_q;
                    case (m3_rsp_gnt)
                        4'b0001: begin m3_resp_tid <= s0_rsp_head_tid; m3_resp_status <= s0_rsp_head_stat; m3_resp_rdata <= s0_rsp_head_data; end
                        4'b0010: begin m3_resp_tid <= s1_rsp_head_tid; m3_resp_status <= s1_rsp_head_stat; m3_resp_rdata <= s1_rsp_head_data; end
                        4'b0100: begin m3_resp_tid <= s2_rsp_head_tid; m3_resp_status <= s2_rsp_head_stat; m3_resp_rdata <= s2_rsp_head_data; end
                        default: begin m3_resp_tid <= s3_rsp_head_tid; m3_resp_status <= s3_rsp_head_stat; m3_resp_rdata <= s3_rsp_head_data; end
                    endcase
                end else begin
                    m3_resp_valid <= 1'b0;
                end
            end

            // Master 4: FMX-BB Baseband Modem DMA
            if (m4_resp_can_load) begin
                if (m4_pick_err) begin
                    m4_resp_valid  <= 1'b1;
                    m4_resp_tid    <= m4_err_tid;
                    m4_resp_status <= m4_err_stat;
                    m4_resp_rdata  <= FAULT_MAGIC;
                    m4_err_valid   <= 1'b0;
                    if (|m4_rsp_vec) m4_err_prio_q <= ~m4_err_prio_q;
                end else if (|m4_rsp_gnt) begin
                    m4_resp_valid <= 1'b1;
                    rsp_rr_m4     <= oh_to_id(m4_rsp_gnt) + 2'd1;
                    if (m4_err_valid) m4_err_prio_q <= ~m4_err_prio_q;
                    case (m4_rsp_gnt)
                        4'b0001: begin m4_resp_tid <= s0_rsp_head_tid; m4_resp_status <= s0_rsp_head_stat; m4_resp_rdata <= s0_rsp_head_data; end
                        4'b0010: begin m4_resp_tid <= s1_rsp_head_tid; m4_resp_status <= s1_rsp_head_stat; m4_resp_rdata <= s1_rsp_head_data; end
                        4'b0100: begin m4_resp_tid <= s2_rsp_head_tid; m4_resp_status <= s2_rsp_head_stat; m4_resp_rdata <= s2_rsp_head_data; end
                        default: begin m4_resp_tid <= s3_rsp_head_tid; m4_resp_status <= s3_rsp_head_stat; m4_resp_rdata <= s3_rsp_head_data; end
                    endcase
                end else begin
                    m4_resp_valid <= 1'b0;
                end
            end
        end
    end

endmodule
