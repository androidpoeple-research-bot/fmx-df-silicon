// FMX Heterogeneous SoC: 4-Master x 4-Slave Non-Blocking Bus Crossbar
// Synthesizable Verilog-2005 RTL (zero latches, round-robin per-slave arbitration)
//
// Masters:
//   M0: FMX-Ultra Host CPU
//   M1: FMX-Pro Realtime / Baseband DSP
//   M2: FMX-G GPU DMA
//   M3: FMX-Nano Security / PMU
//
// Slaves (address map):
//   S0: Shared L2 / Scratchpad      0x0000_0000 .. 0x000F_FFFF
//   S1: External LPDDR/DDR Bridge   0x1000_0000 .. 0x3FFF_FFFF
//   S2: System Peripherals / CSR    0x4000_0000 .. 0x400F_FFFF
//   S3: GPU & Baseband MMIO Control 0x5000_0000 .. 0x500F_FFFF
//
// Security Firewall:
//   Each master carries a 4-bit read/write permission mask (m*_fw_allow[3:0]
//   for slaves S0..S3) plus a 4-bit write-only protection mask (fw_wr_prot[3:0])
//   for sensitive control regions (e.g. blocking untrusted GPU/Baseband DMA
//   from writing S2 Security/PMU space). Blocked transactions are never issued
//   to the target slave, return resp_err=1'b1, and latch firewall_fault,
//   fault_master_id, fault_slave_id, fault_addr, fault_is_write, and fault_cnt.

`timescale 1ns/1ps

module fmx_noc_crossbar (
    input  wire        clk,
    input  wire        rst_n,

    // Per-master Arena/Domain firewall allow masks (bit i = allow access to slave Si)
    input  wire [3:0]  m0_fw_allow,
    input  wire [3:0]  m1_fw_allow,
    input  wire [3:0]  m2_fw_allow,
    input  wire [3:0]  m3_fw_allow,
    // Per-slave write protection for untrusted masters (M1/M2).
    // Bit i = 1 blocks writes to Si from masters without fw_trusted_mask[m] set.
    input  wire [3:0]  fw_wr_prot,
    input  wire [3:0]  fw_trusted_mask,
    // Clear sticky firewall fault latch
    input  wire        fw_fault_clr,

    // Firewall fault telemetry
    output reg         firewall_fault,
    output reg  [1:0]  fault_master_id,
    output reg  [1:0]  fault_slave_id,
    output reg  [31:0] fault_addr,
    output reg         fault_is_write,
    output reg  [31:0] fault_cnt,

    // Master 0: FMX-Ultra Host CPU
    input  wire        m0_req_valid,
    output wire        m0_req_ready,
    input  wire        m0_req_we,
    input  wire [3:0]  m0_req_wmask,
    input  wire [31:0] m0_req_addr,
    input  wire [31:0] m0_req_wdata,
    output reg         m0_resp_valid,
    output reg  [31:0] m0_resp_rdata,
    output reg         m0_resp_err,

    // Master 1: FMX-Pro Realtime / Baseband DSP
    input  wire        m1_req_valid,
    output wire        m1_req_ready,
    input  wire        m1_req_we,
    input  wire [3:0]  m1_req_wmask,
    input  wire [31:0] m1_req_addr,
    input  wire [31:0] m1_req_wdata,
    output reg         m1_resp_valid,
    output reg  [31:0] m1_resp_rdata,
    output reg         m1_resp_err,

    // Master 2: FMX-G GPU DMA
    input  wire        m2_req_valid,
    output wire        m2_req_ready,
    input  wire        m2_req_we,
    input  wire [3:0]  m2_req_wmask,
    input  wire [31:0] m2_req_addr,
    input  wire [31:0] m2_req_wdata,
    output reg         m2_resp_valid,
    output reg  [31:0] m2_resp_rdata,
    output reg         m2_resp_err,

    // Master 3: FMX-Nano Security / PMU
    input  wire        m3_req_valid,
    output wire        m3_req_ready,
    input  wire        m3_req_we,
    input  wire [3:0]  m3_req_wmask,
    input  wire [31:0] m3_req_addr,
    input  wire [31:0] m3_req_wdata,
    output reg         m3_resp_valid,
    output reg  [31:0] m3_resp_rdata,
    output reg         m3_resp_err,

    // Slave 0: Shared L2 / Scratchpad (0x0000_0000 .. 0x000F_FFFF)
    output wire        s0_req_valid,
    input  wire        s0_req_ready,
    output wire        s0_req_we,
    output wire [3:0]  s0_req_wmask,
    output wire [31:0] s0_req_addr,
    output wire [31:0] s0_req_wdata,
    input  wire        s0_resp_valid,
    input  wire [31:0] s0_resp_rdata,
    input  wire        s0_resp_err,

    // Slave 1: External LPDDR/DDR Bridge (0x1000_0000 .. 0x3FFF_FFFF)
    output wire        s1_req_valid,
    input  wire        s1_req_ready,
    output wire        s1_req_we,
    output wire [3:0]  s1_req_wmask,
    output wire [31:0] s1_req_addr,
    output wire [31:0] s1_req_wdata,
    input  wire        s1_resp_valid,
    input  wire [31:0] s1_resp_rdata,
    input  wire        s1_resp_err,

    // Slave 2: System Peripherals UART/Timer/CSR (0x4000_0000 .. 0x400F_FFFF)
    output wire        s2_req_valid,
    input  wire        s2_req_ready,
    output wire        s2_req_we,
    output wire [3:0]  s2_req_wmask,
    output wire [31:0] s2_req_addr,
    output wire [31:0] s2_req_wdata,
    input  wire        s2_resp_valid,
    input  wire [31:0] s2_resp_rdata,
    input  wire        s2_resp_err,

    // Slave 3: GPU & Baseband MMIO Control (0x5000_0000 .. 0x500F_FFFF)
    output wire        s3_req_valid,
    input  wire        s3_req_ready,
    output wire        s3_req_we,
    output wire [3:0]  s3_req_wmask,
    output wire [31:0] s3_req_addr,
    output wire [31:0] s3_req_wdata,
    input  wire        s3_resp_valid,
    input  wire [31:0] s3_resp_rdata,
    input  wire        s3_resp_err,

    // Per-slave round-robin grant observability
    output wire [1:0]  s0_grant_id,
    output wire [1:0]  s1_grant_id,
    output wire [1:0]  s2_grant_id,
    output wire [1:0]  s3_grant_id
);
    // -------------------------------------------------------------------------
    // Address Decoding Functions
    // -------------------------------------------------------------------------
    function [3:0] decode_slave_oh;
        input [31:0] addr;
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

    // Round-robin 4-input arbiter returning one-hot grant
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

    // -------------------------------------------------------------------------
    // Per-Master Decode and Firewall Evaluation
    // -------------------------------------------------------------------------
    wire [3:0] m0_dec = decode_slave_oh(m0_req_addr);
    wire [3:0] m1_dec = decode_slave_oh(m1_req_addr);
    wire [3:0] m2_dec = decode_slave_oh(m2_req_addr);
    wire [3:0] m3_dec = decode_slave_oh(m3_req_addr);

    wire m0_unmapped = m0_req_valid && (m0_dec == 4'b0000);
    wire m1_unmapped = m1_req_valid && (m1_dec == 4'b0000);
    wire m2_unmapped = m2_req_valid && (m2_dec == 4'b0000);
    wire m3_unmapped = m3_req_valid && (m3_dec == 4'b0000);

    // Access allowed if target bit is set in m*_fw_allow AND
    // (not a write OR slave is not write-protected OR master is trusted)
    wire m0_perm_ok = ((m0_dec & m0_fw_allow) != 4'b0000) &&
                      (!m0_req_we || ((m0_dec & fw_wr_prot) == 4'b0000) || fw_trusted_mask[0]);
    wire m1_perm_ok = ((m1_dec & m1_fw_allow) != 4'b0000) &&
                      (!m1_req_we || ((m1_dec & fw_wr_prot) == 4'b0000) || fw_trusted_mask[1]);
    wire m2_perm_ok = ((m2_dec & m2_fw_allow) != 4'b0000) &&
                      (!m2_req_we || ((m2_dec & fw_wr_prot) == 4'b0000) || fw_trusted_mask[2]);
    wire m3_perm_ok = ((m3_dec & m3_fw_allow) != 4'b0000) &&
                      (!m3_req_we || ((m3_dec & fw_wr_prot) == 4'b0000) || fw_trusted_mask[3]);

    wire m0_fw_block = m0_req_valid && (m0_dec != 4'b0000) && !m0_perm_ok;
    wire m1_fw_block = m1_req_valid && (m1_dec != 4'b0000) && !m1_perm_ok;
    wire m2_fw_block = m2_req_valid && (m2_dec != 4'b0000) && !m2_perm_ok;
    wire m3_fw_block = m3_req_valid && (m3_dec != 4'b0000) && !m3_perm_ok;

    wire m0_ok = m0_req_valid && (m0_dec != 4'b0000) && m0_perm_ok;
    wire m1_ok = m1_req_valid && (m1_dec != 4'b0000) && m1_perm_ok;
    wire m2_ok = m2_req_valid && (m2_dec != 4'b0000) && m2_perm_ok;
    wire m3_ok = m3_req_valid && (m3_dec != 4'b0000) && m3_perm_ok;

    // -------------------------------------------------------------------------
    // Per-Slave Non-Blocking Request Vectors & Round-Robin Arbitration
    // -------------------------------------------------------------------------
    reg [1:0] rr_ptr_s0, rr_ptr_s1, rr_ptr_s2, rr_ptr_s3;
    reg [1:0] s0_resp_mid, s1_resp_mid, s2_resp_mid, s3_resp_mid;

    wire [3:0] s0_req_vec = {m3_ok && m3_dec[0], m2_ok && m2_dec[0], m1_ok && m1_dec[0], m0_ok && m0_dec[0]};
    wire [3:0] s1_req_vec = {m3_ok && m3_dec[1], m2_ok && m2_dec[1], m1_ok && m1_dec[1], m0_ok && m0_dec[1]};
    wire [3:0] s2_req_vec = {m3_ok && m3_dec[2], m2_ok && m2_dec[2], m1_ok && m1_dec[2], m0_ok && m0_dec[2]};
    wire [3:0] s3_req_vec = {m3_ok && m3_dec[3], m2_ok && m2_dec[3], m1_ok && m1_dec[3], m0_ok && m0_dec[3]};

    wire [3:0] s0_gnt_oh = rr_arb4(s0_req_vec, rr_ptr_s0);
    wire [3:0] s1_gnt_oh = rr_arb4(s1_req_vec, rr_ptr_s1);
    wire [3:0] s2_gnt_oh = rr_arb4(s2_req_vec, rr_ptr_s2);
    wire [3:0] s3_gnt_oh = rr_arb4(s3_req_vec, rr_ptr_s3);

    assign s0_grant_id = oh_to_id(s0_gnt_oh);
    assign s1_grant_id = oh_to_id(s1_gnt_oh);
    assign s2_grant_id = oh_to_id(s2_gnt_oh);
    assign s3_grant_id = oh_to_id(s3_gnt_oh);

    // Slave 0 Forward Path
    assign s0_req_valid = |s0_gnt_oh;
    assign s0_req_we    = (s0_gnt_oh[0] & m0_req_we)    | (s0_gnt_oh[1] & m1_req_we)    |
                          (s0_gnt_oh[2] & m2_req_we)    | (s0_gnt_oh[3] & m3_req_we);
    assign s0_req_wmask = ({4{s0_gnt_oh[0]}} & m0_req_wmask) | ({4{s0_gnt_oh[1]}} & m1_req_wmask) |
                          ({4{s0_gnt_oh[2]}} & m2_req_wmask) | ({4{s0_gnt_oh[3]}} & m3_req_wmask);
    assign s0_req_addr  = ({32{s0_gnt_oh[0]}} & m0_req_addr) | ({32{s0_gnt_oh[1]}} & m1_req_addr) |
                          ({32{s0_gnt_oh[2]}} & m2_req_addr) | ({32{s0_gnt_oh[3]}} & m3_req_addr);
    assign s0_req_wdata = ({32{s0_gnt_oh[0]}} & m0_req_wdata) | ({32{s0_gnt_oh[1]}} & m1_req_wdata) |
                          ({32{s0_gnt_oh[2]}} & m2_req_wdata) | ({32{s0_gnt_oh[3]}} & m3_req_wdata);

    // Slave 1 Forward Path
    assign s1_req_valid = |s1_gnt_oh;
    assign s1_req_we    = (s1_gnt_oh[0] & m0_req_we)    | (s1_gnt_oh[1] & m1_req_we)    |
                          (s1_gnt_oh[2] & m2_req_we)    | (s1_gnt_oh[3] & m3_req_we);
    assign s1_req_wmask = ({4{s1_gnt_oh[0]}} & m0_req_wmask) | ({4{s1_gnt_oh[1]}} & m1_req_wmask) |
                          ({4{s1_gnt_oh[2]}} & m2_req_wmask) | ({4{s1_gnt_oh[3]}} & m3_req_wmask);
    assign s1_req_addr  = ({32{s1_gnt_oh[0]}} & m0_req_addr) | ({32{s1_gnt_oh[1]}} & m1_req_addr) |
                          ({32{s1_gnt_oh[2]}} & m2_req_addr) | ({32{s1_gnt_oh[3]}} & m3_req_addr);
    assign s1_req_wdata = ({32{s1_gnt_oh[0]}} & m0_req_wdata) | ({32{s1_gnt_oh[1]}} & m1_req_wdata) |
                          ({32{s1_gnt_oh[2]}} & m2_req_wdata) | ({32{s1_gnt_oh[3]}} & m3_req_wdata);

    // Slave 2 Forward Path
    assign s2_req_valid = |s2_gnt_oh;
    assign s2_req_we    = (s2_gnt_oh[0] & m0_req_we)    | (s2_gnt_oh[1] & m1_req_we)    |
                          (s2_gnt_oh[2] & m2_req_we)    | (s2_gnt_oh[3] & m3_req_we);
    assign s2_req_wmask = ({4{s2_gnt_oh[0]}} & m0_req_wmask) | ({4{s2_gnt_oh[1]}} & m1_req_wmask) |
                          ({4{s2_gnt_oh[2]}} & m2_req_wmask) | ({4{s2_gnt_oh[3]}} & m3_req_wmask);
    assign s2_req_addr  = ({32{s2_gnt_oh[0]}} & m0_req_addr) | ({32{s2_gnt_oh[1]}} & m1_req_addr) |
                          ({32{s2_gnt_oh[2]}} & m2_req_addr) | ({32{s2_gnt_oh[3]}} & m3_req_addr);
    assign s2_req_wdata = ({32{s2_gnt_oh[0]}} & m0_req_wdata) | ({32{s2_gnt_oh[1]}} & m1_req_wdata) |
                          ({32{s2_gnt_oh[2]}} & m2_req_wdata) | ({32{s2_gnt_oh[3]}} & m3_req_wdata);

    // Slave 3 Forward Path
    assign s3_req_valid = |s3_gnt_oh;
    assign s3_req_we    = (s3_gnt_oh[0] & m0_req_we)    | (s3_gnt_oh[1] & m1_req_we)    |
                          (s3_gnt_oh[2] & m2_req_we)    | (s3_gnt_oh[3] & m3_req_we);
    assign s3_req_wmask = ({4{s3_gnt_oh[0]}} & m0_req_wmask) | ({4{s3_gnt_oh[1]}} & m1_req_wmask) |
                          ({4{s3_gnt_oh[2]}} & m2_req_wmask) | ({4{s3_gnt_oh[3]}} & m3_req_wmask);
    assign s3_req_addr  = ({32{s3_gnt_oh[0]}} & m0_req_addr) | ({32{s3_gnt_oh[1]}} & m1_req_addr) |
                          ({32{s3_gnt_oh[2]}} & m2_req_addr) | ({32{s3_gnt_oh[3]}} & m3_req_addr);
    assign s3_req_wdata = ({32{s3_gnt_oh[0]}} & m0_req_wdata) | ({32{s3_gnt_oh[1]}} & m1_req_wdata) |
                          ({32{s3_gnt_oh[2]}} & m2_req_wdata) | ({32{s3_gnt_oh[3]}} & m3_req_wdata);

    // Per-master ready: blocked/unmapped requests are accepted immediately with error response
    assign m0_req_ready = m0_fw_block || m0_unmapped ||
                          (s0_gnt_oh[0] && s0_req_ready) ||
                          (s1_gnt_oh[0] && s1_req_ready) ||
                          (s2_gnt_oh[0] && s2_req_ready) ||
                          (s3_gnt_oh[0] && s3_req_ready);

    assign m1_req_ready = m1_fw_block || m1_unmapped ||
                          (s0_gnt_oh[1] && s0_req_ready) ||
                          (s1_gnt_oh[1] && s1_req_ready) ||
                          (s2_gnt_oh[1] && s2_req_ready) ||
                          (s3_gnt_oh[1] && s3_req_ready);

    assign m2_req_ready = m2_fw_block || m2_unmapped ||
                          (s0_gnt_oh[2] && s0_req_ready) ||
                          (s1_gnt_oh[2] && s1_req_ready) ||
                          (s2_gnt_oh[2] && s2_req_ready) ||
                          (s3_gnt_oh[2] && s3_req_ready);

    assign m3_req_ready = m3_fw_block || m3_unmapped ||
                          (s0_gnt_oh[3] && s0_req_ready) ||
                          (s1_gnt_oh[3] && s1_req_ready) ||
                          (s2_gnt_oh[3] && s2_req_ready) ||
                          (s3_gnt_oh[3] && s3_req_ready);

    // -------------------------------------------------------------------------
    // Sequential State: Round-Robin Pointers, Response Routing & Firewall Latch
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_ptr_s0       <= 2'd0;
            rr_ptr_s1       <= 2'd0;
            rr_ptr_s2       <= 2'd0;
            rr_ptr_s3       <= 2'd0;
            s0_resp_mid     <= 2'd0;
            s1_resp_mid     <= 2'd0;
            s2_resp_mid     <= 2'd0;
            s3_resp_mid     <= 2'd0;
            firewall_fault  <= 1'b0;
            fault_master_id <= 2'd0;
            fault_slave_id  <= 2'd0;
            fault_addr      <= 32'd0;
            fault_is_write  <= 1'b0;
            fault_cnt       <= 32'd0;
            m0_resp_valid   <= 1'b0;
            m0_resp_rdata   <= 32'd0;
            m0_resp_err     <= 1'b0;
            m1_resp_valid   <= 1'b0;
            m1_resp_rdata   <= 32'd0;
            m1_resp_err     <= 1'b0;
            m2_resp_valid   <= 1'b0;
            m2_resp_rdata   <= 32'd0;
            m2_resp_err     <= 1'b0;
            m3_resp_valid   <= 1'b0;
            m3_resp_rdata   <= 32'd0;
            m3_resp_err     <= 1'b0;
        end else begin
            // Single-cycle response pulse defaults
            m0_resp_valid <= 1'b0;
            m0_resp_err   <= 1'b0;
            m1_resp_valid <= 1'b0;
            m1_resp_err   <= 1'b0;
            m2_resp_valid <= 1'b0;
            m2_resp_err   <= 1'b0;
            m3_resp_valid <= 1'b0;
            m3_resp_err   <= 1'b0;

            if (fw_fault_clr) begin
                firewall_fault <= 1'b0;
            end

            // Advance round-robin pointers and record in-flight responder master ID
            if (s0_req_valid && s0_req_ready) begin
                rr_ptr_s0   <= s0_grant_id + 2'd1;
                s0_resp_mid <= s0_grant_id;
            end
            if (s1_req_valid && s1_req_ready) begin
                rr_ptr_s1   <= s1_grant_id + 2'd1;
                s1_resp_mid <= s1_grant_id;
            end
            if (s2_req_valid && s2_req_ready) begin
                rr_ptr_s2   <= s2_grant_id + 2'd1;
                s2_resp_mid <= s2_grant_id;
            end
            if (s3_req_valid && s3_req_ready) begin
                rr_ptr_s3   <= s3_grant_id + 2'd1;
                s3_resp_mid <= s3_grant_id;
            end

            // Firewall violation capture & deterministic blocking error response
            if (m0_fw_block || m1_fw_block || m2_fw_block || m3_fw_block) begin
                firewall_fault <= 1'b1;
                fault_cnt      <= fault_cnt + 32'd1;
                if (m0_fw_block) begin
                    fault_master_id <= 2'd0;
                    fault_slave_id  <= oh_to_id(m0_dec);
                    fault_addr      <= m0_req_addr;
                    fault_is_write  <= m0_req_we;
                end else if (m1_fw_block) begin
                    fault_master_id <= 2'd1;
                    fault_slave_id  <= oh_to_id(m1_dec);
                    fault_addr      <= m1_req_addr;
                    fault_is_write  <= m1_req_we;
                end else if (m2_fw_block) begin
                    fault_master_id <= 2'd2;
                    fault_slave_id  <= oh_to_id(m2_dec);
                    fault_addr      <= m2_req_addr;
                    fault_is_write  <= m2_req_we;
                end else begin
                    fault_master_id <= 2'd3;
                    fault_slave_id  <= oh_to_id(m3_dec);
                    fault_addr      <= m3_req_addr;
                    fault_is_write  <= m3_req_we;
                end
            end

            if (m0_fw_block || m0_unmapped) begin
                m0_resp_valid <= 1'b1;
                m0_resp_rdata <= 32'hDEAD_FA11;
                m0_resp_err   <= 1'b1;
            end
            if (m1_fw_block || m1_unmapped) begin
                m1_resp_valid <= 1'b1;
                m1_resp_rdata <= 32'hDEAD_FA11;
                m1_resp_err   <= 1'b1;
            end
            if (m2_fw_block || m2_unmapped) begin
                m2_resp_valid <= 1'b1;
                m2_resp_rdata <= 32'hDEAD_FA11;
                m2_resp_err   <= 1'b1;
            end
            if (m3_fw_block || m3_unmapped) begin
                m3_resp_valid <= 1'b1;
                m3_resp_rdata <= 32'hDEAD_FA11;
                m3_resp_err   <= 1'b1;
            end

            // Slave response return routing (S0 -> S3 priority on same-master collision)
            if (s0_resp_valid) begin
                case (s0_resp_mid)
                    2'd0: begin m0_resp_valid <= 1'b1; m0_resp_rdata <= s0_resp_rdata; m0_resp_err <= s0_resp_err; end
                    2'd1: begin m1_resp_valid <= 1'b1; m1_resp_rdata <= s0_resp_rdata; m1_resp_err <= s0_resp_err; end
                    2'd2: begin m2_resp_valid <= 1'b1; m2_resp_rdata <= s0_resp_rdata; m2_resp_err <= s0_resp_err; end
                    2'd3: begin m3_resp_valid <= 1'b1; m3_resp_rdata <= s0_resp_rdata; m3_resp_err <= s0_resp_err; end
                    default: begin end
                endcase
            end
            if (s1_resp_valid) begin
                case (s1_resp_mid)
                    2'd0: begin m0_resp_valid <= 1'b1; m0_resp_rdata <= s1_resp_rdata; m0_resp_err <= s1_resp_err; end
                    2'd1: begin m1_resp_valid <= 1'b1; m1_resp_rdata <= s1_resp_rdata; m1_resp_err <= s1_resp_err; end
                    2'd2: begin m2_resp_valid <= 1'b1; m2_resp_rdata <= s1_resp_rdata; m2_resp_err <= s1_resp_err; end
                    2'd3: begin m3_resp_valid <= 1'b1; m3_resp_rdata <= s1_resp_rdata; m3_resp_err <= s1_resp_err; end
                    default: begin end
                endcase
            end
            if (s2_resp_valid) begin
                case (s2_resp_mid)
                    2'd0: begin m0_resp_valid <= 1'b1; m0_resp_rdata <= s2_resp_rdata; m0_resp_err <= s2_resp_err; end
                    2'd1: begin m1_resp_valid <= 1'b1; m1_resp_rdata <= s2_resp_rdata; m1_resp_err <= s2_resp_err; end
                    2'd2: begin m2_resp_valid <= 1'b1; m2_resp_rdata <= s2_resp_rdata; m2_resp_err <= s2_resp_err; end
                    2'd3: begin m3_resp_valid <= 1'b1; m3_resp_rdata <= s2_resp_rdata; m3_resp_err <= s2_resp_err; end
                    default: begin end
                endcase
            end
            if (s3_resp_valid) begin
                case (s3_resp_mid)
                    2'd0: begin m0_resp_valid <= 1'b1; m0_resp_rdata <= s3_resp_rdata; m0_resp_err <= s3_resp_err; end
                    2'd1: begin m1_resp_valid <= 1'b1; m1_resp_rdata <= s3_resp_rdata; m1_resp_err <= s3_resp_err; end
                    2'd2: begin m2_resp_valid <= 1'b1; m2_resp_rdata <= s3_resp_rdata; m2_resp_err <= s3_resp_err; end
                    2'd3: begin m3_resp_valid <= 1'b1; m3_resp_rdata <= s3_resp_rdata; m3_resp_err <= s3_resp_err; end
                    default: begin end
                endcase
            end
        end
    end
endmodule
