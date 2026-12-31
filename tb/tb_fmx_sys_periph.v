`timescale 1ns/1ps
// Self-checking Verilog-2005 Testbench for FMX-DF Commercial System-Readiness Peripherals:
//   1. fmx_debug_tap       : halt / single-step / breakpoint hit / resume / CSR R/W
//   2. fmx_precise_exc     : trap_oob capture (mepc, mcause, mtval), priority, mret recovery
//   3. fmx_axi4_lite_bridge: AXI4-Lite read & write under awready/wready/arready stalls
//   4. fmx_sys_wrapper     : TIER=0 integration sanity check

module tb_fmx_sys_periph;
    reg clk;
    reg rst_n;
    integer errors;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task check_eq32;
        input [31:0] got;
        input [31:0] exp;
        input [255:0] label;
        begin
            if (got !== exp) begin
                $display("[FAIL] %0s: got 0x%08h, expected 0x%08h", label, got, exp);
                errors = errors + 1;
            end else begin
                $display("[PASS] %0s: 0x%08h", label, got);
            end
        end
    endtask

    task check_eq1;
        input got;
        input exp;
        input [255:0] label;
        begin
            if (got !== exp) begin
                $display("[FAIL] %0s: got %b, expected %b", label, got, exp);
                errors = errors + 1;
            end else begin
                $display("[PASS] %0s: %b", label, got);
            end
        end
    endtask

    // =========================================================================
    // 1. Standalone fmx_debug_tap + fmx_precise_exc interconnected
    // =========================================================================
    reg         halt_req, resume_req, single_step;
    reg  [15:0] bp0_addr, bp1_addr, probe_addr;
    reg         bp0_en, bp1_en, probe_valid;
    reg         dbg_cmd_valid, dbg_cmd_write;
    reg  [15:0] dbg_cmd_addr;
    reg  [31:0] dbg_cmd_wdata;
    wire [31:0] dbg_cmd_rdata;
    wire        dbg_cmd_ready;
    wire        csr_req_valid, csr_req_write;
    wire [11:0] csr_req_addr;
    wire [31:0] csr_req_wdata, csr_req_rdata;
    wire        csr_req_ready;
    wire        halted, core_halt, step_pulse, bp_hit;
    wire [1:0]  bp_hit_id;
    wire [15:0] bp_hit_addr;

    reg         exc_trap_oob, exc_irq_ack, exc_mret;
    reg  [15:0] exc_oob_addr;
    reg  [31:0] exc_pc, exc_cycle_cnt, exc_retired_cnt;
    wire        trap_taken, trap_ret_valid, in_trap;
    wire [31:0] trap_pc, mstatus_out, mtvec_out, mepc_out, mcause_out, mtval_out;

    fmx_debug_tap u_dbg (
        .clk(clk), .rst_n(rst_n),
        .halt_req(halt_req), .resume_req(resume_req), .single_step(single_step),
        .bp0_addr(bp0_addr), .bp0_en(bp0_en),
        .bp1_addr(bp1_addr), .bp1_en(bp1_en),
        .probe_valid(probe_valid), .probe_addr(probe_addr),
        .dbg_cmd_valid(dbg_cmd_valid), .dbg_cmd_write(dbg_cmd_write),
        .dbg_cmd_addr(dbg_cmd_addr), .dbg_cmd_wdata(dbg_cmd_wdata),
        .dbg_cmd_rdata(dbg_cmd_rdata), .dbg_cmd_ready(dbg_cmd_ready),
        .csr_req_valid(csr_req_valid), .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr), .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata), .csr_req_ready(csr_req_ready),
        .halted(halted), .core_halt(core_halt), .step_pulse(step_pulse),
        .bp_hit(bp_hit), .bp_hit_id(bp_hit_id), .bp_hit_addr(bp_hit_addr)
    );

    fmx_precise_exc u_exc (
        .clk(clk), .rst_n(rst_n),
        .trap_oob(exc_trap_oob), .oob_addr(exc_oob_addr),
        .bp_hit(bp_hit), .bp_addr(bp_hit_addr),
        .irq_ack(exc_irq_ack),
        .exc_pc(exc_pc), .core_cycle_cnt(exc_cycle_cnt), .core_retired_cnt(exc_retired_cnt),
        .mret(exc_mret),
        .csr_req_valid(csr_req_valid), .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr), .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata), .csr_req_ready(csr_req_ready),
        .trap_taken(trap_taken), .trap_pc(trap_pc),
        .trap_ret_valid(trap_ret_valid), .in_trap(in_trap),
        .mstatus_out(mstatus_out), .mtvec_out(mtvec_out),
        .mepc_out(mepc_out), .mcause_out(mcause_out), .mtval_out(mtval_out)
    );

    // =========================================================================
    // 2. Standalone fmx_axi4_lite_bridge
    // =========================================================================
    reg         bus_req_valid, bus_st_valid;
    wire        bus_req_ready, bus_st_ready, bus_resp_valid;
    reg  [15:0] bus_req_addr, bus_st_addr;
    reg  [4:0]  bus_req_rd;
    wire [4:0]  bus_resp_rd;
    wire [31:0] bus_resp_w0;
    reg  [31:0] bus_st_wdata;
    wire        awvalid, wvalid, bready, arvalid, rready;
    reg         awready, wready, bvalid, arready, rvalid;
    wire [31:0] awaddr, wdata, araddr;
    wire [2:0]  awprot, arprot;
    wire [3:0]  wstrb;
    reg  [1:0]  bresp, rresp;
    reg  [31:0] rdata;
    wire        rd_err, wr_err;

    fmx_axi4_lite_bridge u_axi (
        .clk(clk), .rst_n(rst_n),
        .bus_req_valid(bus_req_valid), .bus_req_ready(bus_req_ready),
        .bus_req_addr(bus_req_addr), .bus_req_rd(bus_req_rd),
        .bus_resp_valid(bus_resp_valid), .bus_resp_rd(bus_resp_rd), .bus_resp_w0(bus_resp_w0),
        .bus_st_valid(bus_st_valid), .bus_st_ready(bus_st_ready),
        .bus_st_addr(bus_st_addr), .bus_st_wdata(bus_st_wdata),
        .awvalid(awvalid), .awready(awready), .awaddr(awaddr), .awprot(awprot),
        .wvalid(wvalid), .wready(wready), .wdata(wdata), .wstrb(wstrb),
        .bvalid(bvalid), .bready(bready), .bresp(bresp),
        .arvalid(arvalid), .arready(arready), .araddr(araddr), .arprot(arprot),
        .rvalid(rvalid), .rready(rready), .rdata(rdata), .rresp(rresp),
        .rd_err(rd_err), .wr_err(wr_err)
    );

    // =========================================================================
    // 3. Integrated fmx_sys_wrapper (TIER=0) smoke instantiation
    // =========================================================================
    wire        w_fetch_ready, w_branch_flush, w_irq_ack, w_dma_busy, w_dma_done;
    wire [31:0] w_mispred_cnt, w_irq_serviced_cnt, w_dbg_cmd_rdata, w_trap_pc;
    wire        w_dbg_cmd_ready, w_dbg_halted, w_dbg_step_pulse;
    wire        w_trap_taken, w_trap_ret_valid, w_exc_in_trap, w_trap_oob;
    wire [31:0] w_mstatus, w_mtvec, w_mepc, w_mcause, w_mtval;
    wire        w_awvalid, w_wvalid, w_bready, w_arvalid, w_rready;
    wire [31:0] w_awaddr, w_wdata, w_araddr, w_retired, w_cycle;
    wire [2:0]  w_awprot, w_arprot;
    wire [3:0]  w_wstrb;
    wire        w_rd_err, w_wr_err;

    fmx_sys_wrapper #(.TIER(0)) u_wrap (
        .clk(clk), .rst_n(rst_n),
        .fetch_valid0(1'b0), .fetch_inst0(32'd0), .fetch_pred0(1'b0),
        .fetch_valid1(1'b0), .fetch_inst1(32'd0),
        .fetch_ready(w_fetch_ready), .branch_flush(w_branch_flush), .mispred_cnt(w_mispred_cnt),
        .arena_limit(16'd256),
        .irq_lines(8'd0), .irq_mask(8'd0), .irq_ack(w_irq_ack), .irq_serviced_cnt(w_irq_serviced_cnt),
        .dma_start(1'b0), .dma_src_base(16'd0), .dma_words(6'd0),
        .dma_busy(w_dma_busy), .dma_done(w_dma_done),
        .halt_req(1'b0), .resume_req(1'b0), .single_step(1'b0),
        .bp0_addr(16'd0), .bp0_en(1'b0), .bp1_addr(16'd0), .bp1_en(1'b0),
        .dbg_cmd_valid(1'b0), .dbg_cmd_write(1'b0), .dbg_cmd_addr(16'd0), .dbg_cmd_wdata(32'd0),
        .dbg_cmd_rdata(w_dbg_cmd_rdata), .dbg_cmd_ready(w_dbg_cmd_ready),
        .dbg_halted(w_dbg_halted), .dbg_step_pulse(w_dbg_step_pulse),
        .exc_pc(32'd0), .mret(1'b0),
        .trap_taken(w_trap_taken), .trap_pc(w_trap_pc), .trap_ret_valid(w_trap_ret_valid),
        .exc_in_trap(w_exc_in_trap), .trap_oob(w_trap_oob),
        .mstatus_out(w_mstatus), .mtvec_out(w_mtvec), .mepc_out(w_mepc),
        .mcause_out(w_mcause), .mtval_out(w_mtval),
        .m_axi_awvalid(w_awvalid), .m_axi_awready(1'b1), .m_axi_awaddr(w_awaddr), .m_axi_awprot(w_awprot),
        .m_axi_wvalid(w_wvalid), .m_axi_wready(1'b1), .m_axi_wdata(w_wdata), .m_axi_wstrb(w_wstrb),
        .m_axi_bvalid(1'b0), .m_axi_bready(w_bready), .m_axi_bresp(2'b00),
        .m_axi_arvalid(w_arvalid), .m_axi_arready(1'b1), .m_axi_araddr(w_araddr), .m_axi_arprot(w_arprot),
        .m_axi_rvalid(1'b0), .m_axi_rready(w_rready), .m_axi_rdata(32'd0), .m_axi_rresp(2'b00),
        .axi_rd_err(w_rd_err), .axi_wr_err(w_wr_err),
        .retired_cnt(w_retired), .cycle_cnt(w_cycle)
    );

    initial begin
        errors = 0;
        rst_n = 1'b0;
        halt_req = 1'b0; resume_req = 1'b0; single_step = 1'b0;
        bp0_addr = 16'd0; bp0_en = 1'b0; bp1_addr = 16'd0; bp1_en = 1'b0;
        probe_valid = 1'b0; probe_addr = 16'd0;
        dbg_cmd_valid = 1'b0; dbg_cmd_write = 1'b0; dbg_cmd_addr = 16'd0; dbg_cmd_wdata = 32'd0;
        exc_trap_oob = 1'b0; exc_oob_addr = 16'd0; exc_irq_ack = 1'b0; exc_mret = 1'b0;
        exc_pc = 32'h0000_0040; exc_cycle_cnt = 32'd123; exc_retired_cnt = 32'd89;
        bus_req_valid = 1'b0; bus_req_addr = 16'd0; bus_req_rd = 5'd0;
        bus_st_valid = 1'b0; bus_st_addr = 16'd0; bus_st_wdata = 32'd0;
        awready = 1'b0; wready = 1'b0; bvalid = 1'b0; bresp = 2'b00;
        arready = 1'b0; rvalid = 1'b0; rdata = 32'd0; rresp = 2'b00;

        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        // -----------------------------------------------------------------
        // Test 1: Debug halt -> single-step -> resume -> breakpoint hit
        // -----------------------------------------------------------------
        halt_req = 1'b1;
        @(posedge clk);
        halt_req = 1'b0;
        #1;
        check_eq1(halted, 1'b1, "dbg_halt_asserted");
        check_eq1(core_halt, 1'b1, "dbg_core_halt_high");

        single_step = 1'b1;
        @(posedge clk);
        #1;
        check_eq1(step_pulse, 1'b1, "dbg_step_pulse_high");
        check_eq1(core_halt, 1'b0, "dbg_core_halt_low_on_step");
        single_step = 1'b0;
        @(posedge clk);
        #1;
        check_eq1(step_pulse, 1'b0, "dbg_step_pulse_cleared");
        check_eq1(halted, 1'b1, "dbg_stays_halted_after_step");

        resume_req = 1'b1;
        @(posedge clk);
        resume_req = 1'b0;
        #1;
        check_eq1(halted, 1'b0, "dbg_resume_cleared_halted");

        // Breakpoint 0 hit test
        bp0_addr = 16'h0024;
        bp0_en   = 1'b1;
        probe_valid = 1'b1;
        probe_addr  = 16'h0024;
        exc_pc      = 32'h0000_0090;
        @(posedge clk);
        probe_valid = 1'b0;
        #1;
        check_eq1(bp_hit, 1'b1, "dbg_bp0_hit");
        check_eq1(halted, 1'b1, "dbg_halted_on_bp0");
        check_eq32({30'd0, bp_hit_id}, 32'd1, "dbg_bp_hit_id_0");
        check_eq32({16'd0, bp_hit_addr}, 32'h0000_0024, "dbg_bp_hit_addr");

        // Allow exception controller to latch breakpoint trap
        @(posedge clk);
        #1;
        check_eq32(mcause_out, 32'h0000_0003, "exc_bp_mcause");
        check_eq32(mepc_out, 32'h0000_0090, "exc_bp_mepc");
        check_eq32(mtval_out, 32'h0000_0024, "exc_bp_mtval");

        // Abstract CSR read of mcycle (0x0B00) through debug TAP
        dbg_cmd_valid = 1'b1;
        dbg_cmd_write = 1'b0;
        dbg_cmd_addr  = 16'h0B00;
        @(posedge clk); // forwarded to csr_req_*
        dbg_cmd_valid = 1'b0;
        @(posedge clk); // csr_req_ready
        @(posedge clk); // dbg_cmd_ready
        #1;
        check_eq1(dbg_cmd_ready, 1'b1, "dbg_csr_rd_ready");
        check_eq32(dbg_cmd_rdata, 32'd123, "dbg_csr_rd_mcycle");

        // Resume out of breakpoint halt
        bp0_en = 1'b0;
        resume_req = 1'b1;
        exc_mret   = 1'b1;
        @(posedge clk);
        resume_req = 1'b0;
        exc_mret   = 1'b0;
        #1;
        check_eq1(in_trap, 1'b0, "exc_mret_clears_in_trap");

        // -----------------------------------------------------------------
        // Test 2: Precise exception capture on trap_oob + priority + mret
        // -----------------------------------------------------------------
        exc_pc       = 32'h0000_0148;
        exc_oob_addr = 16'h01FF;
        exc_trap_oob = 1'b1;
        exc_irq_ack  = 1'b1; // lower priority than trap_oob
        @(posedge clk);
        exc_trap_oob = 1'b0;
        exc_irq_ack  = 1'b0;
        #1;
        check_eq1(trap_taken, 1'b1, "exc_oob_trap_taken");
        check_eq1(in_trap, 1'b1, "exc_oob_in_trap");
        check_eq32(mepc_out, 32'h0000_0148, "exc_oob_mepc");
        check_eq32(mcause_out, 32'h0000_0005, "exc_oob_mcause_priority");
        check_eq32(mtval_out, 32'h0000_01FF, "exc_oob_mtval");
        check_eq32(trap_pc, 32'h0000_0100, "exc_oob_trap_pc_mtvec");
        check_eq1(mstatus_out[3], 1'b0, "exc_oob_mie_cleared");
        check_eq1(mstatus_out[7], 1'b1, "exc_oob_mpie_saved");

        // mret recovery
        exc_mret = 1'b1;
        @(posedge clk);
        exc_mret = 1'b0;
        #1;
        check_eq1(trap_ret_valid, 1'b1, "exc_mret_valid");
        check_eq1(in_trap, 1'b0, "exc_mret_in_trap_0");
        check_eq32(trap_pc, 32'h0000_0148, "exc_mret_pc_restored");
        check_eq1(mstatus_out[3], 1'b1, "exc_mret_mie_restored");

        // -----------------------------------------------------------------
        // Test 3: AXI4-Lite Write with independent awready/wready stalls
        // -----------------------------------------------------------------
        bus_st_valid = 1'b1;
        bus_st_addr  = 16'h0012; // byte addr 0x0048
        bus_st_wdata = 32'hDEAD_BEEF;
        @(posedge clk);
        bus_st_valid = 1'b0;
        #1;
        check_eq1(awvalid, 1'b1, "axi_wr_awvalid_set");
        check_eq1(wvalid, 1'b1, "axi_wr_wvalid_set");
        check_eq32(awaddr, 32'h0000_0048, "axi_wr_awaddr_aligned");
        check_eq32(wdata, 32'hDEAD_BEEF, "axi_wr_wdata");

        // Backpressure: stall both for 2 cycles, then accept W first, AW 2 cycles later
        repeat (2) @(posedge clk);
        wready = 1'b1;
        @(posedge clk);
        wready = 1'b0;
        #1;
        check_eq1(wvalid, 1'b0, "axi_wr_wvalid_cleared");
        check_eq1(awvalid, 1'b1, "axi_wr_awvalid_held");
        repeat (2) @(posedge clk);
        awready = 1'b1;
        @(posedge clk);
        awready = 1'b0;
        #1;
        check_eq1(awvalid, 1'b0, "axi_wr_awvalid_cleared");
        check_eq1(bready, 1'b1, "axi_wr_bready_high");
        bvalid = 1'b1;
        bresp  = 2'b00;
        @(posedge clk);
        bvalid = 1'b0;
        #1;
        check_eq1(bus_st_ready, 1'b1, "axi_wr_done_ready");
        check_eq1(wr_err, 1'b0, "axi_wr_no_err");

        // -----------------------------------------------------------------
        // Test 4: AXI4-Lite Read with arready & rvalid stalls
        // -----------------------------------------------------------------
        bus_req_valid = 1'b1;
        bus_req_addr  = 16'h0020; // byte addr 0x0080
        bus_req_rd    = 5'd7;
        @(posedge clk);
        bus_req_valid = 1'b0;
        #1;
        check_eq1(arvalid, 1'b1, "axi_rd_arvalid_set");
        check_eq32(araddr, 32'h0000_0080, "axi_rd_araddr_aligned");
        check_eq1(bus_req_ready, 1'b0, "axi_rd_busy_backpressure");

        // Stall arready for 2 cycles
        repeat (2) @(posedge clk);
        arready = 1'b1;
        @(posedge clk);
        arready = 1'b0;
        #1;
        check_eq1(arvalid, 1'b0, "axi_rd_arvalid_cleared");
        check_eq1(rready, 1'b1, "axi_rd_rready_high");

        // Delay rvalid for 2 cycles
        repeat (2) @(posedge clk);
        rvalid = 1'b1;
        rdata  = 32'hCAFE_BABE;
        rresp  = 2'b00;
        @(posedge clk);
        rvalid = 1'b0;
        #1;
        check_eq1(bus_resp_valid, 1'b1, "axi_rd_resp_valid");
        check_eq32({27'd0, bus_resp_rd}, 32'd7, "axi_rd_resp_tag");
        check_eq32(bus_resp_w0, 32'hCAFE_BABE, "axi_rd_resp_data");
        check_eq1(rd_err, 1'b0, "axi_rd_no_err");

        // Check wrapper reset sanity
        check_eq1(w_trap_oob, 1'b0, "wrap_reset_trap_oob_0");
        check_eq1(w_dbg_halted, 1'b0, "wrap_reset_dbg_halted_0");

        if (errors == 0) begin
            $display("ALL TB_FMX_SYS_PERIPH CHECKS PASSED (0 errors)");
        end else begin
            $display("TB_FMX_SYS_PERIPH FAILED with %0d error(s)", errors);
        end
        $finish;
    end
endmodule
