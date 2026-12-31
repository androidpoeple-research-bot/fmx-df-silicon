// End-to-End Bootable FMX-DF SoC Top-Level (Issue #23 Stage 3 Prep)
// Integrates:
//   - fmx_nano             : Single-ISA FMX-DF core (arena bounds enforced)
//   - 4KB BootROM          : Synchronous 1024x32 ROM (external BOOT_HEX_FILE or built-in "FMX" + timer boot)
//   - 16KB Scratchpad SRAM : FPGA-portable single-cycle BRAM-inferred 4096x32 RAM
//   - MMIO Decode          : Word 0x0000..0x0FFF (byte 0x0000..0x3FFF) -> BRAM Scratchpad
//                            Word 0x1000..0x1FFF (byte 0x4000..0x7FFF) -> fmx_axi4_lite_bridge
//   - fmx_axi4_lite_bridge : 32-bit AXI4-Lite master bridge
//   - fmx_uart_lite        : Byte 0x4000..0x400F (word 0x1000..0x1003)
//   - fmx_timer_lite       : Byte 0x4040..0x404F (word 0x1010..0x1013)
//   - fmx_precise_exc      : Precise exception & CSR trap controller
//   - fmx_debug_tap        : Hardware debug / breakpoint / CSR command TAP
// Synthesizable Verilog-2005 RTL

module fmx_soc_boot_top #(
    parameter        BOOT_HEX_FILE = "",
    parameter        BAUD_DIV      = 4,
    parameter [15:0] ARENA_LIMIT   = 16'h2000
) (
    input  wire        clk,
    input  wire        rst_n,
    // External Interrupt Inputs (ORed with timer_irq[0] and uart_rx_irq[1])
    input  wire [7:0]  ext_irq_lines,
    input  wire [7:0]  irq_mask,
    // UART Serial Pins
    input  wire        uart_rx,
    output wire        uart_tx,
    // JTAG/DTM-Style Hardware Debug Pins
    input  wire        halt_req,
    input  wire        resume_req,
    input  wire        single_step,
    input  wire [15:0] bp0_addr,
    input  wire        bp0_en,
    input  wire [15:0] bp1_addr,
    input  wire        bp1_en,
    input  wire        dbg_cmd_valid,
    input  wire        dbg_cmd_write,
    input  wire [15:0] dbg_cmd_addr,
    input  wire [31:0] dbg_cmd_wdata,
    output wire [31:0] dbg_cmd_rdata,
    output wire        dbg_cmd_ready,
    output wire        dbg_halted,
    output wire        dbg_step_pulse,
    // Trap / Exception Status
    input  wire        mret,
    output wire        trap_taken,
    output wire [31:0] trap_pc,
    output wire        trap_ret_valid,
    output wire        exc_in_trap,
    output wire        trap_oob,
    output wire        timer_irq,
    output wire        uart_rx_irq,
    output wire        axi_rd_err,
    output wire        axi_wr_err,
    output wire [31:0] mstatus_out,
    output wire [31:0] mtvec_out,
    output wire [31:0] mepc_out,
    output wire [31:0] mcause_out,
    output wire [31:0] mtval_out,
    // GPIO / Status & Counters
    output wire [3:0]  status_leds,
    output wire [31:0] retired_cnt,
    output wire [31:0] cycle_cnt
);
    // =========================================================================
    // 1. 4KB Synchronous BootROM (1024 x 32-bit words)
    // =========================================================================
    localparam integer BOOT_WORDS = 1024;
    (* rom_style = "block" *) reg [31:0] boot_rom [0:BOOT_WORDS-1];
    integer bi;

    initial begin
        for (bi = 0; bi < BOOT_WORDS; bi = bi + 1) begin
            boot_rom[bi] = 32'h0000_0000; // NOP
        end
        if (BOOT_HEX_FILE != "") begin
            $readmemh(BOOT_HEX_FILE, boot_rom);
        end else begin
            // Default built-in FMX-DF ISA v1.1 BootROM program:
            //   r1 = 0x1000 (word addr of UART TX_DATA, byte 0x4000)
            //   r5 = 0x1010 (word addr of Timer MTIME_LO, byte 0x4040)
            //   Timer MTIMECMP_LO = 64, CTRL = 3 (en | irq_en)
            //   UART TX_DATA <- 'F' (0x46), 'M' (0x4D), 'X' (0x58)
            boot_rom[0]  = 32'h60FC0FA0; // ADDI  r1, r31, 4000
            boot_rom[1]  = 32'h60840060; // ADDI  r1, r1, 96
            boot_rom[2]  = 32'h62840010; // ADDI  r5, r1, 16
            boot_rom[3]  = 32'h637C0040; // ADDI  r6, r31, 64
            boot_rom[4]  = 32'h5014C001; // STORE r5, r6, 1
            boot_rom[5]  = 32'h63FC0003; // ADDI  r7, r31, 3
            boot_rom[6]  = 32'h5014E002; // STORE r5, r7, 2
            boot_rom[7]  = 32'h617C0046; // ADDI  r2, r31, 70  ('F')
            boot_rom[8]  = 32'h61FC004D; // ADDI  r3, r31, 77  ('M')
            boot_rom[9]  = 32'h627C0058; // ADDI  r4, r31, 88  ('X')
            boot_rom[10] = 32'h50044000; // STORE r1, r2, 0
            boot_rom[11] = 32'h50046000; // STORE r1, r3, 0
            boot_rom[12] = 32'h50048000; // STORE r1, r4, 0
            boot_rom[13] = 32'h00000000; // NOP
        end
    end

    // BootROM Sequential Fetcher feeding fmx_nano (1 instruction/cycle cleanly)
    reg  [9:0]  fetch_pc;
    reg         fetch_valid0;
    reg  [31:0] fetch_inst0;
    wire        core_fetch_ready;
    wire        core_halt;
    wire        fetch_en = core_fetch_ready && !core_halt && !trap_oob;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fetch_pc     <= 10'd0;
            fetch_valid0 <= 1'b0;
            fetch_inst0  <= 32'd0;
        end else if (fetch_en) begin
            fetch_inst0  <= boot_rom[fetch_pc];
            fetch_valid0 <= 1'b1;
            if (fetch_pc != 10'd1023) begin
                fetch_pc <= fetch_pc + 10'd1;
            end
        end else if (core_halt) begin
            fetch_valid0 <= 1'b0;
        end
    end

    // =========================================================================
    // 2. FMX-DF Nano Core
    // =========================================================================
    wire        irq_ack;
    wire [7:0]  irq_lines_mux = ext_irq_lines | {6'd0, uart_rx_irq, timer_irq};

    wire        core_bus_req_valid;
    wire        core_bus_req_ready;
    wire [15:0] core_bus_req_addr;
    wire [4:0]  core_bus_req_rd;
    wire        core_bus_resp_valid;
    wire [4:0]  core_bus_resp_rd;
    wire [31:0] core_bus_resp_rdata;

    wire        core_bus_st_valid;
    wire        core_bus_st_ready;
    wire [15:0] core_bus_st_addr;
    wire [31:0] core_bus_st_wdata;

    fmx_nano u_nano (
        .clk(clk),
        .rst_n(rst_n),
        .fetch_valid0(fetch_valid0 && !core_halt),
        .fetch_inst0(fetch_inst0),
        .fetch_valid1(1'b0),
        .fetch_inst1(32'd0),
        .fetch_ready(core_fetch_ready),
        .arena_limit(ARENA_LIMIT),
        .irq_lines(irq_lines_mux),
        .irq_mask(irq_mask),
        .irq_ack(irq_ack),
        .bus_req_valid(core_bus_req_valid),
        .bus_req_ready(core_bus_req_ready),
        .bus_req_addr(core_bus_req_addr),
        .bus_req_rd(core_bus_req_rd),
        .bus_resp_valid(core_bus_resp_valid),
        .bus_resp_rd(core_bus_resp_rd),
        .bus_resp_rdata(core_bus_resp_rdata),
        .bus_st_valid(core_bus_st_valid),
        .bus_st_ready(core_bus_st_ready),
        .bus_st_addr(core_bus_st_addr),
        .bus_st_wdata(core_bus_st_wdata),
        .trap_oob(trap_oob),
        .retired_cnt(retired_cnt),
        .cycle_cnt(cycle_cnt)
    );

    // =========================================================================
    // 3. 16KB FPGA-Portable BRAM-Inferred Scratchpad (4096 x 32-bit words)
    //    Word addresses 0x0000..0x0FFF <-> Byte addresses 0x0000..0x3FFF
    // =========================================================================
    (* ram_style = "block" *) reg [31:0] spad_mem [0:4095];

    wire ld_is_spad = (core_bus_req_addr[15:12] == 4'h0);
    wire st_is_spad = (core_bus_st_addr[15:12]  == 4'h0);

    reg        spad_resp_valid;
    reg [4:0]  spad_resp_rd;
    reg [31:0] spad_resp_rdata;

    wire axi_bus_req_ready;
    wire axi_bus_resp_valid;
    wire [4:0]  axi_bus_resp_rd;
    wire [31:0] axi_bus_resp_rdata;
    wire axi_bus_st_ready;

    wire spad_ld_fire = core_bus_req_valid && ld_is_spad && !axi_bus_resp_valid;
    wire spad_st_fire = core_bus_st_valid  && st_is_spad;

    // Synchronous single-cycle BRAM read/write template (Artix-7 / ECP5 / Gowin)
    always @(posedge clk) begin
        if (spad_st_fire) begin
            spad_mem[core_bus_st_addr[11:0]] <= core_bus_st_wdata;
        end
        if (spad_ld_fire) begin
            spad_resp_rdata <= spad_mem[core_bus_req_addr[11:0]];
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spad_resp_valid <= 1'b0;
            spad_resp_rd    <= 5'd0;
        end else begin
            spad_resp_valid <= spad_ld_fire;
            if (spad_ld_fire) begin
                spad_resp_rd <= core_bus_req_rd;
            end
        end
    end

    // Bus Decode / Response Mux
    assign core_bus_req_ready  = ld_is_spad ? !axi_bus_resp_valid : axi_bus_req_ready;
    assign core_bus_st_ready   = st_is_spad ? 1'b1                : axi_bus_st_ready;

    assign core_bus_resp_valid = axi_bus_resp_valid | spad_resp_valid;
    assign core_bus_resp_rd    = axi_bus_resp_valid ? axi_bus_resp_rd    : spad_resp_rd;
    assign core_bus_resp_rdata = axi_bus_resp_valid ? axi_bus_resp_rdata : spad_resp_rdata;

    wire axi_bus_req_valid = core_bus_req_valid && !ld_is_spad;
    wire axi_bus_st_valid  = core_bus_st_valid  && !st_is_spad;

    // =========================================================================
    // 4. AXI4-Lite Master Bridge (Word 0x1000+ -> Byte 0x4000+)
    // =========================================================================
    wire        m_axi_awvalid, m_axi_awready;
    wire [31:0] m_axi_awaddr;
    wire [2:0]  m_axi_awprot;
    wire        m_axi_wvalid, m_axi_wready;
    wire [31:0] m_axi_wdata;
    wire [3:0]  m_axi_wstrb;
    wire        m_axi_bvalid, m_axi_bready;
    wire [1:0]  m_axi_bresp;
    wire        m_axi_arvalid, m_axi_arready;
    wire [31:0] m_axi_araddr;
    wire [2:0]  m_axi_arprot;
    wire        m_axi_rvalid, m_axi_rready;
    wire [31:0] m_axi_rdata;
    wire [1:0]  m_axi_rresp;

    fmx_axi4_lite_bridge u_axi (
        .clk(clk),
        .rst_n(rst_n),
        .bus_req_valid(axi_bus_req_valid),
        .bus_req_ready(axi_bus_req_ready),
        .bus_req_addr(core_bus_req_addr),
        .bus_req_rd(core_bus_req_rd),
        .bus_resp_valid(axi_bus_resp_valid),
        .bus_resp_rd(axi_bus_resp_rd),
        .bus_resp_w0(axi_bus_resp_rdata),
        .bus_st_valid(axi_bus_st_valid),
        .bus_st_ready(axi_bus_st_ready),
        .bus_st_addr(core_bus_st_addr),
        .bus_st_wdata(core_bus_st_wdata),
        .awvalid(m_axi_awvalid),
        .awready(m_axi_awready),
        .awaddr(m_axi_awaddr),
        .awprot(m_axi_awprot),
        .wvalid(m_axi_wvalid),
        .wready(m_axi_wready),
        .wdata(m_axi_wdata),
        .wstrb(m_axi_wstrb),
        .bvalid(m_axi_bvalid),
        .bready(m_axi_bready),
        .bresp(m_axi_bresp),
        .arvalid(m_axi_arvalid),
        .arready(m_axi_arready),
        .araddr(m_axi_araddr),
        .arprot(m_axi_arprot),
        .rvalid(m_axi_rvalid),
        .rready(m_axi_rready),
        .rdata(m_axi_rdata),
        .rresp(m_axi_rresp),
        .rd_err(axi_rd_err),
        .wr_err(axi_wr_err)
    );

    // =========================================================================
    // 5. AXI4-Lite 1-to-2 Peripheral Interconnect
    //    0x4000..0x400F -> fmx_uart_lite
    //    0x4040..0x404F -> fmx_timer_lite
    // =========================================================================
    wire sel_uart_aw  = (m_axi_awaddr[15:4] == 12'h400);
    wire sel_timer_aw = (m_axi_awaddr[15:4] == 12'h404);
    wire sel_uart_ar  = (m_axi_araddr[15:4] == 12'h400);
    wire sel_timer_ar = (m_axi_araddr[15:4] == 12'h404);

    reg [1:0] wr_tgt_q;
    reg [1:0] rd_tgt_q;
    reg       unmap_bvalid;
    reg       unmap_rvalid;

    wire uart_awready, uart_wready, uart_bvalid, uart_arready, uart_rvalid;
    wire [1:0]  uart_bresp, uart_rresp;
    wire [31:0] uart_rdata;
    wire        uart_tx_busy;

    wire timer_awready, timer_wready, timer_bvalid, timer_arready, timer_rvalid;
    wire [1:0]  timer_bresp, timer_rresp;
    wire [31:0] timer_rdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_tgt_q     <= 2'd0;
            rd_tgt_q     <= 2'd0;
            unmap_bvalid <= 1'b0;
            unmap_rvalid <= 1'b0;
        end else begin
            if (m_axi_awvalid && m_axi_awready) begin
                if (sel_uart_aw)       wr_tgt_q <= 2'd1;
                else if (sel_timer_aw) wr_tgt_q <= 2'd2;
                else begin
                    wr_tgt_q     <= 2'd3;
                    unmap_bvalid <= 1'b1;
                end
            end else if (unmap_bvalid && m_axi_bready) begin
                unmap_bvalid <= 1'b0;
            end

            if (m_axi_arvalid && m_axi_arready) begin
                if (sel_uart_ar)       rd_tgt_q <= 2'd1;
                else if (sel_timer_ar) rd_tgt_q <= 2'd2;
                else begin
                    rd_tgt_q     <= 2'd3;
                    unmap_rvalid <= 1'b1;
                end
            end else if (unmap_rvalid && m_axi_rready) begin
                unmap_rvalid <= 1'b0;
            end
        end
    end

    assign m_axi_awready = sel_uart_aw  ? uart_awready  :
                           sel_timer_aw ? timer_awready : 1'b1;
    assign m_axi_wready  = (sel_uart_aw  || (wr_tgt_q == 2'd1)) ? uart_wready  :
                           (sel_timer_aw || (wr_tgt_q == 2'd2)) ? timer_wready : 1'b1;
    assign m_axi_bvalid  = uart_bvalid | timer_bvalid | unmap_bvalid;
    assign m_axi_bresp   = uart_bvalid  ? uart_bresp  :
                           timer_bvalid ? timer_bresp : 2'b10;

    assign m_axi_arready = sel_uart_ar  ? uart_arready  :
                           sel_timer_ar ? timer_arready : 1'b1;
    assign m_axi_rvalid  = uart_rvalid | timer_rvalid | unmap_rvalid;
    assign m_axi_rdata   = uart_rvalid  ? uart_rdata  :
                           timer_rvalid ? timer_rdata : 32'd0;
    assign m_axi_rresp   = uart_rvalid  ? uart_rresp  :
                           timer_rvalid ? timer_rresp : 2'b10;

    fmx_uart_lite #(
        .BAUD_DIV(BAUD_DIV)
    ) u_uart (
        .clk(clk),
        .rst_n(rst_n),
        .s_axi_awvalid(m_axi_awvalid && sel_uart_aw),
        .s_axi_awready(uart_awready),
        .s_axi_awaddr(m_axi_awaddr),
        .s_axi_awprot(m_axi_awprot),
        .s_axi_wvalid(m_axi_wvalid && (sel_uart_aw || (wr_tgt_q == 2'd1))),
        .s_axi_wready(uart_wready),
        .s_axi_wdata(m_axi_wdata),
        .s_axi_wstrb(m_axi_wstrb),
        .s_axi_bvalid(uart_bvalid),
        .s_axi_bready(m_axi_bready),
        .s_axi_bresp(uart_bresp),
        .s_axi_arvalid(m_axi_arvalid && sel_uart_ar),
        .s_axi_arready(uart_arready),
        .s_axi_araddr(m_axi_araddr),
        .s_axi_arprot(m_axi_arprot),
        .s_axi_rvalid(uart_rvalid),
        .s_axi_rready(m_axi_rready),
        .s_axi_rdata(uart_rdata),
        .s_axi_rresp(uart_rresp),
        .uart_rx(uart_rx),
        .uart_tx(uart_tx),
        .tx_busy(uart_tx_busy),
        .uart_rx_irq(uart_rx_irq)
    );

    fmx_timer_lite u_timer (
        .clk(clk),
        .rst_n(rst_n),
        .s_axi_awvalid(m_axi_awvalid && sel_timer_aw),
        .s_axi_awready(timer_awready),
        .s_axi_awaddr(m_axi_awaddr),
        .s_axi_awprot(m_axi_awprot),
        .s_axi_wvalid(m_axi_wvalid && (sel_timer_aw || (wr_tgt_q == 2'd2))),
        .s_axi_wready(timer_wready),
        .s_axi_wdata(m_axi_wdata),
        .s_axi_wstrb(m_axi_wstrb),
        .s_axi_bvalid(timer_bvalid),
        .s_axi_bready(m_axi_bready),
        .s_axi_bresp(timer_bresp),
        .s_axi_arvalid(m_axi_arvalid && sel_timer_ar),
        .s_axi_arready(timer_arready),
        .s_axi_araddr(m_axi_araddr),
        .s_axi_arprot(m_axi_arprot),
        .s_axi_rvalid(timer_rvalid),
        .s_axi_rready(m_axi_rready),
        .s_axi_rdata(timer_rdata),
        .s_axi_rresp(timer_rresp),
        .timer_irq(timer_irq)
    );

    // =========================================================================
    // 6. Hardware Debug TAP + Precise Exception / CSR Trap Controller
    // =========================================================================
    wire        bp_hit;
    wire [1:0]  bp_hit_id;
    wire [15:0] bp_hit_addr;
    wire        csr_req_valid;
    wire        csr_req_write;
    wire [11:0] csr_req_addr;
    wire [31:0] csr_req_wdata;
    wire [31:0] csr_req_rdata;
    wire        csr_req_ready;

    wire        probe_valid = core_bus_req_valid || core_bus_st_valid || fetch_valid0;
    wire [15:0] probe_addr  = core_bus_req_valid ? core_bus_req_addr :
                              core_bus_st_valid  ? core_bus_st_addr  : {6'd0, fetch_pc};
    wire [15:0] oob_addr    = core_bus_st_valid  ? core_bus_st_addr  : core_bus_req_addr;

    fmx_debug_tap u_dbg (
        .clk(clk),
        .rst_n(rst_n),
        .halt_req(halt_req),
        .resume_req(resume_req),
        .single_step(single_step),
        .bp0_addr(bp0_addr),
        .bp0_en(bp0_en),
        .bp1_addr(bp1_addr),
        .bp1_en(bp1_en),
        .probe_valid(probe_valid),
        .probe_addr(probe_addr),
        .dbg_cmd_valid(dbg_cmd_valid),
        .dbg_cmd_write(dbg_cmd_write),
        .dbg_cmd_addr(dbg_cmd_addr),
        .dbg_cmd_wdata(dbg_cmd_wdata),
        .dbg_cmd_rdata(dbg_cmd_rdata),
        .dbg_cmd_ready(dbg_cmd_ready),
        .csr_req_valid(csr_req_valid),
        .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr),
        .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata),
        .csr_req_ready(csr_req_ready),
        .halted(dbg_halted),
        .core_halt(core_halt),
        .step_pulse(dbg_step_pulse),
        .bp_hit(bp_hit),
        .bp_hit_id(bp_hit_id),
        .bp_hit_addr(bp_hit_addr)
    );

    fmx_precise_exc u_exc (
        .clk(clk),
        .rst_n(rst_n),
        .trap_oob(trap_oob),
        .oob_addr(oob_addr),
        .bp_hit(bp_hit),
        .bp_addr(bp_hit_addr),
        .irq_ack(irq_ack),
        .exc_pc({22'd0, fetch_pc}),
        .core_cycle_cnt(cycle_cnt),
        .core_retired_cnt(retired_cnt),
        .mret(mret),
        .csr_req_valid(csr_req_valid),
        .csr_req_write(csr_req_write),
        .csr_req_addr(csr_req_addr),
        .csr_req_wdata(csr_req_wdata),
        .csr_req_rdata(csr_req_rdata),
        .csr_req_ready(csr_req_ready),
        .trap_taken(trap_taken),
        .trap_pc(trap_pc),
        .trap_ret_valid(trap_ret_valid),
        .in_trap(exc_in_trap),
        .mstatus_out(mstatus_out),
        .mtvec_out(mtvec_out),
        .mepc_out(mepc_out),
        .mcause_out(mcause_out),
        .mtval_out(mtval_out)
    );

    // Status LEDs: [3]=trap_oob, [2]=dbg_halted, [1]=timer_irq, [0]=uart_tx_busy
    assign status_leds = {trap_oob, dbg_halted, timer_irq, uart_tx_busy};
endmodule
