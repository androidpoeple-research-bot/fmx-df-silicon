`timescale 1ns/1ps
// Self-checking Verilog-2005 Boot Testbench for fmx_soc_boot_top
// Compatible with both Icarus Verilog and Verilator.
// Verifies:
//   1. Built-in BootROM executes cleanly on fmx_nano with zero arena trap_oob
//   2. 8N1 UART TX bit stream decodes to exact ASCII string "FMX"
//   3. fmx_timer_lite asserts timer_irq after mtime >= mtimecmp
//   4. fmx_debug_tap CSR read of mtvec (0x0305) returns reset vector 0x0000_0100

module tb_fmx_soc_boot;
    localparam integer BAUD_DIV = 4;

    reg         clk;
    reg         rst_n;
    reg  [7:0]  ext_irq_lines;
    reg  [7:0]  irq_mask;
    reg         uart_rx;
    wire        uart_tx;
    reg         halt_req;
    reg         resume_req;
    reg         single_step;
    reg  [15:0] bp0_addr;
    reg         bp0_en;
    reg  [15:0] bp1_addr;
    reg         bp1_en;
    reg         dbg_cmd_valid;
    reg         dbg_cmd_write;
    reg  [15:0] dbg_cmd_addr;
    reg  [31:0] dbg_cmd_wdata;
    wire [31:0] dbg_cmd_rdata;
    wire        dbg_cmd_ready;
    wire        dbg_halted;
    wire        dbg_step_pulse;
    reg         mret;
    wire        trap_taken;
    wire [31:0] trap_pc;
    wire        trap_ret_valid;
    wire        exc_in_trap;
    wire        trap_oob;
    wire        timer_irq;
    wire        uart_rx_irq;
    wire        axi_rd_err;
    wire        axi_wr_err;
    wire [31:0] mstatus_out;
    wire [31:0] mtvec_out;
    wire [31:0] mepc_out;
    wire [31:0] mcause_out;
    wire [31:0] mtval_out;
    wire [3:0]  status_leds;
    wire [31:0] retired_cnt;
    wire [31:0] cycle_cnt;

    integer errors;
    integer cyc;
    reg     timer_irq_seen;
    reg     trap_oob_seen;

    // 8N1 UART TX monitor state
    integer rx_mon_state;
    integer rx_mon_cnt;
    integer rx_mon_bit;
    reg [7:0] rx_mon_byte;
    reg [7:0] captured_bytes [0:7];
    integer   captured_cnt;

    // Clock generation (100 MHz nominal, 10ns period)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    fmx_soc_boot_top #(
        .BOOT_HEX_FILE(""),
        .BAUD_DIV(BAUD_DIV),
        .ARENA_LIMIT(16'h2000)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .ext_irq_lines(ext_irq_lines),
        .irq_mask(irq_mask),
        .uart_rx(uart_rx),
        .uart_tx(uart_tx),
        .halt_req(halt_req),
        .resume_req(resume_req),
        .single_step(single_step),
        .bp0_addr(bp0_addr),
        .bp0_en(bp0_en),
        .bp1_addr(bp1_addr),
        .bp1_en(bp1_en),
        .dbg_cmd_valid(dbg_cmd_valid),
        .dbg_cmd_write(dbg_cmd_write),
        .dbg_cmd_addr(dbg_cmd_addr),
        .dbg_cmd_wdata(dbg_cmd_wdata),
        .dbg_cmd_rdata(dbg_cmd_rdata),
        .dbg_cmd_ready(dbg_cmd_ready),
        .dbg_halted(dbg_halted),
        .dbg_step_pulse(dbg_step_pulse),
        .mret(mret),
        .trap_taken(trap_taken),
        .trap_pc(trap_pc),
        .trap_ret_valid(trap_ret_valid),
        .exc_in_trap(exc_in_trap),
        .trap_oob(trap_oob),
        .timer_irq(timer_irq),
        .uart_rx_irq(uart_rx_irq),
        .axi_rd_err(axi_rd_err),
        .axi_wr_err(axi_wr_err),
        .mstatus_out(mstatus_out),
        .mtvec_out(mtvec_out),
        .mepc_out(mepc_out),
        .mcause_out(mcause_out),
        .mtval_out(mtval_out),
        .status_leds(status_leds),
        .retired_cnt(retired_cnt),
        .cycle_cnt(cycle_cnt)
    );

    // 8N1 UART TX bit-stream decoder running synchronously on clk
    always @(posedge clk) begin
        if (!rst_n) begin
            rx_mon_state <= 0;
            rx_mon_cnt   <= 0;
            rx_mon_bit   <= 0;
            rx_mon_byte  <= 8'd0;
            captured_cnt <= 0;
            timer_irq_seen <= 1'b0;
            trap_oob_seen  <= 1'b0;
        end else begin
            if (timer_irq) timer_irq_seen <= 1'b1;
            if (trap_oob)  trap_oob_seen  <= 1'b1;

            case (rx_mon_state)
                0: begin // IDLE: wait for start bit (uart_tx == 0)
                    rx_mon_cnt <= 0;
                    rx_mon_bit <= 0;
                    if (uart_tx === 1'b0) begin
                        rx_mon_state <= 1;
                    end
                end
                1: begin // START: sample at middle of start bit
                    if (rx_mon_cnt == (BAUD_DIV / 2) - 1) begin
                        rx_mon_cnt <= 0;
                        if (uart_tx === 1'b0) begin
                            rx_mon_state <= 2;
                        end else begin
                            rx_mon_state <= 0;
                        end
                    end else begin
                        rx_mon_cnt <= rx_mon_cnt + 1;
                    end
                end
                2: begin // DATA: sample 8 bits LSB-first
                    if (rx_mon_cnt == BAUD_DIV - 1) begin
                        rx_mon_cnt <= 0;
                        rx_mon_byte[rx_mon_bit] <= uart_tx;
                        if (rx_mon_bit == 7) begin
                            rx_mon_state <= 3;
                        end else begin
                            rx_mon_bit <= rx_mon_bit + 1;
                        end
                    end else begin
                        rx_mon_cnt <= rx_mon_cnt + 1;
                    end
                end
                3: begin // STOP: verify stop bit == 1 and record byte
                    if (rx_mon_cnt == BAUD_DIV - 1) begin
                        rx_mon_cnt   <= 0;
                        rx_mon_state <= 0;
                        if (uart_tx === 1'b1 && captured_cnt < 8) begin
                            captured_bytes[captured_cnt] <= rx_mon_byte;
                            $display("[UART] Captured byte[%0d] = 0x%02h ('%c')",
                                     captured_cnt, rx_mon_byte, rx_mon_byte);
                            captured_cnt <= captured_cnt + 1;
                        end
                    end else begin
                        rx_mon_cnt <= rx_mon_cnt + 1;
                    end
                end
                default: begin
                    rx_mon_state <= 0;
                end
            endcase
        end
    end

    initial begin
        errors        = 0;
        rst_n         = 1'b0;
        ext_irq_lines = 8'd0;
        irq_mask      = 8'h03; // Enable timer_irq[0] & uart_rx_irq[1]
        uart_rx       = 1'b1;
        halt_req      = 1'b0;
        resume_req    = 1'b0;
        single_step   = 1'b0;
        bp0_addr      = 16'd0;
        bp0_en        = 1'b0;
        bp1_addr      = 16'd0;
        bp1_en        = 1'b0;
        dbg_cmd_valid = 1'b0;
        dbg_cmd_write = 1'b0;
        dbg_cmd_addr  = 16'd0;
        dbg_cmd_wdata = 32'd0;
        mret          = 1'b0;

        // Hold reset for 5 cycles
        repeat (5) @(posedge clk);
        rst_n = 1'b1;

        // Run enough cycles for BootROM UART "FMX" (3 * 10 * BAUD_DIV) + timer_irq
        for (cyc = 0; cyc < 400; cyc = cyc + 1) begin
            @(posedge clk);
        end

        // Check 1: UART transmitted "FMX"
        if (captured_cnt < 3) begin
            $display("[FAIL] UART captured %0d bytes, expected >= 3 ('FMX')", captured_cnt);
            errors = errors + 1;
        end else if (captured_bytes[0] !== 8'h46 ||
                     captured_bytes[1] !== 8'h4D ||
                     captured_bytes[2] !== 8'h58) begin
            $display("[FAIL] UART string mismatch: got 0x%02h 0x%02h 0x%02h, expected 46 4D 58",
                     captured_bytes[0], captured_bytes[1], captured_bytes[2]);
            errors = errors + 1;
        end else begin
            $display("[PASS] UART transmitted 'FMX'");
        end

        // Check 2: timer_irq fired
        if (!timer_irq_seen) begin
            $display("[FAIL] timer_irq did not assert within 400 cycles");
            errors = errors + 1;
        end else begin
            $display("[PASS] timer_irq asserted");
        end

        // Check 3: no unexpected arena out-of-bounds trap or AXI bus error
        if (trap_oob_seen || axi_rd_err || axi_wr_err) begin
            $display("[FAIL] Unexpected fault: trap_oob=%b axi_rd_err=%b axi_wr_err=%b",
                     trap_oob_seen, axi_rd_err, axi_wr_err);
            errors = errors + 1;
        end else begin
            $display("[PASS] No arena trap_oob or AXI error");
        end

        // Check 4: fmx_debug_tap CSR read of mtvec (0x0305)
        @(posedge clk);
        dbg_cmd_valid = 1'b1;
        dbg_cmd_write = 1'b0;
        dbg_cmd_addr  = 16'h0305;
        @(posedge clk);
        dbg_cmd_valid = 1'b0;
        begin : wait_dbg
            integer t;
            for (t = 0; t < 10; t = t + 1) begin
                if (dbg_cmd_ready) t = 10;
                else @(posedge clk);
            end
        end
        if (dbg_cmd_rdata !== 32'h0000_0100) begin
            $display("[FAIL] Debug CSR mtvec read: got 0x%08h, expected 0x00000100", dbg_cmd_rdata);
            errors = errors + 1;
        end else begin
            $display("[PASS] Debug CSR mtvec read: 0x%08h", dbg_cmd_rdata);
        end

        if (errors == 0) begin
            $display("PASS: tb_fmx_soc_boot completed with 0 errors");
            $finish;
        end else begin
            $display("FAIL: tb_fmx_soc_boot completed with %0d errors", errors);
            $fatal(1, "tb_fmx_soc_boot failed");
        end
    end
endmodule
