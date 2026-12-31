// Lightweight Synthesizable AXI4-Lite UART Peripheral for FMX-DF SoC
// 8N1 Serial TX + RX with 4-byte TX FIFO, 2-FF RX synchronizer, and programmable BAUD_DIV
// Register Map (byte offsets from base 0x4000):
//   0x00 TX_DATA  (W: enqueue byte[7:0], R: last written byte)
//   0x04 RX_DATA  (R: received byte[7:0], clears rx_valid & rx_overrun)
//   0x08 STATUS   (R: {28'd0, tx_full, rx_overrun, rx_valid, tx_busy})
//   0x0C BAUD_DIV (R/W: clock cycles per serial bit; clamped to >= 1 in use)
// Synthesizable Verilog-2005 RTL

module fmx_uart_lite #(
    parameter BAUD_DIV = 4
) (
    input  wire        clk,
    input  wire        rst_n,
    // AXI4-Lite Slave Interface
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    output wire [1:0]  s_axi_bresp,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    input  wire [31:0] s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    // Serial Pins
    input  wire        uart_rx,
    output reg         uart_tx,
    // Status / Interrupt
    output wire        tx_busy,
    output wire        uart_rx_irq
);
    // Register offsets (word-aligned addr[3:2])
    localparam [1:0] REG_TX_DATA  = 2'b00;
    localparam [1:0] REG_RX_DATA  = 2'b01;
    localparam [1:0] REG_STATUS   = 2'b10;
    localparam [1:0] REG_BAUD_DIV = 2'b11;

    // AXI4-Lite response constants (OKAY)
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // Unused protection/strobe tie-offs for clean linting
    wire _unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, s_axi_wstrb};

    // AXI write latching (accept AW and W independently)
    reg        aw_hold_v;
    reg [1:0]  aw_hold_addr;
    reg        w_hold_v;
    reg [31:0] w_hold_data;

    assign s_axi_awready = !aw_hold_v && !s_axi_bvalid;
    assign s_axi_wready  = !w_hold_v  && !s_axi_bvalid;
    assign s_axi_arready = !s_axi_rvalid;

    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;
    wire ar_fire = s_axi_arvalid && s_axi_arready;

    wire        wr_do   = (aw_hold_v || aw_fire) && (w_hold_v || w_fire) && !s_axi_bvalid;
    wire [1:0]  wr_addr = aw_hold_v ? aw_hold_addr : s_axi_awaddr[3:2];
    wire [31:0] wr_data = w_hold_v  ? w_hold_data  : s_axi_wdata;

    // Programmable baud divisor
    reg  [31:0] baud_div_reg;
    wire [31:0] eff_div = (baud_div_reg == 32'd0) ? 32'd1 : baud_div_reg;

    // 4-byte synchronous TX FIFO
    reg [7:0] tx_fifo [0:3];
    reg [1:0] tx_wr_ptr;
    reg [1:0] tx_rd_ptr;
    reg [2:0] tx_count;
    reg [7:0] tx_last_byte;

    wire tx_fifo_empty = (tx_count == 3'd0);
    wire tx_fifo_full  = (tx_count == 3'd4);
    wire tx_push       = wr_do && (wr_addr == REG_TX_DATA) && !tx_fifo_full;

    // TX 8N1 State Machine
    localparam [1:0] TX_IDLE  = 2'd0;
    localparam [1:0] TX_START = 2'd1;
    localparam [1:0] TX_DATA  = 2'd2;
    localparam [1:0] TX_STOP  = 2'd3;

    reg [1:0]  tx_state;
    reg [31:0] tx_baud_cnt;
    reg [2:0]  tx_bit_idx;
    reg [7:0]  tx_shift;

    wire tx_pop = (tx_state == TX_IDLE) && !tx_fifo_empty;
    assign tx_busy = (tx_state != TX_IDLE) || !tx_fifo_empty;

    // RX 2-FF Synchronizer & 8N1 State Machine
    reg rx_sync1;
    reg rx_sync2;

    localparam [1:0] RX_IDLE  = 2'd0;
    localparam [1:0] RX_START = 2'd1;
    localparam [1:0] RX_DATA  = 2'd2;
    localparam [1:0] RX_STOP  = 2'd3;

    reg [1:0]  rx_state;
    reg [31:0] rx_baud_cnt;
    reg [2:0]  rx_bit_idx;
    reg [7:0]  rx_shift;
    reg [7:0]  rx_data_reg;
    reg        rx_valid;
    reg        rx_overrun;

    assign uart_rx_irq = rx_valid;

    wire [31:0] half_div = (eff_div > 32'd1) ? (eff_div >> 1) : 32'd1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_hold_v    <= 1'b0;
            aw_hold_addr <= 2'b00;
            w_hold_v     <= 1'b0;
            w_hold_data  <= 32'd0;
            s_axi_bvalid <= 1'b0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;

            baud_div_reg <= BAUD_DIV;

            tx_fifo[0]   <= 8'd0;
            tx_fifo[1]   <= 8'd0;
            tx_fifo[2]   <= 8'd0;
            tx_fifo[3]   <= 8'd0;
            tx_wr_ptr    <= 2'd0;
            tx_rd_ptr    <= 2'd0;
            tx_count     <= 3'd0;
            tx_last_byte <= 8'd0;

            tx_state     <= TX_IDLE;
            tx_baud_cnt  <= 32'd0;
            tx_bit_idx   <= 3'd0;
            tx_shift     <= 8'd0;
            uart_tx      <= 1'b1;

            rx_sync1     <= 1'b1;
            rx_sync2     <= 1'b1;
            rx_state     <= RX_IDLE;
            rx_baud_cnt  <= 32'd0;
            rx_bit_idx   <= 3'd0;
            rx_shift     <= 8'd0;
            rx_data_reg  <= 8'd0;
            rx_valid     <= 1'b0;
            rx_overrun   <= 1'b0;
        end else begin
            // 2-FF RX synchronizer
            rx_sync1 <= uart_rx;
            rx_sync2 <= rx_sync1;

            // AXI4-Lite Write Channel
            if (aw_fire) begin
                aw_hold_v    <= 1'b1;
                aw_hold_addr <= s_axi_awaddr[3:2];
            end
            if (w_fire) begin
                w_hold_v    <= 1'b1;
                w_hold_data <= s_axi_wdata;
            end
            if (wr_do) begin
                aw_hold_v    <= 1'b0;
                w_hold_v     <= 1'b0;
                s_axi_bvalid <= 1'b1;
                case (wr_addr)
                    REG_TX_DATA: begin
                        tx_last_byte <= wr_data[7:0];
                    end
                    REG_BAUD_DIV: begin
                        baud_div_reg <= wr_data;
                    end
                    default: begin end
                endcase
            end else if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end

            // AXI4-Lite Read Channel
            if (ar_fire) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr[3:2])
                    REG_TX_DATA:  s_axi_rdata <= {24'd0, tx_last_byte};
                    REG_RX_DATA: begin
                        s_axi_rdata <= {24'd0, rx_data_reg};
                        rx_valid    <= 1'b0;
                        rx_overrun  <= 1'b0;
                    end
                    REG_STATUS:   s_axi_rdata <= {28'd0, tx_fifo_full, rx_overrun, rx_valid, tx_busy};
                    REG_BAUD_DIV: s_axi_rdata <= baud_div_reg;
                    default:      s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end

            // TX FIFO pointer & count updates
            if (tx_push) begin
                tx_fifo[tx_wr_ptr] <= wr_data[7:0];
                tx_wr_ptr          <= tx_wr_ptr + 2'd1;
            end
            if (tx_pop) begin
                tx_rd_ptr <= tx_rd_ptr + 2'd1;
            end
            case ({tx_push, tx_pop})
                2'b10: tx_count <= tx_count + 3'd1;
                2'b01: tx_count <= tx_count - 3'd1;
                default: begin end
            endcase

            // TX 8N1 Serializer FSM
            case (tx_state)
                TX_IDLE: begin
                    uart_tx     <= 1'b1;
                    tx_baud_cnt <= 32'd0;
                    tx_bit_idx  <= 3'd0;
                    if (tx_pop) begin
                        tx_shift <= tx_fifo[tx_rd_ptr];
                        tx_state <= TX_START;
                        uart_tx  <= 1'b0;
                    end
                end
                TX_START: begin
                    uart_tx <= 1'b0;
                    if (tx_baud_cnt == (eff_div - 32'd1)) begin
                        tx_baud_cnt <= 32'd0;
                        tx_bit_idx  <= 3'd0;
                        tx_state    <= TX_DATA;
                        uart_tx     <= tx_shift[0];
                    end else begin
                        tx_baud_cnt <= tx_baud_cnt + 32'd1;
                    end
                end
                TX_DATA: begin
                    uart_tx <= tx_shift[tx_bit_idx];
                    if (tx_baud_cnt == (eff_div - 32'd1)) begin
                        tx_baud_cnt <= 32'd0;
                        if (tx_bit_idx == 3'd7) begin
                            tx_state <= TX_STOP;
                            uart_tx  <= 1'b1;
                        end else begin
                            tx_bit_idx <= tx_bit_idx + 3'd1;
                            uart_tx    <= tx_shift[tx_bit_idx + 3'd1];
                        end
                    end else begin
                        tx_baud_cnt <= tx_baud_cnt + 32'd1;
                    end
                end
                TX_STOP: begin
                    uart_tx <= 1'b1;
                    if (tx_baud_cnt == (eff_div - 32'd1)) begin
                        tx_baud_cnt <= 32'd0;
                        tx_state    <= TX_IDLE;
                    end else begin
                        tx_baud_cnt <= tx_baud_cnt + 32'd1;
                    end
                end
                default: begin
                    tx_state <= TX_IDLE;
                    uart_tx  <= 1'b1;
                end
            endcase

            // RX 8N1 Deserializer FSM
            case (rx_state)
                RX_IDLE: begin
                    rx_baud_cnt <= 32'd0;
                    rx_bit_idx  <= 3'd0;
                    if (!rx_sync2) begin
                        rx_state <= RX_START;
                    end
                end
                RX_START: begin
                    if (rx_baud_cnt == (half_div - 32'd1)) begin
                        rx_baud_cnt <= 32'd0;
                        if (!rx_sync2) begin
                            rx_state <= RX_DATA;
                        end else begin
                            rx_state <= RX_IDLE;
                        end
                    end else begin
                        rx_baud_cnt <= rx_baud_cnt + 32'd1;
                    end
                end
                RX_DATA: begin
                    if (rx_baud_cnt == (eff_div - 32'd1)) begin
                        rx_baud_cnt          <= 32'd0;
                        rx_shift[rx_bit_idx] <= rx_sync2;
                        if (rx_bit_idx == 3'd7) begin
                            rx_state <= RX_STOP;
                        end else begin
                            rx_bit_idx <= rx_bit_idx + 3'd1;
                        end
                    end else begin
                        rx_baud_cnt <= rx_baud_cnt + 32'd1;
                    end
                end
                RX_STOP: begin
                    if (rx_baud_cnt == (eff_div - 32'd1)) begin
                        rx_baud_cnt <= 32'd0;
                        rx_state    <= RX_IDLE;
                        if (rx_sync2) begin
                            if (rx_valid) begin
                                rx_overrun <= 1'b1;
                            end
                            rx_data_reg <= rx_shift;
                            rx_valid    <= 1'b1;
                        end
                    end else begin
                        rx_baud_cnt <= rx_baud_cnt + 32'd1;
                    end
                end
                default: begin
                    rx_state <= RX_IDLE;
                end
            endcase
        end
    end
endmodule
