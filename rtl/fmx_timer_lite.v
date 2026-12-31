// Lightweight Synthesizable AXI4-Lite 32-bit Cycle Timer for FMX-DF SoC
// Generates level-triggered timer_irq when enabled and mtime_lo >= mtimecmp_lo
// Register Map (byte offsets from base 0x4040):
//   0x00 MTIME_LO    (R/W: 32-bit free-running cycle counter)
//   0x04 MTIMECMP_LO (R/W: 32-bit compare threshold, reset 0xFFFF_FFFF)
//   0x08 CTRL        (R/W: [0]=en, [1]=irq_en, R-only [2]=irq_pending)
//   0x0C RESERVED    (R: 0)
// Synthesizable Verilog-2005 RTL

module fmx_timer_lite #(
    parameter [31:0] DEFAULT_MTIMECMP = 32'hFFFF_FFFF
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
    // Interrupt Output
    output wire        timer_irq
);
    localparam [1:0] REG_MTIME_LO    = 2'b00;
    localparam [1:0] REG_MTIMECMP_LO = 2'b01;
    localparam [1:0] REG_CTRL        = 2'b10;

    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // Unused protection/strobe tie-offs for clean linting
    wire _unused_ok = &{1'b0, s_axi_awprot, s_axi_arprot, s_axi_wstrb};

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

    reg [31:0] mtime_lo;
    reg [31:0] mtimecmp_lo;
    reg        ctrl_en;
    reg        ctrl_irq_en;

    wire irq_pending = ctrl_en && (mtime_lo >= mtimecmp_lo);
    assign timer_irq = irq_pending && ctrl_irq_en;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_hold_v    <= 1'b0;
            aw_hold_addr <= 2'b00;
            w_hold_v     <= 1'b0;
            w_hold_data  <= 32'd0;
            s_axi_bvalid <= 1'b0;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'd0;

            mtime_lo     <= 32'd0;
            mtimecmp_lo  <= DEFAULT_MTIMECMP;
            ctrl_en      <= 1'b0;
            ctrl_irq_en  <= 1'b0;
        end else begin
            // Free-running cycle counter when enabled
            if (ctrl_en) begin
                mtime_lo <= mtime_lo + 32'd1;
            end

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
                    REG_MTIME_LO:    mtime_lo    <= wr_data;
                    REG_MTIMECMP_LO: mtimecmp_lo <= wr_data;
                    REG_CTRL: begin
                        ctrl_en     <= wr_data[0];
                        ctrl_irq_en <= wr_data[1];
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
                    REG_MTIME_LO:    s_axi_rdata <= mtime_lo;
                    REG_MTIMECMP_LO: s_axi_rdata <= mtimecmp_lo;
                    REG_CTRL:        s_axi_rdata <= {29'd0, irq_pending, ctrl_irq_en, ctrl_en};
                    default:         s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
            end
        end
    end
endmodule
