// Protocol-Compliant 32-bit AXI4-Lite Master Bridge for FMX-DF Processor Family
// Translates FMX-DF load (bus_req_*/bus_resp_*) and store (bus_st_*) ports
// into standard AXI4-Lite channels with full independent channel backpressure.
// Word addresses (16-bit) are converted to 32-bit byte-aligned AXI addresses.
// Synthesizable Verilog-2005 RTL

module fmx_axi4_lite_bridge (
    input  wire        clk,
    input  wire        rst_n,
    // FMX-DF Load Request / Response Interface
    input  wire        bus_req_valid,
    output wire        bus_req_ready,
    input  wire [15:0] bus_req_addr,
    input  wire [4:0]  bus_req_rd,
    output reg         bus_resp_valid,
    output reg  [4:0]  bus_resp_rd,
    output reg  [31:0] bus_resp_w0,
    // FMX-DF Store Interface
    input  wire        bus_st_valid,
    output wire        bus_st_ready,
    input  wire [15:0] bus_st_addr,
    input  wire [31:0] bus_st_wdata,
    // AXI4-Lite Write Address Channel
    output reg         awvalid,
    input  wire        awready,
    output reg  [31:0] awaddr,
    output wire [2:0]  awprot,
    // AXI4-Lite Write Data Channel
    output reg         wvalid,
    input  wire        wready,
    output reg  [31:0] wdata,
    output wire [3:0]  wstrb,
    // AXI4-Lite Write Response Channel
    input  wire        bvalid,
    output reg         bready,
    input  wire [1:0]  bresp,
    // AXI4-Lite Read Address Channel
    output reg         arvalid,
    input  wire        arready,
    output reg  [31:0] araddr,
    output wire [2:0]  arprot,
    // AXI4-Lite Read Data Channel
    input  wire        rvalid,
    output reg         rready,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    // Sticky Error Status Flags
    output reg         rd_err,
    output reg         wr_err
);
    // Read FSM States
    localparam [1:0] RD_IDLE = 2'd0;
    localparam [1:0] RD_AR   = 2'd1;
    localparam [1:0] RD_R    = 2'd2;

    // Write FSM States
    localparam [1:0] WR_IDLE  = 2'd0;
    localparam [1:0] WR_ISSUE = 2'd1;
    localparam [1:0] WR_B     = 2'd2;

    reg [1:0] rd_state;
    reg [4:0] rd_tag_q;

    reg [1:0] wr_state;
    reg       aw_done;
    reg       w_done;

    // Constant AXI4-Lite sideband signals
    assign awprot = 3'b000;
    assign arprot = 3'b000;
    assign wstrb  = 4'b1111;

    assign bus_req_ready = (rd_state == RD_IDLE);
    assign bus_st_ready  = (wr_state == WR_IDLE);

    // Read Channel FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_state       <= RD_IDLE;
            rd_tag_q       <= 5'd0;
            arvalid        <= 1'b0;
            araddr         <= 32'd0;
            rready         <= 1'b0;
            bus_resp_valid <= 1'b0;
            bus_resp_rd    <= 5'd0;
            bus_resp_w0    <= 32'd0;
            rd_err         <= 1'b0;
        end else begin
            bus_resp_valid <= 1'b0;
            case (rd_state)
                RD_IDLE: begin
                    arvalid <= 1'b0;
                    rready  <= 1'b0;
                    if (bus_req_valid) begin
                        arvalid  <= 1'b1;
                        araddr   <= {14'd0, bus_req_addr, 2'b00};
                        rd_tag_q <= bus_req_rd;
                        rd_state <= RD_AR;
                    end
                end
                RD_AR: begin
                    if (arready) begin
                        arvalid  <= 1'b0;
                        rready   <= 1'b1;
                        rd_state <= RD_R;
                    end
                end
                RD_R: begin
                    if (rvalid) begin
                        rready         <= 1'b0;
                        bus_resp_valid <= 1'b1;
                        bus_resp_rd    <= rd_tag_q;
                        bus_resp_w0    <= rdata;
                        if (rresp != 2'b00) rd_err <= 1'b1;
                        rd_state       <= RD_IDLE;
                    end
                end
                default: begin
                    rd_state <= RD_IDLE;
                end
            endcase
        end
    end

    // Write Channel FSM (independent AW and W acceptance)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_state <= WR_IDLE;
            aw_done  <= 1'b0;
            w_done   <= 1'b0;
            awvalid  <= 1'b0;
            awaddr   <= 32'd0;
            wvalid   <= 1'b0;
            wdata    <= 32'd0;
            bready   <= 1'b0;
            wr_err   <= 1'b0;
        end else begin
            case (wr_state)
                WR_IDLE: begin
                    awvalid <= 1'b0;
                    wvalid  <= 1'b0;
                    bready  <= 1'b0;
                    aw_done <= 1'b0;
                    w_done  <= 1'b0;
                    if (bus_st_valid) begin
                        awvalid  <= 1'b1;
                        awaddr   <= {14'd0, bus_st_addr, 2'b00};
                        wvalid   <= 1'b1;
                        wdata    <= bus_st_wdata;
                        wr_state <= WR_ISSUE;
                    end
                end
                WR_ISSUE: begin
                    if (awvalid && awready) begin
                        awvalid <= 1'b0;
                        aw_done <= 1'b1;
                    end
                    if (wvalid && wready) begin
                        wvalid <= 1'b0;
                        w_done <= 1'b1;
                    end
                    if ((aw_done || (awvalid && awready)) &&
                        (w_done  || (wvalid  && wready))) begin
                        bready   <= 1'b1;
                        wr_state <= WR_B;
                    end
                end
                WR_B: begin
                    if (bvalid) begin
                        bready   <= 1'b0;
                        if (bresp != 2'b00) wr_err <= 1'b1;
                        wr_state <= WR_IDLE;
                    end
                end
                default: begin
                    wr_state <= WR_IDLE;
                end
            endcase
        end
    end
endmodule
