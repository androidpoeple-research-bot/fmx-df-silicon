// FMX-DF Silicon: Conflict-Free 16 KB Dual-Bank Scratchpad + Async DMA Ping-Pong Arbiter
// Strict Verilog-2005, zero latches, 1-cycle synchronous SRAM latency.
//
// Instantiates two 8 KB fmx_sram_1rw_2048x32 banks (Bank 0 & Bank 1, total 16 KB).
//   - Active compute bank (active_bank) is dedicated exclusively to the CPU port
//     with hardware Arena bounds checking (arena_limit, trap_oob).
//   - Inactive shadow bank (~active_bank) is dedicated exclusively to the DMA
//     refill/writeback port with ZERO port contention against CPU compute.
//   - Atomic bank_swap handshake flips active_bank on the posedge when !dma_busy
//     and !trap_oob. In-flight reads sampled on the swap edge return data from
//     the pre-swap bank via registered response bank tracking (cpu_resp_bank /
//     dma_resp_bank), yielding zero-bubble bank switching.

`timescale 1ns/1ps

module fmx_dual_bank_spad (
    input  wire        clk,
    input  wire        rst_n,

    // Arena Bounds CSR (word granularity, matches fmx_df_family)
    input  wire [15:0] arena_limit,

    // CPU Compute Port (always routed to active_bank)
    input  wire        cpu_req_valid,
    input  wire        cpu_req_we,
    input  wire [3:0]  cpu_req_wmask,
    input  wire [15:0] cpu_req_addr,
    input  wire [31:0] cpu_req_wdata,
    output wire        cpu_req_ready,
    output reg         cpu_resp_valid,
    output wire [31:0] cpu_resp_rdata,

    // DMA Refill / Writeback Port (always routed to shadow bank ~active_bank)
    input  wire        dma_req_valid,
    input  wire        dma_req_we,
    input  wire [3:0]  dma_req_wmask,
    input  wire [10:0] dma_req_addr,
    input  wire [31:0] dma_req_wdata,
    output wire        dma_req_ready,
    output reg         dma_resp_valid,
    output wire [31:0] dma_resp_rdata,
    input  wire        dma_busy,
    input  wire        dma_done,

    // Atomic Ping-Pong Swap Handshake
    input  wire        bank_swap,
    output reg         swap_ack,
    output reg         active_bank,
    output reg         shadow_ready,

    // Fault & Observability Counters
    output reg         trap_oob,
    output reg  [31:0] swap_cnt,
    output reg  [31:0] cpu_access_cnt,
    output reg  [31:0] dma_access_cnt,
    output reg  [31:0] overlap_cyc_cnt
);
    localparam [15:0] BANK_DEPTH = 16'd2048;

    // Hardware Arena bounds check on CPU word address
    wire cpu_oob;
    assign cpu_oob = (cpu_req_addr >= arena_limit) || (cpu_req_addr >= BANK_DEPTH);

    // Zero-contention ready signals (suppressed only after fatal sticky trap_oob)
    assign cpu_req_ready = !trap_oob;
    assign dma_req_ready = !trap_oob;

    wire cpu_fire;
    wire cpu_ok_fire;
    wire dma_fire;
    assign cpu_fire    = cpu_req_valid && cpu_req_ready;
    assign cpu_ok_fire = cpu_fire && !cpu_oob;
    assign dma_fire    = dma_req_valid && dma_req_ready;

    // Bank 0 / Bank 1 control muxes (strictly orthogonal: never share a port)
    wire        b0_ce;
    wire        b0_we;
    wire [3:0]  b0_wmask;
    wire [10:0] b0_addr;
    wire [31:0] b0_wdata;
    wire [31:0] b0_rdata;

    wire        b1_ce;
    wire        b1_we;
    wire [3:0]  b1_wmask;
    wire [10:0] b1_addr;
    wire [31:0] b1_wdata;
    wire [31:0] b1_rdata;

    assign b0_ce    = (active_bank == 1'b0) ? cpu_ok_fire      : dma_fire;
    assign b0_we    = (active_bank == 1'b0) ? cpu_req_we       : dma_req_we;
    assign b0_wmask = (active_bank == 1'b0) ? cpu_req_wmask    : dma_req_wmask;
    assign b0_addr  = (active_bank == 1'b0) ? cpu_req_addr[10:0] : dma_req_addr;
    assign b0_wdata = (active_bank == 1'b0) ? cpu_req_wdata    : dma_req_wdata;

    assign b1_ce    = (active_bank == 1'b1) ? cpu_ok_fire      : dma_fire;
    assign b1_we    = (active_bank == 1'b1) ? cpu_req_we       : dma_req_we;
    assign b1_wmask = (active_bank == 1'b1) ? cpu_req_wmask    : dma_req_wmask;
    assign b1_addr  = (active_bank == 1'b1) ? cpu_req_addr[10:0] : dma_req_addr;
    assign b1_wdata = (active_bank == 1'b1) ? cpu_req_wdata    : dma_req_wdata;

    fmx_sram_1rw_2048x32 u_bank0 (
        .clk   (clk),
        .ce    (b0_ce),
        .we    (b0_we),
        .wmask (b0_wmask),
        .addr  (b0_addr),
        .wdata (b0_wdata),
        .rdata (b0_rdata)
    );

    fmx_sram_1rw_2048x32 u_bank1 (
        .clk   (clk),
        .ce    (b1_ce),
        .we    (b1_we),
        .wmask (b1_wmask),
        .addr  (b1_addr),
        .wdata (b1_wdata),
        .rdata (b1_rdata)
    );

    // Track which bank served the previous-cycle read so swap edges never alias rdata
    reg cpu_resp_bank;
    reg dma_resp_bank;

    assign cpu_resp_rdata = (cpu_resp_bank == 1'b0) ? b0_rdata : b1_rdata;
    assign dma_resp_rdata = (dma_resp_bank == 1'b0) ? b0_rdata : b1_rdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_bank     <= 1'b0;
            shadow_ready    <= 1'b0;
            swap_ack        <= 1'b0;
            cpu_resp_valid  <= 1'b0;
            cpu_resp_bank   <= 1'b0;
            dma_resp_valid  <= 1'b0;
            dma_resp_bank   <= 1'b1;
            trap_oob        <= 1'b0;
            swap_cnt        <= 32'd0;
            cpu_access_cnt  <= 32'd0;
            dma_access_cnt  <= 32'd0;
            overlap_cyc_cnt <= 32'd0;
        end else begin
            swap_ack       <= 1'b0;
            cpu_resp_valid <= 1'b0;
            dma_resp_valid <= 1'b0;

            if (!trap_oob) begin
                // Track DMA refill completion on shadow bank
                if (dma_done) begin
                    shadow_ready <= 1'b1;
                end

                // CPU port: bounds check + 1-cycle read response tracking
                if (cpu_fire) begin
                    if (cpu_oob) begin
                        trap_oob <= 1'b1;
                    end else begin
                        cpu_access_cnt <= cpu_access_cnt + 32'd1;
                        if (!cpu_req_we) begin
                            cpu_resp_valid <= 1'b1;
                            cpu_resp_bank  <= active_bank;
                        end
                    end
                end

                // DMA port: zero-contention shadow bank refill/writeback
                if (dma_fire) begin
                    dma_access_cnt <= dma_access_cnt + 32'd1;
                    if (!dma_req_we) begin
                        dma_resp_valid <= 1'b1;
                        dma_resp_bank  <= ~active_bank;
                    end
                end

                // Overlap observability (CPU & DMA active in the same clock cycle)
                if (cpu_ok_fire && dma_fire) begin
                    overlap_cyc_cnt <= overlap_cyc_cnt + 32'd1;
                end

                // Atomic Bank Swap (allowed only when DMA is idle)
                if (bank_swap && !dma_busy && !(cpu_fire && cpu_oob)) begin
                    active_bank  <= ~active_bank;
                    swap_ack     <= 1'b1;
                    shadow_ready <= 1'b0;
                    swap_cnt     <= swap_cnt + 32'd1;
                end
            end
        end
    end
endmodule
