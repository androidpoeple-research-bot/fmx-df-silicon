// FMX-DF Silicon: Real 6T SRAM Macro Wrappers (Strict Verilog-2005)
// Compatible with FakeRAM45 / OpenROAD blackbox macro flows under `USE_HARD_SRAM_MACRO`.
// Default simulation/synthesis mode uses clean synchronous 1-cycle behavioral arrays
// with zero latches and byte-level write-mask support.

`timescale 1ns/1ps

// =============================================================================
// 1. fmx_sram_1rw_4096x32 : 16 KB Single-Port Data SRAM Macro Wrapper
//    Depth: 4096 words, Width: 32 bits, Latency: 1-cycle synchronous read/write
// =============================================================================
module fmx_sram_1rw_4096x32 (
    input  wire        clk,
    input  wire        ce,
    input  wire        we,
    input  wire [3:0]  wmask,
    input  wire [11:0] addr,
    input  wire [31:0] wdata,
    output wire [31:0] rdata
);
`ifdef USE_HARD_SRAM_MACRO
    // FakeRAM45 / OpenROAD 1RW blackbox macro hook
    wire [31:0] wmask_bits;
    assign wmask_bits = {
        {8{wmask[3]}},
        {8{wmask[2]}},
        {8{wmask[1]}},
        {8{wmask[0]}}
    };

    fakeram45_4096x32 u_macro (
        .clk       (clk),
        .ce_in     (ce),
        .we_in     (we),
        .w_mask_in (wmask_bits),
        .addr_in   (addr),
        .wd_in     (wdata),
        .rd_out    (rdata)
    );
`else
    reg [31:0] mem [0:4095];
    reg [31:0] rdata_q;

    always @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (wmask[0]) mem[addr][7:0]   <= wdata[7:0];
                if (wmask[1]) mem[addr][15:8]  <= wdata[15:8];
                if (wmask[2]) mem[addr][23:16] <= wdata[23:16];
                if (wmask[3]) mem[addr][31:24] <= wdata[31:24];
            end else begin
                rdata_q <= mem[addr];
            end
        end
    end

    assign rdata = rdata_q;
`endif
endmodule

// =============================================================================
// 2. fmx_sram_1rw_2048x32 : 8 KB Single-Port Bank SRAM Macro Wrapper
//    Used as Bank 0 / Bank 1 in the 16 KB Dual-Bank Ping-Pong Scratchpad.
//    Depth: 2048 words, Width: 32 bits, Latency: 1-cycle synchronous read/write
// =============================================================================
module fmx_sram_1rw_2048x32 (
    input  wire        clk,
    input  wire        ce,
    input  wire        we,
    input  wire [3:0]  wmask,
    input  wire [10:0] addr,
    input  wire [31:0] wdata,
    output wire [31:0] rdata
);
`ifdef USE_HARD_SRAM_MACRO
    // FakeRAM45 / OpenROAD 1RW blackbox macro hook
    wire [31:0] wmask_bits;
    assign wmask_bits = {
        {8{wmask[3]}},
        {8{wmask[2]}},
        {8{wmask[1]}},
        {8{wmask[0]}}
    };

    fakeram45_2048x32 u_macro (
        .clk       (clk),
        .ce_in     (ce),
        .we_in     (we),
        .w_mask_in (wmask_bits),
        .addr_in   (addr),
        .wd_in     (wdata),
        .rd_out    (rdata)
    );
`else
    reg [31:0] mem [0:2047];
    reg [31:0] rdata_q;

    always @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (wmask[0]) mem[addr][7:0]   <= wdata[7:0];
                if (wmask[1]) mem[addr][15:8]  <= wdata[15:8];
                if (wmask[2]) mem[addr][23:16] <= wdata[23:16];
                if (wmask[3]) mem[addr][31:24] <= wdata[31:24];
            end else begin
                rdata_q <= mem[addr];
            end
        end
    end

    assign rdata = rdata_q;
`endif
endmodule

// =============================================================================
// 3. fmx_sram_1rw_512x24 : Tag + Valid SRAM Macro Wrapper
//    Supports 16 KB - 32 KB L1 / I-Cache tag arrays (tag + valid + dirty/meta).
//    Depth: 512 entries, Width: 24 bits, Latency: 1-cycle synchronous read/write
// =============================================================================
module fmx_sram_1rw_512x24 (
    input  wire        clk,
    input  wire        ce,
    input  wire        we,
    input  wire [2:0]  wmask,
    input  wire [8:0]  addr,
    input  wire [23:0] wdata,
    output wire [23:0] rdata
);
`ifdef USE_HARD_SRAM_MACRO
    // FakeRAM45 / OpenROAD 1RW blackbox macro hook
    wire [23:0] wmask_bits;
    assign wmask_bits = {
        {8{wmask[2]}},
        {8{wmask[1]}},
        {8{wmask[0]}}
    };

    fakeram45_512x24 u_macro (
        .clk       (clk),
        .ce_in     (ce),
        .we_in     (we),
        .w_mask_in (wmask_bits),
        .addr_in   (addr),
        .wd_in     (wdata),
        .rd_out    (rdata)
    );
`else
    reg [23:0] mem [0:511];
    reg [23:0] rdata_q;

    always @(posedge clk) begin
        if (ce) begin
            if (we) begin
                if (wmask[0]) mem[addr][7:0]   <= wdata[7:0];
                if (wmask[1]) mem[addr][15:8]  <= wdata[15:8];
                if (wmask[2]) mem[addr][23:16] <= wdata[23:16];
            end else begin
                rdata_q <= mem[addr];
            end
        end
    end

    assign rdata = rdata_q;
`endif
endmodule
