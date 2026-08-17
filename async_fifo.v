// =============================================================================
// Asynchronous FIFO
//   Data width : 32 bits
//   Depth      : 256  (ADDR_WIDTH = 8)
//   Style      : Gray-coded pointers + 2-flop synchronizers (Cummings-style)
//   Flags      : PESSIMISTIC full / empty
//                - "full"  is asserted as soon as the (synchronized) pointer
//                  comparison *could* mean the FIFO is full, i.e. it never
//                  under-reports fullness. Worst case it is asserted one
//                  write-clock cycle "early" (never late) so a write can
//                  never overrun the read pointer -> no data corruption.
//                - "empty" is asserted as soon as the (synchronized) pointer
//                  comparison *could* mean the FIFO is empty, i.e. it never
//                  under-reports emptiness. Worst case it is asserted one
//                  read-clock cycle "early" (never late) so a read can
//                  never pass the write pointer -> no stale/garbage data.
//                This conservatism is the direct, unavoidable consequence of
//                synchronizing pointers across clock domains: we always
//                compare against the *last safely synchronized* value of the
//                other domain's pointer, so we may lag reality by one sync
//                latency, but we can never be wrong in the unsafe direction.
// =============================================================================

`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Top module
// -----------------------------------------------------------------------------
module async_fifo #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 8              // 2^8 = 256 entries deep
)(
    // Write domain
    input                        wclk,
    input                        wrst_n,
    input                        winc,      // write enable / push
    input      [DATA_WIDTH-1:0]  wdata,
    output                       wfull,

    // Read domain
    input                        rclk,
    input                        rrst_n,
    input                        rinc,      // read enable / pop
    output     [DATA_WIDTH-1:0]  rdata,
    output                       rempty
);

    wire [ADDR_WIDTH:0]   wptr_gray;   // write pointer, gray, (ADDR_WIDTH+1) bits
    wire [ADDR_WIDTH:0]   rptr_gray;   // read  pointer, gray, (ADDR_WIDTH+1) bits
    wire [ADDR_WIDTH:0]   wq2_rptr;    // read  pointer synchronized into wclk domain
    wire [ADDR_WIDTH:0]   rq2_wptr;    // write pointer synchronized into rclk domain
    wire [ADDR_WIDTH-1:0] waddr;       // write address into memory
    wire [ADDR_WIDTH-1:0] raddr;       // read  address into memory

    // ---------------------------------------------------------------
    // 2-flop synchronizer: read gray pointer -> write clock domain
    // ---------------------------------------------------------------
    sync_2ff #(.WIDTH(ADDR_WIDTH+1)) sync_r2w (
        .clk        (wclk),
        .rst_n      (wrst_n),
        .async_in   (rptr_gray),
        .sync_out   (wq2_rptr)
    );

    // ---------------------------------------------------------------
    // 2-flop synchronizer: write gray pointer -> read clock domain
    // ---------------------------------------------------------------
    sync_2ff #(.WIDTH(ADDR_WIDTH+1)) sync_w2r (
        .clk        (rclk),
        .rst_n      (rrst_n),
        .async_in   (wptr_gray),
        .sync_out   (rq2_wptr)
    );

    // ---------------------------------------------------------------
    // Write pointer handling + pessimistic FULL generation
    // ---------------------------------------------------------------
    wptr_full #(.ADDR_WIDTH(ADDR_WIDTH)) u_wptr_full (
        .wclk       (wclk),
        .wrst_n     (wrst_n),
        .winc       (winc),
        .wq2_rptr   (wq2_rptr),
        .waddr      (waddr),
        .wptr_gray  (wptr_gray),
        .wfull      (wfull)
    );

    // ---------------------------------------------------------------
    // Read pointer handling + pessimistic EMPTY generation
    // ---------------------------------------------------------------
    rptr_empty #(.ADDR_WIDTH(ADDR_WIDTH)) u_rptr_empty (
        .rclk       (rclk),
        .rrst_n     (rrst_n),
        .rinc       (rinc),
        .rq2_wptr   (rq2_wptr),
        .raddr      (raddr),
        .rptr_gray  (rptr_gray),
        .rempty     (rempty)
    );

    // ---------------------------------------------------------------
    // Dual-port synchronous-write / asynchronous-read memory
    // ---------------------------------------------------------------
    fifo_mem #(.DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH)) u_fifo_mem (
        .wclk       (wclk),
        .wen        (winc & ~wfull),
        .waddr      (waddr),
        .wdata      (wdata),
        .raddr      (raddr),
        .rdata      (rdata)
    );

endmodule


// =============================================================================
// Generic 2-flop (double flip-flop) synchronizer
// Used to safely bring a gray-coded, single-bit-changing pointer across a
// clock-domain boundary while avoiding metastability propagation.
// =============================================================================
module sync_2ff #(
    parameter WIDTH = 9
)(
    input                   clk,
    input                   rst_n,
    input      [WIDTH-1:0]  async_in,
    output reg [WIDTH-1:0]  sync_out
);

    reg [WIDTH-1:0] stage1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stage1   <= {WIDTH{1'b0}};
            sync_out <= {WIDTH{1'b0}};
        end else begin
            stage1   <= async_in;   // 1st flop: may go metastable, resolves within 1 cycle
            sync_out <= stage1;     // 2nd flop: stable value used by logic
        end
    end

endmodule


// =============================================================================
// Write-pointer handler: binary counter, binary->gray conversion,
// and PESSIMISTIC full-flag generation.
// =============================================================================
module wptr_full #(
    parameter ADDR_WIDTH = 8
)(
    input                          wclk,
    input                          wrst_n,
    input                          winc,
    input      [ADDR_WIDTH:0]      wq2_rptr,     // synchronized read gray pointer
    output     [ADDR_WIDTH-1:0]    waddr,
    output reg [ADDR_WIDTH:0]      wptr_gray,
    output reg                     wfull
);

    reg  [ADDR_WIDTH:0] wptr_bin;
    wire [ADDR_WIDTH:0] wptr_bin_next;
    wire [ADDR_WIDTH:0] wptr_gray_next;
    wire                wfull_next;

    // Memory address = low ADDR_WIDTH bits of the binary write pointer
    assign waddr = wptr_bin[ADDR_WIDTH-1:0];

    // Advance binary pointer only on a valid (non-full) write
    assign wptr_bin_next  = wptr_bin + (winc & ~wfull);
    assign wptr_gray_next = (wptr_bin_next >> 1) ^ wptr_bin_next;   // binary -> gray

    // Pessimistic (early/safe) full detection:
    // Full when next write-gray pointer equals the synchronized read-gray
    // pointer with its two MSBs inverted (this is the gray-code equivalent
    // of "write pointer has lapped the read pointer by exactly one full
    // memory depth"). Because wq2_rptr is a *synchronized* (slightly stale)
    // copy of the real read pointer, this can only ever assert full a
    // little earlier than strictly necessary -- never later -- which is
    // exactly the desired pessimistic/safe behavior.
    assign wfull_next = (wptr_gray_next == {~wq2_rptr[ADDR_WIDTH:ADDR_WIDTH-1],
                                              wq2_rptr[ADDR_WIDTH-2:0]});

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wptr_bin  <= {(ADDR_WIDTH+1){1'b0}};
            wptr_gray <= {(ADDR_WIDTH+1){1'b0}};
            wfull     <= 1'b0;
        end else begin
            wptr_bin  <= wptr_bin_next;
            wptr_gray <= wptr_gray_next;
            wfull     <= wfull_next;
        end
    end

endmodule


// =============================================================================
// Read-pointer handler: binary counter, binary->gray conversion,
// and PESSIMISTIC empty-flag generation.
// =============================================================================
module rptr_empty #(
    parameter ADDR_WIDTH = 8
)(
    input                          rclk,
    input                          rrst_n,
    input                          rinc,
    input      [ADDR_WIDTH:0]      rq2_wptr,     // synchronized write gray pointer
    output     [ADDR_WIDTH-1:0]    raddr,
    output reg [ADDR_WIDTH:0]      rptr_gray,
    output reg                     rempty
);

    reg  [ADDR_WIDTH:0] rptr_bin;
    wire [ADDR_WIDTH:0] rptr_bin_next;
    wire [ADDR_WIDTH:0] rptr_gray_next;
    wire                rempty_next;

    // Memory address = low ADDR_WIDTH bits of the binary read pointer
    assign raddr = rptr_bin[ADDR_WIDTH-1:0];

    // Advance binary pointer only on a valid (non-empty) read
    assign rptr_bin_next  = rptr_bin + (rinc & ~rempty);
    assign rptr_gray_next = (rptr_bin_next >> 1) ^ rptr_bin_next;   // binary -> gray

    // Pessimistic (early/safe) empty detection:
    // Empty when next read-gray pointer equals the synchronized write-gray
    // pointer exactly. Since rq2_wptr is a synchronized (slightly stale)
    // copy of the real write pointer, this can only ever assert empty a
    // little earlier than strictly necessary -- never later -- guaranteeing
    // a read can never chase past real, valid write data.
    assign rempty_next = (rptr_gray_next == rq2_wptr);

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rptr_bin  <= {(ADDR_WIDTH+1){1'b0}};
            rptr_gray <= {(ADDR_WIDTH+1){1'b0}};
            rempty    <= 1'b1;
        end else begin
            rptr_bin  <= rptr_bin_next;
            rptr_gray <= rptr_gray_next;
            rempty    <= rempty_next;
        end
    end

endmodule


// =============================================================================
// Dual-port FIFO memory: 256 x 32
//   - Write: synchronous, registered on wclk, gated by external wen
//   - Read : asynchronous / combinational read (typical for FIFO memories);
//            change to registered read here if your target memory requires it
// =============================================================================
module fifo_mem #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 8
)(
    input                        wclk,
    input                        wen,
    input      [ADDR_WIDTH-1:0]  waddr,
    input      [DATA_WIDTH-1:0]  wdata,
    input      [ADDR_WIDTH-1:0]  raddr,
    output     [DATA_WIDTH-1:0]  rdata
);

    localparam DEPTH = 1 << ADDR_WIDTH;

    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge wclk) begin
        if (wen)
            mem[waddr] <= wdata;
    end

    assign rdata = mem[raddr];

endmodule
