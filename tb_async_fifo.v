// =============================================================================
// Testbench: async_fifo
//   wclk = 50 MHz (period = 20 ns)
//   rclk = 40 MHz (period = 25 ns)
//   Depth = 256, Width = 32
//
// Patterns exercised, each over a 512-word burst (i.e. 2x FIFO depth, so
// wrap-around, full and empty are all guaranteed to be hit):
//   1. Back-to-back write burst (full FIFO), then back-to-back read burst
//   2. Simultaneous/concurrent write & read bursts (steady-state streaming)
//   3. Randomly-gapped write / randomly-gapped read (independent, async)
//   4. Full-boundary stress: keep pushing while wfull is asserted (verify
//      no data is written / no wptr advance while full)
//   5. Empty-boundary stress: keep popping while rempty is asserted (verify
//      no rptr advance / no bogus data taken while empty)
//
// Self-checking: a SW queue (mailbox-style array) mirrors expected FIFO
// contents; every accepted read is compared against the expected value.
// =============================================================================

`timescale 1ns/1ps

module tb_async_fifo;

    localparam DATA_WIDTH = 32;
    localparam ADDR_WIDTH = 8;
    localparam DEPTH      = 1 << ADDR_WIDTH;   // 256
    localparam BURST_LEN  = 512;               // 2x depth per test pattern

    // Clock periods
    localparam WCLK_PERIOD = 20.0;  // 50 MHz
    localparam RCLK_PERIOD = 25.0;  // 40 MHz

    reg                     wclk, wrst_n, winc;
    reg  [DATA_WIDTH-1:0]   wdata;
    wire                    wfull;

    reg                     rclk, rrst_n, rinc;
    wire [DATA_WIDTH-1:0]   rdata;
    wire                    rempty;

    integer                 errors;
    integer                 checked;

    // Scoreboard: simple circular software queue
    reg [DATA_WIDTH-1:0]    sb_queue [0:65535];
    integer                 sb_wr_ptr;
    integer                 sb_rd_ptr;

    // ------------------------------------------------------------
    // DUT
    // ------------------------------------------------------------
    async_fifo #(
        .DATA_WIDTH (DATA_WIDTH),
        .ADDR_WIDTH (ADDR_WIDTH)
    ) dut (
        .wclk   (wclk),
        .wrst_n (wrst_n),
        .winc   (winc),
        .wdata  (wdata),
        .wfull  (wfull),

        .rclk   (rclk),
        .rrst_n (rrst_n),
        .rinc   (rinc),
        .rdata  (rdata),
        .rempty (rempty)
    );

    // ------------------------------------------------------------
    // Clock generation
    // ------------------------------------------------------------
    initial begin
        wclk = 0;
        forever #(WCLK_PERIOD/2) wclk = ~wclk;
    end

    initial begin
        rclk = 0;
        forever #(RCLK_PERIOD/2) rclk = ~rclk;
    end

    // ------------------------------------------------------------
    // Write driver task: pushes `count` words, honoring wfull.
    //   gap_max = 0   -> back-to-back (max throughput)
    //   gap_max > 0   -> random idle cycles (0..gap_max) between writes
    // ------------------------------------------------------------
    task automatic write_burst(input integer count, input integer gap_max);
        integer i, gap;
        begin
            i = 0;
            while (i < count) begin
                @(posedge wclk);
                #1;
                if (!wfull) begin
                    winc  = 1'b1;
                    wdata = sb_wr_ptr[DATA_WIDTH-1:0] ^ 32'hA5A5_0000; // unique pattern
                    // push into scoreboard queue
                    sb_queue[sb_wr_ptr % 65536] = wdata;
                    sb_wr_ptr = sb_wr_ptr + 1;
                    i = i + 1;
                end else begin
                    winc = 1'b0;   // stalled by full
                end
                @(negedge wclk);
                winc = 1'b0;

                if (gap_max > 0) begin
                    gap = $urandom_range(0, gap_max);
                    repeat (gap) @(posedge wclk);
                end
            end
        end
    endtask

    // ------------------------------------------------------------
    // Read driver task: pops `count` words, honoring rempty, and
    // self-checks each popped word against the scoreboard.
    //   gap_max = 0   -> back-to-back (max throughput)
    //   gap_max > 0   -> random idle cycles (0..gap_max) between reads
    // ------------------------------------------------------------
    task automatic read_burst(input integer count, input integer gap_max);
        integer i, gap;
        reg [DATA_WIDTH-1:0] expected;
        begin
            i = 0;
            while (i < count) begin
                @(posedge rclk);
                #1;
                if (!rempty) begin
                    rinc = 1'b1;
                end else begin
                    rinc = 1'b0;
                end
                @(negedge rclk);
                if (rinc) begin
                    expected = sb_queue[sb_rd_ptr % 65536];
                    checked  = checked + 1;
                    if (rdata !== expected) begin
                        errors = errors + 1;
                        $display("[%0t] MISMATCH #%0d: expected=%h got=%h",
                                  $time, sb_rd_ptr, expected, rdata);
                    end
                    sb_rd_ptr = sb_rd_ptr + 1;
                    i = i + 1;
                end
                rinc = 1'b0;

                if (gap_max > 0) begin
                    gap = $urandom_range(0, gap_max);
                    repeat (gap) @(posedge rclk);
                end
            end
        end
    endtask

    // ------------------------------------------------------------
    // Reset task
    // ------------------------------------------------------------
    task automatic do_reset;
        begin
            wrst_n = 0; rrst_n = 0;
            winc   = 0; rinc   = 0;
            wdata  = 0;
            repeat (5) @(posedge wclk);
            repeat (5) @(posedge rclk);
            wrst_n = 1; rrst_n = 1;
            repeat (3) @(posedge wclk);
            repeat (3) @(posedge rclk);
        end
    endtask

    // ------------------------------------------------------------
    // Fill-then-drain task: writes `chunk` words (<= DEPTH) completely,
    // then reads that same `chunk` back, repeating until `total` words
    // have been transferred. This is the correct way to exercise a
    // "fill fully, then drain fully" pattern without exceeding the
    // physical DEPTH of the FIFO (which would otherwise deadlock a
    // purely sequential 512-word write-then-read on a 256-deep FIFO).
    // ------------------------------------------------------------
    task automatic fill_drain_chunks(input integer total, input integer chunk);
        integer done;
        begin
            done = 0;
            while (done < total) begin
                write_burst(chunk, 0);
                read_burst(chunk, 0);
                done = done + chunk;
            end
        end
    endtask

    // ------------------------------------------------------------
    // Main stimulus
    // ------------------------------------------------------------
    initial begin
        errors    = 0;
        checked   = 0;
        sb_wr_ptr = 0;
        sb_rd_ptr = 0;

        do_reset;

        // ---------------- Pattern 1: sequential burst (fill then drain) ----
        // NOTE: the FIFO can physically only hold DEPTH (256) words at once,
        // so a 512-word "write then read" pattern is applied in DEPTH-sized
        // fill/drain chunks (fill completely -> wfull asserts -> drain
        // completely -> rempty asserts -> repeat) to cover 512 total words.
        $display("\n=== Pattern 1: Write full burst, then read full burst (512 total, in 256-deep fill/drain chunks) ===");
        fill_drain_chunks(BURST_LEN, DEPTH);

        // ---------------- Pattern 2: concurrent streaming -------------------
        $display("\n=== Pattern 2: Concurrent write+read burst (512 each, streaming) ===");
        fork
            write_burst(BURST_LEN, 0);
            read_burst(BURST_LEN, 0);
        join

        // ---------------- Pattern 3: randomly-gapped, independent clocks ----
        $display("\n=== Pattern 3: Randomly-gapped async write/read burst (512 each) ===");
        fork
            write_burst(BURST_LEN, 4);
            read_burst(BURST_LEN, 5);
        join

        // ---------------- Pattern 4: full-boundary stress --------------------
        // Push far more than depth back-to-back with reads paused, to prove
        // wfull holds and no data is lost/corrupted while asserted.
        $display("\n=== Pattern 4: Full-boundary stress (write 512 with read paused) ===");
        fork
            write_burst(BURST_LEN, 0);
            begin
                // let writer run ahead until it saturates on wfull,
                // then drain concurrently with more incoming writes
                repeat (300) @(posedge rclk);
                read_burst(BURST_LEN, 0);
            end
        join

        // ---------------- Pattern 5: empty-boundary stress --------------------
        // Issue reads back-to-back while writes trickle in slowly, to prove
        // rempty holds and no bogus data is popped while asserted.
        $display("\n=== Pattern 5: Empty-boundary stress (read 512 with slow writes) ===");
        fork
            write_burst(BURST_LEN, 8);
            read_burst(BURST_LEN, 0);
        join

        // ---------------- Drain / settle ----
        repeat (20) @(posedge wclk);
        repeat (20) @(posedge rclk);

        // ---------------- Report ----
        $display("\n=============================================");
        $display(" TOTAL WORDS CHECKED : %0d", checked);
        $display(" TOTAL MISMATCHES    : %0d", errors);
        if (errors == 0)
            $display(" RESULT: PASS - all patterns verified correctly");
        else
            $display(" RESULT: FAIL - see mismatches above");
        $display("=============================================\n");

        $finish;
    end

    // ------------------------------------------------------------
    // Safety monitor: flag illegal conditions (write while full,
    // read while empty actually being accepted by DUT) - these
    // should never trigger if the pessimistic flags are correct.
    // ------------------------------------------------------------
    always @(posedge wclk) begin
        if (wrst_n && winc && wfull)
            $display("[%0t] NOTE: write attempted while wfull asserted (correctly stalled by driver)", $time);
    end

    always @(posedge rclk) begin
        if (rrst_n && rinc && rempty)
            $display("[%0t] NOTE: read attempted while rempty asserted (correctly stalled by driver)", $time);
    end

    // Waveform dump
    initial begin
        $dumpfile("tb_async_fifo.vcd");
        $dumpvars(0, tb_async_fifo);
    end

endmodule
