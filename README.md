# Asynchronous FIFO

This is a standard 32-bit, 256-deep asynchronous FIFO designed to safely pass data between two independent clock domains . I built it using the classic Cummings-style architecture with Gray-coded pointers to avoid metastability issues during clock domain crossing (CDC) . 

You can easily adjust the data width and depth parameters in the top module if you need different specs .

### How It Works Under the Hood

The design is split up into a few straightforward modules[cite: 3]:

*   **`async_fifo`**: The top-level wrapper that ties the read/write clocks, resets, and all the sub-modules together .
*   **`sync_2ff`**: A standard double flip-flop synchronizer . This is what we use to safely pull the Gray-coded pointers across the clock boundaries .
*   **`fifo_mem`**: The actual storage . It's a simple 256x32 dual-port RAM where writes are synchronous to the write clock, and reads are combinational . 
*   **Safety Flags (`wptr_full` & `rptr_empty`)**: To be absolutely safe, the full and empty flags are designed to be pessimistic . 
    *   The write logic compares its pointer against a slightly delayed (synchronized) version of the read pointer . This means the FIFO might yell "Full!" one cycle early, but it will *never* let you overwrite good data . 
    *   The read side does the exact same thing in reverse, guaranteeing you never accidentally read stale or garbage data .

### Testing & Verification

I've included a self-checking testbench (`tb_async_fifo.v`) to prove the CDC logic actually holds up . For this test, I set the write clock to 50 MHz and the read clock to 40 MHz . The testbench uses a software scoreboard queue to mirror what *should* be in the FIFO and automatically flags any mismatches .

It exercises the design by pushing 512-word bursts (double the FIFO depth) through a few different scenarios :
*   Filling it all the way up, then draining it completely .
*   Concurrent back-to-back streaming (reading and writing at the same time) .
*   Random idle gaps between reads and writes to simulate unpredictable traffic .
*   **Boundary Stressing**: Intentionally trying to blast writes while the FIFO is full, and mashing read requests while it's empty, just to verify that the pessimistic flags properly stall the operations and protect the data .