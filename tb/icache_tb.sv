// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

module icache_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic        flush = 1'b0;
  logic        cpu_halted = 1'b0;
  logic [31:0] cpu_addr_i = 32'd0;
  logic [31:0] cpu_dout_o;
  logic        cpu_ready_o;

  logic [31:0] ram_addr_o;
  logic [31:0] ram_rdata_i = 32'd0;
  logic        ram_valid_o;
  logic        ram_ready_i = 1'b0;

  icache #(
      .NUM_SETS  (64),
      .LINE_BYTES(16),
      .ADDR_WIDTH(32)
  ) u_dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .flush       (flush),
      .cpu_halted_i(cpu_halted),
      .cpu_addr_i  (cpu_addr_i),
      .cpu_dout_o  (cpu_dout_o),
      .cpu_ready_o (cpu_ready_o),
      .ram_addr_o  (ram_addr_o),
      .ram_rdata_i (ram_rdata_i),
      .ram_valid_o (ram_valid_o),
      .ram_ready_i (ram_ready_i)
  );

  // Backing RAM model: 2-cycle latency on ram_valid_o.
  // ram_bad: when set, the model returns a distinguishable stale pattern so
  // flush-during-refill tests can prove the aborted line is never served.
  logic ram_bad = 1'b0;
  integer ram_req_cnt = 0;
  logic [1:0] ram_wait = 2'd0;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ram_ready_i <= 1'b0;
      ram_rdata_i <= 32'd0;
      ram_wait    <= 2'd0;
    end else begin
      ram_ready_i <= 1'b0;
      if (ram_valid_o && !ram_ready_i) begin
        if (ram_wait == 2'd2) begin
          ram_ready_i <= 1'b1;
          ram_rdata_i <= (ram_bad ? 32'hBAD0_0000 : 32'hC0DE_0000) ^ ram_addr_o;
          ram_req_cnt <= ram_req_cnt + 1;
          ram_wait    <= 2'd0;
        end else begin
          ram_wait <= ram_wait + 2'd1;
        end
      end else begin
        ram_wait <= 2'd0;
      end
    end
  end

  integer errors = 0;

  // Perform a single-word fetch (skew-1 certified ready contract)
  task icache_fetch(input logic [31:0] addr, input logic [31:0] exp_data,
                    input logic [8*24:1] name);
    begin
      @(negedge clk);
      cpu_addr_i = addr;
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      @(posedge clk);  // latch read for new addr
      @(negedge clk);
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      if (cpu_dout_o !== exp_data) begin
        $display("FAIL %0s: addr=%h got=%h exp=%h", name, addr, cpu_dout_o, exp_data);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  integer prev_cnt;

  initial begin
    $dumpfile("tb/icache_tb.vcd");
    $dumpvars(0, icache_tb);
    $display("--- Running icache_tb ---");
    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);
    // The cache prefetches the line at the (reset) driven address; wait for
    // that refill to run and quiesce before snapshotting beat counters.
    wait (ram_valid_o === 1'b1);
    wait (ram_valid_o === 1'b0);
    repeat (3) @(posedge clk);

    // 1. Cold miss on 0x0000_0010 (fetches all 4 words: 0x10, 0x14, 0x18, 0x1C)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "cold_miss_0x10");
    if (ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL cold miss RAM beat count: got=%0d exp=4", ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end

    // 2. Warm hits on all 4 words of the 16-byte line (0x10, 0x14, 0x18, 0x1C)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "warm_hit_0x10");
    icache_fetch(32'h0000_0014, 32'hC0DE_0014, "warm_hit_0x14");
    icache_fetch(32'h0000_0018, 32'hC0DE_0018, "warm_hit_0x18");
    icache_fetch(32'h0000_001C, 32'hC0DE_001C, "warm_hit_0x1C");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm line hits accessed RAM");
      errors = errors + 1;
    end

    // 2b. Cold miss starting at non-zero word offset (0x0000_0028, word 2 of line 0x20..0x2C)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0028, 32'hC0DE_0028, "cold_miss_midline_0x28");
    if (ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL midline cold miss RAM beat count: got=%0d exp=4", ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0020, 32'hC0DE_0020, "warm_hit_0x20");
    icache_fetch(32'h0000_0024, 32'hC0DE_0024, "warm_hit_0x24");
    icache_fetch(32'h0000_002C, 32'hC0DE_002C, "warm_hit_0x2C");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL midline neighbors accessed RAM");
      errors = errors + 1;
    end

    // 3. Conflict miss (same set index, different tag: +1024 bytes = +0x400)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "conflict_miss_0x410");
    if (ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL conflict miss did not request 4 RAM beats");
      errors = errors + 1;
    end
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "warm_hit_0x410");
    icache_fetch(32'h0000_0418, 32'hC0DE_0418, "warm_hit_0x418");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm hit 0x410/0x418 accessed RAM");
      errors = errors + 1;
    end

    // 4. Flush invalidates cache -> next access to 0x410 must miss
    @(negedge clk);
    flush = 1'b1;
    @(posedge clk);
    @(negedge clk);
    flush = 1'b0;

    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "post_flush_miss_0x410");
    if (ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL post-flush access did not miss");
      errors = errors + 1;
    end

    // 4b. Flush during refill (fill_aborted_q): beats 0, 1, 2, AND exact beat 3.
    // The aborted refill must never set valid0 with pre-flush data.
    begin : flush_during_refill_tests
      integer f;
      for (f = 0; f < 4; f++) begin
        ram_bad = 1'b1;
        @(negedge clk);
        cpu_addr_i = 32'h0000_0500 + (f << 6);
        wait (ram_valid_o === 1'b1);
        while (!(u_dut.fill_cnt == f[1:0] && ram_ready_i)) @(negedge clk);
        flush   = 1'b1;
        ram_bad = 1'b0;
        @(posedge clk);
        @(negedge clk);
        flush = 1'b0;
        wait (ram_valid_o === 1'b0);
        repeat (4) @(posedge clk);
        prev_cnt = ram_req_cnt;
        icache_fetch(32'h0000_0500 + (f << 6), 32'hC0DE_0500 + (f << 6),
                     "flush_during_refill");
        if (ram_req_cnt !== prev_cnt + 4) begin
          $display("FAIL flush_during_refill (beat=%0d): expected 4 refill beats, got %0d",
                   f, ram_req_cnt - prev_cnt);
          errors = errors + 1;
        end
      end
    end

    // 5. Halt suppresses new misses, but finishes an already-accepted refill.
    @(negedge clk);
    cpu_halted = 1'b1;
    cpu_addr_i = 32'h0000_9000;
    prev_cnt   = ram_req_cnt;
    repeat (40) @(negedge clk);
    if (ram_valid_o || ram_req_cnt != prev_cnt) begin
      $display("FAIL halted cache issued a new refill");
      errors = errors + 1;
    end

    cpu_halted = 1'b0;
    begin
      integer wait_cycles;
      wait_cycles = 0;
      while (!ram_valid_o && wait_cycles < 100) begin
        @(negedge clk);
        wait_cycles = wait_cycles + 1;
      end
      if (wait_cycles == 100) begin
        $display("FAIL cold refill did not start");
        errors = errors + 1;
      end
    end
    cpu_halted = 1'b1;
    repeat (60) @(negedge clk);
    if (ram_valid_o || ram_req_cnt != prev_cnt + 4) begin
      $display("FAIL halted cache did not finish its accepted refill exactly once");
      errors = errors + 1;
    end

    if (errors == 0) $display("icache_tb: ALL PASS");
    else begin
      $display("icache_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
