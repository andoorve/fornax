`default_nettype none `timescale 1ns / 1ps

module icache_tb;
  // 2x clock (clk_2x) and 1x gated CPU clock (clk)
  logic clk_2x = 1'b0;
  logic rst_n = 1'b0;
  logic clk_div_en = 1'b1;
  logic clk_gate_en_lat = 1'b1;
  logic clk;

  always #2.5 clk_2x = ~clk_2x;

  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else clk_div_en <= ~clk_div_en;
  end

  always @(*) begin
    if (!clk_2x) clk_gate_en_lat = clk_div_en;
  end

  assign clk = clk_2x & clk_gate_en_lat;

  // -------------------------------------------------------------------------
  // DUT 0: Single-port icache (TDM_DUAL = 0)
  // -------------------------------------------------------------------------
  logic        flush = 1'b0;
  logic [31:0] cpu_addr_i = 32'd0;
  logic        cpu_valid_i = 1'b0;
  logic [31:0] cpu_dout_o;
  logic        cpu_ready_o;

  logic [31:0] ram_addr_o;
  logic [31:0] ram_rdata_i = 32'd0;
  logic        ram_valid_o;
  logic        ram_ready_i = 1'b0;

  icache #(
      .NUM_SETS  (64),
      .LINE_BYTES(16),
      .ADDR_WIDTH(32),
      .TDM_DUAL  (0)
  ) u_dut (
      .clk            (clk),
      .clk_2x         (clk),
      .clk_div_en     (1'b1),
      .hold_clk_div_en(1'b1),
      .rst_n          (rst_n),
      .rst_n_2x       (rst_n),
      .flush          (flush),
      .cpu_addr_i     (cpu_addr_i),
      .cpu_valid_i    (cpu_valid_i),
      .cpu_dout_o     (cpu_dout_o),
      .cpu_ready_o    (cpu_ready_o),
      .ram_addr_o     (ram_addr_o),
      .ram_rdata_i    (ram_rdata_i),
      .ram_valid_o    (ram_valid_o),
      .ram_ready_i    (ram_ready_i),
      .flush1_i       (1'b0),
      .cpu1_addr_i    (32'd0),
      .cpu1_valid_i   (1'b0),
      .cpu1_dout_o    (),
      .cpu1_ready_o   (),
      .ram1_addr_o    (),
      .ram1_rdata_i   (32'd0),
      .ram1_valid_o   (),
      .ram1_ready_i   (1'b0)
  );

  // Backing RAM model for DUT 0: 2-cycle latency on ram_valid_o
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
          ram_rdata_i <= 32'hC0DE_0000 ^ ram_addr_o;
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

  // -------------------------------------------------------------------------
  // DUT 1: 2-Way 2x-Clocked TDM Dual-Port icache (TDM_DUAL = 1)
  // -------------------------------------------------------------------------
  logic        tdm_flush0 = 1'b0;
  logic        tdm_flush1 = 1'b0;
  logic [31:0] p0_addr = 32'd0;
  logic        p0_valid = 1'b0;
  logic [31:0] p0_dout;
  logic        p0_ready;
  logic [31:0] p0_ram_addr;
  logic [31:0] p0_ram_rdata = 32'd0;
  logic        p0_ram_valid;
  logic        p0_ram_ready = 1'b0;

  logic [31:0] p1_addr = 32'd0;
  logic        p1_valid = 1'b0;
  logic [31:0] p1_dout;
  logic        p1_ready;
  logic [31:0] p1_ram_addr;
  logic [31:0] p1_ram_rdata = 32'd0;
  logic        p1_ram_valid;
  logic        p1_ram_ready = 1'b0;

  icache #(
      .NUM_SETS  (64),
      .LINE_BYTES(16),
      .ADDR_WIDTH(32),
      .TDM_DUAL  (1)
  ) u_dut_tdm (
      .clk            (clk),
      .clk_2x         (clk_2x),
      .clk_div_en     (clk_div_en),
      .hold_clk_div_en(clk_div_en),
      .rst_n          (rst_n),
      .rst_n_2x       (rst_n),
      .flush          (tdm_flush0),
      .cpu_addr_i     (p0_addr),
      .cpu_valid_i    (p0_valid),
      .cpu_dout_o     (p0_dout),
      .cpu_ready_o    (p0_ready),
      .ram_addr_o     (p0_ram_addr),
      .ram_rdata_i    (p0_ram_rdata),
      .ram_valid_o    (p0_ram_valid),
      .ram_ready_i    (p0_ram_ready),
      .flush1_i       (tdm_flush1),
      .cpu1_addr_i    (p1_addr),
      .cpu1_valid_i   (p1_valid),
      .cpu1_dout_o    (p1_dout),
      .cpu1_ready_o   (p1_ready),
      .ram1_addr_o    (p1_ram_addr),
      .ram1_rdata_i   (p1_ram_rdata),
      .ram1_valid_o   (p1_ram_valid),
      .ram1_ready_i   (p1_ram_ready)
  );

  integer errors = 0;

  // Perform a single-word fetch from single-port I$ (IDLE -> STREAM/REFILL -> IDLE)
  task icache_fetch(input logic [31:0] addr, input logic [31:0] exp_data,
                    input logic [8*24:1] name);
    begin
      @(negedge clk);
      cpu_addr_i  = addr;
      cpu_valid_i = 1'b1;
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      @(posedge clk);  // latch cache_re
      @(negedge clk);
      cpu_valid_i = 1'b0;  // return to IDLE after word arrives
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

  // Wait until the setup window just before posedge clk (negedge clk_2x when clk_div_en == 1)
  task wait_cpu_setup;
    begin
      @(negedge clk_2x);
      while (!clk_div_en) @(negedge clk_2x);
    end
  endtask

  // Helper to serve a 4-beat refill on Port 0 and/or Port 1 in TDM mode
  task tdm_refill_4beats(input logic do_p0, input logic [31:0] base_p0, input logic do_p1,
                         input logic [31:0] base_p1);
    integer b;
    begin
      for (b = 0; b < 4; b = b + 1) begin
        wait_cpu_setup;
        if (do_p0) begin
          if (!p0_ram_valid || p0_ram_addr !== (base_p0 + (b << 2))) begin
            $display("FAIL TDM P0 beat %0d: v0=%b a0=%h exp=%h", b, p0_ram_valid, p0_ram_addr,
                     base_p0 + (b << 2));
            errors = errors + 1;
          end
          p0_ram_rdata = 32'hAAAA_0000 ^ (base_p0 + (b << 2));
          p0_ram_ready = 1'b1;
        end
        if (do_p1) begin
          if (!p1_ram_valid || p1_ram_addr !== (base_p1 + (b << 2))) begin
            $display("FAIL TDM P1 beat %0d: v1=%b a1=%h exp=%h", b, p1_ram_valid, p1_ram_addr,
                     base_p1 + (b << 2));
            errors = errors + 1;
          end
          p1_ram_rdata = 32'hBBBB_0000 ^ (base_p1 + (b << 2));
          p1_ram_ready = 1'b1;
        end
        @(posedge clk);
      end
      wait_cpu_setup;
      p0_ram_ready = 1'b0;
      p1_ram_ready = 1'b0;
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

    // =========================================================================
    // Part 1: Single-Port Mode (TDM_DUAL = 0)
    // =========================================================================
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

    // =========================================================================
    // Part 2: 2x-Clocked Dual-Port TDM Mode (TDM_DUAL = 1)
    // =========================================================================
    // 5. Simultaneous cold misses on Port 0 (0x0024, word 1) and Port 1 (0x0800_0228, word 2)
    wait_cpu_setup;
    p0_addr  = 32'h0000_0024;
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0228;
    p1_valid = 1'b1;
    #1;
    if (!p0_ready || !p1_ready) begin
      $display("FAIL TDM S_IDLE launch ready: p0=%b p1=%b", p0_ready, p1_ready);
      errors = errors + 1;
    end
    @(posedge clk);  // Both transition S_IDLE -> S_STREAM
    wait_cpu_setup;
    p0_valid = 1'b0;
    p1_valid = 1'b0;
    #1;
    if (p0_ready || p1_ready) begin
      $display("FAIL TDM cold miss falsely hit: p0=%b p1=%b", p0_ready, p1_ready);
      errors = errors + 1;
    end
    @(posedge clk);  // Both transition S_STREAM -> S_MREQ

    // Serve 4 beats on both ports (0x0020..0x002C and 0x0800_0220..0x0800_022C)
    tdm_refill_4beats(1'b1, 32'h0000_0020, 1'b1, 32'h0800_0220);
    #1;
    if (!p0_ready || !p1_ready || p0_dout !== 32'hAAAA_0024 || p1_dout !== 32'hB3BB_0228) begin
      $display("FAIL TDM S_REFILL critical word data: r0=%b d0=%h r1=%b d1=%h", p0_ready, p0_dout,
               p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // Both transition S_REFILL -> S_IDLE

    // 6. Simultaneous 1-cycle warm hits across all 4 words of the refilled line
    for (int w = 0; w < 4; w = w + 1) begin
      wait_cpu_setup;
      p0_addr  = 32'h0000_0020 + (w << 2);
      p0_valid = 1'b1;
      p1_addr  = 32'h0800_0220 + (w << 2);
      p1_valid = 1'b1;
      @(posedge clk);  // S_IDLE -> S_STREAM
      wait_cpu_setup;
      p0_valid = 1'b0;
      p1_valid = 1'b0;
      #1;
      if (!p0_ready || !p1_ready || p0_dout !== (32'hAAAA_0020 + (w << 2)) ||
          p1_dout !== (32'hB3BB_0220 + (w << 2)) || p0_ram_valid || p1_ram_valid) begin
        $display("FAIL TDM simultaneous warm hit word %0d: r0=%b d0=%h r1=%b d1=%h", w, p0_ready,
                 p0_dout, p1_ready, p1_dout);
        errors = errors + 1;
      end
      @(posedge clk);  // Return to S_IDLE
    end

    // 7. Non-blocking test: Port 0 misses on 0x0040 while Port 1 hits on 0x0220..0x022C!
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;  // cold address -> will miss
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0220;  // warm address -> must hit!
    p1_valid = 1'b1;
    @(posedge clk);  // S_IDLE -> S_STREAM
    wait_cpu_setup;
    if (p0_ready || !p1_ready || p1_dout !== 32'hB3BB_0220) begin
      $display("FAIL TDM non-blocking P1 hit during P0 miss: r0=%b r1=%b d1=%h", p0_ready,
               p1_ready, p1_dout);
      errors = errors + 1;
    end
    // Keep Port 1 streaming hits while Port 0 enters S_MREQ
    p1_addr = 32'h0800_0224;
    @(posedge clk);  // P0 -> S_MREQ, P1 stays in S_STREAM
    wait_cpu_setup;
    p1_valid = 1'b0;
    #1;
    if (!p0_ram_valid || !p1_ready || p1_dout !== 32'hB3BB_0224) begin
      $display("FAIL TDM P1 hit while P0 in S_MREQ: mreq0=%b r1=%b d1=%h", p0_ram_valid, p1_ready,
               p1_dout);
      errors = errors + 1;
    end
    // Complete Port 0's 4-beat miss
    p0_valid = 1'b0;
    tdm_refill_4beats(1'b1, 32'h0000_0040, 1'b0, 32'd0);
    #1;
    if (!p0_ready || p0_dout !== 32'hAAAA_0040) begin
      $display("FAIL TDM P0 refill after non-blocking P1 hit: r0=%b d0=%h", p0_ready, p0_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P0 -> S_IDLE

    // 8. Reverse non-blocking test: Port 1 misses on 0x0240 while Port 0 hits on 0x0040!
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;  // warm address -> must hit!
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0240;  // cold address -> will miss
    p1_valid = 1'b1;
    @(posedge clk);  // S_IDLE -> S_STREAM
    wait_cpu_setup;
    if (!p0_ready || p0_dout !== 32'hAAAA_0040 || p1_ready) begin
      $display("FAIL TDM non-blocking P0 hit during P1 miss: r0=%b d0=%h r1=%b", p0_ready, p0_dout,
               p1_ready);
      errors = errors + 1;
    end
    p0_addr = 32'h0000_0044;
    @(posedge clk);  // P0 stays in S_STREAM, P1 -> S_MREQ
    wait_cpu_setup;
    p0_valid = 1'b0;
    #1;
    if (!p0_ready || p0_dout !== 32'hAAAA_0044 || !p1_ram_valid) begin
      $display("FAIL TDM P0 hit while P1 in S_MREQ: r0=%b d0=%h mreq1=%b", p0_ready, p0_dout,
               p1_ram_valid);
      errors = errors + 1;
    end
    p1_valid = 1'b0;
    tdm_refill_4beats(1'b0, 32'd0, 1'b1, 32'h0800_0240);
    #1;
    if (!p1_ready || p1_dout !== 32'hB3BB_0240) begin
      $display("FAIL TDM P1 refill after non-blocking P0 hit: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P1 -> S_IDLE

    // 9. flush0 clears only Port 0's half: P1 keeps hitting through and after it
    wait_cpu_setup;
    p1_addr  = 32'h0800_0240;
    p1_valid = 1'b1;
    @(posedge clk);  // P1: S_IDLE -> S_STREAM
    wait_cpu_setup;
    tdm_flush0 = 1'b1;
    p1_valid   = 1'b0;
    #1;
    if (!p1_ready || p1_dout !== 32'hB3BB_0240) begin
      $display("FAIL TDM P1 hit killed by flush0: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P1: S_STREAM -> S_IDLE
    wait_cpu_setup;
    tdm_flush0 = 1'b0;
    p1_addr    = 32'h0800_0220;  // warm before flush0, must still hit
    p1_valid   = 1'b1;
    @(posedge clk);
    wait_cpu_setup;
    p1_valid = 1'b0;
    #1;
    if (!p1_ready || p1_dout !== 32'hB3BB_0220 || p1_ram_valid) begin
      $display("FAIL TDM P1 line lost after flush0: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);
    // Port 0's own lines must be gone
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;
    p0_valid = 1'b1;
    @(posedge clk);
    wait_cpu_setup;
    p0_valid = 1'b0;
    #1;
    if (p0_ready) begin
      $display("FAIL TDM P0 hit after own flush0");
      errors = errors + 1;
    end
    @(posedge clk);  // P0: S_STREAM -> S_MREQ
    tdm_refill_4beats(1'b1, 32'h0000_0040, 1'b0, 32'd0);
    @(posedge clk);  // P0: S_REFILL -> S_IDLE

    // 10. flush1 clears only Port 1's half: P0 keeps hitting, P1 misses
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;
    p0_valid = 1'b1;
    @(posedge clk);  // P0: S_IDLE -> S_STREAM
    wait_cpu_setup;
    tdm_flush1 = 1'b1;
    p0_valid   = 1'b0;
    #1;
    if (!p0_ready || p0_dout !== 32'hAAAA_0040) begin
      $display("FAIL TDM P0 hit killed by flush1: r0=%b d0=%h", p0_ready, p0_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P0: S_STREAM -> S_IDLE
    wait_cpu_setup;
    tdm_flush1 = 1'b0;
    p1_addr    = 32'h0800_0220;
    p1_valid   = 1'b1;
    @(posedge clk);
    wait_cpu_setup;
    p1_valid = 1'b0;
    #1;
    if (p1_ready) begin
      $display("FAIL TDM P1 hit after own flush1");
      errors = errors + 1;
    end
    @(posedge clk);  // P1: S_STREAM -> S_MREQ
    tdm_refill_4beats(1'b0, 32'd0, 1'b1, 32'h0800_0220);
    #1;
    if (!p1_ready || p1_dout !== 32'hB3BB_0220) begin
      $display("FAIL TDM P1 S_REFILL after flush1: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P1: S_REFILL -> S_IDLE

    // 11. Separate address spaces: P1 fetching an address warm for P0 must miss,
    //     and its refill address must be the un-partitioned one
    wait_cpu_setup;
    p1_addr  = 32'h0000_0040;
    p1_valid = 1'b1;
    @(posedge clk);
    wait_cpu_setup;
    p1_valid = 1'b0;
    #1;
    if (p1_ready) begin
      $display("FAIL TDM P1 hit on P0's line");
      errors = errors + 1;
    end
    @(posedge clk);  // P1: S_STREAM -> S_MREQ
    tdm_refill_4beats(1'b0, 32'd0, 1'b1, 32'h0000_0040);
    #1;
    if (!p1_ready || p1_dout !== 32'hBBBB_0040) begin
      $display("FAIL TDM P1 own-space refill: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);

    if (errors == 0) $display("icache_tb: ALL PASS");
    else begin
      $display("icache_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
