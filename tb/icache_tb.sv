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
      .cpu_halted_i   (cpu_halted),
      .cpu_addr_i     (cpu_addr_i),
      .cpu_dout_o     (cpu_dout_o),
      .cpu_ready_o    (cpu_ready_o),
      .ram_addr_o     (ram_addr_o),
      .ram_rdata_i    (ram_rdata_i),
      .ram_valid_o    (ram_valid_o),
      .ram_ready_i    (ram_ready_i),
      .flush1_i       (1'b0),
      .cpu1_halted_i  (1'b0),
      .cpu1_addr_i    (32'd0),
      .cpu1_dout_o    (),
      .cpu1_ready_o   (),
      .ram1_addr_o    (),
      .ram1_rdata_i   (32'd0),
      .ram1_valid_o   (),
      .ram1_ready_i   (1'b0)
  );

  // Backing RAM model for DUT 0: 2-cycle latency on ram_valid_o.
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

  // -------------------------------------------------------------------------
  // DUT 1: 2-Way 2x-Clocked TDM Dual-Port icache (TDM_DUAL = 1)
  // -------------------------------------------------------------------------
  logic        tdm_flush0 = 1'b0;
  logic        tdm_flush1 = 1'b0;
  logic        tdm_halted0 = 1'b0;
  logic        tdm_halted1 = 1'b0;
  logic [31:0] p0_addr = 32'd0;
  logic [31:0] p0_dout;
  logic        p0_ready;
  logic [31:0] p0_ram_addr;
  logic [31:0] p0_ram_rdata = 32'd0;
  logic        p0_ram_valid;
  logic        p0_ram_ready = 1'b0;

  logic [31:0] p1_addr = 32'd0;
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
      .cpu_halted_i   (tdm_halted0),
      .cpu_addr_i     (p0_addr),
      .cpu_dout_o     (p0_dout),
      .cpu_ready_o    (p0_ready),
      .ram_addr_o     (p0_ram_addr),
      .ram_rdata_i    (p0_ram_rdata),
      .ram_valid_o    (p0_ram_valid),
      .ram_ready_i    (p0_ram_ready),
      .flush1_i       (tdm_flush1),
      .cpu1_halted_i  (tdm_halted1),
      .cpu1_addr_i    (p1_addr),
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
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      @(posedge clk);  // latch cache_re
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

  // -------------------------------------------------------------------------
  // TDM refill models: automatic 2-cycle-latency serving with per-beat
  // address checking against the armed expected line base ('x = no check).
  // -------------------------------------------------------------------------
  logic [31:0] tdm_armed_base_p0 = 'x;
  logic [31:0] tdm_armed_base_p1 = 'x;
  integer      p0_ram_req_cnt = 0;
  integer      p1_ram_req_cnt = 0;
  logic [1:0]  p0_wait = 2'd0;
  logic [1:0]  p1_wait = 2'd0;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      p0_ram_ready <= 1'b0;
      p0_wait      <= 2'd0;
    end else begin
      p0_ram_ready <= 1'b0;
      if (p0_ram_valid && !p0_ram_ready) begin
        if (p0_wait == 2'd2) begin
          p0_ram_ready  <= 1'b1;
          p0_ram_rdata  <= 32'hAAAA_0000 ^ p0_ram_addr;
          p0_ram_req_cnt <= p0_ram_req_cnt + 1;
          p0_wait       <= 2'd0;
          if (^tdm_armed_base_p0 !== 1'bx &&
              (p0_ram_addr < tdm_armed_base_p0 ||
               p0_ram_addr >= tdm_armed_base_p0 + 16)) begin
            $display("FAIL TDM P0 beat addr %h outside armed base %h", p0_ram_addr,
                     tdm_armed_base_p0);
            errors = errors + 1;
          end
        end else begin
          p0_wait <= p0_wait + 2'd1;
        end
      end else begin
        p0_wait <= 2'd0;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      p1_ram_ready <= 1'b0;
      p1_wait      <= 2'd0;
    end else begin
      p1_ram_ready <= 1'b0;
      if (p1_ram_valid && !p1_ram_ready) begin
        if (p1_wait == 2'd2) begin
          p1_ram_ready  <= 1'b1;
          p1_ram_rdata  <= 32'hBBBB_0000 ^ p1_ram_addr;
          p1_ram_req_cnt <= p1_ram_req_cnt + 1;
          p1_wait       <= 2'd0;
          if (^tdm_armed_base_p1 !== 1'bx &&
              (p1_ram_addr < tdm_armed_base_p1 ||
               p1_ram_addr >= tdm_armed_base_p1 + 16)) begin
            $display("FAIL TDM P1 beat addr %h outside armed base %h", p1_ram_addr,
                     tdm_armed_base_p1);
            errors = errors + 1;
          end
        end else begin
          p1_wait <= p1_wait + 2'd1;
        end
      end else begin
        p1_wait <= 2'd0;
      end
    end
  end

  // Fetch one word through a TDM port: drive addr+valid, wait for the
  // certified-ready beat, check data. Valid is an accept indication and is
  // held until the word is taken.
  task tdm_fetch_p0(input logic [31:0] addr, input logic [31:0] exp_data,
                    input logic [8*24:1] name);
    begin
      @(negedge clk);
      p0_addr  = addr;
      // The word for the new address arrives certified once the pipeline
      // drains; wait for ready with the expected data (X-safe).
      while (!(p0_ready && p0_dout === exp_data)) @(posedge clk);
      @(negedge clk);
      if (p0_dout !== exp_data) begin
        $display("FAIL %0s: addr=%h got=%h exp=%h", name, addr, p0_dout, exp_data);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  task tdm_fetch_p1(input logic [31:0] addr, input logic [31:0] exp_data,
                    input logic [8*24:1] name);
    begin
      @(negedge clk);
      p1_addr  = addr;
      // The word for the new address arrives certified once the pipeline
      // drains; wait for ready with the expected data (X-safe).
      while (!(p1_ready && p1_dout === exp_data)) @(posedge clk);
      @(negedge clk);
      if (p1_dout !== exp_data) begin
        $display("FAIL %0s: addr=%h got=%h exp=%h", name, addr, p1_dout, exp_data);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  integer prev_cnt;
  integer prev_p0_cnt;
  integer prev_p1_cnt;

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
    $display("[q] dut0 refill started t=%0t", $time);
    wait (ram_valid_o === 1'b0);
    $display("[q] dut0 refill done t=%0t", $time);
    repeat (3) @(posedge clk);
    wait (p0_ram_valid === 1'b0);
    wait (p1_ram_valid === 1'b0);
    repeat (3) @(posedge clk);
    repeat (3) @(posedge clk);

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
    // 4b. Flush during refill (fill_aborted_q): the aborted refill must never
    // set valid0 with pre-flush data, and the line must re-miss after.
    // =========================================================================
    begin : flush_during_refill_tests
      integer f;
      integer wait_beats;
      for (f = 0; f < 2; f++) begin
        wait_beats = (f == 0) ? 2 : 6;  // early vs late mid-refill flush
        ram_bad = 1'b1;
        @(negedge clk);
        cpu_addr_i = 32'h0000_0500 + (f << 6);
        wait (ram_valid_o === 1'b1);
        repeat (wait_beats) @(posedge clk);
        flush = 1'b1;
        ram_bad = 1'b0;  // backing RAM now holds the GOOD pattern
        @(posedge clk);
        @(negedge clk);
        flush = 1'b0;
        wait (ram_valid_o === 1'b0);
        repeat (4) @(posedge clk);
        // the aborted line must NOT be valid: next access re-misses (4 beats)
        // and returns the GOOD pattern (a stale BAD0 line would fail the data
        // check inside icache_fetch)
        prev_cnt = ram_req_cnt;
        icache_fetch(32'h0000_0500 + (f << 6), 32'hC0DE_0500 + (f << 6),
                     "flush_during_refill");
        if (ram_req_cnt !== prev_cnt + 4) begin
          $display("FAIL flush_during_refill (f=%0d): expected 4 refill beats, got %0d",
                   f, ram_req_cnt - prev_cnt);
          errors = errors + 1;
        end
      end
    end

    // =========================================================================
    // Part 2: 2x-Clocked Dual-Port TDM Mode (TDM_DUAL = 1)
    // New contract: ready certifies the word for the address driven last
    // cycle; valid is an accept indication. Refills are served by automatic
    // 2-cycle-latency models that also check the per-beat DRAM addresses.
    // =========================================================================
    // 5. Simultaneous cold misses on Port 0 (0x0024, word 1) and Port 1
    //    (0x0800_0228, word 2): independent refills, correct data, correct
    //    un-partitioned DRAM addresses (checked by the beat models).
    prev_cnt = p0_ram_req_cnt;
    tdm_armed_base_p0 = 32'h0000_0020;
    tdm_fetch_p0(32'h0000_0024, 32'hAAAA_0024, "tdm_cold_p0_0x24");
    tdm_armed_base_p0 = 'x;
    if (p0_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P0 cold miss beat count: %0d", p0_ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end
    prev_cnt = p1_ram_req_cnt;
    tdm_armed_base_p1 = 32'h0800_0220;
    tdm_fetch_p1(32'h0800_0228, 32'hB3BB_0228, "tdm_cold_p1_0x228");
    tdm_armed_base_p1 = 'x;
    if (p1_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P1 cold miss beat count: %0d", p1_ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end

    // 6. Concurrent streaming hits across all 4 words of both refilled lines
    //    (1-CPI both ports, no RAM traffic).
    prev_cnt = p0_ram_req_cnt;
    prev_p1_cnt = p1_ram_req_cnt;
    for (int w = 0; w < 4; w = w + 1) begin
      tdm_fetch_p0(32'h0000_0020 + (w << 2), 32'hAAAA_0020 + (w << 2),
                   "tdm_warm_p0");
      tdm_fetch_p1(32'h0800_0220 + (w << 2), 32'hB3BB_0220 + (w << 2),
                   "tdm_warm_p1");
    end
    if (p0_ram_req_cnt !== prev_cnt || p1_ram_req_cnt !== prev_p1_cnt) begin
      $display("FAIL TDM warm hits accessed RAM: p0 %0d->%0d p1 %0d->%0d",
               prev_cnt, p0_ram_req_cnt, prev_p1_cnt, p1_ram_req_cnt);
      errors = errors + 1;
    end

    // 7. Non-blocking: Port 0 misses on 0x0040 while Port 1 keeps hitting
    //    its refilled line.
    prev_cnt = p0_ram_req_cnt;
    tdm_armed_base_p0 = 32'h0000_0040;
    fork
      tdm_fetch_p0(32'h0000_0040, 32'hAAAA_0040, "tdm_miss_p0_0x40");
      begin
        for (int w = 0; w < 4; w = w + 1) begin
          tdm_fetch_p1(32'h0800_0220 + (w << 2), 32'hB3BB_0220 + (w << 2),
                       "tdm_hit_p1_during_p0_miss");
        end
      end
    join
    tdm_armed_base_p0 = 'x;
    if (p0_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P0 miss beat count: %0d", p0_ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end

    // 8. Reverse non-blocking: Port 1 misses on 0x0800_0240 while Port 0
    //    streams hits on 0x0040..0x004C.
    prev_cnt = p1_ram_req_cnt;
    tdm_armed_base_p1 = 32'h0800_0240;
    fork
      tdm_fetch_p1(32'h0800_0240, 32'hB3BB_0240, "tdm_miss_p1_0x240");
      begin
        for (int w = 0; w < 4; w = w + 1) begin
          tdm_fetch_p0(32'h0000_0040 + (w << 2), 32'hAAAA_0040 + (w << 2),
                       "tdm_hit_p0_during_p1_miss");
        end
      end
    join
    tdm_armed_base_p1 = 'x;
    if (p1_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P1 miss beat count: %0d", p1_ram_req_cnt - prev_cnt);
      errors = errors + 1;
    end

    // 9. Ready holds while the address is held (contract core promise):
    //    park Port 0 on a warm word across Port 1 miss traffic; ready and
    //    data must stay stable every cycle.
    begin
      int stable_errs;
      stable_errs = 0;
      tdm_armed_base_p1 = 32'h0800_0220;
      @(negedge clk);
      p0_addr  = 32'h0000_0024;
      p1_addr  = 32'h0800_0220;
      while (!(p0_ready && p0_dout === 32'hAAAA_0024)) @(posedge clk);
      repeat (12) begin
        @(posedge clk);
        @(negedge clk);
        if (!p0_ready || p0_dout !== 32'hAAAA_0024) stable_errs = stable_errs + 1;
      end
      tdm_armed_base_p1 = 'x;
      if (stable_errs != 0) begin
        $display("FAIL TDM ready hold across P1 traffic: %0d bad cycles", stable_errs);
        errors = errors + 1;
      end
      @(posedge clk);
    end

    // 10. flush0 clears only Port 0's half: P1 keeps hitting through it.
    // The real fetch drives its post-fence want before the fence retires, so
    // drive p0's new address here: the flush-window miss trigger then
    // prefetches the RIGHT line (one 4-beat refill total).
    @(negedge clk);
    p0_addr  = 32'h0000_0040;
    p1_addr  = 32'h0800_0240;
    prev_cnt = p0_ram_req_cnt;
    prev_p1_cnt = p1_ram_req_cnt;
    @(posedge clk);
    @(negedge clk);
    tdm_flush0 = 1'b1;
    @(posedge clk);
    @(negedge clk);
    tdm_flush0 = 1'b0;
    @(posedge clk);      // let a full clk pass so p1's held cert/data refresh
    @(negedge clk);
    if (!p1_ready || p1_dout !== 32'hB3BB_0240) begin
      $display("FAIL TDM P1 hit killed by flush0: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    // Port 0's own lines must be gone: the flush-window prefetch is the only
    // refill (exactly 4 beats), and the word is ready on first ask.
    tdm_fetch_p0(32'h0000_0040, 32'hAAAA_0040, "tdm_p0_after_flush0");
    if (p0_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P0 did not refill after own flush0: %0d (cnt=%0d prev=%0d)",
               p0_ram_req_cnt - prev_cnt, p0_ram_req_cnt, prev_cnt);
      errors = errors + 1;
    end

    // 11. flush1 clears only Port 1's half: P0 keeps hitting, P1 misses.
    // Drive p1's post-fence want before the flush (same prefetch contract).
    @(negedge clk);
    p1_addr  = 32'h0800_0220;
    p0_addr  = 32'h0000_0040;
    @(posedge clk);
    @(negedge clk);
    tdm_flush1 = 1'b1;
    @(posedge clk);
    @(negedge clk);
    tdm_flush1 = 1'b0;
    prev_cnt = p1_ram_req_cnt;
    tdm_armed_base_p1 = 32'h0800_0220;
    fork
      tdm_fetch_p1(32'h0800_0220, 32'hB3BB_0220, "tdm_p1_after_flush1");
      begin
        repeat (4) begin
          tdm_fetch_p0(32'h0000_0040, 32'hAAAA_0040, "tdm_p0_hit_through_flush1");
        end
      end
    join
    tdm_armed_base_p1 = 'x;
    if (p1_ram_req_cnt !== prev_cnt + 4) begin
      $display("FAIL TDM P1 did not refill after own flush1: %0d (cnt=%0d prev=%0d)",
               p1_ram_req_cnt - prev_cnt, p1_ram_req_cnt, prev_cnt);
      errors = errors + 1;
    end

    // 12. Separate address spaces: P1 fetching an address warm for P0 must
    //     miss and refill from its own un-partitioned address range.
    tdm_armed_base_p1 = 32'h0000_0040;
    tdm_fetch_p1(32'h0000_0040, 32'hBBBB_0040, "tdm_p1_own_space_0x40");
    tdm_armed_base_p1 = 'x;

    // Halt suppresses new misses, but does not cancel an accepted refill.
    @(negedge clk);
    cpu_halted = 1'b1;
    tdm_halted0 = 1'b1;
    tdm_halted1 = 1'b1;
    cpu_addr_i = 32'h0000_9000;
    p0_addr = 32'h0000_8000;
    p1_addr = 32'h0000_8080;
    prev_cnt = ram_req_cnt;
    prev_p0_cnt = p0_ram_req_cnt;
    prev_p1_cnt = p1_ram_req_cnt;
    repeat (40) @(negedge clk);
    if (ram_valid_o || p0_ram_valid || p1_ram_valid || ram_req_cnt != prev_cnt ||
        p0_ram_req_cnt != prev_p0_cnt || p1_ram_req_cnt != prev_p1_cnt) begin
      $display("FAIL halted cache issued a new refill");
      errors = errors + 1;
    end

    cpu_halted = 1'b0;
    tdm_halted0 = 1'b0;
    tdm_halted1 = 1'b0;
    begin
      integer wait_cycles;
      wait_cycles = 0;
      while (!(ram_valid_o && p0_ram_valid && p1_ram_valid) && wait_cycles < 100) begin
        @(negedge clk);
        wait_cycles = wait_cycles + 1;
      end
      if (wait_cycles == 100) begin
        $display("FAIL cold refills did not start");
        errors = errors + 1;
      end
    end
    cpu_halted = 1'b1;
    tdm_halted0 = 1'b1;
    tdm_halted1 = 1'b1;
    repeat (60) @(negedge clk);
    if (ram_valid_o || p0_ram_valid || p1_ram_valid || ram_req_cnt != prev_cnt + 4 ||
        p0_ram_req_cnt != prev_p0_cnt + 4 || p1_ram_req_cnt != prev_p1_cnt + 4) begin
      $display("FAIL halted cache did not finish its accepted refill exactly once");
      errors = errors + 1;
    end

    // Either TDM port can continue independently while its peer is halted.
    prev_p0_cnt = p0_ram_req_cnt;
    prev_p1_cnt = p1_ram_req_cnt;
    p0_addr = 32'h0000_9000;
    p1_addr = 32'h0000_8100;
    tdm_halted1 = 1'b0;
    repeat (70) @(negedge clk);
    if (p0_ram_req_cnt != prev_p0_cnt || p1_ram_req_cnt != prev_p1_cnt + 4) begin
      $display("FAIL TDM P1 did not progress while P0 was halted");
      errors = errors + 1;
    end
    prev_p0_cnt = p0_ram_req_cnt;
    prev_p1_cnt = p1_ram_req_cnt;
    tdm_halted1 = 1'b1;
    p0_addr = 32'h0000_A000;
    p1_addr = 32'h0000_A080;
    tdm_halted0 = 1'b0;
    repeat (70) @(negedge clk);
    if (p0_ram_req_cnt != prev_p0_cnt + 4 || p1_ram_req_cnt != prev_p1_cnt) begin
      $display("FAIL TDM P0 did not progress while P1 was halted");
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
