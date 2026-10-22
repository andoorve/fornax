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
      .NUM_SETS  (256),
      .LINE_BYTES(4),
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
      .NUM_SETS  (256),
      .LINE_BYTES(4),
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
    // 1. Cold miss on 0x0000_0010
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "cold_miss_0x10");
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL cold miss did not request RAM");
      errors = errors + 1;
    end

    // 2. Warm hit on 0x0000_0010 (must not access RAM)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "warm_hit_0x10");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm hit accessed RAM");
      errors = errors + 1;
    end

    // 3. Conflict miss (same set index, different tag: +1024 bytes = +0x400)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "conflict_miss_0x410");
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL conflict miss did not request RAM");
      errors = errors + 1;
    end
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "warm_hit_0x410");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm hit 0x410 accessed RAM");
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
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL post-flush access did not miss");
      errors = errors + 1;
    end

    // =========================================================================
    // Part 2: 2x-Clocked Dual-Port TDM Mode (TDM_DUAL = 1)
    // =========================================================================
    // 5. Simultaneous cold misses on Port 0 (0x0020) and Port 1 (0x0220)
    wait_cpu_setup;
    p0_addr  = 32'h0000_0020;
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0220;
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
    wait_cpu_setup;
    if (!p0_ram_valid || !p1_ram_valid || p0_ram_addr !== 32'h0000_0020 ||
        p1_ram_addr !== 32'h0800_0220) begin
      $display("FAIL TDM concurrent S_MREQ: v0=%b a0=%h v1=%b a1=%h", p0_ram_valid, p0_ram_addr,
               p1_ram_valid, p1_ram_addr);
      errors = errors + 1;
    end

    // Complete both refills on the same cycle
    p0_ram_rdata = 32'hAAAA_0020;
    p0_ram_ready = 1'b1;
    p1_ram_rdata = 32'hBBBB_0220;
    p1_ram_ready = 1'b1;
    @(posedge clk);  // Both transition S_MREQ -> S_REFILL
    wait_cpu_setup;
    p0_ram_ready = 1'b0;
    p1_ram_ready = 1'b0;
    #1;
    if (!p0_ready || !p1_ready || p0_dout !== 32'hAAAA_0020 || p1_dout !== 32'hBBBB_0220) begin
      $display("FAIL TDM S_REFILL data: r0=%b d0=%h r1=%b d1=%h", p0_ready, p0_dout, p1_ready,
               p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // Both transition S_REFILL -> S_IDLE

    // 6. Simultaneous 1-cycle warm hits on Port 0 (0x0020) and Port 1 (0x0220)
    wait_cpu_setup;
    p0_addr  = 32'h0000_0020;
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0220;
    p1_valid = 1'b1;
    @(posedge clk);  // S_IDLE -> S_STREAM (Port 0 reads on even 2x edge, Port 1 on odd 2x edge)
    wait_cpu_setup;
    p0_valid = 1'b0;
    p1_valid = 1'b0;
    #1;
    if (!p0_ready || !p1_ready || p0_dout !== 32'hAAAA_0020 || p1_dout !== 32'hBBBB_0220 ||
        p0_ram_valid || p1_ram_valid) begin
      $display("FAIL TDM simultaneous warm hit: r0=%b d0=%h r1=%b d1=%h", p0_ready, p0_dout,
               p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // Return to S_IDLE

    // 7. Non-blocking test: Port 0 misses on 0x0040 while Port 1 hits on 0x0220!
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;  // cold address -> will miss
    p0_valid = 1'b1;
    p1_addr  = 32'h0800_0220;  // warm address -> must hit!
    p1_valid = 1'b1;
    @(posedge clk);  // S_IDLE -> S_STREAM
    wait_cpu_setup;
    // Port 0 misses (!p0_ready), while Port 1 hits (p1_ready && p1_dout == 0xBBBB_0220)
    if (p0_ready || !p1_ready || p1_dout !== 32'hBBBB_0220) begin
      $display("FAIL TDM non-blocking P1 hit during P0 miss: r0=%b r1=%b d1=%h", p0_ready,
               p1_ready, p1_dout);
      errors = errors + 1;
    end
    // Keep Port 1 streaming hits while Port 0 is stalled in S_MREQ!
    @(posedge clk);  // P0 -> S_MREQ, P1 stays in S_STREAM
    wait_cpu_setup;
    p1_valid = 1'b0;
    #1;
    if (!p0_ram_valid || !p1_ready || p1_dout !== 32'hBBBB_0220) begin
      $display("FAIL TDM P1 hit while P0 in S_MREQ: mreq0=%b r1=%b d1=%h", p0_ram_valid, p1_ready,
               p1_dout);
      errors = errors + 1;
    end
    // Now complete Port 0's miss
    p0_valid     = 1'b0;
    p0_ram_rdata = 32'hAAAA_0040;
    p0_ram_ready = 1'b1;
    @(posedge clk);  // P0 -> S_REFILL, P1 -> S_IDLE
    wait_cpu_setup;
    p0_ram_ready = 1'b0;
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
    @(posedge clk);  // P0 stays in S_STREAM, P1 -> S_MREQ
    wait_cpu_setup;
    p0_valid = 1'b0;
    #1;
    if (!p0_ready || p0_dout !== 32'hAAAA_0040 || !p1_ram_valid) begin
      $display("FAIL TDM P0 hit while P1 in S_MREQ: r0=%b d0=%h mreq1=%b", p0_ready, p0_dout,
               p1_ram_valid);
      errors = errors + 1;
    end
    p1_valid     = 1'b0;
    p1_ram_rdata = 32'hBBBB_0240;
    p1_ram_ready = 1'b1;
    @(posedge clk);  // P0 -> S_IDLE, P1 -> S_REFILL
    wait_cpu_setup;
    p1_ram_ready = 1'b0;
    #1;
    if (!p1_ready || p1_dout !== 32'hBBBB_0240) begin
      $display("FAIL TDM P1 refill after non-blocking P0 hit: r1=%b d1=%h", p1_ready, p1_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P1 -> S_IDLE

    // 9. Asymmetric flush0 (Port 0 executes FENCE.I while Port 1 is in S_STREAM):
    //    Port 1 must NOT drop to S_IDLE; it must transition S_STREAM -> S_MREQ and refill!
    wait_cpu_setup;
    p1_addr  = 32'h0800_0240;  // currently warm in cache
    p1_valid = 1'b1;
    @(posedge clk);  // P1: S_IDLE -> S_STREAM (clocks 0x0800_0240 on odd 2x edge)
    wait_cpu_setup;
    // Now assert tdm_flush0 = 1 (Port 0 FENCE.I) while P1 is in S_STREAM
    tdm_flush0 = 1'b1;
    p1_valid   = 1'b0;
    @(posedge clk);  // Odd 2x edge after this or during flush clears valid0
    wait_cpu_setup;
    tdm_flush0 = 1'b0;
    // Wait for P1 to enter S_MREQ (if P1 hit before flush edge, launch one more P1 access)
    wait_cpu_setup;
    p1_addr  = 32'h0800_0220;  // was warm before flush0, must miss now!
    p1_valid = 1'b1;
    @(posedge clk);  // P1: S_IDLE -> S_STREAM
    wait_cpu_setup;
    p1_valid = 1'b0;
    if (p1_ready) begin
      $display("FAIL TDM P1 hit after P0 flush0");
      errors = errors + 1;
    end
    @(posedge clk);  // P1: S_STREAM -> S_MREQ
    wait_cpu_setup;
    if (!p1_ram_valid || p1_ram_addr !== 32'h0800_0220) begin
      $display("FAIL TDM P1 did not enter S_MREQ after flush0: v1=%b a1=%h", p1_ram_valid,
               p1_ram_addr);
      errors = errors + 1;
    end
    p1_ram_rdata = 32'hBBBB_0220;
    p1_ram_ready = 1'b1;
    @(posedge clk);  // P1: S_MREQ -> S_REFILL
    wait_cpu_setup;
    p1_ram_ready = 1'b0;
    @(posedge clk);  // P1: S_REFILL -> S_IDLE

    // 10. Asymmetric flush1 (Port 1 asserts flush1 while Port 0 is in S_STREAM):
    //     Port 0 must transition S_STREAM -> S_MREQ and refill without dropping to S_IDLE!
    wait_cpu_setup;
    p0_addr  = 32'h0000_0040;  // warm address for P0
    p0_valid = 1'b1;
    @(posedge clk);  // P0: S_IDLE -> S_STREAM (clocks 0x0040 at posedge clk)
    // Assert tdm_flush1 during this cycle so odd 2x edge flushes cache_I & p0_hit_hold
    #1;
    tdm_flush1 = 1'b1;
    wait_cpu_setup;
    p0_valid = 1'b0;
    #1;
    if (p0_ready) begin
      $display("FAIL TDM P0 falsely hit during P1 flush1");
      errors = errors + 1;
    end
    @(posedge clk);  // P0 must transition S_STREAM -> S_MREQ (NOT S_IDLE!)
    wait_cpu_setup;
    tdm_flush1 = 1'b0;
    #1;
    if (!p0_ram_valid || p0_ram_addr !== 32'h0000_0040) begin
      $display("FAIL TDM P0 did not transition S_STREAM->S_MREQ on flush1: v0=%b a0=%h",
               p0_ram_valid, p0_ram_addr);
      errors = errors + 1;
    end
    p0_ram_rdata = 32'hAAAA_0040;
    p0_ram_ready = 1'b1;
    @(posedge clk);  // P0: S_MREQ -> S_REFILL
    wait_cpu_setup;
    p0_ram_ready = 1'b0;
    #1;
    if (!p0_ready || p0_dout !== 32'hAAAA_0040) begin
      $display("FAIL TDM P0 S_REFILL after flush1: r0=%b d0=%h", p0_ready, p0_dout);
      errors = errors + 1;
    end
    @(posedge clk);  // P0: S_REFILL -> S_IDLE

    if (errors == 0) $display("icache_tb: ALL PASS");
    else begin
      $display("icache_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
