// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

// Starvation test for the in-datapath SDRAM arbiter (src/datapath.sv).
//
// The arbiter is not a separate module, so this tb instantiates the full
// datapath and forces its 5 arbiter request wires into a worst-case storm:
// all 4 LSU ports and the single shared IMiss port hold a request valid
// forever. Under the class rule the IMiss (prefetch) port should starve --
// unless the escape valve fires: any port waiting >= ESC_THRESH (64) cycles
// escapes its rank and gets served.
//
// Checks (per arbiter port, tb-side wait counters, independent of the DUT's
// esc_wait logic):
//   1. No port ever waits longer than WAIT_BOUND cycles.
//   2. The escape valve actually fired at least once on an IMiss port
//      (esc_wait reached ESC_THRESH), proving the test exercised the
//      mechanism rather than a workload too gentle to need it.
//   3. Both classes got grants (workload was live on both sides).
//
// WAIT_BOUND derivation: once a port crosses ESC_THRESH it is picked at the
// next free arb slot; worst case it queues behind the other escapees
// (NUM_CORES-1 burst services of <= ~8 cycles each) plus RR slack, so
// ESC_THRESH + 32 covers it. The old age-based arbiter would hang this tb
// at the TIMEOUT watchdog instead.

module arb_starve_tb;

  localparam integer NUM_PORTS = 5;   // ports 0..3 = LSU[0..3], port 4 = IMiss
  localparam integer ESC_THRESH = 64;
  localparam integer WAIT_BOUND = ESC_THRESH + 32;
  localparam integer RUN_CYCLES = 3000;
  localparam integer TIMEOUT    = 10000;

  // 2x clock (clk_2x) and 1x gated CPU clock (clk) matching chip_core.sv
  logic clk_2x = 1'b0;
  logic rst_n  = 1'b0;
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

  logic [27:0] sdram_addr;
  logic [31:0] sdram_din;
  logic [ 3:0] sdram_wmask;
  logic        sdram_valid;
  logic        sdram_burst4;
  logic [31:0] sdram_dout = 32'd0;
  logic        sdram_ready = 1'b0;

  datapath #(
      .NUM_CORES(4)
  ) u_dut (
      .clk         (clk),
      .clk_2x      (clk_2x),
      .clk_div_en  (clk_div_en),
      .rst_n       (rst_n),
      .entry_pc    (32'h0000_0000),
      .sdram_addr  (sdram_addr),
      .sdram_din   (sdram_din),
      .sdram_wmask (sdram_wmask),
      .sdram_valid (sdram_valid),
      .sdram_burst4(sdram_burst4),
      .sdram_dout  (sdram_dout),
      .sdram_ready (sdram_ready)
  );

  // Fixed-latency SDRAM responder (same shape as datapath_tb's model, no
  // memory needed: downstream consumers of rdata are irrelevant here).
  logic [1:0] wait_cnt   = 2'd0;
  logic [1:0] burst_beat = 2'd0;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      sdram_ready <= 1'b0;
      wait_cnt    <= 2'd0;
      burst_beat  <= 2'd0;
    end else begin
      sdram_ready <= 1'b0;
      if (sdram_valid && sdram_burst4 && (burst_beat != 2'd0)) begin
        sdram_ready <= 1'b1;
        burst_beat  <= burst_beat + 2'd1;
      end else if (sdram_valid && !sdram_ready) begin
        if (wait_cnt == 2'd1) begin
          sdram_ready <= 1'b1;
          wait_cnt    <= 2'd0;
          burst_beat  <= sdram_burst4 ? 2'd1 : 2'd0;
        end else begin
          wait_cnt <= wait_cnt + 2'd1;
        end
      end else begin
        wait_cnt   <= 2'd0;
        burst_beat <= 2'd0;
      end
    end
  end

  // ------------------------------------------------------------------
  // Storm stimulus: force all 5 arbiter ports valid forever. Ports 0-3
  // look like stores (wmask=1111), port 4 like a prefetch read.
  // ------------------------------------------------------------------
  genvar g;
  generate
    for (g = 0; g < 4; g++) begin : gen_storm
      initial force u_dut.port_valid[g]        = 1'b1;
      initial force u_dut.port_wmask[g]        = 4'b1111;
      initial force u_dut.port_din[g]          = 32'hA5C0_0000 + g;
      initial force u_dut.port_addr[g]         = 28'h0800000 + g * 4;
    end
    initial force u_dut.port_valid[4]        = 1'b1;
    initial force u_dut.port_addr[4]         = 28'h0900000;
  endgenerate

  // ------------------------------------------------------------------
  // Monitor: per-port wait counters sampled from the DUT's own view of
  // grants, plus escape-fire detection on the IMiss ports.
  // ------------------------------------------------------------------
  logic [NUM_PORTS-1:0] port_valid_bus;

  always_comb begin
    for (int p = 0; p < NUM_PORTS; p++) port_valid_bus[p] = u_dut.port_valid[p];
  end

  integer wait_cnt_port [0:NUM_PORTS-1];
  integer max_wait      [0:NUM_PORTS-1];
  integer grants        [0:NUM_PORTS-1];
  integer escapes       = 0;
  integer cycles        = 0;
  integer errors        = 0;
  logic   running       = 1'b0;

  initial begin
    for (int p = 0; p < NUM_PORTS; p++) begin
      wait_cnt_port[p] = 0;
      max_wait[p]      = 0;
      grants[p]        = 0;
    end
  end

  always_ff @(posedge clk) begin
    if (running && rst_n) begin
      cycles <= cycles + 1;
      for (int p = 0; p < NUM_PORTS; p++) begin
        if (u_dut.arb_busy && (u_dut.arb_grant_q == 3'(p))) begin
          grants[p] <= grants[p] + 1;
          wait_cnt_port[p] <= 0;
        end else if (port_valid_bus[p]) begin
          wait_cnt_port[p] <= wait_cnt_port[p] + 1;
          if (wait_cnt_port[p] + 1 > max_wait[p])
            max_wait[p] <= wait_cnt_port[p] + 1;
        end else begin
          wait_cnt_port[p] <= 0;
        end
        // escape fires when the IMiss port's own counter reaches the threshold
        if (p == 4 && u_dut.esc_wait[p] == 8'd64) escapes <= escapes + 1;
      end
    end else begin
      for (int p = 0; p < NUM_PORTS; p++) wait_cnt_port[p] <= 0;
    end
  end

  initial begin
    string vcd_file;
    if ($value$plusargs("VCD=%s", vcd_file)) begin
      $dumpfile(vcd_file);
      $dumpvars(0, arb_starve_tb);
    end
    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (4) @(posedge clk);
    running = 1'b1;
    repeat (RUN_CYCLES) @(posedge clk);
    running = 1'b0;

    $display("------------------------------------------------------------");
    $display("Arbiter starvation test: %0d cycles, ESC_THRESH=%0d, bound=%0d",
             cycles, ESC_THRESH, WAIT_BOUND);
    $display("Port | class | grants | max wait");
    for (int p = 0; p < NUM_PORTS; p++) begin
      $display("  %0d  |  %0s   |  %0d    |  %0d%s",
               p, (p < 4) ? "LSU" : "IMs", grants[p], max_wait[p],
               (max_wait[p] > WAIT_BOUND) ? "  <-- OVER BOUND" : "");
    end
    $display("Escape-valve firings observed (IMiss esc_wait hit %0d): %0d",
             ESC_THRESH, escapes);
    $display("------------------------------------------------------------");

    for (int p = 0; p < NUM_PORTS; p++) begin
      if (max_wait[p] > WAIT_BOUND) begin
        $display("FAIL: port %0d waited %0d cycles > bound %0d (starvation)",
                 p, max_wait[p], WAIT_BOUND);
        errors++;
      end
      if (grants[p] == 0) begin
        $display("FAIL: port %0d never granted (workload not live)", p);
        errors++;
      end
    end
    if (escapes == 0) begin
      $display("FAIL: escape valve never fired -- workload too gentle to exercise it");
      errors++;
    end
    if (cycles >= TIMEOUT) begin
      $display("FAIL: watchdog timeout");
      errors++;
    end

    if (errors == 0) $display("arb_starve_tb: ALL PASS (escape valve fired %0d times)", escapes);
    else begin
      $display("arb_starve_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

endmodule
