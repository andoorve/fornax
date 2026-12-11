// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none
`timescale 1ns / 1ps

// Exercise chip_core's completion wiring with a delayed SDRAM bridge and a
// queued NET packet. Datapath/bridge signals are driven directly; cache and NI
// state-machine behavior is tested separately by icache_tb and net_ring_tb.
module chip_quiescence_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #10 clk = ~clk;

  logic running = 1'b0;
  logic dp_idle = 1'b0;
  logic sdram_pending = 1'b0;
  logic net_bridge_pending = 1'b0;
  logic net_req = 1'b0;
  logic [1:0] net_core = 2'd0;
  logic [31:0] net_wdata = 32'd0;
  logic host_we = 1'b0;
  logic [31:0] host_wdata = 32'd0;

  // Link pads (v3): TB plays the switch. cs_n (input[5]) and mb_cs_n (input[2]) idle-high; sclk (input[3]) free-runs.
  logic [ 5:0] inputs = 6'b10_0100;
  logic [47:0] pads = 48'h0;
  wire  [47:0] bidir_out;
  wire  [47:0] bidir_oe;
  logic sclk_gen = 1'b0;
  always begin
    #10.2 sclk_gen = ~sclk_gen;
    inputs[3] = sclk_gen;
  end

  chip_core #(.NUM_INPUT_PADS(6), .NUM_BIDIR_PADS(48)) dut (
      .clk      (clk),
      .rst_n    (rst_n),
      .input_in (inputs),
      .input_pu (),
      .input_pd (),
      .bidir_in (pads),
      .bidir_out(bidir_out),
      .bidir_oe (bidir_oe),
      .bidir_cs (),
      .bidir_sl (),
      .bidir_ie (),
      .bidir_pu (),
      .bidir_pd ()
  );

`ifndef NET_RING_EN
  initial begin
    $display("chip_quiescence_tb: ALL PASS (skipped: NET_RING_EN undefined)");
    $finish;
  end
`else
  task automatic push(input logic [1:0] core, input logic [31:0] word);
    begin
      @(negedge clk);
      net_core = core;
      net_wdata = word;
      net_req = 1'b1;
      wait (dut.g_hostif.u_net_ni.core_ready === 1'b1);
      @(negedge clk);
      net_req = 1'b0;
      repeat (2) @(negedge clk);
    end
  endtask

  // ---- minimal switch BFM: standard SPI Mode 0 32-bit word pump over pads ----
  // Chip samples MOSI on sclk posedge and launches MISO on sclk negedge;
  // master captures MISO on posedge and drives next MOSI on negedge.
  reg [1279:0] cap_bits;
  reg [31:0] cap;

  task automatic spi_frame(input [1:0] op, input integer nwords, input [1279:0] tx_words,
                           input logic check_no_done);
    integer n, w2, b2;
    reg [1279:0] drv;
    begin
      drv = tx_words;
      drv[31:0] = {30'b0, op};
      @(negedge sclk_gen);
      inputs[5] = 1'b0;
      inputs[4] = drv[31];
      for (n = 0; n < 32*nwords; n++) begin
        @(posedge sclk_gen);
        w2 = n / 32;
        b2 = 31 - (n % 32);
        if (bidir_oe[47] !== 1'b1) $fatal(1, "spi_s_miso_oe not driven during frame");
        cap_bits[32*w2 + b2] = bidir_out[47];  // real chip MISO pad
        if (check_no_done && dut.g_hostif.cluster_done)
          $fatal(1, "DONE asserted while READ still in flight");
        @(negedge sclk_gen);
        w2 = (n + 1) / 32;
        b2 = 31 - ((n + 1) % 32);
        inputs[4] = (w2 < nwords) ? drv[32*w2 + b2] : 1'b0;
      end
      inputs[5] = 1'b1;
      inputs[4] = 1'b0;
      repeat (6) @(posedge clk);
      cap = cap_bits[32*(nwords-1) +: 32]; // last word captured
    end
  endtask

  task automatic spi_cfg(input [15:0] rank);
    reg [1279:0] w;
    begin
      w = '0;
      w[2*32 +: 32] = {1'b1, 1'b0, 14'd1, rank};
      spi_frame(2'd3, 4, w, 1'b0);
    end
  endtask

  task automatic spi_poll(output [10:0] pending);
    begin
      spi_frame(2'd0, 3, '0, 1'b0);       // CMD + bubble + status
      pending = cap[10:0];                // read real MISO status word
    end
  endtask

  task automatic spi_read(input integer total_words);
    begin
      spi_frame(2'd1, 2 + total_words, '0, 1'b1);  // CMD + bubble + stream
    end
  endtask

  initial begin
    force dut.mb_core_rst_n = running;
    force dut.dp_quiescent = dp_idle;
    force dut.req_valid_2x = sdram_pending;
    force dut.g_hostif.net_req_valid_2x = net_bridge_pending;
    force dut.g_hostif.u_net_ni.core_req = net_req;
    force dut.g_hostif.u_net_ni.core_id = net_core;
    force dut.g_hostif.u_net_ni.core_we = 1'b1;
    force dut.g_hostif.u_net_ni.core_addr = 3'd2;
    force dut.g_hostif.u_net_ni.core_wdata = net_wdata;
    force dut.g_hostif.u_net_ni.host_we = host_we;
    force dut.g_hostif.u_net_ni.host_sel = 1'b1;
    force dut.g_hostif.u_net_ni.host_wdata = host_wdata;

    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    running = 1'b1;
    repeat (5) @(negedge clk);

    // NET starts disabled. Leave one partial packet and one complete packet
    // in separate local buffers; the complete packet must not be discarded.
    push(2'd1, {2'b10, 16'd6, 4'b0000, 10'd2});
    push(2'd0, {2'b10, 16'd6, 4'b0000, 10'd1});
    push(2'd0, 32'd0);
    push(2'd0, 32'h1234_5678);
    if (!dut.g_hostif.u_net_ni.t_queued[0]) $fatal(1, "TX not queued");

    // Even after CPU quiescence crosses the clock boundary, a pending SDRAM
    // bridge must keep DONE low and must not start NET cleanup.
    sdram_pending = 1'b1;
    dp_idle = 1'b1;
    repeat (8) @(negedge clk);
    if (dut.g_hostif.cluster_done || dut.g_hostif.net_cleanup_q)
      $fatal(1, "completion before SDRAM bridge drained");

    net_bridge_pending = 1'b1;
    sdram_pending = 1'b0;
    repeat (8) @(negedge clk);
    if (dut.g_hostif.cluster_done || dut.g_hostif.net_cleanup_q)
      $fatal(1, "completion before NET bridge drained");
    net_bridge_pending = 1'b0;
    repeat (8) @(negedge clk);
    if (!dut.g_hostif.net_cleanup_q || dut.g_hostif.cluster_done ||
        !dut.g_hostif.u_net_ni.t_queued[0])
      $fatal(1, "queued NET traffic did not hold DONE low");
    if (dut.g_hostif.u_net_ni.t_cnt[1] != 0)
      $fatal(1, "partial TX was not cleared");

    // Switch brings link up (CFG sets LINK_OK=1), but NET is still disabled:
    // polls must report pending=0 while ENABLE=0.
    spi_cfg(16'd1);
    begin
      reg [10:0] p0;
      spi_poll(p0);
      if (p0 != 11'd0) $fatal(1, "POLL reported pending=%0d while ENABLE=0", p0);
    end

    // Enabling the network + switch polls: the queued packet drains only
    // when the switch reads it. DONE must stay low until the read
    // completes (t_sending/t_queued cleared).
    @(negedge clk);
    host_wdata = 32'd1;
    host_we = 1'b1;
    @(negedge clk);
    host_we = 1'b0;
    begin
      integer count;
      reg [10:0] pending;
      count = 0;
      while (count < 50) begin
        spi_poll(pending);
        if (pending != 0) begin
          spi_read(pending);
          if (cap_bits[4*32 +: 32] !== 32'h1234_5678)
            $fatal(1, "READ payload mismatch over pad: %h", cap_bits[4*32 +: 32]);
        end
        if (pending == 0) break;
        count = count + 1;
      end
      if (pending != 0) $fatal(1, "switch never drained queued TX");
      if (dut.g_hostif.u_net_ni.t_sending[0] || dut.g_hostif.u_net_ni.t_queued[0])
        $fatal(1, "TX not freed after READ");
      count = 0;
      while (!dut.g_hostif.cluster_done && count < 2000) begin
        @(negedge clk);
        count = count + 1;
      end
      if (!dut.g_hostif.cluster_done) $fatal(1, "DONE never asserted");
      if (|dut.g_hostif.u_net_ni.t_sending || |dut.g_hostif.u_net_ni.t_queued)
        $fatal(1, "DONE before local TX finished");
    end
    repeat (8) @(negedge clk);
    if (!dut.g_hostif.cluster_done || !dut.g_hostif.u_mailbox.done_i)
      $fatal(1, "mailbox DONE was not stable");

    // HALT keeps local cleanup active; the next RUN releases it.
    running = 1'b0;
    dp_idle = 1'b0;
    repeat (8) @(negedge clk);
    if (dut.g_hostif.cluster_done || !dut.g_hostif.net_cleanup_q)
      $fatal(1, "cleanup was not retained across HALT");
    running = 1'b1;
    repeat (8) @(negedge clk);
    if (dut.g_hostif.net_cleanup_q || dut.g_hostif.cluster_done)
      $fatal(1, "cleanup did not release on RUN");

    $display("chip_quiescence_tb: ALL PASS");
    $finish;
  end

  initial begin
    #1_000_000;
    $fatal(1, "chip_quiescence_tb timeout");
  end
`endif // NET_RING_EN
endmodule
`default_nettype wire
