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

  chip_core #(.NUM_INPUT_PADS(2), .NUM_BIDIR_PADS(52)) dut (
      .clk      (clk),
      .rst_n    (rst_n),
      .input_in (2'b0),
      .input_pu (),
      .input_pd (),
      .bidir_in (52'b0),
      .bidir_out(),
      .bidir_oe (),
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
      wait (dut.g_hostif.u_net_ring.core_ready === 1'b1);
      @(negedge clk);
      net_req = 1'b0;
      repeat (2) @(negedge clk);
    end
  endtask

  initial begin
    force dut.mb_core_rst_n = running;
    force dut.dp_quiescent = dp_idle;
    force dut.req_valid_2x = sdram_pending;
    force dut.g_hostif.net_req_valid_2x = net_bridge_pending;
    force dut.g_hostif.u_net_ring.core_req = net_req;
    force dut.g_hostif.u_net_ring.core_id = net_core;
    force dut.g_hostif.u_net_ring.core_we = 1'b1;
    force dut.g_hostif.u_net_ring.core_addr = 3'd2;
    force dut.g_hostif.u_net_ring.core_wdata = net_wdata;
    force dut.g_hostif.u_net_ring.host_we = host_we;
    force dut.g_hostif.u_net_ring.host_sel = 1'b1;
    force dut.g_hostif.u_net_ring.host_wdata = host_wdata;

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
    if (!dut.g_hostif.u_net_ring.t_queued[0]) $fatal(1, "TX not queued");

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
        !dut.g_hostif.u_net_ring.t_queued[0])
      $fatal(1, "queued NET traffic did not hold DONE low");
    if (dut.g_hostif.u_net_ring.t_cnt[1] != 0)
      $fatal(1, "partial TX was not cleared");

    // Enabling the network lets the queued packet serialize. DONE must stay
    // low until its last symbol has been sent.
    host_wdata = 32'd1;
    host_we = 1'b1;
    @(negedge clk);
    host_we = 1'b0;
    begin
      integer count;
      count = 0;
      while (!dut.g_hostif.cluster_done && count < 2000) begin
        @(negedge clk);
        if (dut.g_hostif.cluster_done &&
            (|dut.g_hostif.u_net_ring.t_sending || |dut.g_hostif.u_net_ring.t_queued))
          $fatal(1, "DONE before local TX finished");
        count = count + 1;
      end
      if (!dut.g_hostif.cluster_done) $fatal(1, "DONE never asserted");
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
