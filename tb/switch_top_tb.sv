// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
//
// switch_top_tb: verifies switch/switch_top.sv + switch/spi_mport.sv against
// 4 real src/net_ni.sv chip instances on detuned clocks:
//   1. Link bring-up (OP_CFG -> NET_ID / LINK_OK with non-trivial ranks)
//   2. Unicast routing (LEN=0, 2, 6), multi-core mask, SRC_CHIP stamping
//   3. Self-send unicast (chip sends to own rank)
//   4. Broadcast (0xFFFF) to all other chips, no self-delivery
//   5. Simultaneous contention + RX backpressure + no cross-port HoL blocking
//   6. Broadcast backpressure (busy target receives once free, zero drops)
//   7. Undeliverable unicast drop without stalling source
//   8. Corrupted MISO CRC drop + LINK_ERRS mirrored back via OP_CFG
//   9. Single-chip reset recovery (switch re-pushes NET_ID/LINK_OK)

module switch_top_tb;

  localparam integer NPORTS = 4;
  localparam integer MAXP   = 6;

  // Non-trivial port -> rank mapping (proves routing uses ranks, not port index)
  localparam [15:0] R0 = 16'h0010;
  localparam [15:0] R1 = 16'h0020;
  localparam [15:0] R2 = 16'h0030;
  localparam [15:0] R3 = 16'h0040;
  localparam [NPORTS*16-1:0] RANKS = {R3, R2, R1, R0};

  // Switch clock (sclk) vs chip clk (slightly faster chip clock, detuned)
  logic sw_clk  = 1'b0;
  logic ni_clk  = 1'b0;
  always #10.4 sw_clk = ~sw_clk;  // ~48.1 MHz switch / SPI sclk
  always #10.0 ni_clk = ~ni_clk;  // 50.0 MHz chip clk

  logic              sw_rst_n = 1'b0;
  logic [NPORTS-1:0] ni_rst_n = '0;

  wire  [NPORTS-1:0] sclk, mosi, cs_n, miso_raw, miso_oe;
  logic [NPORTS-1:0] miso_corrupt = '0;
  wire  [NPORTS-1:0] miso = miso_raw ^ miso_corrupt;

  switch_top #(
      .NPORTS           (NPORTS),
      .MAX_PAYLOAD_WORDS(MAXP)
  ) u_sw (
      .clk  (sw_clk),
      .rst_n(sw_rst_n),
      .sclk (sclk),
      .mosi (mosi),
      .cs_n (cs_n),
      .miso (miso),
      .ranks(RANKS)
  );

  // Per-chip core & host ports
  logic        core_req   [0:NPORTS-1];
  logic [1:0]  core_id    [0:NPORTS-1];
  logic        core_we    [0:NPORTS-1];
  logic [2:0]  core_addr  [0:NPORTS-1];
  logic [31:0] core_wdata [0:NPORTS-1];
  wire  [31:0] core_rdata [0:NPORTS-1];
  wire         core_ready [0:NPORTS-1];
  logic        host_we    [0:NPORTS-1];
  logic        host_sel   [0:NPORTS-1];
  logic [31:0] host_wdata [0:NPORTS-1];
  wire  [31:0] cfg_rdata  [0:NPORTS-1];
  wire  [31:0] ctrl_rdata [0:NPORTS-1];

  genvar g;
  generate
    for (g = 0; g < NPORTS; g++) begin : g_ni
      wire        ni_cs_active, ni_fr_start, ni_fr_end, ni_wd_evt, ni_lat_evt;
      wire [ 7:0] ni_wd_idx, ni_lat_idx;
      wire [31:0] ni_rx_word, ni_tx_word;

      net_spi_slave u_spi (
          .clk        (ni_clk),
          .rst_n      (ni_rst_n[g]),
          .sclk_i     (sclk[g]),
          .mosi_i     (mosi[g]),
          .cs_n_i     (cs_n[g]),
          .miso_o     (miso_raw[g]),
          .miso_oe_o  (miso_oe[g]),
          .tx_word_i  (ni_tx_word),
          .cs_active_o(ni_cs_active),
          .fr_start_o (ni_fr_start),
          .fr_end_o   (ni_fr_end),
          .wd_evt_o   (ni_wd_evt),
          .wd_idx_o   (ni_wd_idx),
          .rx_word_o  (ni_rx_word),
          .lat_evt_o  (ni_lat_evt),
          .lat_idx_o  (ni_lat_idx)
      );

      net_ni #(.MAX_PAYLOAD_WORDS(MAXP)) u_ni (
          .clk        (ni_clk),
          .rst_n      (ni_rst_n[g]),
          .cs_active_i(ni_cs_active),
          .fr_start_i (ni_fr_start),
          .fr_end_i   (ni_fr_end),
          .wd_evt_i   (ni_wd_evt),
          .wd_idx_i   (ni_wd_idx),
          .rx_word_i  (ni_rx_word),
          .lat_evt_i  (ni_lat_evt),
          .lat_idx_i  (ni_lat_idx),
          .tx_word_o  (ni_tx_word),
          .core_req   (core_req[g]),
          .core_id    (core_id[g]),
          .core_we    (core_we[g]),
          .core_addr  (core_addr[g]),
          .core_wdata (core_wdata[g]),
          .core_rdata (core_rdata[g]),
          .core_ready (core_ready[g]),
          .quiesce_i  (1'b0),
          .quiescent_o(),
          .host_we    (host_we[g]),
          .host_sel   (host_sel[g]),
          .host_wdata (host_wdata[g]),
          .cfg_rdata  (cfg_rdata[g]),
          .ctrl_rdata (ctrl_rdata[g]),
          .gpio_in_i  (1'b0),
          .gpio_out_o (),
          .gpio_oe_o  (),
          .tx_rdy_o   ()
      );
    end
  endgenerate

  integer errors = 0;

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] expc);
    if (got !== expc) begin
      $display("[FAIL] %0s @ %0t: got %h exp %h", what, $time, got, expc);
      errors = errors + 1;
    end
  endtask

  task automatic set_enable(input integer p, input logic en);
    begin
      @(posedge ni_clk);
      host_we[p]    <= 1'b1;
      host_sel[p]   <= 1'b1;
      host_wdata[p] <= {31'b0, en};
      @(posedge ni_clk);
      host_we[p] <= 1'b0;
    end
  endtask

  task automatic ni_read(input integer p, input [1:0] cid, input [2:0] addr, output [31:0] val);
    begin
      @(posedge ni_clk);
      core_req[p]  <= 1'b1;
      core_id[p]   <= cid;
      core_we[p]   <= 1'b0;
      core_addr[p] <= addr;
      @(posedge ni_clk);
      while (!core_ready[p]) @(posedge ni_clk);
      val = core_rdata[p];
      core_req[p] <= 1'b0;
      @(posedge ni_clk);
    end
  endtask

  task automatic ni_write(input integer p, input [1:0] cid, input [2:0] addr, input [31:0] val);
    begin
      @(posedge ni_clk);
      core_req[p]   <= 1'b1;
      core_id[p]    <= cid;
      core_we[p]    <= 1'b1;
      core_addr[p]  <= addr;
      core_wdata[p] <= val;
      @(posedge ni_clk);
      while (!core_ready[p]) @(posedge ni_clk);
      core_req[p] <= 1'b0;
      @(posedge ni_clk);
    end
  endtask

  // Push a packet (wait for TX_FREE first) from chip p, core cid.
  // Deliberately puts 16'hDEAD in word 1 [31:16] to verify switch stamps SRC_CHIP.
  task automatic send_pkt(
      input integer p, input [1:0] cid,
      input [15:0] dst_rank, input [3:0] dst_msk, input [9:0] plen,
      input [31:0] base_pat
  );
    reg [31:0] st;
    integer    i, cyc;
    begin
      cyc = 0;
      ni_read(p, cid, 3'd1, st);
      while (!st[1] && cyc < 5000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(p, cid, 3'd1, st);
        cyc = cyc + 1;
      end
      if (!st[1]) begin
        $display("[FAIL] send_pkt timeout waiting TX_FREE p=%0d cid=%0d", p, cid);
        errors = errors + 1;
      end
      ni_write(p, cid, 3'd2, {2'b10, dst_rank, dst_msk, plen});
      ni_write(p, cid, 3'd2, {16'hDEAD, cid, 14'b0});
      for (i = 0; i < plen; i++) begin
        ni_write(p, cid, 3'd2, base_pat + i[31:0]);
      end
    end
  endtask

  // Wait for RX_AVAIL on chip p, core cid, then pop & verify header + SRC_CHIP + payload.
  task automatic recv_pkt(
      input string tag, input integer p, input [1:0] cid,
      input [15:0] exp_dst, input [3:0] exp_msk, input [9:0] exp_len,
      input [15:0] exp_src_rank, input [1:0] exp_src_core, input [31:0] exp_base
  );
    reg [31:0] st, w0, w1, wp;
    integer    i, cyc;
    begin
      cyc = 0;
      ni_read(p, cid, 3'd1, st);
      while (!st[0] && cyc < 5000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(p, cid, 3'd1, st);
        cyc = cyc + 1;
      end
      if (!st[0]) begin
        $display("[FAIL] %0s: timeout waiting RX_AVAIL p=%0d cid=%0d", tag, p, cid);
        errors = errors + 1;
        return;
      end
      ni_read(p, cid, 3'd3, w0);
      ni_read(p, cid, 3'd3, w1);
      chk({tag, " hdr0"}, w0, {2'b10, exp_dst, exp_msk, exp_len});
      chk({tag, " hdr1 (SRC_CHIP stamp)"}, w1, {exp_src_rank, exp_src_core, 14'b0});
      for (i = 0; i < exp_len; i++) begin
        ni_read(p, cid, 3'd3, wp);
        chk({tag, " payload"}, wp, exp_base + i[31:0]);
      end
    end
  endtask

  task automatic wait_link_ok(input integer p, input [15:0] exp_rank);
    reg [31:0] st, idv;
    integer    cyc;
    begin
      cyc = 0;
      ni_read(p, 2'd0, 3'd1, st);
      while (!st[2] && cyc < 2000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(p, 2'd0, 3'd1, st);
        cyc = cyc + 1;
      end
      chk("link_ok", {31'b0, st[2]}, 32'd1);
      ni_read(p, 2'd0, 3'd0, idv);
      chk("NET_ID rank", idv, {16'h0, exp_rank});
    end
  endtask

  reg [31:0] r;
  integer    p;

  initial begin
    for (p = 0; p < NPORTS; p++) begin
      core_req[p]   = 1'b0;
      core_id[p]    = 2'd0;
      core_we[p]    = 1'b0;
      core_addr[p]  = 3'd0;
      core_wdata[p] = 32'd0;
      host_we[p]    = 1'b0;
      host_sel[p]   = 1'b0;
      host_wdata[p] = 32'd0;
    end

    $display("--- Running switch_top_tb ---");
    sw_rst_n = 1'b0;
    ni_rst_n = '0;
    repeat (6) @(posedge sw_clk);
    ni_rst_n = {NPORTS{1'b1}};
    sw_rst_n = 1'b1;

    // ------------------------------------------------------------------
    // 1. Bring-up: all 4 chips receive NET_ID & LINK_OK via OP_CFG
    // ------------------------------------------------------------------
    wait_link_ok(0, R0);
    wait_link_ok(1, R1);
    wait_link_ok(2, R2);
    wait_link_ok(3, R3);
    for (p = 0; p < NPORTS; p++) set_enable(p, 1'b1);
    repeat (20) @(posedge ni_clk);

    // ------------------------------------------------------------------
    // 2. Unicast routing (LEN=2, multi-core mask) + SRC_CHIP stamping
    // ------------------------------------------------------------------
    send_pkt(0, 2'd1, R2, 4'b0101, 10'd2, 32'hA000_0000);
    recv_pkt("ucast_c0", 2, 2'd0, R2, 4'b0101, 10'd2, R0, 2'd1, 32'hA000_0000);
    recv_pkt("ucast_c2", 2, 2'd2, R2, 4'b0101, 10'd2, R0, 2'd1, 32'hA000_0000);
    ni_read(2, 2'd1, 3'd1, r); chk("ucast_c1 empty", {31'b0, r[0]}, 32'd0);
    ni_read(2, 2'd3, 3'd1, r); chk("ucast_c3 empty", {31'b0, r[0]}, 32'd0);

    // LEN=0 and LEN=6 unicasts (Chip 3 -> Chip 1)
    send_pkt(3, 2'd0, R1, 4'b1000, 10'd0, 32'h0);
    recv_pkt("ucast_len0", 1, 2'd3, R1, 4'b1000, 10'd0, R3, 2'd0, 32'h0);

    send_pkt(3, 2'd2, R1, 4'b1000, 10'd6, 32'h6600_0000);
    recv_pkt("ucast_len6", 1, 2'd3, R1, 4'b1000, 10'd6, R3, 2'd2, 32'h6600_0000);

    // ------------------------------------------------------------------
    // 3. Self-send unicast (Chip 1 core 2 -> Chip 1 core 1)
    // ------------------------------------------------------------------
    send_pkt(1, 2'd2, R1, 4'b0010, 10'd1, 32'h5E1F_0000);
    recv_pkt("self_send", 1, 2'd1, R1, 4'b0010, 10'd1, R1, 2'd2, 32'h5E1F_0000);

    // ------------------------------------------------------------------
    // 4. Broadcast (DST=0xFFFF) to all other chips, no self-delivery
    // ------------------------------------------------------------------
    send_pkt(0, 2'd3, 16'hFFFF, 4'b0001, 10'd2, 32'hBC00_0000);
    recv_pkt("bcast_p1", 1, 2'd0, 16'hFFFF, 4'b0001, 10'd2, R0, 2'd3, 32'hBC00_0000);
    recv_pkt("bcast_p2", 2, 2'd0, 16'hFFFF, 4'b0001, 10'd2, R0, 2'd3, 32'hBC00_0000);
    recv_pkt("bcast_p3", 3, 2'd0, 16'hFFFF, 4'b0001, 10'd2, R0, 2'd3, 32'hBC00_0000);
    repeat (50) @(posedge ni_clk);
    ni_read(0, 2'd0, 3'd1, r); chk("bcast no self-delivery", {31'b0, r[0]}, 32'd0);

    // ------------------------------------------------------------------
    // 5. Contention + RX backpressure + no cross-port HoL blocking
    //    Fill Chip 2 core 0's RX queue (do NOT drain yet), then have
    //    Chip 0 and Chip 3 both target Chip 2 core 0, while Chip 1
    //    targets Chip 3 core 0 (must arrive despite Chip 2 being full).
    // ------------------------------------------------------------------
    send_pkt(0, 2'd0, R2, 4'b0001, 10'd1, 32'hC100_0000);
    // Wait until Chip 2 core 0's RX queue is full
    begin : wait_full_c2
      integer w;
      w = 0;
      ni_read(2, 2'd0, 3'd1, r);
      while (!r[0] && w < 3000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(2, 2'd0, 3'd1, r);
        w = w + 1;
      end
      chk("bp: c2 filled", {31'b0, r[0]}, 32'd1);
    end

    // Send 2 more contending packets to full Chip 2 core 0 + 1 unrelated packet
    send_pkt(0, 2'd1, R2, 4'b0001, 10'd1, 32'hC200_0000);
    send_pkt(3, 2'd0, R2, 4'b0001, 10'd1, 32'hC300_0000);
    send_pkt(1, 2'd0, R3, 4'b0001, 10'd1, 32'hF00D_0000);

    // Unrelated Chip 1 -> Chip 3 MUST arrive while Chip 2 stays full (no HoL!)
    recv_pkt("no_hol_p1_to_p3", 3, 2'd0, R3, 4'b0001, 10'd1, R1, 2'd0, 32'hF00D_0000);

    // Now drain all 3 packets from Chip 2 core 0: first C1, then C2 and C3 in either RR order
    recv_pkt("bp_pkt1", 2, 2'd0, R2, 4'b0001, 10'd1, R0, 2'd0, 32'hC100_0000);
    begin : drain_contending
      reg [31:0] s2, s3, w0, w1, wp;
      reg        got_c2, got_c3;
      integer    n, cyc;
      got_c2 = 1'b0; got_c3 = 1'b0;
      for (n = 0; n < 2; n++) begin
        cyc = 0;
        ni_read(2, 2'd0, 3'd1, s2);
        while (!s2[0] && cyc < 5000) begin
          repeat (5) @(posedge ni_clk);
          ni_read(2, 2'd0, 3'd1, s2);
          cyc = cyc + 1;
        end
        chk("bp_contend avail", {31'b0, s2[0]}, 32'd1);
        ni_read(2, 2'd0, 3'd3, w0);
        ni_read(2, 2'd0, 3'd3, w1);
        ni_read(2, 2'd0, 3'd3, wp);
        if (wp == 32'hC200_0000 && w1[31:16] == R0) got_c2 = 1'b1;
        else if (wp == 32'hC300_0000 && w1[31:16] == R3) got_c3 = 1'b1;
        else begin
          $display("[FAIL] bp_contend unexpected pkt w1=%h wp=%h", w1, wp);
          errors = errors + 1;
        end
      end
      chk("bp_contend got both", {30'b0, got_c2, got_c3}, 32'd3);
      s3 = 32'd0;
    end

    // ------------------------------------------------------------------
    // 6. Broadcast backpressure: keep Chip 3 core 1 busy, broadcast from
    //    Chip 0 -> Chips 1 & 2 get it immediately, Chip 3 gets it once drained
    // ------------------------------------------------------------------
    send_pkt(2, 2'd0, R3, 4'b0010, 10'd1, 32'hD100_0000);
    begin : wait_full_c3
      integer w;
      w = 0;
      ni_read(3, 2'd1, 3'd1, r);
      while (!r[0] && w < 3000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(3, 2'd1, 3'd1, r);
        w = w + 1;
      end
      chk("bcast_bp: c3 filled", {31'b0, r[0]}, 32'd1);
    end
    send_pkt(0, 2'd0, 16'hFFFF, 4'b0010, 10'd1, 32'hBB00_0000);
    recv_pkt("bcast_bp_p1", 1, 2'd1, 16'hFFFF, 4'b0010, 10'd1, R0, 2'd0, 32'hBB00_0000);
    recv_pkt("bcast_bp_p2", 2, 2'd1, 16'hFFFF, 4'b0010, 10'd1, R0, 2'd0, 32'hBB00_0000);
    // Now drain blocker on Chip 3 core 1, then verify broadcast arrives
    recv_pkt("bcast_bp_blocker", 3, 2'd1, R3, 4'b0010, 10'd1, R2, 2'd0, 32'hD100_0000);
    recv_pkt("bcast_bp_p3",      3, 2'd1, 16'hFFFF, 4'b0010, 10'd1, R0, 2'd0, 32'hBB00_0000);

    // ------------------------------------------------------------------
    // 7. Undeliverable unicast drops cleanly; next packet from same port works
    // ------------------------------------------------------------------
    send_pkt(0, 2'd0, 16'h9999, 4'b0001, 10'd1, 32'hDEAD_0000);
    send_pkt(0, 2'd0, R1,       4'b0001, 10'd1, 32'hCAFE_0000);
    recv_pkt("after_undeliv", 1, 2'd0, R1, 4'b0001, 10'd1, R0, 2'd0, 32'hCAFE_0000);

    // ------------------------------------------------------------------
    // 8. CRC error injection on port 0 MISO -> packet dropped, LINK_ERRS == 1
    // ------------------------------------------------------------------
    send_pkt(0, 2'd0, R2, 4'b0001, 10'd2, 32'hE000_0000);
    // Wait until port 0 enters S_READ_WAIT and has received header word 0,
    // then flip 1 bit during payload word 0 to guarantee a CRC mismatch.
    begin : inject_crc_err
      integer w;
      w = 0;
      while (!(u_sw.st[0] == 3'd3 && u_sw.ing_d[0] == 11'd2) && w < 20000) begin
        @(posedge sw_clk);
        w = w + 1;
      end
      miso_corrupt[0] = 1'b1;
      @(posedge sw_clk);
      miso_corrupt[0] = 1'b0;
    end
    // Wait for OP_CFG to mirror errs[0]==1 down to Chip 0 NET_STATUS[23:16]
    begin : wait_link_errs
      integer w;
      w = 0;
      ni_read(0, 2'd0, 3'd1, r);
      while (r[23:16] == 8'd0 && w < 3000) begin
        repeat (5) @(posedge ni_clk);
        ni_read(0, 2'd0, 3'd1, r);
        w = w + 1;
      end
      chk("crc err mirrored to LINK_ERRS", {24'b0, r[23:16]}, 32'd1);
    end
    ni_read(2, 2'd0, 3'd1, r);
    chk("corrupted pkt dropped (c2 empty)", {31'b0, r[0]}, 32'd0);

    // ------------------------------------------------------------------
    // 9. Single-chip reset recovery: reset Chip 1 alone, switch detects
    //    link_ok==0 and re-pushes OP_CFG; traffic resumes after re-enable.
    // ------------------------------------------------------------------
    ni_rst_n[1] = 1'b0;
    repeat (10) @(posedge ni_clk);
    ni_rst_n[1] = 1'b1;
    wait_link_ok(1, R1);
    set_enable(1, 1'b1);
    send_pkt(2, 2'd0, R1, 4'b0100, 10'd1, 32'h7777_0000);
    recv_pkt("post_reset_p1", 1, 2'd2, R1, 4'b0100, 10'd1, R2, 2'd0, 32'h7777_0000);

    if (errors == 0) $display("switch_top_tb: ALL PASS");
    else begin
      $display("switch_top_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #20_000_000;
    $display("[FAIL] switch_top_tb global timeout");
    $fatal(1);
  end

endmodule

`default_nettype wire
