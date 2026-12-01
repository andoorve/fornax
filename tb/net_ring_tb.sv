`default_nettype none `timescale 1ns / 1ps

// Unit testbench for the NET ring network interface (NET_RING.md):
// framing/delimiting (hunt, false starts, header checks), the TX/RX access
// contracts (word-0 LEN latch, counted pushes, over-push, re-push restart,
// bad-LEN word 0, over-read), all disposition rules incl. lap-death and
// UNDELIV, CRC error injection, RING_OK, full-queue drops, and counter
// clear on ENABLE 0->1.
//
// The link is a loopback through a relay; the tb can also drive rx directly
// to inject foreign packets with chosen CRC/header correctness.
module net_ring_tb;

  localparam MAXP = 6;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #10 clk = ~clk;  // 50 MHz

  wire [1:0] tx_data_w;
  wire       tx_strb_w;

  // RX side: relayed TX or tb-injected symbols.
  // Hardware-faithful relay: the predecessor drives strb = ~its clk and
  // launches data on its clk rising; the receiver samples data on strb
  // rising (= predecessor clk falling). rx_clk emulates the predecessor's
  // clock with a small phase offset (loopback wire delay).
  logic [1:0] rx_data_w = 2'b00;
  wire        rx_strb_w;
  logic       rx_clk = 1'b0;
  logic       tb_drive = 1'b0;      // 1: tb injects, 0: relay TX
  logic [1:0] tb_sym    = 2'b00;
  initial begin
    #3;
    forever begin #10 rx_clk = ~rx_clk; end
  end
  assign rx_strb_w = ~rx_clk;
  always @(posedge rx_clk) begin
    rx_data_w <= tb_drive ? tb_sym : tx_data_w;
  end

  logic       host_we   = 1'b0;
  logic       host_sel  = 1'b0;
  logic [31:0] host_wdata = 32'h0;

  logic       core_req  = 1'b0;
  logic [1:0] core_id   = 2'd0;
  logic       core_we   = 1'b0;
  logic [2:0] core_addr = 3'd0;
  logic [31:0] core_wdata = 32'h0;
  logic [31:0] core_rdata;
  logic        core_ready;
  logic        quiesce = 1'b0;
  wire         quiescent;

  net_ring #(
      .MAX_PAYLOAD_WORDS(MAXP)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .net_rx_data(rx_data_w),
      .net_rx_strb(rx_strb_w),
      .net_tx_data(tx_data_w),
      .net_tx_strb(tx_strb_w),
      .core_req   (core_req),
      .core_id    (core_id),
      .core_we    (core_we),
      .core_addr  (core_addr),
      .core_wdata (core_wdata),
      .core_rdata (core_rdata),
      .core_ready (core_ready),
      .quiesce_i  (quiesce),
      .quiescent_o(quiescent),
      .host_we    (host_we),
      .host_sel   (host_sel),
      .host_wdata (host_wdata),
      .cfg_rdata  (),
      .ctrl_rdata ()
  );

  integer errors = 0;
  integer forwarded_starts = 0;
  always @(posedge clk) begin
    if (rst_n && dut.ser_start_fwd) forwarded_starts <= forwarded_starts + 1;
  end

  task automatic fail(input [127:0] what);
    begin
      errors = errors + 1;
      $display("[FAIL] %0s @ %0t", what, $time);
    end
  endtask

  task automatic check(input bit ok, input [127:0] what);
    if (ok !== 1'b1) fail(what);
  endtask

  // CRC-16/CCITT-FALSE over a 32-bit word, MSB first (matches the RTL's
  // 2-bits-per-symbol order)
  function [15:0] crc_word(input [15:0] c, input [31:0] w);
    integer b;
    reg [15:0] x;
    reg fb;
    begin
      x = c;
      for (b = 31; b >= 0; b--) begin
        fb = x[15] ^ w[b];
        x  = {x[14:0], 1'b0};
        if (fb) x = x ^ 16'h1021;
      end
      crc_word = x;
    end
  endfunction

  // ---- access tasks ----------------------------------------------------
  task automatic host_write(input bit sel, input [31:0] d);
    begin
      @(negedge clk);
      host_sel <= sel; host_wdata <= d; host_we <= 1'b1;
      @(negedge clk);
      host_we <= 1'b0;
    end
  endtask

  task automatic core_write(input [1:0] c, input [2:0] a, input [31:0] d);
    begin
      @(negedge clk);
      core_id <= c; core_addr <= a; core_we <= 1'b1; core_wdata <= d;
      core_req <= 1'b1;
      @(posedge core_ready);
      @(negedge clk);
      core_req <= 1'b0; core_we <= 1'b0;
      @(negedge clk);
    end
  endtask

  task automatic core_read(input [1:0] c, input [2:0] a, output [31:0] d);
    begin
      @(negedge clk);
      core_id <= c; core_addr <= a; core_we <= 1'b0;
      core_req <= 1'b1;
      @(posedge core_ready);
      d = core_rdata;
      @(negedge clk);
      core_req <= 1'b0;
      @(negedge clk);
    end
  endtask

  // Wait until bit `bitn` of core c's status matches `want`
  task automatic wait_status_bit(input [1:0] c, input integer bitn,
                                 input bit want, input integer tries);
    integer n;
    logic [31:0] s;
    logic done;
    begin
      done = 1'b0;
      for (n = 0; n < tries && !done; n++) begin
        core_read(c, 3'd1, s);
        if (s[bitn] === want) done = 1'b1;
      end
      check(done, "timeout waiting for status bit");
    end
  endtask

  // ---- packet helpers --------------------------------------------------
  task automatic push_pkt(input [1:0] c, input [15:0] dst, input [3:0] mask,
                          input integer len, input [31:0] seed);
    integer i;
    begin
      core_write(c, 3'd2, {2'b10, dst, mask, len[9:0]});
      core_write(c, 3'd2, 32'h0);  // SRC placeholder (NI fills it)
      for (i = 0; i < len; i++) core_write(c, 3'd2, seed + i[31:0]);
    end
  endtask

  // Pop a delivered packet from core c's RX queue and verify it
  task automatic check_rx_pkt(input [1:0] c, input [15:0] dst,
                              input [3:0] mask, input integer len,
                              input [15:0] src_chip, input [1:0] src_core,
                              input [31:0] seed);
    integer i;
    logic [31:0] w, s;
    begin
      wait_status_bit(c, 0, 1'b1, 2000);
      core_read(c, 3'd3, w);
      check(w === {2'b10, dst, mask, len[9:0]}, "rx header word 0");
      core_read(c, 3'd3, w);
      check(w === {src_chip, src_core, 14'h0}, "rx header word 1 (SRC)");
      for (i = 0; i < len; i++) begin
        core_read(c, 3'd3, w);
        check(w === seed + i[31:0], "rx payload word");
      end
      core_read(c, 3'd1, s);
      check(s[0] === 1'b0, "RX_AVAIL cleared after exactly 2+LEN reads");
    end
  endtask

  // tb-injected symbol stream: 16 symbols per word, MSB pair first;
  // data changes on the strobe falling edge (rx_clk posedge)
  task automatic inject_word(input [31:0] w);
    integer i;
    begin
      for (i = 15; i >= 0; i--) begin
        @(negedge rx_clk);   // set data half a period before it is sampled
        tb_sym   <= w[2*i +: 2];
        tb_drive <= 1'b1;
      end
    end
  endtask

  task automatic inject_idle(input integer nsyms);
    integer i;
    begin
      for (i = 0; i < nsyms; i++) begin
        @(negedge rx_clk);
        tb_sym   <= 2'b00;
        tb_drive <= 1'b1;
      end
    end
  endtask

  task automatic inject_stop();
    begin
      @(negedge rx_clk);
      tb_drive <= 1'b0;
      tb_sym   <= 2'b00;
    end
  endtask

  // Inject a full packet with chosen CRC correctness
  task automatic inject_pkt(input [15:0] dst, input [3:0] mask,
                            input [15:0] src, input [1:0] src_core,
                            input integer len, input [31:0] seed,
                            input bit bad_crc);
    integer i;
    logic [31:0] w0, w1;
    logic [15:0] crc;
    begin
      w0 = {2'b10, dst, mask, len[9:0]};
      w1 = {src, src_core, 14'h0};
      crc = 16'hFFFF;
      crc = crc_word(crc, w0);
      crc = crc_word(crc, w1);
      for (i = 0; i < len; i++) crc = crc_word(crc, seed + i[31:0]);
      inject_word(w0);
      inject_word(w1);
      for (i = 0; i < len; i++) inject_word(seed + i[31:0]);
      inject_word(bad_crc ? {16'hDEAD, 16'h0} : {crc, 16'h0});
    end
  endtask

  // ---- test sequence ---------------------------------------------------
  logic [31:0] s0, s1, w;
  integer i;

  initial begin
    repeat (4) @(negedge clk);
    rst_n = 1'b1;

    // ---- 1. reset state: TX holds idle 00 while ENABLE=0 (§2/§4) --------
    repeat (200) @(posedge clk);
    @(negedge clk);  #1;  // sample away from the clk edge (delta races)
    check(tx_data_w === 2'b00, "tx idle during reset/disabled");
    check(tx_strb_w === 1'b1, "tx strobe high during clk low");

    // ---- 2. bring-up: NET_CFG then NET_CTRL.ENABLE (§4) -----------------
    host_write(1'b0, {16'd8, 16'd5});          // N=8, RANK=5
    host_write(1'b1, 32'd1);                   // ENABLE=1 (clears counters)

    // ---- 3. TX/RX contract: self-unicast loops once, delivered (rule 1) -
    push_pkt(2'd0, 16'd5, 4'b0001, 3, 32'hA500_1000);
    check_rx_pkt(2'd0, 16'd5, 4'b0001, 3, 16'd5, 2'd0, 32'hA500_1000);
    core_read(2'd0, 3'd1, s0);
    check(s0[1] === 1'b1, "TX_FREE returned after serialization");

    // ---- 4. over-push ignored; pushes beyond 2+LEN ----------------------
    push_pkt(2'd1, 16'd5, 4'b0010, 2, 32'hB600_2000);
    core_write(2'd1, 3'd2, 32'hDEAD_0000);  // beyond 2+LEN: ignored
    check_rx_pkt(2'd1, 16'd5, 4'b0010, 2, 16'd5, 2'd1, 32'hB600_2000);

    // ---- 5. re-pushed word 0 restarts the count (§6) --------------------
    // compose a len=4 packet fully (queued), then immediately re-push word
    // 0 (MAGIC marker) with len=2 and recompose; only len=2 is ever sent
    core_write(2'd0, 3'd2, {2'b10, 16'd5, 4'b0001, 10'd4});
    core_write(2'd0, 3'd2, 32'h0);
    core_write(2'd0, 3'd2, 32'h1111_0000);
    core_write(2'd0, 3'd2, 32'h1111_0001);
    core_write(2'd0, 3'd2, 32'h1111_0002);
    core_write(2'd0, 3'd2, 32'h1111_0003);   // queued: 2+4 pushes done
    core_write(2'd0, 3'd2, {2'b10, 16'd5, 4'b0001, 10'd2});  // restart
    core_write(2'd0, 3'd2, 32'h0);
    core_write(2'd0, 3'd2, 32'h2222_0000);
    core_write(2'd0, 3'd2, 32'h2222_0001);
    check_rx_pkt(2'd0, 16'd5, 4'b0001, 2, 16'd5, 2'd0, 32'h2222_0000);
    repeat (6000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[0] === 1'b0, "discarded composition never delivered");

    // ---- 6. bad word 0 (LEN > MAX): push ignored, count restarts --------
    core_write(2'd1, 3'd2, {2'b10, 16'd5, 4'b0010, 10'd500});
    push_pkt(2'd1, 16'd5, 4'b0010, 1, 32'hC700_3000);
    check_rx_pkt(2'd1, 16'd5, 4'b0010, 1, 16'd5, 2'd1, 32'hC700_3000);

    // ---- 7. rule 4 (forward) + rule 2 (lap death -> UNDELIV) ------------
    push_pkt(2'd0, 16'd6, 4'b0000, 1, 32'hD800_4000);
    repeat (6000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[31:24] === 8'd1, "UNDELIV counted for returned unicast");
    check(s0[0] === 1'b0, "forwarded packet not delivered locally");

    // ---- 8. broadcast dispositions + ring ping + RING_OK ----------------
    // 8a: mask 0 (ring ping): RING_OK set, lap death (rule 2) consumes,
    // no core delivery, no UNDELIV
    push_pkt(2'd0, 16'hFFFF, 4'b0000, 0, 32'h0);
    repeat (4000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[2] === 1'b1, "RING_OK set by ring ping");
    check(s0[31:24] === 8'd1, "broadcast lap death is not UNDELIV");
    core_read(2'd1, 3'd1, s1);
    check(s1[0] === 1'b0, "broadcast with mask 0 delivers to no core");

    // 8b: own broadcast with mask 0010: rule 2 (SRC==RANK) wins over
    // rule 3 (first match, §3) — consumed, NOT delivered locally
    push_pkt(2'd0, 16'hFFFF, 4'b0010, 1, 32'hE900_5000);
    repeat (4000) @(posedge clk);
    core_read(2'd1, 3'd1, s1);
    check(s1[0] === 1'b0, "own broadcast consumed by rule 2, not delivered");

    // 8c: foreign broadcast (SRC != RANK): rule 3 delivers AND forwards.
    // The delivered copy is checked below. The forwarded copy cannot be
    // re-received in this loopback: the forward send starts a few idle
    // symbols after the tb-injected packet ends, below the deframer's
    // 8-idole-symbol arming minimum — in a real ring every packet start
    // is preceded by the sender's TX_GAP >= 8 idle (§2), so the forward
    // is received by the next chip; that path is proven in the multi-chip
    // testbench (§9 broadcast delivery). The mis-captured copy dies in
    // hunt, so the loop ends with no further traffic.
    tb_drive <= 1'b1;
    inject_idle(20);
    inject_pkt(16'hFFFF, 4'b0010, 16'd7, 2'd2, 1, 32'hE900_5000, 1'b0);
    inject_idle(20);
    tb_drive <= 1'b0;
    check_rx_pkt(2'd1, 16'hFFFF, 4'b0010, 1, 16'd7, 2'd2, 32'hE900_5000);

    // ---- 9. per-core status is per-core ---------------------------------
    core_read(2'd2, 3'd1, s0);
    check(s0[1] === 1'b1 && s0[0] === 1'b0, "core 2 TX_FREE/RX_AVAIL");

    // ---- 10. tb-injected packets: CRC error, hunt recovery --------------
    tb_drive <= 1'b1;
    inject_idle(20);
    inject_pkt(16'd5, 4'b0100, 16'd7, 2'd2, 1, 32'hF100_6000, 1'b1);  // bad CRC
    inject_idle(20);
    inject_pkt(16'd5, 4'b0100, 16'd7, 2'd2, 1, 32'hF100_6000, 1'b0);  // good
    inject_idle(20);
    check_rx_pkt(2'd2, 16'd5, 4'b0100, 1, 16'd7, 2'd2, 32'hF100_6000);
    core_read(2'd0, 3'd1, s0);
    check(s0[23:16] >= 8'd1, "CRC_ERRS counted");

    // ---- 10b. header check failures: MAGIC, LEN>MAX, RSVD ---------------
    // (each false start fails the header check and re-arms the hunt)
    inject_idle(20);
    inject_word({2'b01, 16'd5, 4'b0000, 10'd1});   // bad MAGIC
    inject_word(32'h0);
    inject_word(32'h0);
    inject_word(32'h0);
    inject_idle(20);
    inject_word({2'b10, 16'd5, 4'b0000, 10'(MAXP + 1)});  // LEN > MAX
    inject_word(32'h0);
    inject_word(32'h0);
    inject_word(32'h0);
    inject_idle(20);
    inject_word({2'b10, 16'd5, 4'b0000, 10'd1});   // RSVD != 0 in word 1
    inject_word({16'd7, 2'd0, 14'h1});
    inject_word(32'h0);
    inject_word(32'h0);
    inject_idle(20);
    repeat (2000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[23:16] >= 8'd4, "header-check failures counted as CRC_ERRS");
    check(s0[0] === 1'b0, "header failures never delivered");
    // hunt recovery: a good packet right after is delivered
    inject_pkt(16'd5, 4'b0001, 16'd8, 2'd1, 1, 32'h0B00_7000, 1'b0);
    inject_idle(20);
    inject_stop();
    check_rx_pkt(2'd0, 16'd5, 4'b0001, 1, 16'd8, 2'd1, 32'h0B00_7000);

    // ---- 11. full per-core RX queue: only that core's copy drops --------
    // (foreign unicast — rule 1 deliver — so no forward/loop is involved)
    push_pkt(2'd3, 16'd5, 4'b1000, 1, 32'hBB00_8000);  // occupies core 3
    wait_status_bit(3, 0, 1'b1, 2000);
    tb_drive <= 1'b1;
    inject_idle(20);
    inject_pkt(16'd5, 4'b1000, 16'd7, 2'd2, 1, 32'hCC00_9000, 1'b0);
    inject_idle(20);
    tb_drive <= 1'b0;
    repeat (3000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[15:8] >= 8'd1, "RX_DROPS counted for full queue");
    // core 3's packet is undisturbed by the drop
    core_read(2'd3, 3'd3, w);
    check(w === {2'b10, 16'd5, 4'b1000, 10'd1}, "core3 packet intact");
    core_read(2'd3, 3'd3, w);
    check(w === {16'd5, 2'd3, 14'h0}, "core3 packet src");
    core_read(2'd3, 3'd3, w);
    check(w === 32'hBB00_8000, "core3 packet payload");
    core_read(2'd3, 3'd1, s0);
    check(s0[0] === 1'b0, "core 3 slot freed after 3 reads");

    // ---- 12. over-reads eat the next packet's header (§6, software bug) -
    // read counter is persistent: over-reads while the slot is empty keep
    // counting, so the next delivery's pointer starts past its header
    push_pkt(2'd1, 16'd5, 4'b0010, MAXP, 32'h0A00_0000);
    wait_status_bit(1, 0, 1'b1, 4000);
    for (i = 0; i < MAXP + 2; i++) core_read(2'd1, 3'd3, w);  // full pop
    core_read(2'd1, 3'd1, s1);
    check(s1[0] === 1'b0, "core 1 slot freed after full pop");
    core_read(2'd1, 3'd3, w);  // over-read 1 (empty)
    core_read(2'd1, 3'd3, w);  // over-read 2
    core_read(2'd1, 3'd3, w);  // over-read 3
    push_pkt(2'd0, 16'd5, 4'b0010, 1, 32'hDD00_A000);
    wait_status_bit(1, 0, 1'b1, 4000);
    core_read(2'd1, 3'd3, w);
    check(w !== {2'b10, 16'd5, 4'b0010, 10'd1},
          "over-read desynced the queue pointer (header eaten)");
    // drain until the slot frees (counter self-heals after wrapping)
    for (i = 0; i < 70; i++) begin
      core_read(2'd1, 3'd1, s1);
      if (s1[0] === 1'b0) i = 1000;
      else core_read(2'd1, 3'd3, w);
    end
    check(s1[0] === 1'b0, "core 1 slot freed after desync drain");
    // realign core 1's read counter (64 reads mod 64) so later tests on
    // this core start from a clean counter
    for (i = 0; i < 64; i++) core_read(2'd1, 3'd3, w);

    // ---- 13. ENABLE=0: all received packets discarded --------------------
    host_write(1'b1, 32'd0);  // ENABLE=0
    tb_drive <= 1'b1;
    inject_idle(20);
    inject_pkt(16'd5, 4'b0001, 16'd9, 2'd1, 1, 32'hEE00_B000, 1'b0);
    inject_idle(20);
    inject_stop();
    repeat (3000) @(posedge clk);
    core_read(2'd0, 3'd1, s0);
    check(s0[0] === 1'b0, "disabled chip discards received packets");

    // ---- 14. counter clear on ENABLE 0->1 --------------------------------
    host_write(1'b1, 32'd1);
    core_read(2'd0, 3'd1, s0);
    check(s0[15:0] === 16'h0002, "counters+RING_OK cleared on enable, TX_FREE=1");

    // ---- 15. re-enabled ring still works ----------------------------------
    push_pkt(2'd0, 16'd5, 4'b0001, 1, 32'hFF00_C000);
    check_rx_pkt(2'd0, 16'd5, 4'b0001, 1, 16'd5, 2'd0, 32'hFF00_C000);

    // ---- 16. inter-packet gap: >= 16 idle symbols when nothing waits ------
    // Watch the wire only while the serializer is not sending (tx_state
    // != TX_SEND): in-packet zero symbols must not count as gap. The run
    // between the end of one send and the first symbol of the next is
    // TX_GAP (+ idle while queues drain) — minimum 16 with no pending
    // forward.
    begin
      integer gap_syms_w, min_gap_w, runs;
      min_gap_w  = 1000;
      fork
        begin : watcher
          logic prev_send;
          prev_send   = 1'b0;
          gap_syms_w  = 0;
          runs        = 0;
          forever begin
            @(negedge clk);
            if (dut.tx_state !== 2'd1) begin
              prev_send  = 1'b0;
              gap_syms_w = gap_syms_w + 1;
            end else if (!prev_send && tx_data_w !== 2'b00) begin
              // send entry (first symbol is always non-zero MAGIC 10)
              // closes the preceding gap run
              if (runs > 0 && gap_syms_w < min_gap_w) min_gap_w = gap_syms_w;
              runs       = runs + 1;
              gap_syms_w = 0;
              prev_send  = 1'b1;
              if (runs == 3) break;  // 3 packets are sent by the sender branch
            end
          end
        end
        begin : sender
          push_pkt(2'd0, 16'd5, 4'b0001, 1, 32'h1100_D000);
          check_rx_pkt(2'd0, 16'd5, 4'b0001, 1, 16'd5, 2'd0, 32'h1100_D000);
          push_pkt(2'd0, 16'd5, 4'b0001, 1, 32'h2200_E000);
          check_rx_pkt(2'd0, 16'd5, 4'b0001, 1, 16'd5, 2'd0, 32'h2200_E000);
          push_pkt(2'd0, 16'd5, 4'b0001, 1, 32'h3300_F000);
          check_rx_pkt(2'd0, 16'd5, 4'b0001, 1, 16'd5, 2'd0, 32'h3300_F000);
        end
      join
      check(min_gap_w >= 16, "min inter-packet gap >= 16 idle symbols");
    end

    // Completion discards partial local state, but finishes queued sends.
    push_pkt(2'd0, 16'd5, 4'b0001, 1, 32'hAB00_0000);
    wait_status_bit(0, 0, 1'b1, 2000);  // leave an unread RX packet
    core_write(2'd1, 3'd2, {2'b10, 16'd5, 4'b0010, 10'd3});  // partial TX
    push_pkt(2'd2, 16'd6, 4'b0000, 4, 32'hBC00_0000);
    check(dut.t_queued[2] || dut.t_sending[2], "queued TX before cleanup");
    @(negedge clk); quiesce = 1'b1;
    @(negedge clk);
    check(!quiescent, "wait for queued TX");
    for (i = 0; i < 4000 && !quiescent; i++) @(negedge clk);
    check(quiescent, "local cleanup completes");
    check(dut.q_full == 4'b0 && dut.t_cnt[1] == 0, "partial RX/TX discarded");
    check(!(dut.t_queued | dut.t_sending), "queued TX completed");

    // Packets received during cleanup must still forward, without local RX.
    begin
      integer prev_forwarded;
      prev_forwarded = forwarded_starts;
      inject_idle(20);
      inject_pkt(16'hFFFF, 4'b1111, 16'd9, 2'd1, 1, 32'hCD00_0000, 1'b0);
      inject_idle(800);
      check(forwarded_starts > prev_forwarded, "forward during cleanup");
      check(quiescent && dut.q_full == 4'b0, "drop RX during cleanup");
      inject_stop();
    end

    // A queued packet cannot drain while NET is disabled; DONE must wait.
    @(negedge clk); quiesce = 1'b0;
    host_write(1'b1, 32'd0);
    push_pkt(2'd0, 16'd6, 4'b0000, 1, 32'hDE00_0000);
    @(negedge clk); quiesce = 1'b1;
    repeat (100) @(negedge clk);
    check(!quiescent && dut.t_queued[0], "disabled queued TX blocks cleanup");
    host_write(1'b1, 32'd1);
    for (i = 0; i < 4000 && !quiescent; i++) @(negedge clk);
    check(quiescent, "queued TX drains after enable");

    $display("net_ring_tb: %0d errors", errors);
    if (errors == 0) $display("net_ring_tb: ALL PASS");
    else             $display("net_ring_tb: FAILURES = %0d", errors);
    $finish;
  end

  // global watchdog so the sim always terminates
  initial begin
    #4_000_000;
    $display("[FAIL] global timeout");
    $finish;
  end

endmodule

`default_nettype wire
