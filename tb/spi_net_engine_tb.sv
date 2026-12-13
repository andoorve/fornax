// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

// Unit testbench for net_ni (v3 chip-side NI, NET_SWITCH_PLAN.md):
// CFG/NET_ID, status/poll, TX push contract + READ stream (incl. CRC-16),
// RX WRITE contract + commit + pop, round-robin among queued cores,
// ENABLE & LINK_OK gating (TX + RX), slow sclk (< clk/2), gated sclk,
// OP_READ non-zero MOSI / s_null safety, bad-header OP_WRITE rejection,
// fast-pop no-duplicate-commit, aborted-frame atomicity, re-push restart,
// over-read desync, and quiesce cleanup.
module spi_net_engine_tb;

  localparam MAXP = 6;
  localparam int NUM_CORES = 4;
  localparam int BUF_WORDS = MAXP + 2;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #10 clk = ~clk;            // 50 MHz chip clock

  // Switch SPI clock: supports free-running detuned (~49 MHz), slow (10 MHz),
  // and frame-gated (stopped between frames) modes.
  real  sclk_half   = 10.2;         // ~49 MHz default (detuned vs 50 MHz)
  logic sclk_gated  = 1'b0;
  logic sclk_run    = 1'b0;
  logic sclk        = 1'b0;
  always begin
    #(sclk_half);
    if (!sclk_gated || sclk_run) sclk = ~sclk;
    else sclk = 1'b0;
  end

  logic       cs_n = 1'b1;
  logic       mosi = 1'b0;
  wire        miso;
  wire        miso_oe;

  logic       host_we   = 1'b0;
  logic       host_sel  = 1'b0;
  logic [31:0] host_wdata = 32'h0;
  wire [31:0] cfg_rdata;
  wire [31:0] ctrl_rdata;

  logic       core_req  = 1'b0;
  logic [1:0] core_id   = 2'd0;
  logic       core_we   = 1'b0;
  logic [2:0] core_addr = 3'd0;
  logic [31:0] core_wdata = 32'h0;
  wire [31:0] core_rdata;
  wire        core_ready;
  logic       quiesce = 1'b0;
  wire        quiescent;

  wire        ni_cs_active, ni_fr_start, ni_fr_end, ni_wd_evt, ni_lat_evt;
  wire [ 7:0] ni_wd_idx, ni_lat_idx;
  wire [31:0] ni_rx_word, ni_tx_word;
  logic       gpio_in_ext = 1'b0;
  wire        gpio_out_w, gpio_oe_w, tx_rdy_w;

  net_spi_slave u_spi (
      .clk        (clk),
      .rst_n      (rst_n),
      .sclk_i     (sclk),
      .mosi_i     (mosi),
      .cs_n_i     (cs_n),
      .miso_o     (miso),
      .miso_oe_o  (miso_oe),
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

  net_ni #(
      .MAX_PAYLOAD_WORDS(MAXP)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .cs_active_i(ni_cs_active),
      .fr_start_i (ni_fr_start),
      .fr_end_i   (ni_fr_end),
      .wd_evt_i   (ni_wd_evt),
      .wd_idx_i   (ni_wd_idx),
      .rx_word_i  (ni_rx_word),
      .lat_evt_i  (ni_lat_evt),
      .lat_idx_i  (ni_lat_idx),
      .tx_word_o  (ni_tx_word),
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
      .cfg_rdata  (cfg_rdata),
      .ctrl_rdata (ctrl_rdata),
      .gpio_in_i  (gpio_in_ext),
      .gpio_out_o (gpio_out_w),
      .gpio_oe_o  (gpio_oe_w),
      .tx_rdy_o   (tx_rdy_w)
  );

  // ------------------------------------------------------------------
  // switch-side bit pump. Chip samples MOSI at each sclk rising edge;
  // the bit for edge n is driven at the negedge before it.
  // ------------------------------------------------------------------
  reg [40*32-1:0] drv_bits;   // flat driven bits, word k = [32*k +: 32]
  reg [40*32-1:0] cap_bits;   // flat captured bits (same layout)
  integer         cap_words;

  task spi_frame(input [1:0] op, input integer nwords, input [40*32-1:0] words);
    integer n;
    integer w, b;
    begin
      drv_bits = words;
      drv_bits[31:0] = {30'b0, op};   // word 0 = CMD
      if (sclk_gated) begin
        sclk_run = 1'b0;
        #(sclk_half);
        cs_n = 1'b0;
        mosi = drv_bits[31];          // word 0 bit 31
        #(sclk_half);
        sclk_run = 1'b1;
      end else begin
        @(negedge sclk);
        cs_n = 1'b0;
        mosi = drv_bits[31];          // word 0 bit 31
      end
      for (n = 0; n < 32*nwords; n++) begin
        @(posedge sclk);
        w = n / 32;
        b = 31 - (n % 32);
        cap_bits[32*w + b] = miso;
        @(negedge sclk);
        w = (n + 1) / 32;
        b = 31 - ((n + 1) % 32);
        mosi = (w < nwords) ? drv_bits[32*w + b] : 1'b0;
      end
      cs_n = 1'b1;
      mosi = 1'b0;
      if (sclk_gated) begin
        sclk_run = 1'b0;
      end
      repeat (6) @(posedge clk);
      cap_words = nwords;
    end
  endtask

  function [31:0] cap_word(input integer k);
    cap_word = cap_bits[32*k +: 32];
  endfunction

  // ------------------------------------------------------------------
  // core-port helpers
  // ------------------------------------------------------------------
  task core_read(input [1:0] id, input [2:0] addr, output [31:0] rdata);
    begin
      @(posedge clk);
      core_req <= 1'b1; core_id <= id; core_we <= 1'b0; core_addr <= addr;
      @(posedge clk);
      while (!core_ready) @(posedge clk);
      rdata = core_rdata;
      core_req <= 1'b0;
      @(posedge clk);
    end
  endtask

  task core_write(input [1:0] id, input [2:0] addr, input [31:0] wdata);
    begin
      @(posedge clk);
      core_req <= 1'b1; core_id <= id; core_we <= 1'b1;
      core_addr <= addr; core_wdata <= wdata;
      @(posedge clk);
      while (!core_ready) @(posedge clk);
      core_req <= 1'b0;
      @(posedge clk);
    end
  endtask

  task set_enable(input logic en);
    begin
      @(posedge clk); host_we <= 1'b1; host_sel <= 1'b1; host_wdata <= {31'b0, en};
      @(posedge clk); host_we <= 1'b0;
      repeat (2) @(posedge clk);
    end
  endtask

  integer errors = 0;
  reg [31:0] cw;
  task automatic chk(input [255:0] what, input [31:0] got, input [31:0] exp);
    begin
      if (got !== exp) begin
        errors = errors + 1;
        $display("[FAIL] %0s @ %0t: got %h exp %h", what, $time, got, exp);
      end
    end
  endtask

  function [15:0] crc_step2(input [15:0] c, input [1:0] d);
    reg [15:0] x; reg fb;
    begin
      x = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      crc_step2 = x;
    end
  endfunction

  function [15:0] crc_step32(input [15:0] c, input [31:0] w);
    reg [15:0] x; integer p;
    begin
      x = c;
      for (p = 15; p >= 0; p = p - 1) x = crc_step2(x, w[2*p +: 2]);
      crc_step32 = x;
    end
  endfunction

  // Verify CRC-16 word at cap_word(2 + 2 + len) over stream words 0..(len+1)
  task automatic chk_read_crc(input [255:0] what, input integer len);
    integer k;
    reg [15:0] exp_crc;
    begin
      exp_crc = 16'hFFFF;
      for (k = 0; k < len + 2; k++)
        exp_crc = crc_step32(exp_crc, cap_word(2 + k));
      chk(what, cap_word(2 + len + 2), {exp_crc, 16'h0});
    end
  endtask

  // packet builder: header w0, SRC w1, payload w2.., CRC last
  // placed at frame words 2.. (word 0 = CMD, word 1 = bubble)
  function [40*32-1:0] mkpkt(input [15:0] dst, input [3:0] msk,
                             input [15:0] src, input [9:0] len);
    integer i;
    reg [31:0] w; reg [15:0] c;
    reg [40*32-1:0] p;
    begin
      p = '0;
      w = {2'b10, dst, msk, len};
      p[2*32 +: 32] = w;  c = crc_step32(16'hFFFF, w);
      w = {src, 2'd0, 14'b0};
      p[3*32 +: 32] = w;  c = crc_step32(c, w);
      for (i = 0; i < len; i++) begin
        w = 32'hA5A5_0000 + 32'(i);
        p[32*(i+4) +: 32] = w;  c = crc_step32(c, w);
      end
      p[32*(len+4) +: 32] = {c, 16'h0};   // CRC word (v2 wire format)
      mkpkt = p;
    end
  endfunction

  integer i;
  reg [31:0] r;
  reg [40*32-1:0] tx_pat;

  initial begin
    $dumpfile("tb/spi_net_engine_tb.vcd");
    $dumpvars(0, spi_net_engine_tb);
    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (4) @(posedge clk);

    // ------------------------------------------------------------
    // 1. CFG: rank=5, board=1, errs=7; link_ok set
    // ------------------------------------------------------------
    spi_frame(2'd3, 4, {32'h0000_0007, {1'b1, 1'b0, 14'd1, 16'd5}, 32'h0, 32'h0});
    repeat (5) @(posedge clk);
    core_read(2'd0, 3'd0, r);
    chk("cfg: NET_ID rank", r[15:0], 16'd5);
    chk("cfg: NET_ID board", r[31:16], 16'd1);
    chk("cfg: cfg_rdata", cfg_rdata, {16'd1, 16'd5});
    core_read(2'd1, 3'd1, r);
    chk("cfg: LINK_OK", r[2], 1'b1);
    chk("cfg: LINK_ERRS", r[23:16], 8'd7);

    // ------------------------------------------------------------
    // 2. ENABLE=0 gates TX (POLL must report pending=0, READ returns 0
    //    and leaves queued packet intact)
    // ------------------------------------------------------------
    core_write(2'd0, 3'd2, {2'b10, 16'd7, 4'b0010, 10'd6});  // word 0
    core_write(2'd0, 3'd2, {16'hBEEF, 2'd0, 14'b0});         // word 1 (SRC)
    for (i = 0; i < 6; i++)
      core_write(2'd0, 3'd2, 32'h1234_0000 + 32'(i));
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("disabled: POLL pending=0", cw[10:0], 11'd0);
    chk("disabled: POLL enabled=0", cw[18], 1'b0);
    spi_frame(2'd1, 5, '0);
    chk("disabled: READ yields 0", cap_word(2), 32'h0);
    core_read(2'd0, 3'd1, r);
    chk("disabled: TX still queued", r[1], 1'b0);

    // ------------------------------------------------------------
    // 3. host ENABLE=1; POLL reports pending=9, READ streams + CRC-16
    // ------------------------------------------------------------
    set_enable(1'b1);
    chk("enable: ctrl_rdata", ctrl_rdata[0], 1'b1);
    core_read(2'd0, 3'd1, r);
    chk("enable: clears LINK_ERRS", r[23:16], 8'd0);

    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("tx: pending", cw[10:0], 11'd9);
    chk("tx: pick", cw[12:11], 2'd0);
    chk("tx: rx_free", cw[16:13], 4'b1111);
    chk("tx: enabled", cw[18], 1'b1);
    chk("tx: link_ok", cw[17], 1'b1);

    spi_frame(2'd1, 11, '0);
    cw = cap_word(2);
    chk("tx: stream hdr MAGIC", cw[31:30], 2'b10);
    chk("tx: stream hdr LEN", cw[9:0], 10'd6);
    chk("tx: stream hdr dst", cw[29:14], 16'd7);
    chk("tx: stream hdr msk", cw[13:10], 4'b0010);
    cw = cap_word(3);
    chk("tx: stream SRC", cw[31:16], 16'hBEEF);
    chk("tx: stream pay0", cap_word(4), 32'h1234_0000);
    chk("tx: stream pay5", cap_word(9), 32'h1234_0005);
    chk_read_crc("tx: stream CRC-16 (LEN=6)", 6);
    core_read(2'd0, 3'd1, r);
    chk("tx: TX_FREE after READ", r[1], 1'b1);

    // ------------------------------------------------------------
    // 4. RX: WRITE to cores 0 and 1 (mask 0011); both commit; pops work
    // ------------------------------------------------------------
    spi_frame(2'd2, 11, mkpkt(16'd5, 4'b0011, 16'd2, 10'd6));
    core_read(2'd0, 3'd1, r);
    chk("rx: RX_AVAIL c0", r[0], 1'b1);
    core_read(2'd1, 3'd1, r);
    chk("rx: RX_AVAIL c1", r[0], 1'b1);
    for (i = 0; i < 8; i++) begin
      core_read(2'd0, 3'd3, r);
      if (i == 0) chk("rx: pop0 dst", r[29:14], 16'd5);
      else if (i == 1) chk("rx: pop1 src", r[31:16], 16'd2);
      else chk("rx: pop pay", r, 32'hA5A5_0000 + 32'(i - 2));
    end
    core_read(2'd0, 3'd1, r);
    chk("rx: RX_AVAIL cleared", r[0], 1'b0);
    core_read(2'd1, 3'd1, r);
    chk("rx: c1 still avail", r[0], 1'b1);

    // ------------------------------------------------------------
    // 5. RR + non-zero MOSI on last word of OP_READ must NOT re-decode
    //    CMD or steal core 2's queued packet; check CRC on both
    // ------------------------------------------------------------
    core_write(2'd1, 3'd2, {2'b10, 16'd9, 4'b0001, 10'd2});
    core_write(2'd1, 3'd2, 32'h0);
    core_write(2'd1, 3'd2, 32'hDEAD_0001);
    core_write(2'd1, 3'd2, 32'hDEAD_0002);
    // Debounce check: immediately after last push, core 1 is not yet eligible
    chk("debounce: c1 not eligible at age 0", dut.tx_elig[1], 1'b0);
    core_write(2'd2, 3'd2, {2'b10, 16'd9, 4'b0001, 10'd2});
    core_write(2'd2, 3'd2, 32'h0);
    core_write(2'd2, 3'd2, 32'hCAFE_0001);
    core_write(2'd2, 3'd2, 32'hCAFE_0002);
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("rr: pick c1", cw[12:11], 2'd1);
    // Drive MOSI = OP_READ (32'h1) on word 6 (CRC word) to test re-decode bug
    tx_pat = '0;
    tx_pat[6*32 +: 32] = 32'h0000_0001;
    spi_frame(2'd1, 7, tx_pat);
    chk("rr: c1 pay0", cap_word(4), 32'hDEAD_0001);
    chk("rr: c1 pay1", cap_word(5), 32'hDEAD_0002);
    chk_read_crc("rr: c1 CRC-16 (LEN=2)", 2);
    repeat (4) @(posedge clk);
    chk("rr: op_active idle after READ", dut.op_active, 1'b0);
    // Core 2 MUST still be queued and picked next
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("rr: pick c2 (not stolen)", cw[12:11], 2'd2);
    chk("rr: c2 pending=5", cw[10:0], 11'd5);
    spi_frame(2'd1, 7, '0);
    chk("rr: c2 pay0", cap_word(4), 32'hCAFE_0001);
    chk("rr: c2 pay1", cap_word(5), 32'hCAFE_0002);
    chk_read_crc("rr: c2 CRC-16 (LEN=2)", 2);
    core_read(2'd2, 3'd1, r);
    chk("rr: c2 freed", r[1], 1'b1);

    // ------------------------------------------------------------
    // 6. s_null OP_READ must NOT clobber an unrelated core's partial TX
    // ------------------------------------------------------------
    // Start partial TX on core 2 (the last s_core!)
    core_write(2'd2, 3'd2, {2'b10, 16'd11, 4'b0001, 10'd0});  // LEN=0 (2 words)
    spi_frame(2'd1, 7, '0);   // s_null READ (nothing queued)
    chk("s_null: returns 0", cap_word(2), 32'h0);
    // Finish core 2's LEN=0 packet and read it back
    core_write(2'd2, 3'd2, 32'h4321_0000);
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("s_null: c2 partial survived (pending=3)", cw[10:0], 11'd3);
    spi_frame(2'd1, 5, '0);
    chk("s_null: c2 LEN=0 SRC", cap_word(3), 32'h4321_0000);
    chk_read_crc("s_null: c2 CRC-16 (LEN=0)", 0);

    // ------------------------------------------------------------
    // 7. Slow sclk (10 MHz < clk/2): OP_READ must not zero xc_word
    // ------------------------------------------------------------
    sclk_half = 50.0;  // 10 MHz
    core_write(2'd0, 3'd2, {2'b10, 16'd8, 4'b0100, 10'd2});
    core_write(2'd0, 3'd2, 32'h55AA_0000);
    core_write(2'd0, 3'd2, 32'h1122_3344);
    core_write(2'd0, 3'd2, 32'h5566_7788);
    repeat (20) @(posedge clk);
    spi_frame(2'd1, 7, '0);
    chk("slow_sclk: hdr", cap_word(2), {2'b10, 16'd8, 4'b0100, 10'd2});
    chk("slow_sclk: src", cap_word(3), 32'h55AA_0000);
    chk("slow_sclk: pay0", cap_word(4), 32'h1122_3344);
    chk("slow_sclk: pay1", cap_word(5), 32'h5566_7788);
    chk_read_crc("slow_sclk: CRC-16", 2);

    // ------------------------------------------------------------
    // 8. Fast core RX pop during slow CRC word must NOT double-commit
    //    on fr_end (sclk still 10 MHz -> 32 sclk CRC = 3200ns >> pop time)
    // ------------------------------------------------------------
    fork
      begin
        spi_frame(2'd2, 7, mkpkt(16'd5, 4'b0001, 16'd4, 10'd2));
      end
      begin
        // Wait until core 0 sees RX_AVAIL (before CRC word / fr_end), pop all 4 words
        r = 32'd0;
        while (!r[0]) core_read(2'd0, 3'd1, r);
        for (i = 0; i < 4; i++) core_read(2'd0, 3'd3, r);
      end
    join
    repeat (5) @(posedge clk);
    core_read(2'd0, 3'd1, r);
    chk("fast_pop: no duplicate commit on fr_end", r[0], 1'b0);

    // ------------------------------------------------------------
    // 9. Frame-gated sclk (stopped between frames): back-to-back frames
    // ------------------------------------------------------------
    sclk_half  = 10.2;
    sclk_gated = 1'b1;
    core_write(2'd3, 3'd2, {2'b10, 16'd12, 4'b0001, 10'd1});
    core_write(2'd3, 3'd2, 32'hABCD_0000);
    core_write(2'd3, 3'd2, 32'h9988_7766);
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("gated_sclk: POLL pending=4", cw[10:0], 11'd4);
    spi_frame(2'd1, 6, '0);
    chk("gated_sclk: READ pay0", cap_word(4), 32'h9988_7766);
    chk_read_crc("gated_sclk: READ CRC-16", 1);
    spi_frame(2'd2, 6, mkpkt(16'd5, 4'b1000, 16'd9, 10'd1));
    core_read(2'd3, 3'd1, r);
    chk("gated_sclk: WRITE committed", r[0], 1'b1);
    for (i = 0; i < 3; i++) core_read(2'd3, 3'd3, r);
    sclk_gated = 1'b0;

    // ------------------------------------------------------------
    // 10. Bad-header OP_WRITE (bad MAGIC or LEN > MAXP) rejected
    // ------------------------------------------------------------
    tx_pat = mkpkt(16'd5, 4'b0100, 16'd2, 10'd2);
    tx_pat[2*32 +: 32] = {2'b01, 16'd5, 4'b0100, 10'd2};   // bad MAGIC
    spi_frame(2'd2, 7, tx_pat);
    core_read(2'd2, 3'd1, r);
    chk("bad_write: bad MAGIC rejected", r[0], 1'b0);

    tx_pat = '0;
    tx_pat[2*32 +: 32] = {2'b10, 16'd5, 4'b0100, 10'd9};   // LEN > MAXP
    spi_frame(2'd2, 13, tx_pat);
    core_read(2'd2, 3'd1, r);
    chk("bad_write: LEN>MAXP rejected", r[0], 1'b0);

    // ------------------------------------------------------------
    // 11. ENABLE=0: WRITE discarded; LINK_OK=0: WRITE & TX blocked
    // ------------------------------------------------------------
    set_enable(1'b0);
    spi_frame(2'd2, 11, mkpkt(16'd5, 4'b0100, 16'd2, 10'd6));
    core_read(2'd2, 3'd1, r);
    chk("disabled: no RX_AVAIL", r[0], 1'b0);

    // LINK_OK=0 with ENABLE=1
    set_enable(1'b1);
    spi_frame(2'd3, 4, {32'h0, {1'b0, 1'b0, 14'd1, 16'd5}, 32'h0, 32'h0});
    spi_frame(2'd2, 11, mkpkt(16'd5, 4'b0100, 16'd2, 10'd6));
    core_read(2'd2, 3'd1, r);
    chk("link_down: no RX_AVAIL", r[0], 1'b0);
    // restore LINK_OK=1
    spi_frame(2'd3, 4, {32'h0, {1'b1, 1'b0, 14'd1, 16'd5}, 32'h0, 32'h0});

    // ------------------------------------------------------------
    // 12. aborted WRITE (cs_n mid-frame): no commit
    // ------------------------------------------------------------
    begin
      reg [40*32-1:0] pkt;
      integer n, w2, b2;
      pkt = mkpkt(16'd5, 4'b0100, 16'd2, 10'd6);
      drv_bits = pkt;
      drv_bits[31:0] = {30'b0, 2'd2};
      @(negedge sclk);
      cs_n = 1'b0;
      mosi = drv_bits[31];
      for (n = 1; n < 32*7; n++) begin
        @(negedge sclk);
        w2 = n / 32; b2 = 31 - (n % 32);
        mosi = drv_bits[32*w2 + b2];
      end
      @(negedge sclk);
      cs_n = 1'b1;
      mosi = 1'b0;
    end
    repeat (10) @(posedge clk);
    core_read(2'd2, 3'd1, r);
    chk("abort: no RX_AVAIL", r[0], 1'b0);

    // ------------------------------------------------------------
    // 13. bad-LEN word 0 ignored; re-push word 0 restarts
    // ------------------------------------------------------------
    core_write(2'd3, 3'd2, {2'b10, 16'd3, 4'b1000, 10'd63}); // LEN > MAXP
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("badlen: pending 0", cw[10:0], 11'd0);
    core_write(2'd3, 3'd2, {2'b10, 16'd3, 4'b1000, 10'd2});
    core_write(2'd3, 3'd2, 32'h0);
    core_write(2'd3, 3'd2, 32'hF00D_0001);
    core_write(2'd3, 3'd2, 32'hF00D_0002);
    core_write(2'd3, 3'd2, {2'b10, 16'd4, 4'b1000, 10'd2}); // re-push w0
    core_write(2'd3, 3'd2, 32'h0);
    core_write(2'd3, 3'd2, 32'hF00D_0003);
    core_write(2'd3, 3'd2, 32'hF00D_0004);
    repeat (20) @(posedge clk);
    spi_frame(2'd1, 7, '0);
    cw = cap_word(2);
    chk("rep: dst is re-push", cw[29:14], 16'd4);
    chk("rep: payload0", cap_word(4), 32'hF00D_0003);
    chk("rep: payload1", cap_word(5), 32'hF00D_0004);
    chk_read_crc("rep: CRC-16", 2);

    // ------------------------------------------------------------
    // 14. over-read desync: core 1 pops 10 reads (2 extra) on its c1
    //     packet from test 4 -> eats next header; next WRITE commits
    // ------------------------------------------------------------
    for (i = 0; i < 10; i++) core_read(2'd1, 3'd3, r);
    core_read(2'd1, 3'd1, r);
    chk("overread: RX_AVAIL cleared", r[0], 1'b0);
    spi_frame(2'd2, 11, mkpkt(16'd6, 4'b0010, 16'd3, 10'd6));
    core_read(2'd1, 3'd1, r);
    chk("overread: RX_AVAIL after commit", r[0], 1'b1);
    core_read(2'd1, 3'd3, r);
    core_read(2'd1, 3'd3, r);
    core_read(2'd1, 3'd3, r);
    chk("overread: resync (wrapped)", r, 32'hA5A5_0002);

    // ------------------------------------------------------------
    // 15. quiesce: deliveries discarded, quiescent asserts
    // ------------------------------------------------------------
    quiesce = 1'b1;
    repeat (10) @(posedge clk);
    chk("quiesce: quiescent", quiescent, 1'b1);
    spi_frame(2'd2, 11, mkpkt(16'd6, 4'b0100, 16'd3, 10'd6));
    core_read(2'd2, 3'd1, r);
    chk("quiesce: delivery discarded", r[0], 1'b0);
    quiesce = 1'b0;
    repeat (5) @(posedge clk);

    // ------------------------------------------------------------------
    // 16. CRC-16/CCITT-FALSE known-answer check (independently computed with
    // a byte-serial reference: poly 0x1021, init 0xFFFF, MSB-first — the same
    // bit order the NI's word-serial crc_step32 implements over the 4 bytes
    // of each wire word, big-endian):
    //   CRC16-CCITT-FALSE("1234")       = 0x5349
    //   CRC16-CCITT-FALSE("12345678")   = 0xA12B
    //   CRC16-CCITT-FALSE(deadbeefcafebabe) = 0x07BA
    //   (byte-serial NIST vector "123456789" -> 0x29B1 is not word-aligned;
    //   the NI CRCs whole 32-bit words only)
    // ------------------------------------------------------------------
    begin
      reg [15:0] k;
      k = 16'hFFFF;  k = crc_step32(k, 32'h31323334);
      chk("crc16 KAT (1234 -> 0x5349)", {16'h0, k}, 32'h5349);
      k = 16'hFFFF;  k = crc_step32(k, 32'h31323334);
      k = crc_step32(k, 32'h35363738);
      chk("crc16 KAT (12345678 -> 0xA12B)", {16'h0, k}, 32'hA12B);
      k = 16'hFFFF;  k = crc_step32(k, 32'hDEADBEEF);
      k = crc_step32(k, 32'hCAFEBABE);
      chk("crc16 KAT (deadbeefcafebabe -> 0x07BA)", {16'h0, k}, 32'h07BA);
    end

    // ------------------------------------------------------------------
    // 17. Synchronous frame-epoch recovery: empty cs_n pulse + 1-bit abort
    //     (fr_end_d edge case) + 13-bit mid-word abort followed by OP_POLL
    // ------------------------------------------------------------------
    begin
      // Empty cs_n pulse (no sclk edges while cs_n low)
      sclk_gated = 1'b1;
      sclk_run   = 1'b0;
      repeat (6) @(posedge clk);
      cs_n = 1'b0;
      repeat (6) @(posedge clk);
      cs_n = 1'b1;
      repeat (6) @(posedge clk);
      // 1-bit aborted frame (tests fr_end_d seeing s_frame_seen flip before c_frame_tog)
      cs_n = 1'b0;
      mosi = 1'b1;
      #(sclk_half);
      sclk_run = 1'b1;
      @(negedge sclk);
      sclk_run = 1'b0;
      cs_n = 1'b1;
      mosi = 1'b0;
      repeat (6) @(posedge clk);
      spi_frame(2'd0, 3, '0);
      cw = cap_word(2);
      chk("epoch_recov: link_ok & enable after 1-bit abort", cw[18:17], 2'b11);
      // 13-bit mid-word abort (non-word-aligned!)
      cs_n = 1'b0;
      mosi = 1'b1;
      #(sclk_half);
      sclk_run = 1'b1;
      repeat (13) @(negedge sclk);
      sclk_run = 1'b0;
      cs_n = 1'b1;
      mosi = 1'b0;
      repeat (6) @(posedge clk);
      // Next OP_POLL must still align at word 0 bit 31 and read clean status
      spi_frame(2'd0, 3, '0);
      cw = cap_word(2);
      chk("epoch_recov: link_ok & enable after 13-bit abort", cw[18:17], 2'b11);
      sclk_gated = 1'b0;
    end

    // ----------------------------------------------------------------
    // 18. Auxiliary West pads: tx_rdy_o + bidir GPIO (core_addr == 3'd4)
    // ----------------------------------------------------------------
    begin
      logic [31:0] gr;
      // GPIO defaults to OE=0, OUT=0; bit 2 reflects live gpio_in_ext
      chk("gpio: reset oe=0",  {31'b0, gpio_oe_w},  32'd0);
      chk("gpio: reset out=0", {31'b0, gpio_out_w}, 32'd0);
      gpio_in_ext = 1'b1;
      core_read(2'd0, 3'd4, gr);
      chk("gpio: read in=1 oe=0 out=0", gr, 32'b100);
      gpio_in_ext = 1'b0;
      core_read(2'd2, 3'd4, gr);
      chk("gpio: read in=0 oe=0 out=0", gr, 32'b000);

      // Write OE=1, OUT=1 then OUT=0, then release OE=0
      core_write(2'd1, 3'd4, 32'hFFFF_FF03);
      chk("gpio: wr oe=1",  {31'b0, gpio_oe_w},  32'd1);
      chk("gpio: wr out=1", {31'b0, gpio_out_w}, 32'd1);
      core_read(2'd3, 3'd4, gr);
      chk("gpio: rdback oe=1 out=1", gr, 32'b011);

      core_write(2'd0, 3'd4, 32'h0000_0002);
      chk("gpio: wr oe=1 out=0", {30'b0, gpio_oe_w, gpio_out_w}, 32'b10);

      // Quiesce must not disturb GPIO state
      quiesce = 1'b1;
      repeat (4) @(posedge clk);
      chk("gpio: preserved across quiesce", {30'b0, gpio_oe_w, gpio_out_w}, 32'b10);
      quiesce = 1'b0;
      core_write(2'd0, 3'd4, 32'h0000_0000);
      chk("gpio: release oe=0 out=0", {30'b0, gpio_oe_w, gpio_out_w}, 32'b00);

      // tx_rdy_o: 0 when idle, stays 0 before LOC_ARB_AGE, 1 after age, 0 once OP_READ drains
      chk("tx_rdy: idle=0", {31'b0, tx_rdy_w}, 32'd0);
      core_write(2'd0, 3'd2, {2'b10, 16'd0, 4'b0001, 10'd1});
      core_write(2'd0, 3'd2, 32'h0);
      core_write(2'd0, 3'd2, 32'h1357_2468);
      @(posedge clk);
      chk("tx_rdy: 0 before LOC_ARB_AGE", {31'b0, tx_rdy_w}, 32'd0);
      repeat (20) @(posedge clk);
      chk("tx_rdy: 1 after LOC_ARB_AGE", {31'b0, tx_rdy_w}, 32'd1);
      spi_frame(2'd1, 6, '0);
      repeat (2) @(posedge clk);
      chk("tx_rdy: 0 after OP_READ drain", {31'b0, tx_rdy_w}, 32'd0);
    end

    $display("spi_net_engine_tb: %0d errors", errors);
    if (errors == 0) $display("spi_net_engine_tb: ALL PASS");
    else begin
      $display("spi_net_engine_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #500000;
    $display("[FAIL] global timeout");
    $finish;
  end

endmodule

`default_nettype wire
