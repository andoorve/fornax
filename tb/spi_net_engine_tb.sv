`default_nettype none `timescale 1ns / 1ps

// Unit testbench for net_ni (v3 chip-side NI, NET_SWITCH_PLAN.md):
// CFG/NET_ID, status/poll, TX push contract + READ stream, RX WRITE
// contract + commit + pop, round-robin among queued cores, ENABLE
// gating, aborted-frame atomicity, re-push restart, over-read desync,
// and quiesce cleanup.
//
// The tb is the switch: it is SPI master on an independent (detuned)
// oscillator, drives one cs_n frame per operation. Frame layout: word 0
// CMD, word 1 bubble (switch ignores MISO), words 2.. op data.
module spi_net_engine_tb;

  localparam MAXP = 6;
  localparam int NUM_CORES = 4;
  localparam int BUF_WORDS = MAXP + 2;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #10 clk = ~clk;            // 50 MHz chip clock

  logic sclk = 1'b0;
  always #10.2 sclk = ~sclk;        // ~49 MHz switch oscillator (detuned)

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

  net_ni #(
      .MAX_PAYLOAD_WORDS(MAXP)
  ) dut (
      .clk           (clk),
      .rst_n         (rst_n),
      .spi_s_sclk    (sclk),
      .spi_s_mosi    (mosi),
      .spi_s_cs_n    (cs_n),
      .spi_s_miso    (miso),
      .spi_s_miso_oe (miso_oe),
      .core_req    (core_req),
      .core_id     (core_id),
      .core_we     (core_we),
      .core_addr   (core_addr),
      .core_wdata  (core_wdata),
      .core_rdata  (core_rdata),
      .core_ready  (core_ready),
      .quiesce_i   (quiesce),
      .quiescent_o (quiescent),
      .host_we     (host_we),
      .host_sel    (host_sel),
      .host_wdata  (host_wdata),
      .cfg_rdata   (cfg_rdata),
      .ctrl_rdata  (ctrl_rdata)
  );

  // ------------------------------------------------------------------
  // switch-side bit pump. Chip samples MOSI at each sclk rising edge;
  // the bit for edge n is driven at the negedge before it. Frame
  // relative: negedge 0 asserts cs_n and drives CMD bit31.
  // ------------------------------------------------------------------
  reg [40*32-1:0] drv_bits;   // flat driven bits, word k = [32*k +: 32]
  reg [40*32-1:0] cap_bits;   // flat captured bits (same layout)
  integer         cap_words;  // words captured

  task spi_frame(input [1:0] op, input integer nwords, input [40*32-1:0] words);
    integer n;
    integer w, b;
    begin
      drv_bits = words;
      drv_bits[31:0] = {30'b0, op};   // word 0 = CMD
      @(negedge sclk);
      cs_n = 1'b0;
      mosi = drv_bits[40*32-1];       // flat bit 0 = word0 bit31
      for (n = 1; n <= 32*nwords; n++) begin
        @(negedge sclk);
        // capture launched at the posedge inside (negedge n-1, negedge n):
        // chip output flat bit n-1, which lives in word (n-1)/32
        w = (n-1) / 32;
        b = 31 - ((n-1) % 32);
        cap_bits[32*w + b] = miso;
        // drive flat bit n
        w = n / 32;
        b = 31 - (n % 32);
        mosi = drv_bits[32*w + b];
      end
      // (the loop's n=32*nwords iteration already captured the last bit;
      //  an extra capture here would sample after cs_n rises and clobber
      //  the last word's bit0 with the next word's bit31)
      cs_n = 1'b1;
      mosi = 1'b0;
      repeat (2) @(negedge sclk);
      cap_words = nwords;
      $display("SPIF: op=%0d words=%0d", op, nwords);
      for (w = 0; w < nwords; w++)
        $display("  drv[%0d]=%h  cap[%0d]=%h", w, drv_bits[32*w +: 32], w, cap_bits[32*w +: 32]);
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

  integer errors = 0;
  reg [31:0] cw;
  task automatic chk(input [127:0] what, input [31:0] got, input [31:0] exp);
    begin
      if (got !== exp) begin
        errors = errors + 1;
        $display("[FAIL] %0s @ %0t: got %0d exp %0d", what, $time, got, exp);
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

  // packet builder: header w0, SRC w1, payload w2..
  // packet placed at frame words 2.. (word 0 = CMD, word 1 = bubble)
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
  reg [31:0] r, s;

  initial begin
    $dumpfile("tb/spi_net_engine_tb.vcd");
    $dumpvars(0, spi_net_engine_tb);
    // reset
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
    // 2. host ENABLE=1 via mailbox sideband; ctrl_rdata mirrors
    // ------------------------------------------------------------
    @(posedge clk); host_we <= 1'b1; host_sel <= 1'b1; host_wdata <= 32'h1;
    @(posedge clk); host_we <= 1'b0;
    repeat (2) @(posedge clk);
    chk("enable: ctrl_rdata", ctrl_rdata[0], 1'b1);

    // ------------------------------------------------------------
    // 3. TX: core 0 pushes a full packet, POLL reports it, READ streams it
    // ------------------------------------------------------------
    core_write(2'd0, 3'd2, {2'b10, 16'd7, 4'b0010, 10'd6});  // word 0
    core_write(2'd0, 3'd2, {16'hBEEF, 2'd0, 14'b0});          // word 1 (SRC)
    for (i = 0; i < 6; i++)
      core_write(2'd0, 3'd2, 32'h1234_0000 + 32'(i));          // payload
    core_read(2'd0, 3'd1, r);
    chk("tx: TX_FREE after push", r[1], 1'b0);

    // debounce: not eligible until 16 clk quiet
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("tx: pending (pushes exceeded debounce)", cw[10:0], 11'd9);
    repeat (20) @(posedge clk);

    spi_frame(2'd0, 3, '0);
    $display("DBGP pick=%0d pp=%0d len0=%0d cap2=%h", dut.tx_pick, dut.pick_pending, dut.t_len[0], cap_word(2));
    cw = cap_word(2);
    chk("tx: pending", cw[10:0], 11'd9);
    cw = cap_word(2);
    chk("tx: pick", cw[12:11], 2'd0);
    cw = cap_word(2);
    chk("tx: rx_free", cw[16:13], 4'b1111);
    cw = cap_word(2);
    chk("tx: enabled", cw[18], 1'b1);
    cw = cap_word(2);
    chk("tx: link_ok", cw[17], 1'b1);

    // READ: switch clocks 2 + LEN words from word 2
    spi_frame(2'd1, 11, '0);
    cw = cap_word(2);
    chk("tx: stream hdr MAGIC", cw[31:30], 2'b10);
    cw = cap_word(2);
    chk("tx: stream hdr LEN", cw[9:0], 10'd6);
    cw = cap_word(2);
    chk("tx: stream hdr dst", cw[29:14], 16'd7);
    cw = cap_word(2);
    chk("tx: stream hdr msk", cw[13:10], 4'b0010);
    cw = cap_word(3);
    chk("tx: stream SRC", cw[31:16], 16'hBEEF);
    chk("tx: stream pay0", cap_word(4), 32'h1234_0000);
    chk("tx: stream pay5", cap_word(9), 32'h1234_0005);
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
    // 5. RR among queued cores: push on cores 1 and 2, poll picks 1 then 2
    // ------------------------------------------------------------
    core_write(2'd1, 3'd2, {2'b10, 16'd9, 4'b0001, 10'd2});
    core_write(2'd1, 3'd2, 32'h0);
    core_write(2'd1, 3'd2, 32'hDEAD_0001);
    core_write(2'd1, 3'd2, 32'hDEAD_0002);
    core_write(2'd2, 3'd2, {2'b10, 16'd9, 4'b0001, 10'd2});
    core_write(2'd2, 3'd2, 32'h0);
    core_write(2'd2, 3'd2, 32'hCAFE_0001);
    core_write(2'd2, 3'd2, 32'hCAFE_0002);
    repeat (20) @(posedge clk);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("rr: pick c1", cw[12:11], 2'd1);
    spi_frame(2'd1, 5, '0);
    chk("rr: c1 pay", cap_word(4), 32'hDEAD_0001);
    spi_frame(2'd0, 3, '0);
    cw = cap_word(2);
    chk("rr: pick c2", cw[12:11], 2'd2);
    spi_frame(2'd1, 7, '0);              // drain core 2
    cw = cap_word(4);
    chk("rr: c2 pay", cw, 32'hCAFE_0001);
    core_read(2'd2, 3'd1, r);
    chk("rr: c2 freed", r[1], 1'b1);

    // ------------------------------------------------------------
    // 6. ENABLE=0: WRITE discarded (no commit, no counter)
    // ------------------------------------------------------------
    @(posedge clk); host_we <= 1'b1; host_sel <= 1'b1; host_wdata <= 32'h0;
    @(posedge clk); host_we <= 1'b0;
    repeat (2) @(posedge clk);
    spi_frame(2'd2, 11, mkpkt(16'd5, 4'b0100, 16'd2, 10'd6));
    core_read(2'd2, 3'd1, r);
    chk("disabled: no RX_AVAIL", r[0], 1'b0);

    // ------------------------------------------------------------
    // 7. aborted WRITE (cs_n mid-frame): no commit
    // ------------------------------------------------------------
    @(posedge clk); host_we <= 1'b1; host_sel <= 1'b1; host_wdata <= 32'h1;
    @(posedge clk); host_we <= 1'b0;
    // send only 5 of 8 words then abort
    begin
      // drive CMD + bubble + 5 of 8 data words, then cut the frame
      reg [40*32-1:0] pkt;
      integer n, w2, b2;
      pkt = mkpkt(16'd5, 4'b0100, 16'd2, 10'd6);
      drv_bits = pkt;
      drv_bits[31:0] = {30'b0, 2'd2};
      @(negedge sclk);
      cs_n = 1'b0;
      mosi = drv_bits[31];               // CMD bit31
      for (n = 1; n < 32*7; n++) begin   // 7 words driven, frame cut early
        @(negedge sclk);
        w2 = n / 32; b2 = 31 - (n % 32);
        mosi = drv_bits[32*w2 + b2];
      end
      @(negedge sclk);
      cs_n = 1'b1;
    end
    repeat (10) @(posedge clk);
    core_read(2'd2, 3'd1, r);
    chk("abort: no RX_AVAIL", r[0], 1'b0);

    // ------------------------------------------------------------
    // 8. bad-LEN word 0 ignored; re-push word 0 restarts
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
    spi_frame(2'd1, 5, '0);
    cw = cap_word(2);
    chk("rep: dst is re-push", cw[29:14], 16'd4);
    chk("rep: payload", cap_word(4), 32'hF00D_0003);

    // ------------------------------------------------------------
    // 9. over-read desync: core 1 pops 10 reads (2 extra) on its c1
    //    packet from test 4 -> eats next header; next WRITE commits and
    //    the counter self-heals
    // ------------------------------------------------------------
    for (i = 0; i < 10; i++) core_read(2'd1, 3'd3, r);
    core_read(2'd1, 3'd1, r);
    chk("overread: RX_AVAIL cleared", r[0], 1'b0);
    spi_frame(2'd2, 11, mkpkt(16'd6, 4'b0010, 16'd3, 10'd6));
    core_read(2'd1, 3'd1, r);
    chk("overread: RX_AVAIL after commit", r[0], 1'b1);
    // first 2 reads return stale garbage (desync), then resync
    core_read(2'd1, 3'd3, r);   // eats word0 (desynced)
    core_read(2'd1, 3'd3, r);   // eats word1
    core_read(2'd1, 3'd3, r);
    // q_rem underflowed to 14: read ptr = 8-14 wraps to 2 -> payload idx 0
    // is skipped; the desync self-heals after the counter wraps (v2 §6)
    chk("overread: resync (wrapped)", r, 32'hA5A5_0002);

    // ------------------------------------------------------------
    // 10. quiesce: deliveries discarded, quiescent asserts
    // ------------------------------------------------------------
    quiesce = 1'b1;
    repeat (10) @(posedge clk);
    chk("quiesce: quiescent", quiescent, 1'b1);
    spi_frame(2'd2, 11, mkpkt(16'd6, 4'b0100, 16'd3, 10'd6));
    core_read(2'd2, 3'd1, r);
    chk("quiesce: delivery discarded", r[0], 1'b0);
    quiesce = 1'b0;
    repeat (5) @(posedge clk);

    $display("spi_net_engine_tb: %0d errors", errors);
    if (errors == 0) $display("spi_net_engine_tb: ALL PASS");
    else             $display("spi_net_engine_tb: FAILURES = %0d", errors);
    $finish;
  end

  initial begin
    #100000;
    $display("[FAIL] global timeout");
    $finish;
  end

endmodule

`default_nettype wire
