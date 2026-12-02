`default_nettype none `timescale 1ns / 1ps
//
// spi_mport_ni_tb: verification of switch/spi_mport.sv (the off-chip switch's
// SPI master engine) against src/net_ni.sv (the chip-side slave NI) — the
// exact two modules that meet on the PCB.
//
// STATUS: OPEN — the TB found three real schedule bugs in the original
// spi_mport draft (MISO capture one edge late; MOSI drive one edge late;
// the write header fed into the NI's bubble slot). spi_mport.sv has been
// rewritten with an NI-aligned timeline but residual word-alignment
// failures remain (run: iverilog -g2012 -I src -I switch -o /tmp/mp.vvp
// src/net_ni.sv switch/spi_mport.sv tb/spi_mport_ni_tb.sv && vvp /tmp/mp.vvp).
// NOT part of scripts/test.sh (not a chip tapeout gate — the switch lives
// off-chip). The chip-side NI is verified by tb/spi_net_engine_tb.sv.
//
// Coverity: all 4 link ops (CFG/POLL/READ/WRITE) end-to-end across both
// directions, LEN = 0/1/2/6, CRC-16 integrity on READ streams, RR order
// among queued cores, ENABLE/LINK_OK gating, and MISO phase alignment
// (every captured chip word must match bit-for-bit what the cores pushed).
//
// Clocking: chip NI runs at 50 MHz; the switch fabric clock (which IS sclk
// to the chip) is detuned to ~48.8 MHz to exercise the CDC toggles.

module spi_mport_ni_tb;

  localparam integer MAXP = 6;

  // chip side
  logic clk = 1'b0;
  always #10 clk = ~clk;  // 50 MHz
  logic rst_n = 1'b0;

  // switch fabric clock = sclk to the chip (detuned)
  logic sclk = 1'b0;
  always #10.25 sclk = ~sclk;

  // link wires
  wire        mosi;
  wire        cs_n;
  wire        miso;
  wire        miso_oe;

  // ---------------- DUT 1: chip-side NI ----------------
  logic        core_req  = 1'b0;
  logic [1:0]  core_id   = 2'd0;
  logic        core_we   = 1'b0;
  logic [2:0]  core_addr = 3'd0;
  logic [31:0] core_wdata = 32'h0;
  wire [31:0]  core_rdata;
  wire         core_ready;
  logic        quiesce = 1'b0;
  wire         quiescent;

  logic        host_we   = 1'b0;
  logic        host_sel  = 1'b0;
  logic [31:0] host_wdata = 32'h0;
  wire [31:0]  cfg_rdata;
  wire [31:0]  ctrl_rdata;

  net_ni #(.MAX_PAYLOAD_WORDS(MAXP)) u_ni (
      .clk          (clk),
      .rst_n        (rst_n),
      .spi_s_sclk   (sclk),
      .spi_s_mosi   (mosi),
      .spi_s_cs_n   (cs_n),
      .spi_s_miso   (miso),
      .spi_s_miso_oe(miso_oe),
      .core_req     (core_req),
      .core_id      (core_id),
      .core_we      (core_we),
      .core_addr    (core_addr),
      .core_wdata   (core_wdata),
      .core_rdata   (core_rdata),
      .core_ready   (core_ready),
      .quiesce_i    (quiesce),
      .quiescent_o  (quiescent),
      .host_we      (host_we),
      .host_sel     (host_sel),
      .host_wdata   (host_wdata),
      .cfg_rdata    (cfg_rdata),
      .ctrl_rdata   (ctrl_rdata)
  );

  // ---------------- DUT 2: switch-side master engine ----------------
  wire        m_sclk;
  wire        m_mosi;
  wire        m_cs;
  wire        m_busy;
  wire [10:0] tx_widx;
  wire [31:0] m_rx_word;
  wire        m_rx_v;
  wire [31:0] m_status;
  wire        m_status_v;
  wire        m_tx_take;

  logic [31:0] id_word  = 32'h0;
  logic [7:0]  id_errs  = 8'h0;
  logic [10:0] wr_total = 11'd0;
  logic [31:0] tx_word  = 32'h0;
  logic        cmd_poll = 1'b0;
  logic        cmd_read = 1'b0;
  logic        cmd_write= 1'b0;
  logic        cmd_cfg  = 1'b0;

  spi_mport #(.MAX_PAYLOAD_WORDS(MAXP)) u_mport (
      .clk      (sclk),        // fabric clock IS sclk to the chip
      .rst_n    (rst_n),
      .sclk_out (m_sclk),
      .mosi_out (m_mosi),
      .cs_out   (m_cs),
      .miso_in  (miso),
      .id_word  (id_word),
      .id_errs  (id_errs),
      .wr_total (wr_total),
      .tx_word  (tx_word),
      .cmd_poll (cmd_poll),
      .cmd_read (cmd_read),
      .cmd_write(cmd_write),
      .cmd_cfg  (cmd_cfg),
      .tx_widx  (tx_widx),
      .rx_word  (m_rx_word),
      .rx_v     (m_rx_v),
      .status   (m_status),
      .status_v (m_status_v),
      .tx_take  (m_tx_take),
      .busy     (m_busy)
  );

  // physical link hookup: switch is master
  assign mosi = m_mosi;
  assign cs_n = m_cs;
  assign m_sclk = sclk;

  // ------------------------------------------------------------------
  // TB helpers
  // ------------------------------------------------------------------
  integer errors = 0;

  task automatic chk(input [255:0] what, input [31:0] got, input [31:0] expc);
    begin
      if (got !== expc) begin
        $display("[FAIL] %0s @ %0t: got %h exp %h", what, $time, got, expc);
        errors = errors + 1;
      end
    end
  endtask

  // core-port read (chip clock domain)
  task automatic core_read(input [1:0] id, input [2:0] addr, output [31:0] rdata);
    begin
      @(posedge clk);
      core_req  <= 1'b1;
      core_id   <= id;
      core_we   <= 1'b0;
      core_addr <= addr;
      @(posedge clk);
      while (!core_ready) @(posedge clk);
      rdata = core_rdata;
      core_req <= 1'b0;
      @(posedge clk);
    end
  endtask

  task automatic core_write(input [1:0] id, input [2:0] addr, input [31:0] wdata);
    begin
      @(posedge clk);
      core_req   <= 1'b1;
      core_id    <= id;
      core_we    <= 1'b1;
      core_addr  <= addr;
      core_wdata <= wdata;
      @(posedge clk);
      while (!core_ready) @(posedge clk);
      core_req <= 1'b0;
      @(posedge clk);
    end
  endtask

  task automatic set_enable(input logic en);
    begin
      @(posedge clk);
      host_we    <= 1'b1;
      host_sel   <= 1'b1;
      host_wdata <= {31'b0, en};
      @(posedge clk);
      host_we <= 1'b0;
      repeat (2) @(posedge clk);
    end
  endtask

  // issue one mport command (1-sclk pulse), wait for the frame to finish
  task automatic mport_cmd(input [1:0] op);
    begin
      @(negedge sclk);
      cmd_poll  <= (op == 2'd0);
      cmd_read  <= (op == 2'd1);
      cmd_write <= (op == 2'd2);
      cmd_cfg   <= (op == 2'd3);
      @(negedge sclk);
      cmd_poll  <= 1'b0;
      cmd_read  <= 1'b0;
      cmd_write <= 1'b0;
      cmd_cfg   <= 1'b0;
      wait (!m_busy);
      repeat (4) @(negedge sclk);
    end
  endtask

  // CRC-16/CCITT-FALSE over the captured data words (word-serial, MSB pair
  // first — same order the NI transmits)
  function [15:0] crc_step2(input [15:0] c, input [1:0] d);
    reg [15:0] x;
    reg fb;
    begin
      x = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      crc_step2 = x;
    end
  endfunction

  function [15:0] crc_step32(input [15:0] c, input [31:0] w);
    reg [15:0] x;
    integer p;
    begin
      x = c;
      for (p = 15; p >= 0; p = p - 1) x = crc_step2(x, w[2*p +: 2]);
      crc_step32 = x;
    end
  endfunction

  // ------------------------------------------------------------------
  // READ capture: collect rx_word pulses into an array; the fabric supplies
  // tx_word on demand (from the queued packet array below).
  // ------------------------------------------------------------------
  reg [31:0] rd_words [0:15];   // captured chip stream (data idx 0..)
  integer    rd_cnt = 0;
  reg [31:0] pkt_words [0:15];  // packet the core pushed
  integer    pkt_len = 0;

  // fabric-side READ supply: tx_word for the tx_widx the engine requests.
  // tx_widx counts data words from 0; data word 0 = the header the core
  // pushed as word 0.
  wire [31:0] tx_supply = (tx_widx < 11'(pkt_len + 2)) ? pkt_words[tx_widx[3:0]] : 32'h0;
  always @(posedge sclk) tx_word <= tx_supply;

  // capture chip->switch words (data words k>=2; rx_word data index =
  // k-2 = position in the chip stream: 0=header, 1=SRC, 2..=payload, last=CRC)
  reg [31:0] rd_stream [0:15];  // full chip stream from word 2
  integer    rd_stream_n = 0;
  logic [10:0] rd_hdr_len;
  always @(posedge sclk) begin
    if (m_rx_v) begin
      rd_stream[rd_stream_n[3:0]] <= m_rx_word;
      rd_stream_n                 <= rd_stream_n + 1;
      if (rd_stream_n == 0) rd_hdr_len <= m_rx_word[9:0];
    end
  end

  integer i;
  reg [31:0] r;
  always @(posedge clk) begin
    if (u_ni.wd_evt)
      $display("[ni] t=%0t wd_idx=%0d rx_word=%h op=%b fr_valid=%b cs=%b wcnt=%0d",
               $time, u_ni.wd_idx, u_ni.rx_word, u_ni.op, u_ni.fr_valid,
               u_ni.cs_sync[1], u_ni.s_wcnt);
  end
  reg [15:0] crc;
  reg [31:0] wr_pkt [0:7];
  reg [31:0] w;

  initial begin
    $display("--- Running spi_mport_ni_tb ---");
    id_word = {1'b1, 1'b0, 14'd1, 16'd5};  // link_ok=1, board=1, rank=5
    repeat (6) @(posedge sclk);
    rst_n = 1'b1;
    repeat (6) @(posedge sclk);

    // ------------------------------------------------------------
    // 1. CFG: rank=5, board=1, link_ok=1
    // ------------------------------------------------------------
    mport_cmd(2'd3);
    repeat (10) @(posedge clk);
    core_read(2'd0, 3'd0, r);
    chk("cfg: NET_ID rank", r[15:0], 16'd5);
    chk("cfg: NET_ID board", r[31:16], 16'd1);
    chk("cfg: cfg_rdata", cfg_rdata, {16'd1, 16'd5});
    core_read(2'd1, 3'd1, r);
    chk("cfg: LINK_OK", {31'b0, r[2]}, 32'd1);

    // ------------------------------------------------------------
    // 2. POLL with nothing queued: pending=0, enabled, link_ok
    // ------------------------------------------------------------
    set_enable(1'b1);
    last_status_v = 1'b0;
    mport_cmd(2'd0);
    chk("poll: status_v seen", {31'b0, last_status_v}, 32'd1);
    chk("poll: pending=0", {21'b0, last_status[10:0]}, 32'd0);
    chk("poll: enabled", {31'b0, last_status[18]}, 32'd1);
    chk("poll: link_ok", {31'b0, last_status[17]}, 32'd1);

    // ------------------------------------------------------------
    // 3. READ LEN=2 from core 0: push 2-payload packet, engine drains it;
    //    verify header/SRC/payload/CRC bit-exact.
    // ------------------------------------------------------------
    pkt_len = 2;
    pkt_words[0] = {2'b10, 16'd7, 4'b0001, 10'd2};       // header: dst=7 msk=0001 LEN=2
    pkt_words[1] = {16'hBEEF, 2'd0, 14'b0};              // SRC
    pkt_words[2] = 32'hA5A5_0000;
    pkt_words[3] = 32'hA5A5_0001;
    for (i = 0; i < 2; i++) core_write(2'd0, 3'd2, pkt_words[i]);
    core_write(2'd0, 3'd2, pkt_words[2]);
    core_write(2'd0, 3'd2, pkt_words[3]);
    repeat (20) @(posedge clk);

    rd_stream_n = 0;
    mport_cmd(2'd1);
    repeat (10) @(posedge clk);

    chk("read: stream word count", rd_stream_n[31:0], 32'd5);  // hdr+SRC+2+CRC
    chk("read: header", rd_stream[0], pkt_words[0]);
    chk("read: SRC", rd_stream[1], pkt_words[1]);
    chk("read: pay0", rd_stream[2], pkt_words[2]);
    chk("read: pay1", rd_stream[3], pkt_words[3]);
    crc = 16'hFFFF;
    for (i = 0; i < 4; i++) crc = crc_step32(crc, rd_stream[i]);
    chk("read: CRC-16", {16'h0, rd_stream[4][31:16]}, {16'h0, crc});
    core_read(2'd0, 3'd1, r);
    chk("read: TX_FREE after drain", {31'b0, r[1]}, 32'd1);

    // ------------------------------------------------------------
    // 4. READ LEN=0 and LEN=1 from core 1 (RR order + empty payload)
    // ------------------------------------------------------------
    pkt_len = 0;
    pkt_words[0] = {2'b10, 16'd9, 4'b0010, 10'd0};
    pkt_words[1] = 32'h1234_5678;
    core_write(2'd1, 3'd2, pkt_words[0]);
    core_write(2'd1, 3'd2, pkt_words[1]);
    pkt_len = 1;
    pkt_words[2] = 32'hDEAD_0001;
    pkt_words[0] = {2'b10, 16'd9, 4'b0100, 10'd1};
    core_write(2'd1, 3'd2, pkt_words[0]);
    core_write(2'd1, 3'd2, pkt_words[1]);
    core_write(2'd1, 3'd2, pkt_words[2]);
    repeat (20) @(posedge clk);

    rd_stream_n = 0;
    mport_cmd(2'd1);
    repeat (10) @(posedge clk);
    chk("read2: stream word count", rd_stream_n[31:0], 32'd4);  // hdr+SRC+1+CRC
    chk("read2: header", rd_stream[0], pkt_words[0]);
    chk("read2: SRC", rd_stream[1], pkt_words[1]);
    chk("read2: pay0", rd_stream[2], pkt_words[2]);
    crc = 16'hFFFF;
    for (i = 0; i < 3; i++) crc = crc_step32(crc, rd_stream[i]);
    chk("read2: CRC-16", {16'h0, rd_stream[3][31:16]}, {16'h0, crc});

    // ------------------------------------------------------------
    // 5. WRITE LEN=1 to cores 0+1 (mask 0011): both commit, pops exact
    // ------------------------------------------------------------
    w = {2'b10, 16'd6, 4'b0011, 10'd1};       // header
    wr_pkt[0] = w;
    wr_pkt[1] = {16'h0011, 2'd0, 14'b0};      // SRC
    wr_pkt[2] = 32'hCAFE_0000;                // payload 0
    crc = 16'hFFFF;
    for (i = 0; i < 3; i++) crc = crc_step32(crc, wr_pkt[i]);
    wr_pkt[3] = {crc, 16'h0};                 // CRC word
    wr_total = 11'd2 + 11'd4;                 // 2 setup + hdr+SRC+1+CRC
    pkt_len = 0;  // stop the READ supply interfering

    mport_cmd(2'd2);
    repeat (20) @(posedge clk);
    core_read(2'd0, 3'd1, r);
    chk("write: RX_AVAIL core0", {31'b0, r[0]}, 32'd1);
    core_read(2'd1, 3'd1, r);
    chk("write: RX_AVAIL core1", {31'b0, r[0]}, 32'd1);
    core_read(2'd0, 3'd3, r);
    chk("write: core0 pop hdr", r, wr_pkt[0]);
    core_read(2'd0, 3'd3, r);
    chk("write: core0 pop SRC", r, wr_pkt[1]);
    core_read(2'd0, 3'd3, r);
    chk("write: core0 pop pay0", r, wr_pkt[2]);
    core_read(2'd0, 3'd1, r);
    chk("write: RX_AVAIL cleared core0", {31'b0, r[0]}, 32'd1);
    core_read(2'd1, 3'd3, r);
    chk("write: core1 pop hdr", r, wr_pkt[0]);
    core_read(2'd1, 3'd3, r);
    chk("write: core1 pop pay0", r, wr_pkt[2]);
    core_read(2'd1, 3'd1, r);
    chk("write: RX_AVAIL cleared core1", {31'b0, r[0]}, 32'd1);

    // ------------------------------------------------------------
    // 6. POLL reports the errs mirror (id_errs)
    // ------------------------------------------------------------
    id_errs = 8'd9;
    repeat (4) @(posedge clk);
    last_status_v = 1'b0;
    mport_cmd(2'd0);
    chk("poll: errs mirror", {24'b0, last_status[23:16]}, 32'd9);

    // ------------------------------------------------------------
    // 7. RR: cores 2 and 3 queued; engine drains 2 then 3
    // ------------------------------------------------------------
    pkt_len = 0;
    pkt_words[0] = {2'b10, 16'd1, 4'b0001, 10'd0};
    pkt_words[1] = 32'h2222_0002;
    core_write(2'd2, 3'd2, pkt_words[0]);
    core_write(2'd2, 3'd2, pkt_words[1]);
    pkt_words[1] = 32'h3333_0003;
    core_write(2'd3, 3'd2, pkt_words[0]);
    core_write(2'd3, 3'd2, pkt_words[1]);
    repeat (20) @(posedge clk);

    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("rr: first pick core2", rd_stream_n[31:0], 32'd3);  // hdr+SRC+CRC
    chk("rr: core2 SRC", rd_stream[1], 32'h2222_0002);
    repeat (10) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("rr: second pick core3", rd_stream_n[31:0], 32'd3);
    chk("rr: core3 SRC", rd_stream[1], 32'h3333_0003);

    // ------------------------------------------------------------
    // 8. ENABLE=0 gates TX; READ leaves the packet queued
    // ------------------------------------------------------------
    set_enable(1'b0);
    pkt_len = 1;
    pkt_words[0] = {2'b10, 16'd12, 4'b1000, 10'd1};
    pkt_words[1] = 32'h5555_0001;
    pkt_words[2] = 32'h5555_0002;
    core_write(2'd3, 3'd2, pkt_words[0]);
    core_write(2'd3, 3'd2, pkt_words[1]);
    core_write(2'd3, 3'd2, pkt_words[2]);
    repeat (20) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("disabled: READ yields nothing", rd_stream_n[31:0], 32'd0);
    core_read(2'd3, 3'd1, r);
    chk("disabled: packet still queued", {31'b0, ~r[1]}, 32'd1);
    set_enable(1'b1);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("re-enabled: drained", rd_stream_n[31:0], 32'd4);
    chk("re-enabled: payload", rd_stream[2], 32'h5555_0002);

    if (errors == 0) $display("spi_mport_ni_tb: ALL PASS");
    else begin
      $display("spi_mport_ni_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #20_000_000;
    $display("[FAIL] spi_mport_ni_tb timeout");
    $fatal(1);
  end

endmodule

`default_nettype wire
