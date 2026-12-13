// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
//
// spi_mport_ni_tb: verifies switch/spi_mport.sv (switch-side SPI master)
// directly against src/net_ni.sv (chip-side SPI slave NI) on detuned and
// slow clocks across all 4 link ops (CFG, POLL, READ, WRITE), LEN=0/1/2/6,
// CRC-16, round-robin arbitration, and ENABLE/LINK_OK gating.

module spi_mport_ni_tb;

  localparam integer MAXP = 6;

  logic clk = 1'b0;
  always #10 clk = ~clk;  // 50 MHz chip clock
  logic rst_n = 1'b0;

  real  sclk_half = 10.25;  // ~48.8 MHz detuned switch clock
  logic sclk = 1'b0;
  always #(sclk_half) sclk = ~sclk;

  wire        m_sclk, m_mosi, m_cs, miso, miso_oe;
  wire        m_busy, m_rx_v, m_status_v, m_tx_take;
  wire [10:0] tx_widx;
  wire [31:0] m_rx_word, m_status;

  logic        core_req = 1'b0, core_we = 1'b0;
  logic [1:0]  core_id = 2'd0;
  logic [2:0]  core_addr = 3'd0;
  logic [31:0] core_wdata = 32'h0;
  wire [31:0]  core_rdata, cfg_rdata, ctrl_rdata;
  wire         core_ready, quiescent;
  logic        quiesce = 1'b0;
  logic        host_we = 1'b0, host_sel = 1'b0;
  logic [31:0] host_wdata = 32'h0;

  wire        ni_cs_active, ni_fr_start, ni_fr_end, ni_wd_evt, ni_lat_evt;
  wire [ 7:0] ni_wd_idx, ni_lat_idx;
  wire [31:0] ni_rx_word, ni_tx_word;

  net_spi_slave u_spi (
      .clk        (clk),
      .rst_n      (rst_n),
      .sclk_i     (m_sclk),
      .mosi_i     (m_mosi),
      .cs_n_i     (m_cs),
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

  net_ni #(.MAX_PAYLOAD_WORDS(MAXP)) u_ni (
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
      .gpio_in_i  (1'b0),
      .gpio_out_o (),
      .gpio_oe_o  (),
      .tx_rdy_o   ()
  );

  logic [31:0] id_word = 32'h0;
  logic [7:0]  id_errs = 8'h0;
  logic [10:0] wr_total = 11'd0;
  logic        cmd_poll = 1'b0, cmd_read = 1'b0, cmd_write = 1'b0, cmd_cfg = 1'b0;

  // Fabric egress buffer for OP_WRITE (combinational lookup by tx_widx)
  reg [31:0] wr_pkt [0:15];
  wire [31:0] tx_word = (tx_widx < 11'd16) ? wr_pkt[tx_widx[3:0]] : 32'h0;

  spi_mport #(.MAX_PAYLOAD_WORDS(MAXP)) u_mport (
      .clk      (sclk),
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

  integer errors = 0;

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] expc);
    if (got !== expc) begin
      $display("[FAIL] %0s @ %0t: got %h exp %h", what, $time, got, expc);
      errors = errors + 1;
    end
  endtask

  task automatic core_read(input [1:0] id, input [2:0] addr, output [31:0] rdata);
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

  task automatic core_write(input [1:0] id, input [2:0] addr, input [31:0] wdata);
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

  task automatic set_enable(input logic en);
    begin
      @(posedge clk); host_we <= 1'b1; host_sel <= 1'b1; host_wdata <= {31'b0, en};
      @(posedge clk); host_we <= 1'b0;
      repeat (2) @(posedge clk);
    end
  endtask

  // Capture streams & poll status
  reg [31:0] rd_stream [0:15];
  integer    rd_stream_n = 0;
  reg [31:0] last_status = 32'h0;
  reg        last_status_v = 1'b0;

  always @(posedge sclk) begin
    if (m_rx_v) begin
      rd_stream[rd_stream_n[3:0]] <= m_rx_word;
      rd_stream_n                 <= rd_stream_n + 1;
    end
    if (m_status_v) begin
      last_status   <= m_status;
      last_status_v <= 1'b1;
    end
  end

  task automatic mport_cmd(input [1:0] op);
    begin
      @(negedge sclk);
      cmd_poll  = (op == 2'd0);
      cmd_read  = (op == 2'd1);
      cmd_write = (op == 2'd2);
      cmd_cfg   = (op == 2'd3);
      @(posedge sclk);
      #1;
      cmd_poll = 1'b0; cmd_read = 1'b0; cmd_write = 1'b0; cmd_cfg = 1'b0;
      @(posedge sclk);
      while (m_busy) @(posedge sclk);
      repeat (4) @(posedge sclk);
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

  integer i;
  reg [31:0] r;
  reg [15:0] crc;

  initial begin
    $display("--- Running spi_mport_ni_tb ---");
    for (i = 0; i < 16; i++) wr_pkt[i] = 32'h0;
    id_word = {1'b1, 1'b0, 14'd1, 16'd5};  // link_ok=1, board=1, rank=5
    id_errs = 8'd7;
    repeat (6) @(posedge sclk);
    rst_n = 1'b1;
    repeat (6) @(posedge sclk);

    // 1. OP_CFG: rank=5, board=1, link_ok=1, errs=7
    mport_cmd(2'd3);
    repeat (8) @(posedge clk);
    core_read(2'd0, 3'd0, r);
    chk("cfg: NET_ID rank", {16'h0, r[15:0]}, 32'd5);
    chk("cfg: NET_ID board", {16'h0, r[31:16]}, 32'd1);
    chk("cfg: cfg_rdata", cfg_rdata, {16'd1, 16'd5});
    core_read(2'd1, 3'd1, r);
    chk("cfg: LINK_OK", {31'b0, r[2]}, 32'd1);
    chk("cfg: LINK_ERRS", {24'b0, r[23:16]}, 32'd7);

    // 2. Enable + OP_POLL
    set_enable(1'b1);
    last_status_v = 1'b0;
    mport_cmd(2'd0);
    chk("poll: status_v", {31'b0, last_status_v}, 32'd1);
    chk("poll: pending=0", {21'b0, last_status[10:0]}, 32'd0);
    chk("poll: rx_free=1111", {28'b0, last_status[16:13]}, 32'hF);
    chk("poll: link_ok=1", {31'b0, last_status[17]}, 32'd1);
    chk("poll: enabled=1", {31'b0, last_status[18]}, 32'd1);

    // 3. OP_READ LEN=2 from core 0
    core_write(2'd0, 3'd2, {2'b10, 16'd7, 4'b0001, 10'd2});
    core_write(2'd0, 3'd2, {16'hBEEF, 2'd0, 14'b0});
    core_write(2'd0, 3'd2, 32'hA5A5_0000);
    core_write(2'd0, 3'd2, 32'hA5A5_0001);
    repeat (20) @(posedge clk);
    last_status_v = 1'b0;
    mport_cmd(2'd0);
    chk("poll: pending=5 (LEN=2)", {21'b0, last_status[10:0]}, 32'd5);
    chk("poll: pick=0", {30'b0, last_status[12:11]}, 32'd0);

    rd_stream_n = 0;
    mport_cmd(2'd1);
    repeat (8) @(posedge clk);
    chk("read(LEN=2): count", rd_stream_n, 32'd5);
    chk("read(LEN=2): hdr", rd_stream[0], {2'b10, 16'd7, 4'b0001, 10'd2});
    chk("read(LEN=2): src", rd_stream[1], {16'hBEEF, 2'd0, 14'b0});
    chk("read(LEN=2): pay0", rd_stream[2], 32'hA5A5_0000);
    chk("read(LEN=2): pay1", rd_stream[3], 32'hA5A5_0001);
    crc = 16'hFFFF;
    for (i = 0; i < 4; i++) crc = crc_step32(crc, rd_stream[i]);
    chk("read(LEN=2): CRC-16", {16'h0, rd_stream[4][31:16]}, {16'h0, crc});
    core_read(2'd0, 3'd1, r);
    chk("read(LEN=2): TX_FREE", {31'b0, r[1]}, 32'd1);

    // 4. OP_READ LEN=6 (max payload) from core 1
    core_write(2'd1, 3'd2, {2'b10, 16'd9, 4'b0100, 10'd6});
    core_write(2'd1, 3'd2, 32'h1234_5678);
    for (i = 0; i < 6; i++) core_write(2'd1, 3'd2, 32'hDEAD_0000 + i);
    repeat (20) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    repeat (8) @(posedge clk);
    chk("read(LEN=6): count", rd_stream_n, 32'd9);
    chk("read(LEN=6): hdr", rd_stream[0], {2'b10, 16'd9, 4'b0100, 10'd6});
    chk("read(LEN=6): src", rd_stream[1], 32'h1234_5678);
    chk("read(LEN=6): pay0", rd_stream[2], 32'hDEAD_0000);
    chk("read(LEN=6): pay5", rd_stream[7], 32'hDEAD_0005);
    crc = 16'hFFFF;
    for (i = 0; i < 8; i++) crc = crc_step32(crc, rd_stream[i]);
    chk("read(LEN=6): CRC-16", {16'h0, rd_stream[8][31:16]}, {16'h0, crc});

    // 5. OP_WRITE LEN=1 to cores 0+1 (mask 0011)
    wr_pkt[0] = {2'b10, 16'd5, 4'b0011, 10'd1};
    wr_pkt[1] = {16'h0011, 2'd0, 14'b0};
    wr_pkt[2] = 32'hCAFE_0000;
    crc = 16'hFFFF;
    for (i = 0; i < 3; i++) crc = crc_step32(crc, wr_pkt[i]);
    wr_pkt[3] = {crc, 16'h0};
    wr_total = 11'd2 + 11'd4;  // CMD + bubble + hdr + src + 1 pay + CRC

    mport_cmd(2'd2);
    repeat (10) @(posedge clk);
    core_read(2'd0, 3'd1, r); chk("write(LEN=1): c0 RX_AVAIL", {31'b0, r[0]}, 32'd1);
    core_read(2'd1, 3'd1, r); chk("write(LEN=1): c1 RX_AVAIL", {31'b0, r[0]}, 32'd1);
    core_read(2'd0, 3'd3, r); chk("write(LEN=1): c0 hdr", r, wr_pkt[0]);
    core_read(2'd0, 3'd3, r); chk("write(LEN=1): c0 src", r, wr_pkt[1]);
    core_read(2'd0, 3'd3, r); chk("write(LEN=1): c0 pay0", r, wr_pkt[2]);
    core_read(2'd0, 3'd1, r); chk("write(LEN=1): c0 RX_AVAIL cleared", {31'b0, r[0]}, 32'd0);
    core_read(2'd1, 3'd3, r); chk("write(LEN=1): c1 hdr", r, wr_pkt[0]);
    core_read(2'd1, 3'd3, r); chk("write(LEN=1): c1 src", r, wr_pkt[1]);
    core_read(2'd1, 3'd3, r); chk("write(LEN=1): c1 pay0", r, wr_pkt[2]);
    core_read(2'd1, 3'd1, r); chk("write(LEN=1): c1 RX_AVAIL cleared", {31'b0, r[0]}, 32'd0);

    // 6. OP_WRITE LEN=6 to core 3 (mask 1000)
    wr_pkt[0] = {2'b10, 16'd5, 4'b1000, 10'd6};
    wr_pkt[1] = 32'h0022_0000;
    for (i = 0; i < 6; i++) wr_pkt[2 + i] = 32'hBEEF_1000 + i;
    crc = 16'hFFFF;
    for (i = 0; i < 8; i++) crc = crc_step32(crc, wr_pkt[i]);
    wr_pkt[8] = {crc, 16'h0};
    wr_total = 11'd2 + 11'd9;

    mport_cmd(2'd2);
    repeat (10) @(posedge clk);
    core_read(2'd3, 3'd1, r); chk("write(LEN=6): c3 RX_AVAIL", {31'b0, r[0]}, 32'd1);
    for (i = 0; i < 8; i++) begin
      core_read(2'd3, 3'd3, r);
      chk($sformatf("write(LEN=6): c3 w%0d", i), r, wr_pkt[i]);
    end
    core_read(2'd3, 3'd1, r); chk("write(LEN=6): c3 RX_AVAIL cleared", {31'b0, r[0]}, 32'd0);

    // 7. RR LEN=0: cores 2 and 3 queued -> drains 2 then 3
    core_write(2'd2, 3'd2, {2'b10, 16'd1, 4'b0001, 10'd0});
    core_write(2'd2, 3'd2, 32'h2222_0002);
    core_write(2'd3, 3'd2, {2'b10, 16'd1, 4'b0001, 10'd0});
    core_write(2'd3, 3'd2, 32'h3333_0003);
    repeat (20) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("rr(LEN=0): c2 count", rd_stream_n, 32'd3);
    chk("rr(LEN=0): c2 src", rd_stream[1], 32'h2222_0002);
    repeat (8) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("rr(LEN=0): c3 count", rd_stream_n, 32'd3);
    chk("rr(LEN=0): c3 src", rd_stream[1], 32'h3333_0003);

    // 8. ENABLE=0 gates TX (OP_READ returns zeros, MAGIC fails, packet survives)
    set_enable(1'b0);
    core_write(2'd3, 3'd2, {2'b10, 16'd12, 4'b1000, 10'd1});
    core_write(2'd3, 3'd2, 32'h5555_0001);
    core_write(2'd3, 3'd2, 32'h5555_0002);
    repeat (20) @(posedge clk);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("disabled: s_null hdr=0", rd_stream[0], 32'h0);
    core_read(2'd3, 3'd1, r);
    chk("disabled: packet still queued", {31'b0, ~r[1]}, 32'd1);
    // Slow sclk (~20 MHz) + re-enable
    sclk_half = 25.0;
    set_enable(1'b1);
    rd_stream_n = 0;
    mport_cmd(2'd1);
    chk("slow+re-enabled: count", rd_stream_n, 32'd4);
    chk("slow+re-enabled: pay0", rd_stream[2], 32'h5555_0002);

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
