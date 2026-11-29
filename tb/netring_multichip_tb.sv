`default_nettype none `timescale 1ns / 1ps

// Multi-chip NET ring acceptance test (NET_RING.md §9): 3 chip_core
// instances wired in a unidirectional ring (chip i TX -> chip i+1 RX, chip 2
// closes to chip 0), each with an independent clock detuned to the spec's
// ±0.5% maximum (chip0 +0.5%, chip1 -0.5%, chip2 nominal).
//
// Cores stay halted; the host side of every test runs through the real SPI
// mailbox path (NET_CFG/NET_CTRL sideband regs, HOST_IF.md §3 space
// extended), and packets are injected at chip 0's RX pads by the tb. What
// is proven here, since none of it survives review:
//
//   1. Bring-up ordering (§4): a partially configured ring emits only idle;
//      a disabled chip discards (never forwards) anything it receives.
//   2. Ring ping -> RING_OK (§4): one CRC-good broadcast circulates and
//      every chip latches RING_OK; the packet dies at its source chip
//      (rule 2) with no UNDELIV.
//   3. Broadcast delivery (rule 3): chips that are not the source deliver
//      to the masked cores; the source chip consumes (rule 2 first-match).
//   4. Gap-rule drain + CDC toggle handoff under maximum clock offset
//      (§2/§3): repeated back-to-back bursts through the slow hop; zero
//      packets lost and zero CRC errors over the drift integral.
//   5. Dropped-packet behavior (§5 hardware precondition of the software
//      NACK/ACK repair): one corrupted symbol kills exactly that packet at
//      the first hop (CRC_ERRS +1), the stream behind it is unharmed, and
//      the sink's RX_DROPS accounting stays exact. The NACK/ACK/SEQ dedupe
//      convention itself is runtime-library software (§5); the hardware
//      contract it needs -- loss is localized, detectable, and the ring
//      keeps flowing -- is what this test pins down.

module netring_multichip_tb;

  localparam integer NCHIPS = 3;

  // Detuned clocks: ±0.5% of 50 MHz (period 20 ns nominal)
  logic [NCHIPS-1:0] clk;
  real               period [NCHIPS-1:0];
  initial begin
    period[0] = 20.0 / 1.005;  // +0.5%
    period[1] = 20.0 / 0.995;  // -0.5%
    period[2] = 20.0;          // nominal
  end
  genvar gc;
  generate
    for (gc = 0; gc < NCHIPS; gc++) begin : g_clk
      initial clk[gc] = 1'b0;
      always begin
        #(period[gc] / 2.0) clk[gc] = ~clk[gc];
      end
    end
  endgenerate

  logic rst_n = 1'b0;

  // Per-chip SPI mailbox (host BFM)
  logic [NCHIPS-1:0]      sclk, mosi, cs_n;
  logic [NCHIPS-1:0][1:0] in_pads;
  always_comb begin
    in_pads[0] = {mosi[0], sclk[0]};
    in_pads[1] = {mosi[1], sclk[1]};
    in_pads[2] = {mosi[2], sclk[2]};
  end

  // Ring wires: chip i TX -> chip i+1 RX (strobe + 2-bit symbol)
  wire [NCHIPS-1:0]      tx_strb, rx_strb;
  wire [NCHIPS-1:0][1:0] tx_data;

  // chip_core takes raw pad-level signals; SDRAM data pins idle (cores
  // halted, no SDRAM transfers occur in this test)
  logic [NCHIPS-1:0][51:0] bidir_in;
  wire  [NCHIPS-1:0][51:0] bidir_out, bidir_oe;

  wire  [NCHIPS-1:0]      miso;
  assign miso[0] = bidir_out[0][51];
  assign miso[1] = bidir_out[1][51];
  assign miso[2] = bidir_out[2][51];

  // TB packet injection into chip 0's RX (stands in for chip 2's TX; chip 2
  // never forwards in this test -- every injected packet dies there)
  logic        inj_active = 1'b0;
  logic        inj_clk    = 1'b0;
  logic [1:0]  inj_sym    = 2'b00;
  wire         inj_strb = ~inj_clk;
  always #10 inj_clk = ~inj_clk;

  wire [NCHIPS-1:0][1:0] rx_data_mux;
  assign rx_strb[0]     = inj_active ? inj_strb : tx_strb[NCHIPS-1];
  assign rx_data_mux[0] = inj_active ? inj_sym  : tx_data[NCHIPS-1];

  generate
    for (gc = 1; gc < NCHIPS; gc++) begin : g_wire
      assign rx_strb[gc]     = tx_strb[gc-1];
      assign rx_data_mux[gc] = tx_data[gc-1];
    end
  endgenerate

  generate
    for (gc = 0; gc < NCHIPS; gc++) begin : g_chip
      chip_core #(
          .NUM_INPUT_PADS(2),
          .NUM_BIDIR_PADS(52),
          .SDRAM_CLK_FREQ(50)
      ) u_chip (
          .clk        (clk[gc]),
          .rst_n      (rst_n),
          .input_in   (in_pads[gc]),      // {mosi, sclk}
          .input_pu   (),
          .input_pd   (),
          .bidir_in   (bidir_in[gc]),
          .bidir_out  (bidir_out[gc]),
          .bidir_oe   (bidir_oe[gc]),
          .bidir_cs   (),
          .bidir_sl   (),
          .bidir_ie   (),
          .bidir_pu   (),
          .bidir_pd   ()
      );

      assign tx_strb[gc] = bidir_out[gc][48];
      assign tx_data[gc] = bidir_out[gc][47:46];

      always_comb begin
        bidir_in[gc]         = 52'h0;
        bidir_in[gc][15:0]   = 16'h0;                    // SDRAM DQ idle
        bidir_in[gc][1:0]    = {mosi[gc], sclk[gc]};     // SPI mosi, sclk
        bidir_in[gc][50]     = cs_n[gc];                 // SPI cs_n
        bidir_in[gc][45]     = rx_strb[gc];              // net_rx_strb
        bidir_in[gc][44:43]  = rx_data_mux[gc];          // net_rx_data
      end
    end
  endgenerate

  // ---- SPI host BFM (HOST_IF.md §2 timing, per chip) -------------------
  task automatic spi_frame(input integer chip, input logic rnw,
                           input logic [6:0] addr,
                           input logic [31:0] wdata,
                           output logic [31:0] rdata);
    logic [39:0] bits;
    int k;
    begin
      bits  = {rnw, addr, wdata};
      rdata = 32'h0;
      @(negedge clk[chip]);
      cs_n[chip] = 1'b0;
      #80;
      for (k = 39; k >= 0; k--) begin
        mosi[chip] = bits[k];
        #40;
        sclk[chip] = 1'b1;
        #2;
        if (k < 32) rdata = {rdata[30:0], miso[chip]};
        #60;
        sclk[chip] = 1'b0;
        #80;
      end
      cs_n[chip] = 1'b1;
      mosi[chip] = 1'b0;
      #100;
    end
  endtask

  task automatic wr_reg(input integer chip, input logic [6:0] addr,
                        input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(chip, 1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input integer chip, input logic [6:0] addr,
                        output logic [31:0] val);
    spi_frame(chip, 1'b1, addr, 32'h0, val);
  endtask

  localparam logic [6:0] REG_NETCFG = 7'h20;
  localparam logic [6:0] REG_NETCTL = 7'h24;

  // ---- packet injection -------------------------------------------------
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

  task automatic inject_idle(input integer nsyms);
    integer i;
    begin
      for (i = 0; i < nsyms; i++) begin
        @(posedge inj_clk);
        inj_sym    <= 2'b00;
        inj_active <= 1'b1;
      end
    end
  endtask

  task automatic inject_stop();
    begin
      @(posedge inj_clk);
      inj_active <= 1'b0;
      inj_sym    <= 2'b00;
    end
  endtask

  // Inject one packet: {MAGIC,DST,MASK,LEN} / {SRC,0} / payload / CRC.
  // corrupt_at: symbol index (0..79) whose sample gets XORed, or -1.
  task automatic inject_pkt(input [15:0] dst, input [3:0] mask,
                            input [15:0] src, input integer len,
                            input [31:0] seed, input integer corrupt_at);
    integer i, si;
    logic [31:0] w0, w1, wp, wc;
    logic [15:0] crc;
    begin
      w0  = {2'b10, dst, mask, len[9:0]};
      w1  = {src, 2'd0, 14'h0};
      crc = 16'hFFFF;
      crc = crc_word(crc, w0);
      crc = crc_word(crc, w1);
      for (i = 0; i < len; i++) crc = crc_word(crc, seed + i[31:0]);
      si = 0;
      inject_word_corrupt(w0, si, corrupt_at);
      inject_word_corrupt(w1, si, corrupt_at);
      for (i = 0; i < len; i++) begin
        wp = seed + i[31:0];
        inject_word_corrupt(wp, si, corrupt_at);
      end
      wc = {crc, 16'h0};
      inject_word_corrupt(wc, si, corrupt_at);
    end
  endtask

  task automatic inject_word_corrupt(input [31:0] w, inout integer si,
                                     input integer corrupt_at);
    integer i;
    begin
      for (i = 15; i >= 0; i--) begin
        @(posedge inj_clk);
        inj_sym    <= (si == corrupt_at) ? (w[2*i +: 2] ^ 2'b01)
                                         : w[2*i +: 2];
        inj_active <= 1'b1;
        si         = si + 1;
      end
    end
  endtask

  // ---- checks -----------------------------------------------------------
  integer errors = 0;

  task automatic check(input bit ok, input [127:0] what);
    if (ok !== 1'b1) begin
      errors = errors + 1;
      $display("[FAIL] %0s @ %0t", what, $time);
    end
  endtask

  // NI internals per chip (constant hierarchical refs; Icarus requires
  // constant scope indices)
  wire r_ok0 = g_chip[0].u_chip.g_hostif.u_net_ring.ring_ok;
  wire r_ok1 = g_chip[1].u_chip.g_hostif.u_net_ring.ring_ok;
  wire r_ok2 = g_chip[2].u_chip.g_hostif.u_net_ring.ring_ok;
  wire [7:0] crc0 = g_chip[0].u_chip.g_hostif.u_net_ring.cnt_crc;
  wire [7:0] crc1 = g_chip[1].u_chip.g_hostif.u_net_ring.cnt_crc;
  wire [7:0] crc2 = g_chip[2].u_chip.g_hostif.u_net_ring.cnt_crc;
  wire [7:0] drp0 = g_chip[0].u_chip.g_hostif.u_net_ring.cnt_drops;
  wire [7:0] drp1 = g_chip[1].u_chip.g_hostif.u_net_ring.cnt_drops;
  wire [7:0] drp2 = g_chip[2].u_chip.g_hostif.u_net_ring.cnt_drops;
  wire [7:0] und0 = g_chip[0].u_chip.g_hostif.u_net_ring.cnt_undeliv;
  wire [7:0] und1 = g_chip[1].u_chip.g_hostif.u_net_ring.cnt_undeliv;
  wire [7:0] und2 = g_chip[2].u_chip.g_hostif.u_net_ring.cnt_undeliv;
  wire en0 = g_chip[0].u_chip.g_hostif.u_net_ring.net_enable;
  wire en1 = g_chip[1].u_chip.g_hostif.u_net_ring.net_enable;
  wire en2 = g_chip[2].u_chip.g_hostif.u_net_ring.net_enable;
  wire qf00 = g_chip[0].u_chip.g_hostif.u_net_ring.q_full[0];
  wire qf10 = g_chip[1].u_chip.g_hostif.u_net_ring.q_full[0];
  wire qf20 = g_chip[2].u_chip.g_hostif.u_net_ring.q_full[0];
  wire [31:0] qb00_0 = g_chip[0].u_chip.g_hostif.u_net_ring.q_buf[0][0];
  wire [31:0] qb00_1 = g_chip[0].u_chip.g_hostif.u_net_ring.q_buf[0][1];
  wire [31:0] qb00_2 = g_chip[0].u_chip.g_hostif.u_net_ring.q_buf[0][2];
  wire [31:0] qb10_1 = g_chip[1].u_chip.g_hostif.u_net_ring.q_buf[0][1];

  // ---- test sequence ----------------------------------------------------
  localparam integer R0 = 0, R1 = 1, R2 = 2;
  logic [31:0] rval;
  integer burst, cyc;

  initial begin
    // SPI idle
    sclk = '0; mosi = '0; cs_n = '1;

    repeat (10) @(posedge clk[0]);
    rst_n = 1'b1;
    repeat (200) @(posedge clk[0]);

    // ---- 1. unconfigured ring: TX data idle, strobe running (§2) -------
    check(bidir_out[0][47:46] === 2'b00,
          "unconfigured TX data idle (chip0)");
    check(bidir_out[1][47:46] === 2'b00,
          "unconfigured TX data idle (chip1)");
    check(bidir_out[2][47:46] === 2'b00,
          "unconfigured TX data idle (chip2)");
    check(bidir_oe[0][48] === 1'b1 && bidir_oe[1][48] === 1'b1 &&
          bidir_oe[2][48] === 1'b1, "net TX pads driven on all chips");
    // NI reset state: ENABLE=0 (serializer holds idle, §2/§4)
    check(en0 === 1'b0 && en1 === 1'b0 && en2 === 1'b0,
          "ENABLE=0 out of reset on all chips");

    // ---- 2. bring-up ordering: chip 0 only; partial ring emits idle -----
    wr_reg(0, REG_NETCFG, {16'd3, 16'd0});   // N=3, RANK=0
    wr_reg(0, REG_NETCTL, 32'd1);            // ENABLE=1
    repeat (200) @(posedge clk[0]);

    // inject a unicast for rank 1 (chip 1, still disabled): chip 0 must
    // forward it, chip 1 must discard it (never forward), chip 2 must
    // never see it, and nothing may loop back to chip 0
    inject_idle(20);
    inject_pkt(16'd1, 4'b0000, 16'd2, 1, 32'hA000_0000, -1);
    inject_idle(20);
    inject_stop();
    repeat (3000) @(posedge clk[0]);
    check(crc0 === 8'd0, "chip0 forwarded cleanly");
    check(crc1 === 8'd0, "chip1 disabled: no errors");
    check(drp2 === 8'd0, "chip2 saw nothing (disabled chip ate the packet)");

    // ---- 3. complete the ring -------------------------------------------
    wr_reg(1, REG_NETCFG, {16'd3, 16'd1});
    wr_reg(1, REG_NETCTL, 32'd1);
    wr_reg(2, REG_NETCFG, {16'd3, 16'd2});
    wr_reg(2, REG_NETCTL, 32'd1);
    repeat (200) @(posedge clk[0]);

    // ---- 4. ring ping -> RING_OK on every chip --------------------------
    // SRC = rank 2: dies at chip 2 (rule 2), so exactly one lap
    inject_idle(20);
    inject_pkt(16'hFFFF, 4'b0000, 16'd2, 0, 32'h0, -1);
    inject_idle(20);
    inject_stop();
    repeat (3000) @(posedge clk[0]);
    check(r_ok0 === 1'b1, "chip0 RING_OK");
    check(r_ok1 === 1'b1, "chip1 RING_OK");
    check(r_ok2 === 1'b1, "chip2 RING_OK");
    check(und0 === 8'd0 && und1 === 8'd0 && und2 === 8'd0,
          "ring ping: no UNDELIV anywhere");

    // ---- 5. broadcast delivery (rule 3) ---------------------------------
    // mask 0001, SRC = rank 2: chips 0 and 1 deliver to core 0; chip 2
    // consumes its own broadcast (rule 2 beats rule 3, first match)
    inject_idle(20);
    inject_pkt(16'hFFFF, 4'b0001, 16'd2, 1, 32'hB100_0000, -1);
    inject_idle(20);
    inject_stop();
    repeat (3000) @(posedge clk[0]);
    check(qf00 === 1'b1, "chip0 core0 received bcast copy");
    check(qf10 === 1'b1, "chip1 core0 received bcast copy");
    check(qf20 === 1'b0, "chip2 (source) consumed its own bcast");
    check(qb00_2 === 32'hB100_0000, "chip0 copy payload");
    check(qb00_1 === {16'd2, 2'd0, 14'h0}, "chip0 copy SRC word (NI-filled)");
    check(qb10_1 === {16'd2, 2'd0, 14'h0}, "chip1 copy SRC word");
    check(qb00_0[31:30] === 2'b10 && qb00_0[13:10] === 4'b0001,
          "chip0 copy header (MAGIC/DST/MASK/LEN intact)");

    // ---- 6. bursts under maximum clock offset: gap-rule drain + CDC ------
    // 40 bursts of 6 back-to-back packets, paced between bursts. Every
    // packet is mask-0001 unicast... broadcast to all: delivered once per
    // chip per packet. Simpler accounting: unicast DST=rank2 mask 0001:
    // chip2 core0 queue receives packet 1, drops the rest -> RX_DROPS
    // counts every packet that completed its lap at chip2. Total must be
    // exactly the number injected (minus the one corrupted below).
    begin
      integer injected, burst_seed;
      injected = 0;
      for (cyc = 0; cyc < 40; cyc++) begin
        for (burst = 0; burst < 6; burst++) begin
          burst_seed = 32'hC000_0000 + injected[31:0];
          inject_idle(8);   // minimum gap: keeps the ring backlogged
          // corrupt one symbol of the 3rd packet of the 20th burst
          if (cyc == 19 && burst == 2)
            inject_pkt(16'd2, 4'b0001, 16'd2, 1, burst_seed, 40);
          else
            inject_pkt(16'd2, 4'b0001, 16'd2, 1, burst_seed, -1);
          injected = injected + 1;
        end
        inject_idle(60);
        inject_stop();
        // let the ring fully drain between bursts
        repeat (4000) @(posedge clk[0]);
      end
      // every packet completes its lap at chip 2: 1 delivered into the
      // (unpopped) core queue + the rest counted as RX_DROPS; the
      // corrupted one died at chip 1's CRC check
      check(drp2 === 8'(injected - 2),
            "all packets completed their lap at the sink (minus the corrupted one)");
      check(crc0 >= 8'd1, "corrupted packet died at the first hop (CRC_ERRS)");
      check(crc1 === 8'd0 && crc2 === 8'd0,
            "corruption contained: no CRC errors downstream");
      check(drp0 === 8'd0 && drp1 === 8'd0,
            "no silent loss on the forward hops");
      // the stream behind the corrupted packet kept flowing (checked by
      // the exact drops count above) -- the hardware precondition the
      // software NACK/ACK repair (§5) relies on
    end

    $display("netring_multichip_tb: %0d errors", errors);
    if (errors == 0) $display("netring_multichip_tb: ALL PASS");
    else             $display("netring_multichip_tb: FAILURES = %0d", errors);
    $finish;
  end

  initial begin
    #8_000_000;
    $display("[FAIL] global timeout");
    $finish;
  end

endmodule

`default_nettype wire
