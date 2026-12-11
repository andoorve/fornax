// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// net_spi_slave.sv — SPI Mode-0 (CPOL=0, CPHA=0) 32-bit word-stream front-end
// and CDC boundary for src/net_ni.sv (off-chip switch link).
//
// Clocking & CDC (matches src/host_spi_slave.sv):
//   - Shift registers run directly in the asynchronous sclk_i domain (MOSI
//     sampled on posedge sclk_i, MISO launched/shifted on negedge sclk_i).
//   - Synchronous frame-start reset via c_frame_tog/s_frame_seen (no async
//     cs_n reset): works for both free-running and frame-gated SPI masters as
//     long as cs_n_i stays high >= 6 clk cycles between frames.
//   - Whole 32-bit received words and MISO latch indices cross to clk via
//     2-FF toggle handshakes (s_wd_req, s_lat_req; toggle rate <= sclk/32).
//     Handoff registers (s_rx_word, s_wd_idx, s_lat_idx) stay quasi-static for
//     32 sclk cycles after each toggle and are sampled directly on the
//     synchronized toggle edge.

`default_nettype none

module net_spi_slave (
    input  wire        clk,
    input  wire        rst_n,

    // Link pads (switch is SPI master; sclk_i is an asynchronous clock)
    input  wire        sclk_i,
    input  wire        mosi_i,
    input  wire        cs_n_i,       // active-low frame
    output wire        miso_o,
    output wire        miso_oe_o,    // driven during frames only

    // clk-domain interface to net_ni
    input  wire [31:0] tx_word_i,    // quasi-static output word (latched on negedge sclk_i)
    output wire        cs_active_o,  // 2-FF synced !cs_n_i
    output wire        fr_start_o,   // 1-clk pulse: synced cs_n falling edge
    output wire        fr_end_o,     // 1-clk pulse: synced cs_n rising edge
    output wire        wd_evt_o,     // 1-clk pulse: 32-bit MOSI word received
    output wire [ 7:0] wd_idx_o,     // frame word index of rx_word_o (0 = CMD)
    output wire [31:0] rx_word_o,    // received 32-bit word (valid on wd_evt_o)
    output wire        lat_evt_o,    // 1-clk pulse: tx_word_i latched into MISO SR
    output wire [ 7:0] lat_idx_o     // frame word index just latched for MISO
`ifdef FORMAL
    ,
    output wire [ 4:0] f_s_pos_cur,
    output wire [ 7:0] f_s_wcnt_cur,
    output wire        f_s_new_frame
`endif
);

  // ------------------------------------------------------------------
  // sclk_i domain: Mode-0 full-duplex 32-bit word pump
  // ------------------------------------------------------------------
  logic [4:0]  s_pos;        // bit index within current word (0..31)
  logic [31:0] s_mosi;       // received shift register
  logic [31:0] s_miso;       // output shift register (negedge launched)
  logic [31:0] s_rx_word;    // completed received word (stable 32 sclk cycles)
  logic        s_frame_seen; // mirrors c_frame_tog at first posedge of a frame
  logic        s_load_miso;  // set on word-end posedge; consumed on next negedge
  logic [7:0]  s_wcnt;       // completed words since frame start
  logic [7:0]  s_wd_idx;     // index of word just completed (stable 32 sclk)
  logic [7:0]  s_lat_idx;    // index of word just latched (stable 32 sclk)
  logic        s_wd_req;     // toggle: received word available
  logic        s_lat_req;    // toggle: s_miso latched; tx_word_i free

  // clk -> sclk_i quasi-static frame-epoch toggle
  logic        c_frame_tog;

  wire       s_active   = !cs_n_i;
  wire       s_new_frame = (c_frame_tog != s_frame_seen);
  wire [4:0] s_pos_cur  = s_new_frame ? 5'd0 : s_pos;
  wire [7:0] s_wcnt_cur = s_new_frame ? 8'd0 : s_wcnt;

  always_ff @(posedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_pos        <= 5'd0;
      s_wcnt       <= 8'd0;
      s_frame_seen <= 1'b0;
      s_load_miso  <= 1'b0;
      s_mosi       <= 32'd0;
      s_rx_word    <= 32'd0;
      s_wd_idx     <= 8'd0;
      s_wd_req     <= 1'b0;
    end else if (s_active) begin
      s_mosi <= {s_mosi[30:0], mosi_i};
      if (s_new_frame) s_frame_seen <= c_frame_tog;
      if (s_pos_cur == 5'd31) begin
        s_rx_word   <= {s_mosi[30:0], mosi_i};
        s_wd_idx    <= s_wcnt_cur;
        s_wd_req    <= ~s_wd_req;
        s_wcnt      <= (s_wcnt_cur == 8'hFF) ? 8'hFF : (s_wcnt_cur + 8'd1);
        s_pos       <= 5'd0;
        s_load_miso <= 1'b1;
      end else begin
        s_wcnt      <= s_wcnt_cur;
        s_pos       <= s_pos_cur + 5'd1;
        s_load_miso <= 1'b0;
      end
    end else begin
      // Free-running sclk while cs_n is high: clear frame counters immediately
      s_pos       <= 5'd0;
      s_wcnt      <= 8'd0;
      s_load_miso <= 1'b0;
    end
  end

  always_ff @(negedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_miso    <= 32'd0;
      s_lat_idx <= 8'd0;
      s_lat_req <= 1'b0;
    end else if (s_active) begin
      if (s_new_frame) begin
        // New frame not yet started on posedge: keep word 0 MISO clean 0
        // and never fire a stale s_lat_req from the previous frame.
        s_miso <= 32'd0;
      end else if (s_load_miso) begin
        s_miso    <= tx_word_i;
        s_lat_idx <= s_wcnt;
        s_lat_req <= ~s_lat_req;
      end else begin
        s_miso <= {s_miso[30:0], 1'b0};
      end
    end else begin
      s_miso <= 32'd0;
    end
  end

  assign miso_o    = s_miso[31];
  assign miso_oe_o = s_active;

  // ------------------------------------------------------------------
  // clk domain: 2-FF toggle & cs_n synchronizers + synchronous epoch arm
  // ------------------------------------------------------------------
  logic [1:0] wd_sync, lat_sync, seen_sync, cs_sync;
  logic       wd_last, lat_last, cs_last, fr_end_d;

  assign cs_active_o = !cs_sync[1];
  assign fr_start_o  = cs_last  && !cs_sync[1];
  assign fr_end_o    = !cs_last &&  cs_sync[1];
  assign wd_evt_o    = (wd_sync[1]  != wd_last);
  assign lat_evt_o   = (lat_sync[1] != lat_last);
  assign rx_word_o   = s_rx_word;
  assign wd_idx_o    = s_wd_idx;
  assign lat_idx_o   = s_lat_idx;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wd_sync     <= 2'b00;
      wd_last     <= 1'b0;
      lat_sync    <= 2'b00;
      lat_last    <= 1'b0;
      seen_sync   <= 2'b00;
      cs_sync     <= 2'b11;
      cs_last     <= 1'b1;
      fr_end_d    <= 1'b0;
      c_frame_tog <= 1'b0;
    end else begin
      cs_sync   <= {cs_sync[0], cs_n_i};
      cs_last   <= cs_sync[1];
      seen_sync <= {seen_sync[0], s_frame_seen};
      fr_end_d  <= fr_end_o;
      if (fr_end_d && cs_sync[1]) c_frame_tog <= ~seen_sync[1];

      wd_sync  <= {wd_sync[0], s_wd_req};
      lat_sync <= {lat_sync[0], s_lat_req};
      if (wd_evt_o)  wd_last  <= wd_sync[1];
      if (lat_evt_o) lat_last <= lat_sync[1];
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, s_mosi[31], s_miso[30:0], 1'b1};

`ifdef FORMAL
  assign f_s_pos_cur   = s_pos_cur;
  assign f_s_wcnt_cur  = s_wcnt_cur;
  assign f_s_new_frame = s_new_frame;
`endif

endmodule

`default_nettype wire
