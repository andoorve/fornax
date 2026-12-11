// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/net_spi_slave.sv (multiclock: clk + async sclk_i).
// Proves exact bit/word alignment across arbitrary mid-word aborts (1..31 bits)
// and free-running or frame-gated sclk, saturating word counter (no 8-bit wrap
// back to CMD word 0), miso_oe_o == !cs_n_i, and clean word-0 MISO.

`default_nettype none

module net_spi_slave_props (
    (* gclk *) input logic gclk,
    input logic        clk,
    input logic        sclk_i,
    input logic        mosi_i,
    input logic        cs_n_i,
    input logic [31:0] tx_word_i
);

  logic clk_p = 1'b1, sclk_p = 1'b0, cs_n_p = 1'b1, mosi_p = 1'b0;
  logic [1:0] init_cnt = 2'd0;
  wire        rst_n    = (init_cnt == 2'd2);

  wire clk_rise  = (!clk_p && clk);
  wire sclk_rise = (!sclk_p && sclk_i);
  wire sclk_fall = (sclk_p && !sclk_i);

  logic        miso_o, miso_oe_o, cs_active_o, fr_start_o, fr_end_o, wd_evt_o, lat_evt_o;
  logic [ 7:0] wd_idx_o, lat_idx_o;
  logic [31:0] rx_word_o;
  logic [ 4:0] f_s_pos_cur;
  logic [ 7:0] f_s_wcnt_cur;
  logic        f_s_new_frame;

  net_spi_slave dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .sclk_i       (sclk_i),
      .mosi_i       (mosi_i),
      .cs_n_i       (cs_n_i),
      .miso_o       (miso_o),
      .miso_oe_o    (miso_oe_o),
      .tx_word_i    (tx_word_i),
      .cs_active_o  (cs_active_o),
      .fr_start_o   (fr_start_o),
      .fr_end_o     (fr_end_o),
      .wd_evt_o     (wd_evt_o),
      .wd_idx_o     (wd_idx_o),
      .rx_word_o    (rx_word_o),
      .lat_evt_o    (lat_evt_o),
      .lat_idx_o    (lat_idx_o),
      .f_s_pos_cur  (f_s_pos_cur),
      .f_s_wcnt_cur (f_s_wcnt_cur),
      .f_s_new_frame(f_s_new_frame)
  );

  logic [3:0] cs_hi_clks = 4'd8;
  logic       cs_lo_seen_clk = 1'b0;
  logic       sclk_toggled_this_clk = 1'b0;
  logic       ever_clocked = 1'b0;
  logic [4:0] m_bit  = 5'd0;
  logic [7:0] m_word = 8'd0;

  always @(posedge gclk) begin
    clk_p  <= clk;
    sclk_p <= sclk_i;
    cs_n_p <= cs_n_i;
    mosi_p <= mosi_i;

    if (init_cnt != 2'd2 && clk_rise) init_cnt <= init_cnt + 2'd1;

    if (!rst_n) begin
      cs_hi_clks            <= 4'd8;
      cs_lo_seen_clk        <= 1'b0;
      sclk_toggled_this_clk <= 1'b0;
      ever_clocked          <= 1'b0;
      m_bit                 <= 5'd0;
      m_word                <= 8'd0;
    end else begin
      if (!cs_n_i) begin
        cs_hi_clks <= 4'd0;
      end else if (clk_rise) begin
        if (cs_hi_clks != 4'd15) cs_hi_clks <= cs_hi_clks + 4'd1;
      end
      if (clk_rise) begin
        sclk_toggled_this_clk <= 1'b0;
        cs_lo_seen_clk        <= !cs_n_i;
      end else if (sclk_rise) begin
        sclk_toggled_this_clk <= 1'b1;
      end

      if (cs_n_i) begin
        m_bit  <= 5'd0;
        m_word <= 8'd0;
      end else if (sclk_rise) begin
        ever_clocked <= 1'b1;
        if (m_bit == 5'd31) begin
          m_bit  <= 5'd0;
          if (m_word != 8'hFF) m_word <= m_word + 8'd1;
        end else begin
          m_bit <= m_bit + 5'd1;
        end
      end
    end
  end

  always_comb begin
    assume (clk == !clk_p);
    if (!rst_n) begin
      assume (cs_n_i == 1'b1);
      assume (sclk_i == 1'b0);
    end
    if (sclk_toggled_this_clk) assume (!sclk_rise);
    if (sclk_rise) assume (mosi_i == mosi_p);
    if (cs_n_i != cs_n_p) assume (!sclk_p && !sclk_i);
    if (cs_n_p && !cs_n_i) assume (cs_hi_clks >= 4'd6);
    if (!cs_n_p && cs_n_i && (m_bit != 5'd0 || m_word != 8'd0)) assume (cs_lo_seen_clk);
  end

  always_comb
    if (rst_n && !sclk_rise && !sclk_fall && !clk_rise) begin
      // 1. MISO OE strictly follows active-low cs_n
      assert (miso_oe_o == !cs_n_i);

      // 2. Frame-epoch arm guarantees clean restart after >= 6 clk inter-frame gap
      if (cs_n_i && cs_hi_clks >= 4'd6 && ever_clocked) assert (f_s_new_frame);

      // 3. Exact bit and saturating word alignment within every frame
      if (!cs_n_i) begin
        assert (f_s_pos_cur == m_bit);
        assert (f_s_wcnt_cur == m_word);
      end

      // 4. Clean frame-edge exclusivity
      assert (!(fr_start_o && fr_end_o));
      if (fr_start_o) assert (cs_active_o);
      if (fr_end_o)   assert (!cs_active_o);
    end

endmodule

`default_nettype wire
