// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/host_spi_slave.sv (multiclock: clk + async sclk_i).
// Proves glitch-free miso_oe_o across deselected cs_n, write frames, bytes 0-1,
// read data phase (bits 16..47), and arbitrary 1..47-bit mid-read aborts under
// the HOST_IF.md >= 6 clk inter-frame cs_n-high contract.

`default_nettype none

module host_spi_slave_props (
    (* gclk *) input logic gclk,
    input logic        clk,
    input logic        sclk_i,
    input logic        mosi_i,
    input logic        cs_n_i,
    input logic [31:0] tx_data_i,
    input logic        tx_load_i
);

  // Start clk_p=1 so t=0 has clk=0 (giving clk2fflogic a clean rst_n=0 sample before first clk edge at t=1)
  logic clk_p = 1'b1, sclk_p = 1'b0, cs_n_p = 1'b1, mosi_p = 1'b0;
  logic [1:0] init_cnt = 2'd0;
  wire        rst_n    = (init_cnt == 2'd2);

  wire clk_rise  = (!clk_p && clk);
  wire sclk_rise = (!sclk_p && sclk_i);
  wire sclk_fall = (sclk_p && !sclk_i);

  logic        miso_o, miso_oe_o, byte8_o, frame_done_o, cmd_rnw_o;
  logic [ 6:0] cmd_addr_o;
  logic [31:0] rx_data_o;
  logic [ 5:0] f_s_pos_cur;
  logic        f_s_new_frame, f_c_frame_tog, f_s_frame_seen;
  logic        f_s_tx_active, f_s_tx_epoch;

  host_spi_slave dut (
      .clk           (clk),
      .rst_n         (rst_n),
      .sclk_i        (sclk_i),
      .mosi_i        (mosi_i),
      .cs_n_i        (cs_n_i),
      .tx_data_i     (tx_data_i),
      .tx_load_i     (tx_load_i),
      .miso_o        (miso_o),
      .miso_oe_o     (miso_oe_o),
      .byte8_o       (byte8_o),
      .frame_done_o  (frame_done_o),
      .cmd_rnw_o     (cmd_rnw_o),
      .cmd_addr_o    (cmd_addr_o),
      .rx_data_o     (rx_data_o),
      .f_s_pos_cur   (f_s_pos_cur),
      .f_s_new_frame (f_s_new_frame),
      .f_c_frame_tog (f_c_frame_tog),
      .f_s_frame_seen(f_s_frame_seen),
      .f_s_tx_active (f_s_tx_active),
      .f_s_tx_epoch  (f_s_tx_epoch)
  );

  // Master-side SPI frame tracker (updates in lockstep with dut's sclk_i edges)
  logic [3:0] cs_hi_clks = 4'd8;
  logic       cs_lo_seen_clk = 1'b0;
  logic       sclk_toggled_this_clk = 1'b0;
  logic       ever_clocked = 1'b0;   // at least 1 sclk posedge occurred in a frame
  logic [5:0] m_bits = 6'd0;
  logic       m_rnw  = 1'b0;
  logic       m_negedge15 = 1'b0;
  logic       m_negedge47 = 1'b0;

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
      m_bits                <= 6'd0;
      m_rnw                 <= 1'b0;
      m_negedge15           <= 1'b0;
      m_negedge47           <= 1'b0;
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
        m_bits      <= 6'd0;
        m_rnw       <= 1'b0;
        m_negedge15 <= 1'b0;
        m_negedge47 <= 1'b0;
      end else begin
        if (sclk_rise) begin
          ever_clocked <= 1'b1;
          if (m_bits == 6'd0) m_rnw <= mosi_i;
          if (m_bits < 6'd48) m_bits <= m_bits + 6'd1;
        end
        if (sclk_fall) begin
          if (m_bits == 6'd16) m_negedge15 <= 1'b1;
          if (m_bits == 6'd48) m_negedge47 <= 1'b1;
        end
      end
    end
  end

  always_comb begin
    // clk toggles cleanly every global tick
    assume (clk == !clk_p);

    if (!rst_n) begin
      assume (cs_n_i == 1'b1);
      assume (sclk_i == 1'b0);
    end

    // SPI Mode-0 & HOST_IF.md §2 contract:
    //   - sclk <= clk (at most one sclk posedge per clk cycle)
    //   - cs_n only changes while sclk is idle-low (no simultaneous sclk edge)
    //   - cs_n stays high >= 6 clk rising edges between frames
    //   - frame length <= 48 bits
    if (sclk_toggled_this_clk) assume (!sclk_rise);
    if (sclk_rise) assume (mosi_i == mosi_p);  // Mode-0 MOSI setup across posedge sclk
    if (cs_n_i != cs_n_p) assume (!sclk_p && !sclk_i);
    if (cs_n_p && !cs_n_i) assume (cs_hi_clks >= 4'd6);
    // Any frame that clocks >= 1 bit at sclk <= clk spans at least 1 clk rising edge
    if (!cs_n_p && cs_n_i && m_bits > 6'd0) assume (cs_lo_seen_clk);
    if (!cs_n_i && m_bits == 6'd48) assume (!sclk_rise);
  end

  // Safety assertions (checked after reset, away from simultaneous clock transition)
  always_comb
    if (rst_n && !sclk_rise && !sclk_fall && !clk_rise) begin
      // 1. Epoch & bit-position lock across arbitrary aborts
      if (!cs_n_i) assert (f_s_pos_cur == m_bits);
      if (cs_n_i && cs_hi_clks >= 4'd6 && ever_clocked) assert (f_s_new_frame);

      // 2. Glitch-free miso_oe_o invariants
      if (cs_n_i) assert (!miso_oe_o);
      if (!cs_n_i && m_bits >= 6'd1 && !m_rnw) assert (!miso_oe_o);
      if (!cs_n_i && !m_negedge15) assert (!miso_oe_o);
      if (!cs_n_i && m_rnw && m_negedge15 && !m_negedge47) assert (miso_oe_o);
      if (!cs_n_i && m_negedge47) assert (!miso_oe_o);
    end

endmodule

`default_nettype wire
