// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/net_ni.sv (pure single-clock clk domain).
// Proves RX no-overwrite, ENABLE/LINK_OK/quiesce gating, quiescence safety,
// TX mutual exclusion (queued vs sending, onehot0 sending), mid-frame abort
// cleanup, bad-header OP_WRITE rejection, and TX push bounds across all 4 cores.

`default_nettype none

module net_ni_props #(
    parameter integer MAXP = 6
) (
    input logic        clk,
    input logic        rst_n,

    // Link events from net_spi_slave
    input logic        cs_active_i,
    input logic        wd_evt_i,
    input logic [ 7:0] wd_idx_i,
    input logic [31:0] rx_word_i,
    input logic        lat_evt_i,
    input logic [ 7:0] lat_idx_i,

    // Core MMIO port
    input logic        core_req,
    input logic [ 1:0] core_id,
    input logic        core_we,
    input logic [ 2:0] core_addr,
    input logic [31:0] core_wdata,

    // Quiescence & host sideband
    input logic        quiesce_i,
    input logic        host_we,
    input logic        host_sel,
    input logic [31:0] host_wdata,
    input logic        gpio_in_i
);

  localparam logic [1:0] OP_READ = 2'd1;

  // Derive exact fr_start_i / fr_end_i edge pulses from cs_active_i (matching net_spi_slave)
  logic cs_prev = 1'b0;
  always_ff @(posedge clk) cs_prev <= rst_n ? cs_active_i : 1'b0;
  wire fr_start_i = rst_n && !cs_prev &&  cs_active_i;
  wire fr_end_i   = rst_n &&  cs_prev && !cs_active_i;

  (* anyconst *) logic [1:0] C;

  logic [31:0] tx_word_o, core_rdata, cfg_rdata, ctrl_rdata;
  logic        core_ready, quiescent_o;
  logic        gpio_out_o, gpio_oe_o, tx_rdy_o;
  logic [ 3:0] f_q_full, f_t_queued, f_t_sending;
  logic        f_op_active, f_s_null, f_w_bad, f_w_committed;
  logic [ 1:0] f_op;
  logic        f_link_ok, f_net_enable, f_cp_busy;
  logic [ 9:0] f_t_len_c;
  logic [ 3:0] f_t_cnt_c, f_q_len_c;

  net_ni #(.MAX_PAYLOAD_WORDS(MAXP)) dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .cs_active_i  (cs_active_i),
      .fr_start_i   (fr_start_i),
      .fr_end_i     (fr_end_i),
      .wd_evt_i     (wd_evt_i),
      .wd_idx_i     (wd_idx_i),
      .rx_word_i    (rx_word_i),
      .lat_evt_i    (lat_evt_i),
      .lat_idx_i    (lat_idx_i),
      .tx_word_o    (tx_word_o),
      .core_req     (core_req),
      .core_id      (core_id),
      .core_we      (core_we),
      .core_addr    (core_addr),
      .core_wdata   (core_wdata),
      .core_rdata   (core_rdata),
      .core_ready   (core_ready),
      .quiesce_i    (quiesce_i),
      .quiescent_o  (quiescent_o),
      .host_we      (host_we),
      .host_sel     (host_sel),
      .host_wdata   (host_wdata),
      .cfg_rdata    (cfg_rdata),
      .ctrl_rdata   (ctrl_rdata),
      .gpio_in_i    (gpio_in_i),
      .gpio_out_o   (gpio_out_o),
      .gpio_oe_o    (gpio_oe_o),
      .tx_rdy_o     (tx_rdy_o),
      .f_core       (C),
      .f_q_full     (f_q_full),
      .f_t_queued   (f_t_queued),
      .f_t_sending  (f_t_sending),
      .f_op_active  (f_op_active),
      .f_op         (f_op),
      .f_s_null     (f_s_null),
      .f_w_bad      (f_w_bad),
      .f_w_committed(f_w_committed),
      .f_link_ok    (f_link_ok),
      .f_net_enable (f_net_enable),
      .f_cp_busy    (f_cp_busy),
      .f_t_len_c    (f_t_len_c),
      .f_t_cnt_c    (f_t_cnt_c),
      .f_q_len_c    (f_q_len_c)
  );

  // Reset once at cycle 0
  logic f_live = 1'b0;
  always_ff @(posedge clk) f_live <= 1'b1;
  always_comb assume (rst_n == f_live);

  // net_spi_slave contract:
  //   - word 0 (CMD) arrives only while cs_active_i (never on fr_start/fr_end)
  //   - wd_idx_i starts at 0 per frame and increments per wd_evt_i, saturating at 8'hFF
  logic [7:0] exp_wd_idx = 8'd0;
  always_ff @(posedge clk) begin
    if (!rst_n || fr_start_i)                  exp_wd_idx <= 8'd0;
    else if (wd_evt_i && exp_wd_idx != 8'hFF)  exp_wd_idx <= exp_wd_idx + 8'd1;
  end
  always_comb begin
    if (wd_evt_i) assume (wd_idx_i == exp_wd_idx);
    if (wd_evt_i && wd_idx_i == 8'd0) assume (cs_active_i && !fr_start_i && !fr_end_i);
  end

  // Previous-cycle snapshots for transition properties
  logic        p_live = 1'b0;
  logic [ 3:0] p_q_full, p_t_queued, p_t_sending;
  logic [ 3:0] p_q_len_c;
  logic        p_fr_end, p_fr_start, p_op_active, p_wd_evt;
  logic        p_link_ok, p_net_enable, p_quiesce, p_w_bad;
  logic        p_cp_is_rx_c;
  logic        p_core_req, p_cp_busy;
  logic        p_gpio_wr, p_gpio_rd, p_gpio_in, p_gpio_out, p_gpio_oe;
  logic [ 1:0] p_gpio_wdata;

  wire cp_accept   = core_req && !f_cp_busy;
  wire cp_is_rx_c  = cp_accept && !core_we && (core_addr == 3'd3) && (core_id == C);
  wire cp_gpio_wr  = cp_accept &&  core_we && (core_addr == 3'd4);
  wire cp_gpio_rd  = cp_accept && !core_we && (core_addr == 3'd4);

  always_ff @(posedge clk) begin
    p_live       <= f_live;
    p_q_full     <= f_q_full;
    p_t_queued   <= f_t_queued;
    p_t_sending  <= f_t_sending;
    p_q_len_c    <= f_q_len_c;
    p_fr_end     <= fr_end_i;
    p_fr_start   <= fr_start_i;
    p_op_active  <= f_op_active;
    p_wd_evt     <= wd_evt_i;
    p_link_ok    <= f_link_ok;
    p_net_enable <= f_net_enable;
    p_quiesce    <= quiesce_i;
    p_w_bad      <= f_w_bad;
    p_cp_is_rx_c <= cp_is_rx_c;
    p_core_req   <= core_req;
    p_cp_busy    <= f_cp_busy;
    p_gpio_wr    <= cp_gpio_wr;
    p_gpio_rd    <= cp_gpio_rd;
    p_gpio_in    <= gpio_in_i;
    p_gpio_out   <= gpio_out_o;
    p_gpio_oe    <= gpio_oe_o;
    p_gpio_wdata <= core_wdata[1:0];
  end

  always_comb
    if (f_live) begin
      // 1. TX buffer state invariants (across all 4 cores)
      assert ((f_t_queued & f_t_sending) == 4'b0000);
      assert ((f_t_sending & (f_t_sending - 4'd1)) == 4'b0000);  // at most 1 sending
      assert (f_t_cnt_c <= 4'(MAXP + 2));
      assert (f_t_len_c <= 10'(MAXP));

      // 2. Quiescence safety: never asserts with any live TX/core/OP_READ work
      if (quiescent_o) begin
        assert (quiesce_i);
        assert (!core_req && !f_cp_busy);
        assert (f_t_queued == 4'b0000 && f_t_sending == 4'b0000);
        assert (!(f_op_active && (f_op == OP_READ) && !f_s_null));
      end

      // 3. Control readback matches internal enable bit
      assert (ctrl_rdata == {31'b0, f_net_enable});

      // 4. Transition invariants
      if (p_live) begin
        // Occupied RX queue is NEVER overwritten by OP_WRITE
        if (p_q_full[C] && !p_cp_is_rx_c && !(p_quiesce && !p_core_req && !p_cp_busy)) begin
          assert (f_q_full[C]);
          assert (f_q_len_c == p_q_len_c);
        end

        // Gating: disabled, link-down, or quiescing NEVER commits a new RX packet
        if (!p_net_enable || !p_link_ok || p_quiesce) begin
          assert (!(~p_q_full[C] && f_q_full[C]));
        end

        // Bad OP_WRITE header never commits RX packets
        if (p_w_bad && !(p_wd_evt && wd_idx_i == 8'd0)) begin
          // Only a new word-0 CMD can clear w_bad; while w_bad was 1, q_full cannot rise
          if (!p_fr_start) assert (!(~p_q_full[C] && f_q_full[C]));
        end

        // Disabled or link-down NEVER starts a new TX OP_READ
        if (!p_net_enable || !p_link_ok) begin
          assert ((~p_t_sending & f_t_sending) == 4'b0000);
        end

        // Frame end (without simultaneous new CMD) clears op_active, tx_word_o, t_sending
        if (p_fr_end && !p_wd_evt) begin
          assert (!f_op_active);
          assert (tx_word_o == 32'd0);
          assert (f_t_sending == 4'b0000);
        end

        // 5. tx_rdy_o safety: never high if disabled, link-down, or no TX queued
        if (!p_net_enable || !p_link_ok || (p_t_queued == 4'b0000)) begin
          assert (!tx_rdy_o);
        end

        // 6. GPIO MMIO (core_addr == 3'd4) read/write contract
        if (p_gpio_wr) begin
          assert (gpio_out_o == p_gpio_wdata[0]);
          assert (gpio_oe_o  == p_gpio_wdata[1]);
        end else begin
          assert (gpio_out_o == p_gpio_out);
          assert (gpio_oe_o  == p_gpio_oe);
        end
        if (p_gpio_rd) begin
          assert (core_ready);
          assert (core_rdata == {29'b0, p_gpio_in, p_gpio_oe, p_gpio_out});
        end
      end
    end

endmodule

`default_nettype wire
