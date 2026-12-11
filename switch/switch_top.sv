// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// switch_top.sv — off-chip network switch (v3, NET_SWITCH_PLAN.md §5).
// N independent SPI master port engines (spi_mport) poll their chips; a
// single-cycle round-robin star router forwards CRC-verified packets by rank
// (unicast, including self-send) or replicates them to all other configured
// ports (broadcast, DST_CHIP == 0xFFFF). Topology and SRC_CHIP stamping live
// entirely here — chips know neither (§1, §2.2).
//
// Backpressure / no-drop invariants (§7):
//   - Ingress: 1-packet buffer per port; while parked (ing_hold), the port
//     skips OP_READ so the upstream chip holds subsequent packets.
//   - Routing: round-robin skips ports whose destination egress buffer is
//     full (no cross-port head-of-line blocking). Broadcast tracks a
//     per-source remaining-target mask so busy destinations receive their
//     copy once free (zero silent drops).
//   - Egress: 1-packet buffer per port; OP_WRITE fires only after OP_POLL
//     confirms net_enable, link_ok, and rx_free covering every bit of eg_msk.
//   - Fairness: when a port has both egress ready and ingress pending, it
//     alternates WRITE/READ via tx_turn so neither direction starves.

`default_nettype none

module switch_top #(
    parameter integer NPORTS            = 8,
    parameter integer MAX_PAYLOAD_WORDS = 6
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Per-port SPI master pads (sclk = clk)
    output wire [NPORTS-1:0]     sclk,
    output wire [NPORTS-1:0]     mosi,
    output wire [NPORTS-1:0]     cs_n,
    input  wire [NPORTS-1:0]     miso,

    // Port -> global rank map (16'hFFFF = port unconfigured / link_ok=0)
    input  wire [NPORTS*16-1:0]  ranks
);

  localparam int BUF_WORDS = MAX_PAYLOAD_WORDS + 2;
  localparam int PKT_WORDS = BUF_WORDS + 1;          // header(2) + payload + CRC(1)
  localparam int PKT_IDX_W = $clog2(PKT_WORDS);
  localparam int PORT_W    = (NPORTS > 1) ? $clog2(NPORTS) : 1;

  function automatic [15:0] crc_step2(input [15:0] c, input [1:0] d);
    reg [15:0] x;
    reg        fb;
    begin
      x  = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      crc_step2 = x;
    end
  endfunction

  function automatic [15:0] crc32(input [15:0] c, input [31:0] w);
    reg [15:0] x;
    integer    i;
    begin
      x = c;
      for (i = 15; i >= 0; i = i - 1) x = crc_step2(x, w[2*i +: 2]);
      crc32 = x;
    end
  endfunction

  // ------------------------------------------------------------------
  // Per-port spi_mport instances
  // ------------------------------------------------------------------
  logic [31:0] rx_word  [0:NPORTS-1];
  logic        rx_v     [0:NPORTS-1];
  logic [31:0] status   [0:NPORTS-1];
  logic        status_v [0:NPORTS-1];
  logic [31:0] tx_word  [0:NPORTS-1];
  logic [10:0] wr_total [0:NPORTS-1];
  logic        cmd_poll [0:NPORTS-1];
  logic        cmd_read [0:NPORTS-1];
  logic        cmd_write[0:NPORTS-1];
  logic        cmd_cfg  [0:NPORTS-1];
  logic        busy     [0:NPORTS-1];
  logic [10:0] tx_widx  [0:NPORTS-1];
  wire  [31:0] id_word  [0:NPORTS-1];
  wire  [7:0]  id_errs  [0:NPORTS-1];

  // Per-port buffers & link state
  logic [31:0]       ing_buf      [0:NPORTS-1][0:PKT_WORDS-1];
  logic [10:0]       ing_d        [0:NPORTS-1];
  logic [9:0]        ing_len      [0:NPORTS-1];
  logic [15:0]       ing_dst      [0:NPORTS-1];
  logic [3:0]        ing_msk      [0:NPORTS-1];
  logic [15:0]       ing_crc      [0:NPORTS-1];
  logic [NPORTS-1:0] ing_bad;
  logic [NPORTS-1:0] ing_hold;
  logic [NPORTS-1:0] ing_is_bcast;
  logic [NPORTS-1:0] ing_bcast_rem[0:NPORTS-1];

  logic [31:0]       eg_buf       [0:NPORTS-1][0:PKT_WORDS-1];
  logic [10:0]       eg_tot       [0:NPORTS-1];  // LEN + 3 data words
  logic [3:0]        eg_msk       [0:NPORTS-1];
  logic [NPORTS-1:0] eg_v;

  logic [7:0]        errs         [0:NPORTS-1];
  logic [7:0]        errs_sent    [0:NPORTS-1];
  logic [NPORTS-1:0] cfg_done;
  logic [NPORTS-1:0] need_cfg;
  logic [NPORTS-1:0] tx_turn;                    // 0=egress first, 1=ingress first

  // Last polled chip status fields
  logic [NPORTS-1:0] poll_en;
  logic [NPORTS-1:0] poll_lok;
  logic [3:0]        poll_rxf     [0:NPORTS-1];
  logic [NPORTS-1:0] poll_pend;

  // Per-port mini-FSM
  localparam [2:0] S_IDLE       = 3'd0;
  localparam [2:0] S_CFG_WAIT   = 3'd1;
  localparam [2:0] S_POLL_WAIT  = 3'd2;
  localparam [2:0] S_READ_WAIT  = 3'd3;
  localparam [2:0] S_WRITE_WAIT = 3'd4;
  logic [2:0] st [0:NPORTS-1];

  // Configured-port mask (rank != 16'hFFFF)
  logic [NPORTS-1:0] port_cfg;

  logic [NPORTS-1:0] tx_take_unused;

  genvar gi;
  generate
    for (gi = 0; gi < NPORTS; gi++) begin : g_port
      assign port_cfg[gi] = (ranks[16*gi +: 16] != 16'hFFFF);
      assign id_word[gi]  = {port_cfg[gi], 1'b0, 14'b0, ranks[16*gi +: 16]};
      assign id_errs[gi]  = errs[gi];
      assign tx_word[gi]  = (tx_widx[gi] < 11'(PKT_WORDS))
                            ? eg_buf[gi][tx_widx[gi][PKT_IDX_W-1:0]] : 32'd0;
      assign wr_total[gi] = 11'd2 + eg_tot[gi];

      spi_mport #(.MAX_PAYLOAD_WORDS(MAX_PAYLOAD_WORDS)) u_port (
          .clk      (clk),
          .rst_n    (rst_n),
          .sclk_out (sclk[gi]),
          .mosi_out (mosi[gi]),
          .cs_out   (cs_n[gi]),
          .miso_in  (miso[gi]),
          .id_word  (id_word[gi]),
          .id_errs  (id_errs[gi]),
          .wr_total (wr_total[gi]),
          .tx_word  (tx_word[gi]),
          .cmd_poll (cmd_poll[gi]),
          .cmd_read (cmd_read[gi]),
          .cmd_write(cmd_write[gi]),
          .cmd_cfg  (cmd_cfg[gi]),
          .tx_widx  (tx_widx[gi]),
          .rx_word  (rx_word[gi]),
          .rx_v     (rx_v[gi]),
          .status   (status[gi]),
          .status_v (status_v[gi]),
          .tx_take  (tx_take_unused[gi]),
          .busy     (busy[gi])
      );
    end
  endgenerate

  // ------------------------------------------------------------------
  // Central round-robin star router (1 parked source serviced per clk)
  // Built with genvar continuous assigns for clean Icarus/Verilator/Yosys
  // sensitivity inference.
  // ------------------------------------------------------------------
  logic [NPORTS-1:0] u_match   [0:NPORTS-1];
  logic [NPORTS-1:0] u_found;
  logic [NPORTS-1:0] u_ready;
  logic [PORT_W-1:0] u_dst_idx [0:NPORTS-1];
  logic [NPORTS-1:0] b_free    [0:NPORTS-1];
  logic [NPORTS-1:0] src_can_act;

  genvar gs, gd;
  generate
    for (gs = 0; gs < NPORTS; gs++) begin : g_route_src
      for (gd = 0; gd < NPORTS; gd++) begin : g_route_dst
        assign u_match[gs][gd] = port_cfg[gd] && (ranks[16*gd +: 16] == ing_dst[gs]);
      end
      assign u_found[gs] = |u_match[gs];
      assign u_ready[gs] = |(u_match[gs] & ~eg_v);
      assign b_free[gs]  = ing_bcast_rem[gs] & ~eg_v;
      assign src_can_act[gs] = ing_hold[gs] && (
          ing_is_bcast[gs]
            ? ((|b_free[gs]) || (ing_bcast_rem[gs] == '0))
            : (u_ready[gs] || !u_found[gs])
      );

      // First matching destination port index (ranks are unique per port)
      always_comb begin
        u_dst_idx[gs] = '0;
        for (int q = NPORTS - 1; q >= 0; q--) begin
          if (u_match[gs][q]) u_dst_idx[gs] = PORT_W'(q);
        end
      end
    end
  endgenerate

  logic [PORT_W-1:0] route_rr;
  logic              route_act;
  logic [PORT_W-1:0] route_src;

  always_comb begin
    route_act = 1'b0;
    route_src = route_rr;
    for (int i = 0; i < NPORTS; i++) begin
      logic [PORT_W:0] sum_idx;
      logic [PORT_W-1:0] idx;
      sum_idx = {1'b0, route_rr} + (PORT_W + 1)'(i);
      if (sum_idx >= (PORT_W + 1)'(NPORTS)) sum_idx = sum_idx - (PORT_W + 1)'(NPORTS);
      idx = sum_idx[PORT_W-1:0];
      if (!route_act && src_can_act[idx]) begin
        route_act = 1'b1;
        route_src = idx;
      end
    end
  end

  // ------------------------------------------------------------------
  // Single always_ff: per-port SPI FSM + ingress assembly + star router
  // ------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      route_rr <= '0;
      eg_v     <= '0;
      ing_bad  <= '0;
      ing_hold <= '0;
      ing_is_bcast <= '0;
      cfg_done <= '0;
      need_cfg <= '0;
      tx_turn  <= '0;
      poll_en  <= '0;
      poll_lok <= '0;
      poll_pend <= '0;
      for (int p = 0; p < NPORTS; p++) begin
        for (int k = 0; k < PKT_WORDS; k++) begin
          ing_buf[p][k] <= 32'd0;
          eg_buf[p][k]  <= 32'd0;
        end
        ing_d[p]         <= 11'd0;
        ing_len[p]       <= 10'd0;
        ing_dst[p]       <= 16'd0;
        ing_msk[p]       <= 4'h0;
        ing_crc[p]       <= 16'hFFFF;
        ing_bcast_rem[p] <= '0;
        eg_tot[p]        <= 11'd0;
        eg_msk[p]        <= 4'h0;
        errs[p]          <= 8'd0;
        errs_sent[p]     <= 8'd0;
        poll_rxf[p]      <= 4'h0;
        cmd_poll[p]      <= 1'b0;
        cmd_read[p]      <= 1'b0;
        cmd_write[p]     <= 1'b0;
        cmd_cfg[p]       <= 1'b0;
        st[p]            <= S_IDLE;
      end
    end else begin
      // ---- Per-port SPI engine control & ingress assembly ----
      for (int p = 0; p < NPORTS; p++) begin
        logic cmd_sent;
        logic eg_can, rd_can;
        cmd_sent = cmd_poll[p] || cmd_read[p] || cmd_write[p] || cmd_cfg[p];
        cmd_poll[p]  <= 1'b0;
        cmd_read[p]  <= 1'b0;
        cmd_write[p] <= 1'b0;
        cmd_cfg[p]   <= 1'b0;

        // Latch poll response
        if (status_v[p]) begin
          poll_en[p]   <= status[p][18];
          poll_lok[p]  <= status[p][17];
          poll_rxf[p]  <= status[p][16:13];
          poll_pend[p] <= (status[p][10:0] != 11'd0);
        end

        // Ingress word assembly: strictly gated on S_READ_WAIT so POLL/CFG/WRITE
        // rx_v pulses never touch ing_buf or ing_d.
        if (rx_v[p] && (st[p] == S_READ_WAIT)) begin
          if (ing_d[p] == 11'd0) begin
            logic [9:0] cap_len;
            cap_len = (rx_word[p][9:0] > 10'(MAX_PAYLOAD_WORDS))
                      ? 10'(MAX_PAYLOAD_WORDS) : rx_word[p][9:0];
            ing_buf[p][0] <= rx_word[p];
            ing_len[p]    <= cap_len;
            ing_dst[p]    <= rx_word[p][29:14];
            ing_msk[p]    <= rx_word[p][13:10];
            ing_crc[p]    <= crc32(16'hFFFF, rx_word[p]);
            ing_bad[p]    <= (rx_word[p][31:30] != 2'b10) ||
                             (rx_word[p][9:0] > 10'(MAX_PAYLOAD_WORDS));
          end else if (ing_d[p] == 11'd1) begin
            // Stamp SRC_CHIP from port rank; CRC folds raw word from chip.
            ing_buf[p][1] <= {ranks[16*p +: 16], rx_word[p][15:0]};
            ing_crc[p]    <= crc32(ing_crc[p], rx_word[p]);
          end else if (ing_d[p] <= {1'b0, ing_len[p]} + 11'd1) begin
            if (ing_d[p] < 11'(PKT_WORDS)) ing_buf[p][ing_d[p][PKT_IDX_W-1:0]] <= rx_word[p];
            ing_crc[p] <= crc32(ing_crc[p], rx_word[p]);
          end else if (ing_d[p] == {1'b0, ing_len[p]} + 11'd2) begin
            if (ing_d[p] < 11'(PKT_WORDS)) ing_buf[p][ing_d[p][PKT_IDX_W-1:0]] <= rx_word[p];
            if (({ing_crc[p], 16'h0} != rx_word[p]) || ing_bad[p]) begin
              if (errs[p] != 8'hFF) errs[p] <= errs[p] + 8'd1;
            end else begin
              ing_hold[p]     <= 1'b1;
              ing_is_bcast[p] <= (ing_dst[p] == 16'hFFFF);
              if (ing_dst[p] == 16'hFFFF) begin
                ing_bcast_rem[p] <= port_cfg & ~(NPORTS'(1) << p);
              end
            end
          end
          ing_d[p] <= ing_d[p] + 11'd1;
        end

        case (st[p])
          S_IDLE: begin
            if (!busy[p] && !cmd_sent) begin
              if (!port_cfg[p]) begin
                if (!cfg_done[p]) begin
                  cmd_cfg[p]   <= 1'b1;
                  cfg_done[p]  <= 1'b1;
                  errs_sent[p] <= errs[p];
                  st[p]        <= S_CFG_WAIT;
                end
              end else if (!cfg_done[p] || need_cfg[p] || (errs[p] != errs_sent[p])) begin
                cmd_cfg[p]   <= 1'b1;
                cfg_done[p]  <= 1'b1;
                need_cfg[p]  <= 1'b0;
                errs_sent[p] <= errs[p];
                st[p]        <= S_CFG_WAIT;
              end else begin
                cmd_poll[p] <= 1'b1;
                st[p]       <= S_POLL_WAIT;
              end
            end
          end

          S_CFG_WAIT: begin
            if (!busy[p] && !cmd_sent) st[p] <= S_IDLE;
          end

          S_POLL_WAIT: begin
            if (!busy[p] && !cmd_sent) begin
              if (!poll_lok[p]) begin
                // Chip reset or missed initial CFG: re-push NET_ID/link_ok
                need_cfg[p] <= 1'b1;
                st[p]       <= S_IDLE;
              end else begin
                eg_can = eg_v[p] && poll_en[p] && ((eg_msk[p] & poll_rxf[p]) == eg_msk[p]);
                rd_can = poll_pend[p] && poll_en[p] && !ing_hold[p];
                if (eg_can && (!rd_can || !tx_turn[p])) begin
                  cmd_write[p] <= 1'b1;
                  tx_turn[p]   <= 1'b1;
                  st[p]        <= S_WRITE_WAIT;
                end else if (rd_can) begin
                  cmd_read[p]  <= 1'b1;
                  ing_d[p]     <= 11'd0;
                  ing_bad[p]   <= 1'b0;
                  tx_turn[p]   <= 1'b0;
                  st[p]        <= S_READ_WAIT;
                end else begin
                  st[p] <= S_IDLE;
                end
              end
            end
          end

          S_WRITE_WAIT: begin
            if (!busy[p] && !cmd_sent) begin
              eg_v[p] <= 1'b0;
              st[p]   <= S_IDLE;
            end
          end

          S_READ_WAIT: begin
            if (!busy[p] && !cmd_sent) st[p] <= S_IDLE;
          end

          default: st[p] <= S_IDLE;
        endcase
      end

      // ---- Central star router: 1 parked ingress source per clk ----
      if (route_act) begin
        route_rr <= (int'(route_src) == NPORTS - 1) ? '0 : (route_src + PORT_W'(1));
        if (!ing_is_bcast[route_src]) begin
          if (u_found[route_src]) begin
            logic [PORT_W-1:0] dst_p;
            dst_p = u_dst_idx[route_src];
            eg_v[dst_p]   <= 1'b1;
            eg_tot[dst_p] <= {1'b0, ing_len[route_src]} + 11'd3;
            eg_msk[dst_p] <= ing_msk[route_src];
            for (int k = 0; k < PKT_WORDS; k++) begin
              eg_buf[dst_p][k] <= ing_buf[route_src][k];
            end
          end
          ing_hold[route_src] <= 1'b0;
        end else begin
          for (int q = 0; q < NPORTS; q++) begin
            if (b_free[route_src][q]) begin
              eg_v[q]   <= 1'b1;
              eg_tot[q] <= {1'b0, ing_len[route_src]} + 11'd3;
              eg_msk[q] <= ing_msk[route_src];
              for (int k = 0; k < PKT_WORDS; k++) begin
                eg_buf[q][k] <= ing_buf[route_src][k];
              end
            end
          end
          ing_bcast_rem[route_src] <= ing_bcast_rem[route_src] & ~b_free[route_src];
          if ((ing_bcast_rem[route_src] & ~b_free[route_src]) == '0) begin
            ing_hold[route_src] <= 1'b0;
          end
        end
      end
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, tx_take_unused, 1'b1};

endmodule

`default_nettype wire
