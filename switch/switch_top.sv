// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// STATUS: DRAFT — UNVERIFIED. Unicast routing and egress S_EG drive unimplemented; no TB. Do not tape or assemble from this file.
//
// switch_top.sv — off-chip network switch (v3, NET_SWITCH_PLAN.md §5).
// N independent port engines (spi_mport) poll their chips; the star fabric
// routes packets by rank (unicast) or replicates them (broadcast). Topology
// lives entirely here — the chips know nothing (§1 of the plan).
//
// v1 scope: flat star, per-port single-deep ingress/egress packet buffers,
// rank map from the `ranks` input (config-flash wired later). CRC verified
// at ingress (chip-computed CRC word vs fabric recomputation); mismatch =
// drop + LINK_ERRS. Delivery backpressure: egress packets are written only
// when the chip's last-polled rx_free mask covers the packet's core mask;
// otherwise they hold — chips never drop (§7). No trunk port yet (§8).
//
// Single always_ff (the net_ni pattern): every shared signal has exactly
// one writer.

`default_nettype none

module switch_top #(
    parameter integer NPORTS = 8,
    parameter integer MAX_PAYLOAD_WORDS = 6
) (
    input  wire        clk,
    input  wire        rst_n,

    // per-port link pads (sclk is common)
    output wire [NPORTS-1:0] sclk,
    output reg  [NPORTS-1:0] mosi,
    output reg  [NPORTS-1:0] cs_n,
    input  wire [NPORTS-1:0] miso,

    // rank map (port -> global rank); wired from config (§6)
    input  wire [NPORTS*16-1:0] ranks
);
  localparam int BUF_WORDS = MAX_PAYLOAD_WORDS + 2;
  localparam int PKT_WORDS = BUF_WORDS + 1;           // + CRC word
  localparam int PKT_IDX_W = $clog2(PKT_WORDS);

  function [15:0] crc_step2(input [15:0] c, input [1:0] d);
    reg [15:0] x; reg fb;
    begin
      x = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      crc_step2 = x;
    end
  endfunction

  function [15:0] crc32(input [15:0] c, input [31:0] w);
    reg [15:0] x; integer p;
    begin
      x = c;
      for (p = 15; p >= 0; p = p - 1) x = crc_step2(x, w[2*p +: 2]);
      crc32 = x;
    end
  endfunction

  // per-port engine wires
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
  logic        tx_take  [0:NPORTS-1];
  wire  [31:0] id_word  [0:NPORTS-1];
  wire  [7:0]  id_errs  [0:NPORTS-1];

  // per-port state
  logic [31:0] ing_buf [0:NPORTS-1][0:PKT_WORDS-1];
  logic [11:0] ing_d   [0:NPORTS-1];    // data word index within packet
  logic [9:0]  ing_len [0:NPORTS-1];
  logic [15:0] ing_dst [0:NPORTS-1];
  logic [3:0]  ing_msk [0:NPORTS-1];
  logic [15:0] ing_crc [0:NPORTS-1];
  logic [7:0]  errs    [0:NPORTS-1];
  logic        ing_bad [0:NPORTS-1];    // bad MAGIC or LEN > MAX_PAYLOAD_WORDS
  logic        ing_hold[0:NPORTS-1];    // good packet parked for routing
  logic [31:0] eg_buf  [0:NPORTS-1][0:PKT_WORDS-1];
  logic [11:0] eg_w    [0:NPORTS-1];    // word index being sent
  logic [11:0] eg_tot  [0:NPORTS-1];
  logic [3:0]  eg_msk  [0:NPORTS-1];
  logic        eg_v    [0:NPORTS-1];
  logic [NPORTS-1:0] link_ok, cfg_done;

  // per-port mini-FSM state
  typedef enum logic [2:0] {S_CFG, S_POLL, S_READ, S_WAITRO, S_EG} fsm_t;
  fsm_t st [0:NPORTS-1];

  genvar gi;

  generate
    for (gi = 0; gi < NPORTS; gi++) begin : g_port
      assign id_word[gi] = {1'b1, 1'b0, 14'b0, ranks[16*gi +: 16]};
      assign id_errs[gi] = errs[gi];
      assign tx_word[gi] = (tx_widx[gi] < 11'(PKT_WORDS)) ? eg_buf[gi][tx_widx[gi][PKT_IDX_W-1:0]] : 32'd0;
      assign wr_total[gi] = 11'd2 + eg_tot[gi][10:0];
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
          .tx_take  (tx_take[gi]),
          .busy     (busy[gi])
      );
    end
  endgenerate

  // route a good packet (called combinationally per target below)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int p = 0; p < NPORTS; p++) begin
        for (int k = 0; k < PKT_WORDS; k++) begin
          ing_buf[p][k] <= 32'd0;
          eg_buf[p][k]  <= 32'd0;
        end
        ing_d[p] <= 12'd0; ing_len[p] <= 10'd0;
        ing_dst[p] <= 16'd0; ing_msk[p] <= 4'h0; ing_crc[p] <= 16'hFFFF;
        errs[p] <= 8'd0; ing_bad[p] <= 1'b0; ing_hold[p] <= 1'b0;
        eg_w[p] <= 12'd0; eg_tot[p] <= 12'd0;
        eg_msk[p] <= 4'h0; eg_v[p] <= 1'b0;
        link_ok[p] <= 1'b0; cfg_done[p] <= 1'b0;
        cmd_poll[p] <= 1'b0; cmd_read[p] <= 1'b0;
        cmd_write[p] <= 1'b0; cmd_cfg[p] <= 1'b0;
        st[p] <= S_CFG;
      end
    end else begin
      for (int p = 0; p < NPORTS; p++) begin
        cmd_poll[p] <= 1'b0; cmd_read[p] <= 1'b0;
        cmd_write[p] <= 1'b0; cmd_cfg[p] <= 1'b0;

        // ---- ingress word assembly (rx pulses during S_READ) ----
        if (rx_v[p]) begin
          if (ing_d[p] < 12'(PKT_WORDS)) ing_buf[p][ing_d[p][PKT_IDX_W-1:0]] <= rx_word[p];
          if (ing_d[p] == 0) begin
            ing_len[p] <= rx_word[p][9:0];
            ing_dst[p] <= rx_word[p][29:14];
            ing_msk[p] <= rx_word[p][13:10];
            ing_crc[p] <= crc32(16'hFFFF, rx_word[p]);
            ing_bad[p] <= !(rx_word[p][31:30] == 2'b10) ||
                          (rx_word[p][9:0] > 10'(MAX_PAYLOAD_WORDS));
          end else if (ing_d[p] <= {2'b0, ing_len[p]} + 12'd1) begin
            ing_crc[p] <= crc32(ing_crc[p], rx_word[p]);
          end else begin
            // CRC word: verify and park for routing (or drop)
            if (({ing_crc[p], 16'h0} != rx_word[p]) || ing_bad[p]) begin
              ing_hold[p] <= 1'b0;
              if (errs[p] != 8'hFF) errs[p] <= errs[p] + 8'd1;
            end else begin
              ing_hold[p] <= 1'b1;
            end
          end
          ing_d[p] <= ing_d[p] + 12'd1;
        end

        case (st[p])
          S_CFG: if (!busy[p] && !cfg_done[p]) begin
            cmd_cfg[p] <= 1'b1;
            cfg_done[p] <= 1'b1;
          end else if (cfg_done[p]) st[p] <= S_POLL;

          S_POLL: if (!busy[p] && !cmd_poll[p] && !status_v[p]) begin
            cmd_poll[p] <= 1'b1;
            st[p] <= S_READ;
          end

          S_READ: begin
            // rx_v pulses above accumulate; on status_v decide
            if (status_v[p]) begin
              link_ok[p] <= status[p][17];
              if (status[p][10:0] != 11'd0 && !ing_hold[p]) begin
                cmd_read[p] <= 1'b1;
                ing_d[p] <= 12'd0;
                // stay in S_READ; completion detected when READ finishes
              end else begin
                st[p] <= S_WAITRO;
              end
            end else if (!busy[p] && !cmd_read[p] && ing_d[p] != 12'd0) begin
              ing_d[p] <= 12'd0;
              st[p] <= S_WAITRO;
            end
          end

          S_WAITRO: begin
            if (ing_hold[p]) begin
              // route the parked packet now (single-writer: this port's FSM
              // owns the routing of its own ingress)
              ing_hold[p] <= 1'b0;
              if (ing_dst[p] == 16'hFFFF) begin
                for (int q = 0; q < NPORTS; q++) begin
                  if (q != p && !eg_v[q]) begin
                    eg_v[q] <= 1'b1;
                    eg_tot[q] <= {2'b0, ing_len[p]} + 12'd3;
                    eg_msk[q] <= ing_msk[p];
                    eg_w[q] <= 12'd0;
                    for (int k = 0; k < PKT_WORDS; k++)
                      eg_buf[q][k] <= ing_buf[p][k];
                  end
                end
              end else begin
                // unicast
              end
            end
            st[p] <= S_POLL;
          end

          S_EG: begin
            st[p] <= S_POLL;
          end
          default: st[p] <= S_POLL;
        endcase
      end
    end
  end

endmodule

`default_nettype wire
