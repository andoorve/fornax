// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// net_ni.sv — chip-side network interface for the off-chip switch (v3,
// NET_SWITCH_PLAN.md). The die knows no topology and no rank: this module
// is per-core counted word streams (the v2 §6 contract, unchanged) plus a
// small SPI-slave link engine. All framing, routing and switch counters live
// off-chip; this NI regenerates the v2-format CRC-16 word on READ streams.
//
// Buffers (MAX_PAYLOAD_WORDS=6 as instantiated by chip_core):
//   4 per-core TX buffers  (MAX_PAYLOAD_WORDS+2 words: header + payload)
//   4 per-core RX queues   (MAX_PAYLOAD_WORDS+2 words: header + payload)
//
// Link protocol (switch = SPI master, chip = slave, full duplex, 32-bit
// words MSB first, one cs_n frame per operation; works with both free-running
// and frame-gated sclk):
//   word 0: CMD   {30'b0, OP[1:0]}   MISO don't-care
//   word 1: bubble (switch ignores MISO; chip cannot have decoded CMD yet)
//   word 2..: op data
//   OP: 0=POLL (1 word: status), 1=READ (LEN+3 words streamed from the
//   queued TX buffer in v2 wire format — 2 header + LEN payload + CRC-16
//   word), 2=WRITE (LEN+3 words into RX queues, CRC word consumed, commit on
//   count completion), 3=CFG (2 words: {link_ok, rsvd, board[13:0], rank},
//   {24'b0, errs[7:0]}).
//
// CDC: SPI bits shift in the sclk domain; whole words and word indices cross
// to clk via 2-FF toggle handshakes (toggle rate <= sclk/32). Data registers
// (s_rx_word, s_wd_idx, s_lat_idx) are quasi-static for 32 sclk cycles after
// each toggle and are sampled directly on the synchronized toggle edge.
//
// Access contracts (§6 NET_RING.md / §2.3 NET_SWITCH_PLAN.md):
//   TX: push word 0 (LEN latched), then 1+LEN more words — exactly 2+LEN
//   pushes queue the buffer. Pushes beyond are ignored while queued;
//   pushing word 0 while queued (not sending) restarts the count. Pushes
//   while sending are ignored entirely.
//   RX: with RX_AVAIL, exactly 2+LEN reads free the slot. The read counter
//   is persistent: stopping mid-pop leaves the slot occupied (switch holds
//   future packets — no drops, NET_SWITCH_PLAN §7); over-reads eat the
//   next packet's header (software bug) and the counter self-heals on the
//   next delivery.
//
// Registers (core MMIO, 3-bit word offset):
//   0x00 NET_ID     R  {board[15:0], rank[15:0]} (link-written; 0 = unset)
//   0x04 NET_STATUS R  {8'b0, errs[7:0], 13'b0, link_ok, tx_free, rx_avail}
//   0x08 NET_TX_DATA W (per-core push)
//   0x0C NET_RX_DATA R (per-core pop)
//   0x18 NET_CTRL   R  {31'b0, enable} (host writes via mailbox sideband)

`default_nettype none

module net_ni #(
    parameter integer MAX_PAYLOAD_WORDS = 6   // LEN wire cap 1023 (10 bits)
) (
    input  wire        clk,
    input  wire        rst_n,

    // Link pads (switch is SPI master)
    input  wire        spi_s_sclk,
    input  wire        spi_s_mosi,
    input  wire        spi_s_cs_n,      // active-low frame
    output wire        spi_s_miso,
    output wire        spi_s_miso_oe,   // driven during frames only

    // Core MMIO port (clk domain; request held until the 1-clk ready pulse)
    input  wire        core_req,
    input  wire [1:0]  core_id,
    input  wire        core_we,
    input  wire [2:0]  core_addr,       // word offset 0..6
    input  wire [31:0] core_wdata,
    output logic [31:0] core_rdata,
    output logic        core_ready,

    // Completion cleanup (same contract as v2)
    input  wire         quiesce_i,
    output wire         quiescent_o,

    // Host sideband (mailbox; clk domain)
    input  wire        host_we,         // 1-clk pulse
    input  wire        host_sel,        // 0 = NET_ID slot (reads only), 1 = NET_CTRL
    input  wire [31:0] host_wdata,
    output wire [31:0] cfg_rdata,       // NET_ID readback {board, rank}
    output wire [31:0] ctrl_rdata       // {31'b0, enable}
);

  // ------------------------------------------------------------------
  // Sizing
  // ------------------------------------------------------------------
  localparam int NUM_CORES = 4;
  localparam int BUF_WORDS = MAX_PAYLOAD_WORDS + 2;
  localparam int BUF_IDX_W = $clog2(BUF_WORDS);
  localparam int BUF_CNT_W = $clog2(BUF_WORDS + 1);
  // Push-quiet debounce (v2 LOC_ARB_AGE): a word-0 re-push must land
  // before the engine reports/streams the buffer.
  localparam int LOC_ARB_AGE = 16;

  localparam [9:0]           MAXP_W    = 10'(MAX_PAYLOAD_WORDS);
  localparam [BUF_IDX_W-1:0] BUF_LAST  = BUF_IDX_W'(BUF_WORDS - 1);
  localparam [BUF_CNT_W-1:0] CNT_ONE   = {{(BUF_CNT_W-1){1'b0}}, 1'b1};
  localparam [4:0]           ARB_AGE_W = 5'(LOC_ARB_AGE);

  localparam [1:0] OP_POLL = 2'd0, OP_READ = 2'd1, OP_WRITE = 2'd2, OP_CFG = 2'd3;

  // ------------------------------------------------------------------
  // sclk domain: standard SPI Mode 0 (CPOL=0, CPHA=0) full-duplex word pump.
  //   - MOSI sampled on posedge spi_s_sclk
  //   - MISO launched/shifted on negedge spi_s_sclk
  //   - Synchronous frame-start reset via c_frame_tog/s_frame_seen (no async
  //     cs_n reset): works for both free-running and frame-gated SPI masters
  //     as long as cs_n stays high >= 6 clk cycles between frames.
  //   - Handoff registers (s_rx_word, s_wd_idx, s_wd_req, s_lat_idx, s_lat_req)
  //     reset only on !rst_n so the clk domain safely reads the final word
  //     after cs_n rises.
  // ------------------------------------------------------------------
  logic [4:0]  s_pos;        // bit index within the current word (0..31)
  logic [31:0] s_mosi;       // received shift register
  logic [31:0] s_miso;       // output shift register (negedge launched)
  logic [31:0] s_rx_word;    // completed received word (stable 32 sclk cycles)
  logic        s_frame_seen; // mirrors c_frame_tog at first posedge of a frame
  logic        s_load_miso;  // set on word-end posedge; consumed on next negedge
  logic [7:0]  s_wcnt;       // completed words since frame start
  logic [7:0]  s_wd_idx;     // index of word just completed (stable 32 sclk)
  logic [7:0]  s_lat_idx;    // index of word just latched (stable 32 sclk)
  logic        s_wd_req;     // toggle: received word available
  logic        s_lat_req;    // toggle: miso_shift latched; xc_word free

  // clk -> sclk quasi-static signals
  logic [31:0] xc_word;      // output word for next slot (latched at word start)
  logic        c_frame_tog;  // toggled in clk on fr_end_d to arm next frame start

  wire s_active    = !spi_s_cs_n;
  wire s_new_frame = (c_frame_tog != s_frame_seen);
  wire [4:0] s_pos_cur  = s_new_frame ? 5'd0 : s_pos;
  wire [7:0] s_wcnt_cur = s_new_frame ? 8'd0 : s_wcnt;

  always_ff @(posedge spi_s_sclk or negedge rst_n) begin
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
      s_mosi <= {s_mosi[30:0], spi_s_mosi};
      if (s_new_frame) s_frame_seen <= c_frame_tog;
      if (s_pos_cur == 5'd31) begin
        s_rx_word   <= {s_mosi[30:0], spi_s_mosi};
        s_wd_idx    <= s_wcnt_cur;
        s_wd_req    <= ~s_wd_req;
        s_wcnt      <= s_wcnt_cur + 8'd1;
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

  always_ff @(negedge spi_s_sclk or negedge rst_n) begin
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
        s_miso    <= xc_word;
        s_lat_idx <= s_wcnt;
        s_lat_req <= ~s_lat_req;
      end else begin
        s_miso <= {s_miso[30:0], 1'b0};
      end
    end else begin
      s_miso <= 32'd0;
    end
  end

  assign spi_s_miso    = s_miso[31];
  assign spi_s_miso_oe = s_active;

  // ------------------------------------------------------------------
  // clk domain state
  // ------------------------------------------------------------------
  // Per-core RX queues
  logic [31:0]          q_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [BUF_CNT_W-1:0] q_len [0:NUM_CORES-1];
  logic [BUF_CNT_W-1:0] q_rem [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] q_full;

  // Per-core TX buffers
  logic [31:0]          t_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [9:0]           t_len [0:NUM_CORES-1];
  logic [BUF_CNT_W-1:0] t_cnt [0:NUM_CORES-1];
  logic [4:0]           t_age [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] t_queued, t_sending;

  // Identity / status (link-written)
  logic [15:0] id_rank, id_board;
  logic        link_ok;
  logic [7:0]  link_errs;
  logic        net_enable;

  assign cfg_rdata  = {id_board, id_rank};
  assign ctrl_rdata = {31'b0, net_enable};

  // Toggle + cs_n + frame-seen synchronizers
  logic [1:0] wd_sync, lat_sync, seen_sync;
  logic       wd_last, lat_last;
  wire        wd_evt  = (wd_sync[1]  != wd_last);
  wire        lat_evt = (lat_sync[1] != lat_last);
  logic [1:0] cs_sync;
  logic       cs_last;
  logic       fr_end_d;
  wire        fr_start = cs_last  && !cs_sync[1];   // falling edge
  wire        fr_end   = !cs_last &&  cs_sync[1];   // rising edge

  // Engine frame state
  logic        op_active;     // live frame in flight (0 when idle)
  logic        fr_valid;      // valid CMD decoded for current/just-ended frame
  logic [1:0]  op;

  // WRITE packet assembly
  logic [9:0]  w_len;
  logic [3:0]  w_msk;
  logic        w_bad;         // bad MAGIC or LEN > MAXP_W
  logic        w_committed;   // prevents duplicate commit

  // READ stream state
  logic [1:0]  s_core;        // core being drained (valid when !s_null)
  logic        s_null;        // no eligible core: stream zeros (MAGIC fail)
  logic        rd_done;       // CRC word latched: READ stream finished cleanly
  logic [15:0] tx_crc;        // CRC-16/CCITT-FALSE over stream words 0..LEN+1
  logic [31:0] sent_word;     // last produced stream word (for CRC chain)

  function [15:0] crc_step2;
    input [15:0] c;
    input [1:0]  d;
    reg [15:0] x;
    reg        fb;
    begin
      x  = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      crc_step2 = x;
    end
  endfunction

  function [15:0] crc_step32;   // 32 bits MSB pair first
    input [15:0] c;
    input [31:0] w;
    reg [15:0] x;
    integer p;
    begin
      x = c;
      for (p = 15; p >= 0; p = p - 1) x = crc_step2(x, w[2*p +: 2]);
      crc_step32 = x;
    end
  endfunction

  // Quasi-static sclk-domain outputs sampled only on synchronized toggle edges
  wire [31:0] rx_word = s_rx_word;
  wire [7:0]  wd_idx  = s_wd_idx;
  wire [7:0]  lat_idx = s_lat_idx;

  // Round-robin pick among queued, quiet cores (gated by net_enable & link_ok)
  logic [1:0] rr_ptr;
  logic [1:0] tx_pick;
  logic       tx_pick_v;
  logic [NUM_CORES-1:0] tx_elig;
  generate
    for (genvar gi = 0; gi < NUM_CORES; gi++) begin : g_elig
      assign tx_elig[gi] = net_enable && link_ok &&
                           t_queued[gi] && (t_age[gi] >= ARB_AGE_W);
    end
  endgenerate
  always_comb begin
    tx_pick_v = 1'b0;
    tx_pick   = rr_ptr;
    for (int i = 0; i < NUM_CORES; i++) begin
      logic [1:0] c;
      c = 2'(32'(rr_ptr + 32'(i)) % 32'(NUM_CORES));
      if (!tx_pick_v && tx_elig[c]) begin
        tx_pick_v = 1'b1;
        tx_pick   = c;
      end
    end
  end

  wire [10:0] pick_pending = tx_pick_v ? (11'd3 + 11'(t_len[tx_pick])) : 11'd0;

  // Status word (POLL response)
  wire [31:0] status_word = {13'b0, net_enable, link_ok, ~q_full,
                             tx_pick, pick_pending};

  wire [10:0] s_total = 11'd3 + 11'(t_len[s_core]);   // LEN+3 words (CRC last)
  wire [10:0] w_dcnt  = 11'(wd_idx) - 11'd2;          // data-word index (word 2 = 0)

  // Core port
  logic        cp_busy;
  logic        cleanup_done_q;
  logic [31:0] core_rdata_r;
  assign core_rdata = core_rdata_r;

  wire cp_accept = core_req && !cp_busy;
  wire cp_is_rx  = cp_accept && !core_we && (core_addr == 3'd3);
  wire [BUF_IDX_W-1:0] cp_rx_idx = BUF_IDX_W'(q_len[core_id] - q_rem[core_id]);

  // Same-cycle race guard: a core re-pushing word 0 on the exact cycle an
  // OP_READ starts draining its buffer is ignored (buffer is now sending).
  wire rd_start_now = wd_evt && (wd_idx == 8'd0) && !cs_sync[1] &&
                      (rx_word[1:0] == OP_READ) && tx_pick_v;

  // quiescent: v2 contract + no live TX OP_READ still shifting its CRC word.
  // Ongoing switch OP_POLL / OP_CFG / s_null / discarded OP_WRITE frames must
  // NOT flap quiescent_o (and STATUS.DONE) back to 0 while the host issues HALT.
  assign quiescent_o = quiesce_i && cleanup_done_q && !core_req && !cp_busy &&
                       !(|t_queued) && !(|t_sending) &&
                       !(op_active && (op == OP_READ) && !s_null);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wd_sync <= 2'b00;   wd_last <= 1'b0;
      lat_sync <= 2'b00;  lat_last <= 1'b0;
      seen_sync <= 2'b00;
      cs_sync <= 2'b11;   cs_last <= 1'b1;
      fr_end_d <= 1'b0;   c_frame_tog <= 1'b0;
      xc_word <= 32'd0;
      op_active <= 1'b0;  fr_valid <= 1'b0;  op <= 2'd0;
      w_len <= 10'd0;     w_msk <= 4'h0;
      w_bad <= 1'b0;      w_committed <= 1'b0;
      s_core <= 2'd0;     s_null <= 1'b0;    rd_done <= 1'b0;
      tx_crc <= 16'hFFFF; sent_word <= 32'd0;
      rr_ptr <= 2'd0;
      id_rank <= 16'h0;   id_board <= 16'h0;
      link_ok <= 1'b0;    link_errs <= 8'd0; net_enable <= 1'b0;
      q_full <= '0;
      for (int c = 0; c < NUM_CORES; c++) begin
        q_len[c] <= '0;  q_rem[c] <= '0;
        t_len[c] <= 10'd0;  t_cnt[c] <= '0;  t_age[c] <= 5'd0;
        t_queued[c] <= 1'b0; t_sending[c] <= 1'b0;
      end
      cp_busy <= 1'b0;    core_rdata_r <= 32'd0;  core_ready <= 1'b0;
      cleanup_done_q <= 1'b0;
    end else begin
      // ------------------------------------------------------------
      // Frame edges (2FF-synced cs_n) + synchronous frame-epoch arm
      // ------------------------------------------------------------
      cs_sync   <= {cs_sync[0], spi_s_cs_n};
      cs_last   <= cs_sync[1];
      seen_sync <= {seen_sync[0], s_frame_seen};
      fr_end_d  <= fr_end;
      if (fr_end_d && cs_sync[1]) c_frame_tog <= ~seen_sync[1];
      if (fr_start) begin
        fr_valid <= 1'b0;
      end
      if (fr_end || (fr_start && op_active)) begin
        // Abort an unfinished READ; clean completion already set rd_done.
        if (op == OP_READ && op_active && !s_null && !rd_done) begin
          t_sending[s_core] <= 1'b0;
          t_cnt[s_core]     <= '0;
        end
        op_active <= 1'b0;
        xc_word   <= 32'd0;
      end

      // ------------------------------------------------------------
      // wd_req: a word arrived from the switch
      // ------------------------------------------------------------
      wd_sync <= {wd_sync[0], s_wd_req};
      if (wd_evt) begin
        wd_last <= wd_sync[1];
        if (wd_idx == 8'd0) begin
          // CMD word: only start an op while frame is still active.
          if (!cs_sync[1]) begin
            op_active   <= 1'b1;
            fr_valid    <= 1'b1;
            op          <= rx_word[1:0];
            rd_done     <= 1'b0;
            w_bad       <= 1'b0;
            w_committed <= 1'b0;
            case (rx_word[1:0])
              OP_POLL: begin
                xc_word <= status_word;
              end
              OP_READ: begin
                if (tx_pick_v) begin
                  s_core             <= tx_pick;
                  s_null             <= 1'b0;
                  t_queued[tx_pick]  <= 1'b0;
                  t_sending[tx_pick] <= 1'b1;
                  rr_ptr             <= tx_pick + 2'd1;
                  tx_crc             <= 16'hFFFF;
                  // stream word 0 (NI forces MAGIC, §3 of NET_RING.md)
                  xc_word            <= {2'b10, t_buf[tx_pick][0][29:0]};
                  sent_word          <= {2'b10, t_buf[tx_pick][0][29:0]};
                end else begin
                  s_null  <= 1'b1;
                  xc_word <= 32'h0;   // switch MAGIC-check fails, packet dies
                end
              end
              default: xc_word <= 32'h0;
            endcase
          end
        end else if (wd_idx == 8'd1) begin
          // word 1 bubble: word-2 response was loaded at CMD decode
        end else if (fr_valid) begin
          // data words (frame words 2..; data index = wd_idx - 2).
          // Keyed on fr_valid so a last-word wd_evt racing 1 clk after fr_end
          // still completes OP_CFG / OP_WRITE without re-triggering CMD.
          case (op)
            OP_POLL: xc_word <= 32'h0;
            OP_READ: begin
              // MOSI don't-care during READ; lat_evt owns xc_word exclusively
            end
            OP_WRITE: begin
              xc_word <= 32'h0;
              if (w_dcnt == 11'd0) begin
                // header word 0: validate MAGIC + LEN cap, latch LEN + mask
                w_bad <= (rx_word[31:30] != 2'b10) || (rx_word[9:0] > MAXP_W);
                w_len <= rx_word[9:0];
                w_msk <= rx_word[13:10];
                if ((rx_word[31:30] == 2'b10) && (rx_word[9:0] <= MAXP_W)) begin
                  for (int c = 0; c < NUM_CORES; c++) begin
                    if (rx_word[10 + c] && net_enable && link_ok && !quiesce_i &&
                        !q_full[c]) begin
                      q_buf[c][0] <= rx_word;
                    end
                  end
                end
              end else if (!w_bad && !w_committed &&
                           (w_dcnt <= 11'(w_len) + 11'd1)) begin
                // words 1..LEN+1 -> q_buf indices 1..LEN+1. Final word
                // (w_dcnt == LEN+2) is CRC: consumed, not stored.
                for (int c = 0; c < NUM_CORES; c++) begin
                  if (w_msk[c] && net_enable && link_ok && !quiesce_i &&
                      !q_full[c]) begin
                    q_buf[c][BUF_IDX_W'(w_dcnt)] <= rx_word;
                  end
                end
                if (w_dcnt == 11'(w_len) + 11'd1) begin
                  w_committed <= 1'b1;
                  for (int c = 0; c < NUM_CORES; c++) begin
                    if (w_msk[c] && net_enable && link_ok && !quiesce_i &&
                        !q_full[c]) begin
                      q_full[c] <= 1'b1;
                      q_len[c]  <= BUF_CNT_W'(11'(w_len) + 11'd2);
                      if (q_rem[c] == '0)   // over-read desync persists (§6)
                        q_rem[c] <= BUF_CNT_W'(11'(w_len) + 11'd2);
                    end
                  end
                end
              end
            end
            OP_CFG: begin
              if (w_dcnt == 11'd0) begin
                // {link_ok, rsvd, board[13:0], rank[15:0]}
                id_rank  <= rx_word[15:0];
                id_board <= {2'b00, rx_word[29:16]};
                link_ok  <= rx_word[31];
              end else if (w_dcnt == 11'd1) begin
                // {24'b0, errs[7:0]} — switch-side running count (mirror)
                link_errs <= rx_word[7:0];
              end
              xc_word <= 32'h0;
            end
            default: xc_word <= 32'h0;
          endcase
        end
      end

      // ------------------------------------------------------------
      // lat_req: sclk latched xc_word for this slot; advance OP_READ.
      // ------------------------------------------------------------
      lat_sync <= {lat_sync[0], s_lat_req};
      if (lat_evt) begin
        lat_last <= lat_sync[1];
        if (op_active && op == OP_READ && !rd_done && (lat_idx >= 8'd2)) begin
          if (s_null) begin
            xc_word <= 32'h0;
          end else if ({3'b0, lat_idx} < s_total) begin
            // lat_idx in 2..LEN+2: supply t_buf[1..LEN+1], fold previous word
            xc_word   <= t_buf[s_core][BUF_IDX_W'(lat_idx - 8'd1)];
            tx_crc    <= crc_step32(tx_crc, sent_word);
            sent_word <= t_buf[s_core][BUF_IDX_W'(lat_idx - 8'd1)];
          end else if ({3'b0, lat_idx} == s_total) begin
            // lat_idx == LEN+3: fold final word (t_buf[LEN+1]) and emit CRC
            xc_word <= {crc_step32(tx_crc, sent_word), 16'h0};
          end else begin
            // lat_idx == LEN+4 (s_total+1): CRC word latched; send complete
            xc_word           <= 32'h0;
            t_sending[s_core] <= 1'b0;
            t_cnt[s_core]     <= '0;
            rd_done           <= 1'b1;
          end
        end
      end

      // ------------------------------------------------------------
      // Core port reads (RX pop is positional and never resets: an
      // over-read keeps counting and eats the next packet's header, §6)
      // ------------------------------------------------------------
      core_ready <= 1'b0;
      if (cp_accept) begin
        cp_busy    <= 1'b1;
        core_ready <= 1'b1;
        if (!core_we) begin
          case (core_addr)
            3'd0: core_rdata_r <= {id_board, id_rank};
            3'd1: core_rdata_r <= {8'b0, link_errs, 13'b0, link_ok,
                                   ~(t_queued[core_id] | t_sending[core_id]),
                                   q_full[core_id]};
            3'd3: core_rdata_r <= q_full[core_id] ? q_buf[core_id][cp_rx_idx] : 32'h0;
            3'd6: core_rdata_r <= {31'b0, net_enable};
            default: core_rdata_r <= 32'h0;
          endcase
        end
      end else if (cp_busy && !core_req) begin
        cp_busy <= 1'b0;
      end
      if (cp_is_rx) begin
        q_rem[core_id] <= q_rem[core_id] - CNT_ONE;
        if (q_full[core_id] && (q_rem[core_id] == 1)) q_full[core_id] <= 1'b0;
      end

      // ------------------------------------------------------------
      // Core port TX push (NET_TX_DATA, offset 2) — v2 §6 contract
      // ------------------------------------------------------------
      if (cp_accept && core_we && (core_addr == 3'd2) &&
          !t_sending[core_id] && !(rd_start_now && (tx_pick == core_id))) begin
        if (!t_queued[core_id]) begin
          if (t_cnt[core_id] == '0) begin
            // word 0: latch LEN, start the count (bad LEN: push ignored)
            if (core_wdata[9:0] <= MAXP_W) begin
              t_len[core_id]    <= core_wdata[9:0];
              t_buf[core_id][0] <= core_wdata;
              t_cnt[core_id]    <= CNT_ONE;
              t_age[core_id]    <= 5'd0;
            end
          end else if (t_cnt[core_id] <= BUF_CNT_W'(BUF_LAST)) begin
            // words 1..LEN+1 (positional; payload words are opaque)
            t_buf[core_id][t_cnt[core_id][BUF_IDX_W-1:0]] <= core_wdata;
            t_cnt[core_id] <= t_cnt[core_id] + 1'b1;
            t_age[core_id] <= 5'd0;
            if (t_cnt[core_id] == BUF_CNT_W'(t_len[core_id]) + CNT_ONE) begin
              t_queued[core_id] <= 1'b1;
            end
          end
        end else if ((core_wdata[31:30] == 2'b10) &&
                     (core_wdata[9:0] <= MAXP_W)) begin
          // re-pushed word 0 while queued: restart the count (§6)
          t_queued[core_id] <= 1'b0;
          t_len[core_id]    <= core_wdata[9:0];
          t_buf[core_id][0] <= core_wdata;
          t_cnt[core_id]    <= CNT_ONE;
          t_age[core_id]    <= 5'd0;
        end
      end

      // push-quiet age (eligible for status/READ only after ARB_AGE quiet)
      for (int c = 0; c < NUM_CORES; c++) begin
        if (t_queued[c]) begin
          if (t_age[c] != 5'd31) t_age[c] <= t_age[c] + 5'd1;
        end else begin
          t_age[c] <= 5'd0;
        end
      end

      // cleanup_done_q + completion cleanup (v2 contract)
      if (quiesce_i && !core_req && !cp_busy) cleanup_done_q <= 1'b1;
      else cleanup_done_q <= 1'b0;
      if (quiesce_i && !core_req && !cp_busy) begin
        q_full <= '0;
        for (int c = 0; c < NUM_CORES; c++) begin
          q_len[c] <= '0;
          q_rem[c] <= '0;
          if (!t_queued[c] && !t_sending[c]) t_cnt[c] <= '0;
        end
      end

      // ------------------------------------------------------------
      // Host sideband: NET_CTRL (ENABLE). NET_ID slot: reads only.
      // ENABLE 0->1 clears the link-error mirror.
      // ------------------------------------------------------------
      if (host_we && host_sel) begin
        net_enable <= host_wdata[0];
        if (host_wdata[0] && !net_enable) link_errs <= 8'd0;
      end
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, host_wdata[31:1], s_mosi[31], s_miso[30:0],
                        1'b1};

endmodule

`default_nettype wire
