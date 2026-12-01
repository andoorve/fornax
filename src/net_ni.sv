// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// net_ni.sv — chip-side network interface for the off-chip switch (v3,
// NET_SWITCH_PLAN.md). The die knows no topology and no rank: this module
// is per-core counted word streams (the v2 §6 contract, unchanged) plus a
// small SPI-slave link engine. All framing, CRC, routing and counters live
// in the switch.
//
// Buffers (MAX_PAYLOAD_WORDS=6 as instantiated by chip_core):
//   4 per-core TX buffers  (MAX_PAYLOAD_WORDS+2 words: header + payload)
//   4 per-core RX queues   (MAX_PAYLOAD_WORDS+2 words: header + payload)
// No ingress FIFO, no meta queue, no deframer/framer/CRC/disposition —
// those are switch fabric state now.
//
// Link protocol (switch = SPI master, chip = slave, full duplex, 32-bit
// words MSB first, one cs_n frame per operation):
//   word 0: CMD   {30'b0, OP[1:0]}   MISO don't-care
//   word 1: bubble (switch ignores MISO; chip cannot have decoded CMD yet)
//   word 2..: op data
//   OP: 0=POLL (1 word: status), 1=READ (LEN+3 words streamed from the
//   queued TX buffer in v2 wire format — 2 header + LEN payload + CRC word
//   computed by this NI; the switch verifies it at ingress and delivery),
//   2=WRITE (LEN+3 words into the RX queues, CRC word consumed, commit on
//   count completion), 3=CFG (2 words: {link_ok, board, rank}, {errs[7:0]}).
//
// CDC: the SPI bits shift in the sclk domain; only whole words cross to
// clk via 4-phase toggle handshakes (the v2 deframer pattern, minus every
// hard part: no hunt, no gap rule, no symbol framing; toggle rate is
// sclk/32). Two clk->sclk events per word boundary: the sclk side latches
// the clk-provided output word (xc_word) at each word start and toggles
// lat_req; the clk side may then rewrite xc_word freely until the next
// boundary. Received words are handed up via wd_req at each word end.
//
// Timing hazard handled by protocol: the engine learns the op only when
// the CMD word completes (~2 clk into the next word), so it cannot fill
// xc_word for the bubble word — the switch therefore ignores MISO for
// words 0 and 1, and the engine fills the response for word 2 directly at
// CMD decode (same-cycle assignment after the lat_req handler).
//
// TX stream start races (discard/recompose vs. switch READ): the engine
// only reports and streams buffers that have been push-quiet for >= 16
// clk (t_age, the v2 debounce). A word-0 re-push resets the age; if it
// races a switch READ the engine streams all-zero words, the switch's
// MAGIC header check fails and the packet dies at the switch (software
// SEQ/ACK retransmits). Rare, safe, and never commits on the chip.
//
// RX commit safety: words are written into masked cores' queues as they
// arrive, but visibility is gated by q_full, which is set only when the
// 2+LEN count completes. An aborted frame (cs_n deassert) leaves garbage
// below q_full that the next delivery overwrites — never read, §6.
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
//   0x00 NET_ID    R   {board[15:0], rank[15:0]} (link-written; 0 = unset)
//   0x04 NET_STATUS R  {errs[23:16], 13'b0, link_ok, tx_free, rx_avail}
//   0x08 NET_TX_DATA W (per-core push)
//   0x0C NET_RX_DATA R (per-core pop)
//   0x18 NET_CTRL  R   {31'b0, enable} (host writes via mailbox sideband)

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

  localparam [9:0]           MAXP_W  = 10'(MAX_PAYLOAD_WORDS);
  localparam [BUF_IDX_W-1:0] BUF_LAST = BUF_IDX_W'(BUF_WORDS - 1);
  localparam [BUF_CNT_W-1:0] CNT_ONE  = {{(BUF_CNT_W-1){1'b0}}, 1'b1};
  localparam [4:0]           ARB_AGE_W = 5'(LOC_ARB_AGE);

  localparam [1:0] OP_POLL = 2'd0, OP_READ = 2'd1, OP_WRITE = 2'd2, OP_CFG = 2'd3;

  // ------------------------------------------------------------------
  // sclk domain: full-duplex word pump with a gray-coded word counter.
  // Every handshake carries the word index it refers to (gray code: the
  // counter moves by 1 per ~32 sclk, so multi-bit sampling races are
  // impossible in practice), which makes the clk-side handlers keyed by
  // index and immune to toggle-ordering races at word boundaries.
  // ------------------------------------------------------------------
  logic [5:0]  s_pos;       // shifts within the current word (0..31)
  logic [31:0] s_mosi;      // received shift register
  logic [31:0] s_miso;      // output shift register
  logic [31:0] s_rx_word;   // completed received word (stable during handoff)
  logic        s_started;   // frame active in the shift sense
  logic        s_latch_next;// next posedge latches xc_word (word start)
  logic [7:0]  s_wcnt;      // completed words since frame start
  logic [7:0]  s_wd_gray;   // gray(word just completed)
  logic [7:0]  s_lat_gray;  // gray(word whose output was just latched)
  logic        s_wd_req;    // toggle: received word available
  logic        s_lat_req;   // toggle: miso_shift latched; xc_word free

  // clk -> sclk output word (asynchronous read; sclk latches at word start)
  logic [31:0] xc_word;

  wire s_active = !spi_s_cs_n;

  function [7:0] gray8(input [7:0] b);
    gray8 = b ^ (b >> 1);
  endfunction

  // Word alignment: word k's output bit31 launches at the same posedge
  // where MOSI bit31 of word k is sampled (the frame-start or word-end
  // edge), and word k's last output bit launches at word k's word-end
  // edge. Output and input grids are therefore identical, and the
  // receiver samples each launched bit exactly one half period later.
  always_ff @(posedge spi_s_sclk or negedge rst_n) begin
    if (!rst_n) begin
      s_pos      <= 6'd0;
      s_mosi     <= 32'd0;
      s_miso     <= 32'd0;
      s_rx_word  <= 32'd0;
      s_started  <= 1'b0;
      s_latch_next <= 1'b0;
      s_wcnt     <= 8'd0;
      s_wd_gray  <= 8'h00;
      s_lat_gray <= 8'h00;
      s_wd_req   <= 1'b0;
      s_lat_req  <= 1'b0;
    end else begin
      if (s_active) begin
        s_mosi <= {s_mosi[30:0], spi_s_mosi};
        if (!s_started) begin
          // frame start: word0's output (don't-care to the switch)
          s_miso     <= xc_word;
          s_started  <= 1'b1;
          s_pos      <= 6'd0;
          s_lat_gray <= gray8(s_wcnt);   // word 0 latched
          s_lat_req  <= ~s_lat_req;
        end else if (s_latch_next) begin
          // word start: latch the clk-provided output word for this slot
          s_miso       <= xc_word;
          s_latch_next <= 1'b0;
          s_pos        <= 6'd0;
          s_lat_gray   <= gray8(s_wcnt); // index of the latched word
          s_lat_req    <= ~s_lat_req;
        end else if (s_pos == 6'd30) begin
          // word end: last output bit (bit0) launches; the received word
          // is complete and hands off to the clk domain
          s_miso       <= {s_miso[30:0], 1'b0};
          s_rx_word    <= {s_mosi[30:0], spi_s_mosi};
          s_wd_gray    <= gray8(s_wcnt); // index of the completed word
          s_wd_req     <= ~s_wd_req;
          s_wcnt       <= s_wcnt + 8'd1;
          s_latch_next <= 1'b1;
          s_pos        <= 6'd0;
        end else begin
          s_miso <= {s_miso[30:0], 1'b0};
          s_pos  <= s_pos + 6'd1;
        end
      end else begin
        s_started    <= 1'b0;
        s_latch_next <= 1'b0;
        s_pos        <= 6'd0;
        s_wcnt       <= 8'd0;
      end
    end
  end

  assign spi_s_miso    = s_miso[31];
  assign spi_s_miso_oe = s_active;

  // ------------------------------------------------------------------
  // clk domain state
  // ------------------------------------------------------------------
  // Per-core RX queues
  logic [31:0] q_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [BUF_CNT_W-1:0] q_len [0:NUM_CORES-1];
  logic [BUF_CNT_W-1:0] q_rem [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] q_full;

  // Per-core TX buffers
  logic [31:0] t_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [9:0]  t_len [0:NUM_CORES-1];
  logic [BUF_CNT_W-1:0] t_cnt [0:NUM_CORES-1];
  logic [4:0]  t_age [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] t_queued, t_sending;

  // Identity / status (link-written)
  logic [15:0] id_rank, id_board;
  logic        link_ok;
  logic [7:0]  link_errs;
  logic        net_enable;

  assign cfg_rdata  = {id_board, id_rank};
  assign ctrl_rdata = {31'b0, net_enable};

  // Toggle + index synchronizers (index travels gray-coded)
  logic [1:0] wd_sync, lat_sync;
  logic       wd_last, lat_last;
  wire        wd_evt  = (wd_sync[1]  != wd_last);
  wire        lat_evt = (lat_sync[1] != lat_last);
  logic [7:0] wd_gray_s1, wd_gray_s2, lat_gray_s1, lat_gray_s2;
  // binary indices of the CURRENT events (wires: handlers must see this
  // event's index, not the previous one's registered value)
  wire [7:0] wd_idx  = ungray8(wd_gray_s2);
  wire [7:0] lat_idx = ungray8(lat_gray_s2);
  logic [1:0] cs_sync;
  logic       cs_last;
  wire        fr_start = cs_last  && !cs_sync[1];   // falling edge
  wire        fr_end   = !cs_last &&  cs_sync[1];   // rising edge

  function [7:0] ungray8(input [7:0] g);
    reg [7:0] b;
    integer i;
    begin
      b[7] = g[7];
      for (i = 6; i >= 0; i = i - 1) b[i] = b[i+1] ^ g[i];
      ungray8 = b;
    end
  endfunction

  // Engine frame state
  logic        op_active;
  logic [1:0]  op;
  logic [10:0] dcnt;          // data-word cursor within the op (word 2 = 0)

  // WRITE packet assembly
  logic [9:0]  w_len;
  logic [3:0]  w_msk;

  // READ stream state
  logic [1:0]  s_core;         // core being drained (valid when t_sending)
  logic        s_null;         // no eligible core: stream zeros (MAGIC fail)
  logic [15:0] tx_crc;         // CRC-16/CCITT-FALSE over stream words 0..LEN+1
  logic [31:0] sent_word;      // last produced stream word (for CRC chain)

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

  wire [31:0] rx_word = s_rx_word;

  // Round-robin pick among queued, quiet cores (status + READ agree on this)
  logic [1:0] rr_ptr;
  logic [1:0] tx_pick;
  logic       tx_pick_v;
  logic [NUM_CORES-1:0] tx_elig;
  generate
    for (genvar gi = 0; gi < NUM_CORES; gi++) begin : g_elig
      assign tx_elig[gi] = t_queued[gi] && (t_age[gi] >= ARB_AGE_W);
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

  wire [10:0] s_total = 11'd3 + 11'(t_len[s_core]);   // words in the stream (v2 format: LEN+3, CRC last)
  wire [10:0] w_dcnt  = 11'(wd_idx) - 11'd2;   // data-word index (word 2 = 0)

  // Core port
  logic        cp_busy;
  logic        cleanup_done_q;
  logic [31:0] core_rdata_r;
  assign core_rdata = core_rdata_r;

  wire cp_accept = core_req && !cp_busy;
  wire cp_is_rx  = cp_accept && !core_we && (core_addr == 3'd3);
  wire [BUF_IDX_W-1:0] cp_rx_idx = BUF_IDX_W'(q_len[core_id] - q_rem[core_id]);

  // quiescent: v2 contract + no frame in flight
  assign quiescent_o = quiesce_i && cleanup_done_q && !core_req && !cp_busy &&
                       !(|t_queued) && !(|t_sending) && !op_active;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wd_sync <= 2'b00;   wd_last <= 1'b0;
      lat_sync <= 2'b00;  lat_last <= 1'b0;
      wd_gray_s1 <= 8'h00; wd_gray_s2 <= 8'h00;
      lat_gray_s1 <= 8'h00; lat_gray_s2 <= 8'h00;
      cs_sync <= 2'b11;   cs_last <= 1'b1;
      xc_word <= 32'd0;
      op_active <= 1'b0;  op <= 2'd0;
      w_len <= 10'd0;     w_msk <= 4'h0;
      s_core <= 2'd0;     s_null <= 1'b0;
      tx_crc <= 16'hFFFF; sent_word <= 32'd0;
      rr_ptr <= 2'd0;
      id_rank <= 16'h0;   id_board <= 16'h0;
      link_ok <= 1'b0;    link_errs <= 8'd0;  net_enable <= 1'b0;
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
      // Frame edges (slow signals, 2FF-synced)
      // ------------------------------------------------------------
      cs_sync <= {cs_sync[0], spi_s_cs_n};
      cs_last <= cs_sync[1];
      // frame abort / normal end: retire the stream, reset cursors
      if (fr_end || (fr_start && op_active)) begin
        // fr_start while active = premature frame end (cs glitch); treat as
        // abort. Normal end is fr_end. Either way: no new commit happens
        // (WRITE commits only at count completion, checked at wd_evt).
        if (op == OP_READ && op_active) begin
          // buffer not fully sent: clear sending state; core will re-push
          t_sending[s_core] <= 1'b0;
          t_cnt[s_core]     <= '0;
        end
        // belt-and-braces: a WRITE whose last word raced the cs_n rise
        // still commits here (the wd_evt commit path is idempotent: same
        // q_full/q_len values, q_rem sync guarded by ==0 in both)
        if (op == OP_WRITE && op_active && (dcnt == 11'(w_len) + 11'd1) &&
            (|w_msk) && net_enable && !quiesce_i) begin
          for (int c = 0; c < NUM_CORES; c++) begin
            if (w_msk[c]) begin
              q_full[c] <= 1'b1;
              q_len[c]  <= BUF_CNT_W'(11'(w_len) + 11'd2);
              if (q_rem[c] == '0)
                q_rem[c] <= BUF_CNT_W'(11'(w_len) + 11'd2);
            end
          end
        end
        op_active <= 1'b0;
        dcnt      <= 11'd0;
        xc_word   <= 32'd0;
      end

      // ------------------------------------------------------------
      // wd_req: a word arrived from the switch
      // ------------------------------------------------------------
      wd_sync <= {wd_sync[0], s_wd_req};
      wd_gray_s1 <= s_wd_gray;
      wd_gray_s2 <= wd_gray_s1;
      if (wd_evt) begin
        wd_last <= wd_sync[1];
        if (!op_active) begin
          // CMD word: decode and produce the word-2 response immediately
          // (this assignment is sequenced after the lat_evt handler below,
          // so it wins for the same cycle)
          op_active <= 1'b1;
          op        <= rx_word[1:0];
          case (rx_word[1:0])
            OP_POLL: begin
              xc_word <= status_word;
            end
            OP_READ: begin
              if (tx_pick_v) begin
                s_core     <= tx_pick;
                s_null     <= 1'b0;
                t_queued[tx_pick]  <= 1'b0;
                t_sending[tx_pick] <= 1'b1;
                rr_ptr     <= tx_pick + 2'd1;
                tx_crc     <= 16'hFFFF;
                // stream word 0 (NI forces MAGIC, §3 of NET_RING.md)
                xc_word    <= {2'b10, t_buf[tx_pick][0][29:0]};
                sent_word  <= {2'b10, t_buf[tx_pick][0][29:0]};
              end else begin
                s_null     <= 1'b1;
                xc_word    <= 32'h0;   // switch MAGIC-check fails, packet dies
              end
            end
            OP_WRITE: begin
              xc_word <= 32'h0;
            end
            OP_CFG: begin
              xc_word <= 32'h0;
            end
            default: xc_word <= 32'h0;
          endcase
        end else if (wd_idx < 8'd2) begin
          // word 0 re-decode guard / word 1 bubble: the op's response for
          // word 2 was loaded at CMD decode; nothing to process here
        end else begin
          // data words (frame words 2..; data index = wd_idx - 2)
          dcnt <= w_dcnt;
          case (op)
            OP_POLL: xc_word <= 32'h0;
            OP_READ: xc_word <= 32'h0;   // MOSI don't-care during READ
            OP_WRITE: begin
              xc_word <= 32'h0;
              if (w_dcnt == 11'd0) begin
                // header word 0: latch LEN + core mask; store it at index 0
                // (mask for THIS word comes from the wire: w_msk is stale)
                w_len <= rx_word[9:0];
                w_msk <= rx_word[13:10];
                for (int c = 0; c < NUM_CORES; c++) begin
                  if (rx_word[10 + c] && !quiesce_i) begin
                    q_buf[c][0] <= rx_word;
                  end
                end
              end else if (w_dcnt <= 11'(w_len) + 11'd1) begin
                // words 1..LEN+1 -> q_buf indices 1..LEN+1. The final word
                // (w_dcnt == LEN+2) is the CRC: consumed, not stored.
                // Visibility is gated by q_full (set only at commit); an
                // aborted frame leaves never-read garbage (§ commit safety).
                for (int c = 0; c < NUM_CORES; c++) begin
                  if (w_msk[c] && !quiesce_i) begin
                    q_buf[c][BUF_IDX_W'(w_dcnt)] <= rx_word;
                  end
                end
                if (w_dcnt == 11'(w_len) + 11'd1) begin
                  // count complete: commit (2+LEN words received)
                  for (int c = 0; c < NUM_CORES; c++) begin
                    if (w_msk[c] && net_enable && !quiesce_i) begin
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
      // lat_req: sclk latched xc_word for this slot; the next slot's
      // content may be loaded now. For READ streams this advances the
      // stream; everything else holds zeros.
      // ------------------------------------------------------------
      lat_sync <= {lat_sync[0], s_lat_req};
      lat_gray_s1 <= s_lat_gray;
      lat_gray_s2 <= lat_gray_s1;
      if (lat_evt) begin
        lat_last <= lat_sync[1];
        // lat_idx = index of the word the sclk side just latched. Words 0
        // (CMD echo) and 1 (bubble) need nothing; for word k >= 2 the clk
        // side must supply word k+1 = stream word (k-1).
        if (op_active && op == OP_READ && (lat_idx >= 8'd2)) begin
          if (!s_null && ({3'b0, lat_idx} < s_total + 11'd2)) begin
            // prepare stream word (lat_idx-1): data for lat_idx <= s_total-1,
            // the CRC word for lat_idx == s_total+1. The CRC accumulates over
            // the previously sent word (v2 §3: words 0..LEN+1, MSB pair first).
            if (lat_idx == 8'd2) begin
              xc_word <= t_buf[s_core][1];
              tx_crc    <= crc_step32(tx_crc, sent_word);
              sent_word <= t_buf[s_core][1];
            end else if (lat_idx <= 8'(s_total) - 8'd1) begin
              xc_word <= t_buf[s_core][BUF_IDX_W'(lat_idx - 8'd1)];
              tx_crc    <= crc_step32(tx_crc, sent_word);
              sent_word <= t_buf[s_core][BUF_IDX_W'(lat_idx - 8'd1)];
            end else begin
              xc_word <= {tx_crc, 16'h0};
            end
          end else begin
            xc_word <= 32'h0;
          end
          if ({3'b0, lat_idx} == s_total + 11'd1) begin
            // last stream word latched: send complete
            t_sending[s_core] <= 1'b0;
            t_cnt[s_core]     <= '0;
            op_active         <= 1'b0;   // fr_end cleanup becomes a no-op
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
          !t_sending[core_id]) begin
        if (!t_queued[core_id]) begin
          if (t_cnt[core_id] == '0) begin
            // word 0: latch LEN, start the count (bad LEN: push ignored,
            // count restarts at 0)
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
          // pushes beyond 2+LEN: ignored (queued by then)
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
