// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// net_ring.sv — chip-to-chip unidirectional store-and-forward ring network
// interface (NET_RING.md v2).
//
// Clocking: everything runs in the link (2x `clk`) domain except the RX
// deframer, which runs in the `net_rx_strb` domain and hands completed words
// to `clk` through a toggle handshake (the only CDC block; no async FIFO).
// The core register port is consumed here in the `clk` domain; chip_core
// bridges it to clk_cpu with the same 1:2 handshake pattern used for the
// SDRAM port.
//
// Reset: chip reset (rst_n), NOT the core-domain reset — HALT on one chip
// must not break the ring.
//
// CRC: CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection) over
// wire words 0..LEN+1, computed 2 bits per symbol, MSB pair first.
//
// TX access contract (§6): push header word 0 (LEN latched from bits [9:0]),
// then 1+LEN more words (the SRC placeholder + LEN payload) — exactly 2+LEN
// pushes; the count completing queues the buffer. Pushes beyond 2+LEN are
// ignored. Word 0 is recognized positionally (count 0), or — once the buffer
// is queued — by the MAGIC marker (bits [31:30] == 2'b10), which restarts the
// count (discard + recompose). A mid-composition restart cannot be
// distinguished from a payload word without content-sniffing (arbitrary
// payload words may carry 2'b10 in bits [31:30]), so software discards a
// half-composed packet by completing the count with filler words and
// re-pushing word 0. The arbiter debounces local sends by 16 clk so an
// immediate re-push reliably wins the race.
//
// RX access contract (§6): with RX_AVAIL set, exactly 2+LEN reads free the
// slot. The read counter is persistent: a core that stops mid-pop leaves
// the slot occupied (next packet -> RX_DROPS), and over-reads keep counting
// past the slot, so the next packet's header is eaten (software bug, §6);
// the counter self-heals after it wraps. Correct software (which only reads
// while RX_AVAIL) always sees a freshly aligned packet.
//
// Buffers (all sized by MAX_PAYLOAD_WORDS, default 30):
//   4 per-core TX buffers  (MAX_PAYLOAD_WORDS+2 words: header + payload)
//   1 ingress FIFO         (MAX_PAYLOAD_WORDS+5 words: max packet + slack)
//   4 per-core RX queues   (MAX_PAYLOAD_WORDS+2 words: header + payload,
//                           CRC stripped)

`default_nettype none

module net_ring #(
    parameter integer MAX_PAYLOAD_WORDS = 30  // RTL parameter; wire cap 1023 (LEN is 10 bits)
) (
    input  wire        clk,
    input  wire        rst_n,

    // Link pins
    input  wire [1:0]  net_rx_data,  // 2-bit symbol, sampled on net_rx_strb rising
    input  wire        net_rx_strb,
    output wire [1:0]  net_tx_data,  // 2-bit symbol, launched on clk rising
    output wire        net_tx_strb,  // ~clk; receiver samples on its rising edge

    // Core MMIO port (clk domain; request held until the 1-clk ready pulse)
    input  wire        core_req,
    input  wire [1:0]  core_id,
    input  wire        core_we,
    input  wire [2:0]  core_addr,    // word offset 0..6 (NET_CFG..NET_CTRL)
    input  wire [31:0] core_wdata,
    output logic [31:0] core_rdata,
    output logic        core_ready,

    // Completion cleanup; forwarding continues while local state is discarded.
    input  wire         quiesce_i,
    output wire         quiescent_o,

    // Host port (mailbox sideband, clk domain)
    input  wire        host_we,      // 1-clk pulse
    input  wire        host_sel,     // 0 = NET_CFG, 1 = NET_CTRL
    input  wire [31:0] host_wdata,
    output wire [31:0] cfg_rdata,    // {N[15:0], RANK[15:0]}
    output wire [31:0] ctrl_rdata    // {31'h0, ENABLE}
);

  // ------------------------------------------------------------------
  // Sizing
  // ------------------------------------------------------------------
  localparam int NUM_CORES = 4;
  localparam int BUF_WORDS = MAX_PAYLOAD_WORDS + 2;          // header + payload
  localparam int BUF_IDX_W = $clog2(BUF_WORDS);
  localparam int BUF_CNT_W = $clog2(BUF_WORDS + 1);
  localparam int ING_DEPTH = MAX_PAYLOAD_WORDS + 5;          // one max packet + slack
  localparam int ING_IDX_W = $clog2(ING_DEPTH);
  localparam int ING_CNT_W = $clog2(ING_DEPTH + 1);
  localparam int MQ_DEPTH  = 4;                              // packet meta queue
  // Local-send arbitration debounce: a re-pushed word 0 (buffer discard,
  // §6) must land before the arbiter picks the buffer. Core-port pushes
  // take >= 4 clk, so 16 clk guarantees the restart wins the race.
  localparam int LOC_ARB_AGE = 16;

  localparam [9:0]        MAXP_W     = 10'(MAX_PAYLOAD_WORDS);  // LEN wire cap
  localparam [BUF_IDX_W-1:0] BUF_LAST = BUF_IDX_W'(BUF_WORDS - 1);
  localparam [ING_IDX_W-1:0] ING_LAST    = ING_IDX_W'(ING_DEPTH - 1);
  localparam [ING_IDX_W-1:0] ING_IDX_ONE = {{(ING_IDX_W-1){1'b0}}, 1'b1};
  localparam [ING_CNT_W-1:0] ING_DEPTH_W = ING_CNT_W'(ING_DEPTH);
  localparam [ING_CNT_W-1:0] ING_CNT_ONE = {{(ING_CNT_W-1){1'b0}}, 1'b1};
  localparam [2:0]        MQ_DEPTH_W  = 3'(MQ_DEPTH);
  localparam [4:0]        ARB_AGE_W   = 5'(LOC_ARB_AGE);
  localparam [BUF_CNT_W-1:0] CNT_ONE  = {{(BUF_CNT_W-1){1'b0}}, 1'b1};

  // ------------------------------------------------------------------
  // Configuration + status counters
  // ------------------------------------------------------------------
  logic [15:0] cfg_rank, cfg_n;
  logic        net_enable;
  logic [7:0]  cnt_drops, cnt_crc, cnt_undeliv;
  logic        ring_ok;

  assign cfg_rdata  = {cfg_n, cfg_rank};
  assign ctrl_rdata = {31'b0, net_enable};

  // CRC-error events cross from the deframer as a toggle (errors are always
  // >= 8 symbols = 16 clk apart, so every toggle transition is one event)
  logic [1:0] ce_sync;
  logic       ce_last;
  wire        ce_evt = (ce_sync[1] != ce_last);

  // ------------------------------------------------------------------
  // Deframer (net_rx_strb domain)
  // ------------------------------------------------------------------
  localparam [1:0] DF_HUNT = 2'd0, DF_PKT = 2'd1;

  logic [1:0]  df_state;
  logic [3:0]  df_zeros;   // consecutive 00 symbols in hunt (armed at 8)
  logic [3:0]  df_sym;     // 0..15 within word
  logic [29:0] df_acc;     // symbol shift register (MSB pair first)
  logic [9:0]  df_len;
  logic [15:0] df_idx;     // index of the word currently being received
  logic [15:0] df_crc;
  logic [31:0] df_hold;    // word awaiting publication (header safety delay)
  logic        df_lost;    // handoff overwrite since packet start
  logic        df_err_tg;  // CRC/header error event toggle

  // Word handoff holding register + 4-phase toggle handshake to clk
  logic [31:0] df_word;
  logic        df_sop, df_eop, df_ok;
  logic        df_req;
  logic [1:0]  df_ack_sync;
  logic        cdc_ack;   // clk-domain ack toggle (4-phase handshake)

  wire [1:0]  df_sym_in = net_rx_data;
  wire [31:0] df_w      = {df_acc[29:0], df_sym_in};  // word just completed
  wire [15:0] df_len16  = {6'd0, df_len};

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

  always_ff @(posedge net_rx_strb or negedge rst_n) begin
    if (!rst_n) begin
      df_state    <= DF_HUNT;
      df_zeros    <= 4'd0;
      df_sym      <= 4'd0;
      df_acc      <= 30'd0;
      df_len      <= 10'd0;
      df_idx      <= 16'd0;
      df_crc      <= 16'hFFFF;
      df_hold     <= 32'd0;
      df_lost     <= 1'b0;
      df_err_tg   <= 1'b0;
      df_word     <= 32'd0;
      df_sop      <= 1'b0;
      df_eop      <= 1'b0;
      df_ok       <= 1'b0;
      df_req      <= 1'b0;
      df_ack_sync <= 2'b00;
    end else begin
      df_ack_sync <= {df_ack_sync[0], cdc_ack};
      case (df_state)
        DF_HUNT: begin
          if (df_sym_in == 2'b00) begin
            if (!df_zeros[3]) df_zeros <= df_zeros + 4'd1;  // saturate at 8
          end else if (df_zeros == 4'd8) begin
            // packet start: first non-zero symbol after >= 8 idle symbols
            df_state <= DF_PKT;
            df_acc   <= {28'd0, df_sym_in};
            df_sym   <= 4'd1;
            df_idx   <= 16'd0;
            df_crc   <= crc_step2(16'hFFFF, df_sym_in);
            df_lost  <= 1'b0;
          end else begin
            df_zeros <= 4'd0;
          end
        end
        DF_PKT: begin
          df_acc <= {df_acc[27:0], df_sym_in};
          // CRC over words 0..LEN+1 (the LEN+2 word carries the CRC itself)
          if (df_idx <= df_len16 + 16'd1) df_crc <= crc_step2(df_crc, df_sym_in);
          if (df_sym == 4'd15) begin
            df_sym <= 4'd0;
            df_idx <= df_idx + 16'd1;
            if (df_idx == 16'd0) begin
              // header word 0: MAGIC + LEN check; held (not published) until
              // word 1 passes, so a failed header never reaches the FIFO
              if (df_w[31:30] == 2'b10 && df_w[9:0] <= MAXP_W) begin
                df_len  <= df_w[9:0];
                df_hold <= df_w;
              end else begin
                df_state  <= DF_HUNT;
                df_zeros  <= 4'd0;
                df_err_tg <= ~df_err_tg;
              end
            end else if (df_idx == 16'd1) begin
              // header word 1: RSVD check; release held word 0 (sop)
              if (df_w[13:0] == 14'h0) begin
                if (df_ack_sync[1] != df_req) df_lost <= 1'b1;
                df_word <= df_hold;
                df_sop  <= 1'b1;
                df_eop  <= 1'b0;
                df_ok   <= 1'b1;
                df_req  <= ~df_req;
                df_hold <= df_w;
              end else begin
                df_state  <= DF_HUNT;
                df_zeros  <= 4'd0;
                df_err_tg <= ~df_err_tg;
              end
            end else if (df_idx == df_len16 + 16'd2) begin
              // CRC word: publish held last data word carrying eop + verdict
              df_word <= df_hold;
              df_sop  <= 1'b0;
              df_eop  <= 1'b1;
              df_ok   <= (df_w[31:16] == df_crc) && !df_lost &&
                         (df_ack_sync[1] == df_req);
              if (df_w[31:16] != df_crc) df_err_tg <= ~df_err_tg;
              df_req  <= ~df_req;
              df_state <= DF_HUNT;
              df_zeros <= 4'd0;
            end else begin
              // data word: publish previous held word, hold current
              if (df_ack_sync[1] != df_req) df_lost <= 1'b1;
              df_word <= df_hold;
              df_sop  <= 1'b0;
              df_eop  <= 1'b0;
              df_ok   <= 1'b1;
              df_req  <= ~df_req;
              df_hold <= df_w;
            end
          end else begin
            df_sym <= df_sym + 4'd1;
          end
        end
        default: df_state <= DF_HUNT;
      endcase
    end
  end

  // ------------------------------------------------------------------
  // clk-domain engine: CDC capture, ingress FIFO, disposition, meta
  // queue, drain, TX serializer, RX queues, TX buffers, core + host
  // ports. One always_ff so every shared signal has exactly one writer.
  // ------------------------------------------------------------------
  logic [1:0] t_sync;
  logic       t_last;
  wire        t_evt = (t_sync[1] != t_last);   // a deframer word arrived

  // Ingress FIFO (data words only; framing lives in the meta queue)
  logic [31:0] fifo_mem [0:ING_DEPTH-1];
  logic [ING_IDX_W-1:0] fifo_wp, fifo_rp;
  logic [ING_CNT_W-1:0] fifo_cnt;
  wire         fifo_full  = (fifo_cnt == ING_DEPTH_W);
  wire         fifo_empty = (fifo_cnt == '0);
  wire [31:0]  fifo_rdata = fifo_mem[fifo_rp];

  // Packet being assembled (from pushes)
  logic        p_in, p_lost;
  logic [9:0]  p_len;
  logic [15:0] p_dst, p_src;
  logic [3:0]  p_msk;
  logic [10:0] p_pushed;

  // Packet meta queue
  logic        mq_fwd   [0:MQ_DEPTH-1];
  logic [3:0]  mq_alloc [0:MQ_DEPTH-1];
  logic [10:0] mq_nw    [0:MQ_DEPTH-1];
  logic [1:0]  mq_rp;
  logic [2:0]  mq_cnt;
  wire         head_v     = (mq_cnt != 3'd0);
  wire         head_fwd   = mq_fwd[mq_rp];
  wire [3:0]   head_alloc = mq_alloc[mq_rp];
  wire [10:0]  head_nw    = mq_nw[mq_rp];

  // Per-core RX queues
  logic [31:0] q_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [BUF_CNT_W-1:0] q_len [0:NUM_CORES-1];   // readable words in packet
  logic [BUF_CNT_W-1:0] q_rem [0:NUM_CORES-1];   // words left; read ptr = len-rem
  logic [NUM_CORES-1:0] q_full;

  // Per-core TX buffers
  logic [31:0] t_buf [0:NUM_CORES-1][0:BUF_WORDS-1];
  logic [9:0]  t_len [0:NUM_CORES-1];
  logic [BUF_CNT_W-1:0] t_cnt [0:NUM_CORES-1];   // pushes so far
  logic [4:0]  t_age [0:NUM_CORES-1];           // cycles since queued
  logic [NUM_CORES-1:0] t_queued, t_sending;

  // Drain FSM (consumes FIFO for deliver/consume/disabled dispositions)
  logic        drain_on;
  logic [10:0] drain_i;
  logic [9:0]  drain_len;
  logic [3:0]  drain_alloc;

  // TX serializer
  localparam [1:0] TX_IDLE = 2'd0, TX_SEND = 2'd1, TX_GAP = 2'd2;
  logic [1:0]  tx_state;
  logic        tx_fwd;
  logic [1:0]  tx_lcore;
  logic [3:0]  tx_sym;
  logic [10:0] tx_widx;
  logic [9:0]  tx_len;
  logic [31:0] tx_shr, tx_word;
  logic [15:0] tx_crc;
  logic [3:0]  tx_alloc;
  logic [4:0]  tx_gap;

  logic [1:0]  rr_ptr;

  // Core port
  logic        cp_busy;
  logic        cleanup_done_q;
  logic [31:0] core_rdata_r;
  assign core_rdata = core_rdata_r;
  // cleanup_done_q certifies that a full cleanup pass ran with the core port
  // idle: q_full and half-filled t_cnt were then cleared and cannot repopulate
  // without a core request, so only queued/sending TX gate completion.
  assign quiescent_o = quiesce_i && cleanup_done_q && !core_req && !cp_busy &&
                       !(|t_queued) && !(|t_sending);

  // ------------------------------------------------------------------
  // Disposition (combinational, evaluated at the eop push; first match
  // wins per §3: disabled / dst==rank / src==rank / bcast / forward)
  // ------------------------------------------------------------------
  wire ev_sop    = t_evt && df_sop;
  wire ev_push   = t_evt && (df_sop || p_in);            // candidate FIFO push
  wire ev_full   = ev_push && fifo_full;                 // spec-timing impossible
  wire ev_push_i = ev_push && !fifo_full;
  wire ev_eop    = t_evt && df_eop && p_in;
  wire ev_good   = ev_eop && df_ok && !p_lost && net_enable;

  wire [15:0] d_dst = p_dst;
  wire [3:0]  d_msk = p_msk;
  wire [15:0] d_src = p_src;

  genvar gc;
  logic [NUM_CORES-1:0] a_deliv;
  generate
    for (gc = 0; gc < NUM_CORES; gc++) begin : g_deliv
      assign a_deliv[gc] = d_msk[gc] && !q_full[gc] && !quiesce_i;
    end
  endgenerate

  wire        r1 = ev_good && (d_dst == cfg_rank);                         // deliver, consume
  wire        r2 = ev_good && (d_dst != cfg_rank) && (d_src == cfg_rank);  // lap death
  wire        r3 = ev_good && (d_dst != cfg_rank) && (d_src != cfg_rank) &&
                   (d_dst == 16'hFFFF);                                   // bcast: deliver + fwd
  wire        r4 = ev_good && (d_dst != cfg_rank) && (d_src != cfg_rank) &&
                   (d_dst != 16'hFFFF);                                   // forward
  wire        dsp_fwd   = r3 || r4;
  wire [3:0]  dsp_alloc = (r1 || r3) ? a_deliv : 4'h0;
  // Completion cleanup discards arrivals without counting RX_DROPS (§3:
  // only queue-full drops count).
  wire [3:0]  drop_core = quiesce_i ? 4'h0 :
                          (r1 || r3) ? (d_msk & ~a_deliv) : 4'h0;
  wire [10:0] dsp_nw    = ev_good ? ({1'b0, p_len} + 11'd2) : (p_pushed + 11'd1);
  wire        undeliv_evt = r2 && (d_dst != 16'hFFFF);
  // A meta-queue overflow is impossible under the gap rule (§2); if it ever
  // happened, the packet's FIFO entries would misframe the next packet and
  // die at the next CRC check (self-healing), so no entry is enqueued.
  wire        mq_enq    = ev_eop && (mq_cnt != MQ_DEPTH_W);
  wire [1:0]  mq_wp_now = mq_rp + mq_cnt[1:0];

  wire [2:0] n_drop = {2'b00, drop_core[0]} + {2'b00, drop_core[1]} +
                      {2'b00, drop_core[2]} + {2'b00, drop_core[3]};

  // Drain start: head meta is a DRAIN and the serializer is not using the FIFO
  wire drain_go  = head_v && !head_fwd && !((tx_state == TX_SEND) && tx_fwd);
  wire drain_pop = drain_on && (drain_i == head_nw - 11'd1);
  wire drain_rd  = drain_on && (drain_i < head_nw);

  // Local-send arbitration (round-robin, debounced)
  logic [1:0] tx_pick;
  logic       tx_pick_v;
  always_comb begin
    tx_pick_v = 1'b0;
    tx_pick   = rr_ptr;
    for (int i = 0; i < NUM_CORES; i++) begin
      logic [1:0] c;
      c = 2'(32'(rr_ptr + 32'(i)) % 32'(NUM_CORES));
      if (!tx_pick_v && t_queued[c] && (t_age[c] >= ARB_AGE_W)) begin
        tx_pick_v = 1'b1;
        tx_pick   = 2'(c);
      end
    end
  end

  wire ser_start_fwd = (tx_state == TX_IDLE) && head_v && head_fwd;
  wire ser_start_loc = (tx_state == TX_IDLE) && !ser_start_fwd && net_enable &&
                       fifo_empty && !p_in && tx_pick_v;
  wire ser_rd = ser_start_fwd ||
                ((tx_state == TX_SEND) && tx_fwd && (tx_sym == 4'd15) &&
                 (tx_widx <= {1'b0, tx_len}));
  wire [15:0] crc_next  = crc_step2(tx_crc, tx_shr[31:30]);
  wire [10:0] tx_len16  = {1'b0, tx_len};

  // Core port
  wire cp_accept = core_req && !cp_busy;
  wire cp_is_rx  = cp_accept && !core_we && (core_addr == 3'd3);
  wire [BUF_IDX_W-1:0] cp_rx_idx = BUF_IDX_W'(q_len[core_id] - q_rem[core_id]);

  wire [BUF_CNT_W-1:0] cp_tcnt = t_cnt[core_id];

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      t_sync <= 2'b00;      t_last <= 1'b0;      cdc_ack <= 1'b0;
      ce_sync <= 2'b00;     ce_last <= 1'b0;
      cfg_rank <= 16'hFFFF; cfg_n <= 16'd0;      net_enable <= 1'b0;
      cnt_drops <= 8'd0;    cnt_crc <= 8'd0;     cnt_undeliv <= 8'd0;
      ring_ok <= 1'b0;
      fifo_wp <= '0;        fifo_rp <= '0;       fifo_cnt <= '0;
      p_in <= 1'b0;         p_lost <= 1'b0;      p_len <= 10'd0;
      p_dst <= 16'd0;       p_src <= 16'd0;      p_msk <= 4'h0;
      p_pushed <= 11'd0;
      mq_rp <= 2'd0;        mq_cnt <= 3'd0;
      for (int i = 0; i < MQ_DEPTH; i++) begin
        mq_fwd[i] <= 1'b0;  mq_alloc[i] <= 4'h0; mq_nw[i] <= 11'd0;
      end
      q_full <= '0;
      for (int c = 0; c < NUM_CORES; c++) begin
        q_len[c] <= '0;     q_rem[c] <= '0;
        t_len[c] <= 10'd0;  t_cnt[c] <= '0;      t_age[c] <= 5'd0;
        t_queued[c] <= 1'b0; t_sending[c] <= 1'b0;
      end
      drain_on <= 1'b0;     drain_i <= 11'd0;
      drain_len <= 10'd0;   drain_alloc <= 4'h0;
      tx_state <= TX_IDLE;  tx_fwd <= 1'b0;      tx_lcore <= 2'd0;
      tx_sym <= 4'd0;       tx_widx <= 11'd0;    tx_len <= 10'd0;
      tx_shr <= 32'd0;      tx_word <= 32'd0;    tx_crc <= 16'hFFFF;
      tx_alloc <= 4'h0;     tx_gap <= 5'd0;
      rr_ptr <= 2'd0;
      cp_busy <= 1'b0;      core_rdata_r <= 32'd0; core_ready <= 1'b0;
      cleanup_done_q <= 1'b0;
    end else begin
      // ------------------------------------------------------------
      // CDC toggle detect (deframer -> clk)
      // ------------------------------------------------------------
      t_sync <= {t_sync[0], df_req};
      if (t_evt) begin
        t_last  <= t_sync[1];
        cdc_ack <= ~cdc_ack;

        // packet bookkeeping + ingress FIFO push
        if (ev_sop) begin
          p_in     <= 1'b1;
          p_lost   <= 1'b0;
          p_len    <= df_word[9:0];
          p_dst    <= df_word[29:14];
          p_msk    <= df_word[13:10];
          p_pushed <= ev_push_i ? 11'd1 : 11'd0;
        end else if (p_in) begin
          if (p_pushed == 11'd1) p_src <= df_word[31:16];
          p_pushed <= p_pushed + (ev_push_i ? 11'd1 : 11'd0);
          if (df_eop) p_in <= 1'b0;
        end
        if (ev_full) p_lost <= 1'b1;
        if (ev_push_i) begin
          fifo_mem[fifo_wp] <= df_word;
          fifo_wp <= (fifo_wp == ING_LAST) ? '0 : fifo_wp + ING_IDX_ONE;
        end

        // disposition at packet completion -> meta queue
        if (mq_enq) begin
          mq_fwd[mq_wp_now]   <= dsp_fwd;
          mq_alloc[mq_wp_now] <= dsp_alloc;
          mq_nw[mq_wp_now]    <= dsp_nw;
        end

        // counters + RING_OK (saturating)
        if (|drop_core) begin
          if (cnt_drops <= (8'hFF - {5'b00000, n_drop}))
            cnt_drops <= cnt_drops + {5'b00000, n_drop};
          else
            cnt_drops <= 8'hFF;
        end
        if (undeliv_evt && (cnt_undeliv != 8'hFF)) cnt_undeliv <= cnt_undeliv + 8'd1;
        if (ev_good) ring_ok <= 1'b1;
      end

      // CRC-error counter from the deframer toggle
      ce_sync <= {ce_sync[0], df_err_tg};
      if (ce_evt) begin
        ce_last <= ce_sync[1];
        if (cnt_crc != 8'hFF) cnt_crc <= cnt_crc + 8'd1;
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
            3'd0: core_rdata_r <= {cfg_n, cfg_rank};
            3'd1: core_rdata_r <= {cnt_undeliv, cnt_crc, cnt_drops,
                                   5'b00000, ring_ok,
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
      // Drain FSM: pop FIFO word-at-a-time into allocated RX queues
      // (alloc=0 -> pure discard/consume)
      // ------------------------------------------------------------
      if (!drain_on && drain_go) begin
        drain_on    <= 1'b1;
        drain_i     <= 11'd0;
        drain_len   <= fifo_rdata[9:0];
        drain_alloc <= head_alloc;
      end else if (drain_on) begin
        drain_i <= drain_i + 11'd1;
        if (drain_pop) drain_on <= 1'b0;
      end
      if (drain_on && drain_rd) begin
        for (int c = 0; c < NUM_CORES; c++) begin
          if (drain_alloc[c] && (drain_i <= {1'b0, drain_len} + 11'd1)) begin
            q_buf[c][drain_i[BUF_IDX_W-1:0]] <= fifo_rdata[31:0];
            if (drain_i == {1'b0, drain_len} + 11'd1) begin
              q_full[c] <= 1'b1;
              q_len[c]  <= BUF_CNT_W'({1'b0, drain_len} + 11'd2);
              if (q_rem[c] == '0)  // over-read desync persists (§6)
                q_rem[c] <= BUF_CNT_W'({1'b0, drain_len} + 11'd2);
            end
          end
        end
      end

      // ------------------------------------------------------------
      // TX serializer: transit priority (FIFO forward first), then
      // round-robin local sends; gap width latched at packet end (§2)
      // ------------------------------------------------------------
      case (tx_state)
        TX_IDLE: begin
          if (ser_start_fwd) begin
            tx_state <= TX_SEND;
            tx_fwd   <= 1'b1;
            tx_alloc <= head_alloc;
            tx_shr   <= fifo_rdata[31:0];
            tx_word  <= fifo_rdata[31:0];
            tx_len   <= fifo_rdata[9:0];
            tx_sym   <= 4'd0;
            tx_widx  <= 11'd0;
            tx_crc   <= 16'hFFFF;
          end else if (ser_start_loc) begin
            tx_state <= TX_SEND;
            tx_fwd   <= 1'b0;
            tx_lcore <= tx_pick;
            // NI fills MAGIC / SRC_CHIP / SRC_CORE / RSVD (§3)
            tx_shr   <= {2'b10, t_buf[tx_pick][0][29:0]};
            tx_len   <= t_len[tx_pick];
            tx_sym   <= 4'd0;
            tx_widx  <= 11'd0;
            tx_crc   <= 16'hFFFF;
            t_queued[tx_pick]  <= 1'b0;
            t_sending[tx_pick] <= 1'b1;
            rr_ptr   <= tx_pick + 2'd1;
          end
        end
        TX_SEND: begin
          tx_sym <= tx_sym + 4'd1;
          tx_shr <= {tx_shr[29:0], 2'b00};
          if (tx_widx < tx_len16 + 11'd2) tx_crc <= crc_next;
          if (tx_sym == 4'd15) begin
            tx_sym <= 4'd0;
            // delivery tap for forwarded packets (store-and-forward: the
            // packet was CRC-checked before this send started)
            if (tx_fwd && (|tx_alloc) && (tx_widx <= tx_len16 + 11'd1)) begin
              for (int c = 0; c < NUM_CORES; c++) begin
                if (tx_alloc[c]) begin
                  q_buf[c][tx_widx[BUF_IDX_W-1:0]] <= tx_word;
                  if (tx_widx == tx_len16 + 11'd1) begin
                    q_full[c] <= 1'b1;
                    q_len[c]  <= BUF_CNT_W'(tx_len16 + 11'd2);
                    if (q_rem[c] == '0)  // over-read desync persists (§6)
                      q_rem[c] <= BUF_CNT_W'(tx_len16 + 11'd2);
                  end
                end
              end
            end
            if (tx_widx == tx_len16 + 11'd2) begin
              // CRC word sent: packet complete
              tx_state <= TX_GAP;
              tx_gap   <= (head_v && head_fwd) ? 5'd8 : 5'd16;
              if (!tx_fwd) begin
                t_sending[tx_lcore] <= 1'b0;
                t_cnt[tx_lcore]     <= '0;
              end
            end else begin
              tx_widx <= tx_widx + 11'd1;
              if (tx_widx == tx_len16 + 11'd1) begin
                // last data word done: append the CRC word
                tx_shr  <= {crc_next, 16'h0};
              end else if (tx_fwd) begin
                tx_shr  <= fifo_rdata[31:0];
                tx_word <= fifo_rdata[31:0];
              end else if (tx_widx == 11'd0) begin
                tx_shr  <= {cfg_rank, tx_lcore, 14'h0};
              end else begin
                tx_shr  <= t_buf[tx_lcore][BUF_IDX_W'(tx_widx + 11'd1)];
              end
            end
          end
        end
        TX_GAP: begin
          if (tx_gap == 5'd0) tx_state <= TX_IDLE;
          else tx_gap <= tx_gap - 5'd1;
        end
        default: tx_state <= TX_IDLE;
      endcase

      // ------------------------------------------------------------
      // Core port TX push (NET_TX_DATA, offset 2)
      // ------------------------------------------------------------
      if (cp_accept && core_we && (core_addr == 3'd2) &&
          !t_sending[core_id]) begin
        if (!t_queued[core_id]) begin
          if (cp_tcnt == '0) begin
            // word 0: latch LEN, start the count (bad LEN: push ignored,
            // count restarts at 0)
            if (core_wdata[9:0] <= MAXP_W) begin
              t_len[core_id]    <= core_wdata[9:0];
              t_buf[core_id][0] <= core_wdata;
              t_cnt[core_id]    <= CNT_ONE;
            end
          end else if (cp_tcnt <= BUF_CNT_W'(BUF_LAST)) begin
            // words 1..LEN+1 (positional; payload words are opaque)
            t_buf[core_id][cp_tcnt[BUF_IDX_W-1:0]] <= core_wdata;
            t_cnt[core_id] <= cp_tcnt + 1'b1;
            if (cp_tcnt == BUF_CNT_W'(t_len[core_id]) + CNT_ONE) begin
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
        end
      end

      // per-core queue age (local-send debounce)
      for (int c = 0; c < NUM_CORES; c++) begin
        if (t_queued[c]) begin
          if (t_age[c] != 5'd31) t_age[c] <= t_age[c] + 5'd1;
        end else begin
          t_age[c] <= 5'd0;
        end
      end

      // FIFO pointer/count (push and pop may coincide)
      fifo_rp <= (drain_rd || ser_rd) ?
                 ((fifo_rp == ING_LAST) ? '0 : fifo_rp + ING_IDX_ONE) : fifo_rp;
      fifo_cnt <= fifo_cnt + (ev_push_i ? ING_CNT_ONE : '0) -
                  (((drain_rd || ser_rd) ? ING_CNT_ONE : '0));

      // meta queue: advance the read pointer when the head is consumed
      // (serializer taking a FWD head, or the drain finishing a DRAIN
      // head; the two cannot coincide — drain_go forbids a FWD head)
      if (ser_start_fwd || drain_pop) mq_rp <= mq_rp + 2'd1;

      // meta queue count (enqueue and pop may coincide)
      mq_cnt <= mq_cnt + (mq_enq ? 3'd1 : 3'd0) -
                ((ser_start_fwd || drain_pop) ? 3'd1 : 3'd0);

      // cleanup_done_q: a cleanup pass ran with the core port idle.
      if (quiesce_i && !core_req && !cp_busy) cleanup_done_q <= 1'b1;
      else cleanup_done_q <= 1'b0;

      // Once all core requests drain, discard unread local RX and incomplete
      // TX. Fully queued/active local packets still finish; forwarding stays
      // live. Clear pending delivery masks so old packets cannot repopulate RX.
      if (quiesce_i && !core_req && !cp_busy) begin
        q_full      <= '0;
        drain_alloc <= '0;
        tx_alloc    <= '0;
        for (int c = 0; c < NUM_CORES; c++) begin
          q_len[c] <= '0;
          q_rem[c] <= '0;
          if (!t_queued[c] && !t_sending[c]) t_cnt[c] <= '0;
        end
        for (int i = 0; i < MQ_DEPTH; i++) mq_alloc[i] <= '0;
      end

      // ------------------------------------------------------------
      // Host port: NET_CFG / NET_CTRL (CFG writable only while
      // ENABLE=0; RANK=0xFFFF invalid; ENABLE 0->1 clears counters
      // and RING_OK)
      // ------------------------------------------------------------
      if (host_we && !host_sel && !net_enable &&
          (host_wdata[15:0] != 16'hFFFF)) begin
        cfg_rank <= host_wdata[15:0];
        cfg_n    <= host_wdata[31:16];
      end
      if (host_we && host_sel) begin
        net_enable <= host_wdata[0];
        if (host_wdata[0] && !net_enable) begin
          cnt_drops   <= 8'd0;
          cnt_crc     <= 8'd0;
          cnt_undeliv <= 8'd0;
          ring_ok     <= 1'b0;
        end
      end
    end
  end

  assign net_tx_strb = ~clk;
  assign net_tx_data = (tx_state == TX_SEND) ? tx_shr[31:30] : 2'b00;

endmodule

`default_nettype wire
