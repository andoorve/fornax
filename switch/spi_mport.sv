// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// STATUS: REWRITE IN PROGRESS. tb/spi_mport_ni_tb.sv found three real
// schedule bugs in the original draft (the MISO capture window one engine
// edge late; the MOSI bit drive one edge late; the write-path header fed
// into the NI's bubble slot). This rewrite aligns the drive/capture
// timeline with the NI's observed behavior; tb/spi_mport_ni_tb.sv still
// reports residual word-alignment failures (see the TB). Do not assemble
// the switch FPGA image until that TB passes. THE CHIP SIDE (net_ni.sv) is
// verified independently by tb/spi_net_engine_tb.sv and is unaffected.
//
// spi_mport.sv — switch-side SPI master port engine (v3, NET_SWITCH_PLAN.md).
// One instance per chip port. Mirrors the chip's net_ni link engine as the
// master: polls the chip, drains queued TX packets (the chip's CRC word is
// passed through for the fabric to verify), delivers queued packets with
// backpressure (the switch never writes while the polled rx_free mask is not
// fully free), and pushes NET_ID at link-up.
//
// Clocking: everything runs in the switch fabric clock, which IS the SCLK
// driven to the chip (sclk_out = clk). Frame timeline (all edges are sclk
// posedges; "start edge" = the edge where the command pulse is accepted):
//   start edge: cs_out asserts (low from this edge on), mosi_word loads the
//     CMD word, mosi_out drives the CMD's bit31. The chip's NI sees cs_n low
//     asynchronously and its first active sclk posedge is the NEXT edge =
//     its word-0 bit-31 sample.
//   The NI's word w spans NI edges 32w..32w+31 = fabric edges start+32w ..
//   start+32w+31 (w=0 starts at the fabric edge right after the start edge).
//   MOSI: bit m of word w is driven during [start+32w+m, start+32w+m+1):
//     mosi_out <= mosi_word[31-bit_pos] with bit_pos = m. Word k+1's
//     mosi_word loads at the bit_pos==31 edge of word k (the bubble word is
//     loaded with zeros — the NI ignores its word 1).
//   MISO: the NI loads its output shift register at ITS word-start edge
//     (= fabric edge start+32w+1), so word w's bit m is valid during
//     [start+32w+m+1, start+32w+m+2) — one sclk period later than the MOSI
//     bits. Captures therefore start two edges after the start edge and the
//     word k capture window is [start+32k+2, start+32k+33].
// Frame layout (NI contract): word 0 = CMD {30'b0, OP}; word 1 = bubble
// (don't-care); words 2.. = op data. For WRITE the fabric supplies the
// packet words (header first) as tx_word[tx_widx]; tx_widx counts data words
// from 0. For READ the fabric supplies nothing; the chip streams LEN+3 data
// words (2 header + LEN payload + CRC) after the bubble.
//
// The engine is word-dumb on purpose: it pulses rx_v per received data word
// (word index >= 2) and lets the fabric parse the header, verify the CRC and
// route. Poll responses are latched and pulsed as status_v.

`default_nettype none

module spi_mport #(
    parameter integer MAX_PAYLOAD_WORDS = 6
) (
    input  wire        clk,           // fabric clock = SCLK to the chip
    input  wire        rst_n,
    output wire        sclk_out,      // = clk (the chip samples this)
    output reg         mosi_out,
    output reg         cs_out,        // active-low frame (1 = idle)
    input  wire        miso_in,

    // fabric interface (clk domain)
    input  wire [31:0] id_word,       // {link_ok, rsvd, board, rank} for CFG
    input  wire [7:0]  id_errs,       // link-error count to mirror down
    input  wire [10:0] wr_total,     // WRITE frame word count (incl. 2 setup)
    input  wire [31:0] tx_word,       // egress data word for tx_widx (data idx)
    input  wire        cmd_poll,      // 1-clk pulses: start a frame
    input  wire        cmd_read,
    input  wire        cmd_write,
    input  wire        cmd_cfg,
    output reg  [10:0] tx_widx,       // data index of the word being loaded
    output reg  [31:0] rx_word,       // received data word (word idx >= 2)
    output reg         rx_v,          // 1-clk pulse per received data word
    output reg  [31:0] status,        // POLL response (chip word 2)
    output reg         status_v,      // 1-clk pulse
    output reg         tx_take,       // 1-clk pulse per WRITE data-word load
    output wire        busy
);
  localparam [1:0] OP_POLL = 2'd0, OP_READ = 2'd1, OP_WRITE = 2'd2, OP_CFG = 2'd3;

  logic [1:0]  op;
  logic        active;
  logic [5:0]  bit_pos;      // 0..31 within the current word (0 = bit31)
  logic [10:0] word_cnt;     // transmitted words (drive side)
  logic [10:0] rx_word_cnt;  // captured words (receive side)
  logic [10:0] cap_cnt;      // captures done (per capture-enable)
  logic        cap_en;       // capture window open (from the 2nd post-start edge)
  logic [31:0] mosi_word;    // word currently on the MOSI drive
  logic [30:0] miso_shr;     // capture shift register
  logic [10:0] total;        // frame word count (READ: from header)
  logic        total_set;    // total valid (READ learns it at word 2)
  logic [31:0] hdr_word;     // blocking temp: captured header word (READ)
  logic [9:0]  hdr_len;      // blocking temp: header LEN field

  assign sclk_out = clk;
  assign busy = active;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      op <= 2'd0; active <= 1'b0; bit_pos <= 6'd0; word_cnt <= 11'd0;
      rx_word_cnt <= 11'd0; cap_cnt <= 12'd0; cap_en <= 1'b0;
      mosi_word <= 32'd0; miso_shr <= 31'd0; total <= 11'd0;
      total_set <= 1'b0; tx_take <= 1'b0;
      mosi_out <= 1'b0; cs_out <= 1'b1;
      tx_widx <= 11'd0; rx_word <= 32'd0; rx_v <= 1'b0;
      status <= 32'd0; status_v <= 1'b0;
    end else begin
      rx_v <= 1'b0; status_v <= 1'b0; tx_take <= 1'b0;

      if (!active) begin
        cs_out <= 1'b1;
        cap_en <= 1'b0;
        if (cmd_poll || cmd_read || cmd_write || cmd_cfg) begin
          active  <= 1'b1;
          cs_out  <= 1'b0;
          bit_pos <= 6'd0;      // this edge drives word 0 bit 31 (below)
          word_cnt <= 11'd0;
          rx_word_cnt <= 11'd0;
          cap_cnt <= 12'd0;
          tx_widx <= 11'd0;
          op      <= cmd_cfg   ? OP_CFG :
                     cmd_write ? OP_WRITE :
                     cmd_read  ? OP_READ : OP_POLL;
          mosi_word <= {30'b0, cmd_cfg ? OP_CFG :
                        cmd_write ? OP_WRITE :
                        cmd_read ? OP_READ : OP_POLL};
          mosi_out <= mosi_word[31];   // = 0 (CMD bit31)
          total    <= cmd_cfg   ? 11'd4 :
                      cmd_poll  ? 11'd3 :
                      cmd_write ? wr_total : 11'd3;  // READ: from header
          total_set <= !cmd_read;
        end
      end else begin
        // ---------------- word boundary (bit_pos == 31) ----------------
        if (bit_pos == 6'd31) begin
          bit_pos  <= 6'd0;
          word_cnt <= word_cnt + 11'd1;   // transmitted-word boundary
          // load the next word: word 1 = bubble (don't care), words 2.. =
          // fabric data words (WRITE) / CFG id words
          if (word_cnt == 11'd0) begin
            mosi_word <= 32'd0;                      // bubble
          end else if (op == OP_WRITE) begin
            mosi_word <= tx_word;                    // data[word_cnt-1]
            tx_take   <= 1'b1;
            tx_widx   <= word_cnt[10:0];             // next data index
          end else if (op == OP_CFG && word_cnt == 11'd1) begin
            mosi_word <= id_word;                    // data 0
          end else if (op == OP_CFG && word_cnt == 11'd2) begin
            mosi_word <= {24'b0, id_errs};           // data 1
          end else begin
            mosi_word <= 32'd0;                      // POLL/READ don't-care
          end
          mosi_out <= mosi_word[0];   // this edge drives the CURRENT word bit0
        end else begin
          bit_pos <= bit_pos + 6'd1;
          mosi_out <= mosi_word[31 - bit_pos - 6'd1];
        end

        // ---------------- MISO capture ----------------
        // Captures open two edges after the start edge (the first capture
        // takes word 0's bit31). Word k's 32 captures complete at
        // cap_cnt[4:0] == 31.
        if (cap_en) begin
          miso_shr <= {miso_shr[29:0], miso_in};
          if (cap_cnt[4:0] == 5'd31) begin
            cap_cnt     <= cap_cnt + 12'd1;
            rx_word_cnt <= rx_word_cnt + 11'd1;   // captured-word boundary
            if (cap_cnt[11:5] >= 7'd2) begin   // data word (word idx >= 2)
              rx_word <= {miso_shr[30:0], miso_in};
              rx_v    <= 1'b1;
            end
            if (op == OP_POLL && cap_cnt[11:5] == 7'd2) begin
              status   <= {miso_shr[30:0], miso_in};
              status_v <= 1'b1;
            end
            // READ frame length from the header (data word 0)
            if (op == OP_READ && cap_cnt[11:5] == 7'd2) begin
              hdr_word  = {miso_shr[30:0], miso_in};
              hdr_len   = (hdr_word[9:0] > 10'(MAX_PAYLOAD_WORDS))
                          ? 10'(MAX_PAYLOAD_WORDS) : hdr_word[9:0];
              total     <= 11'd5 + {1'b0, hdr_len};
              total_set <= 1'b1;
            end
            // frame end: all words captured
            if (rx_word_cnt + 11'd1 == total) begin
              active <= 1'b0;
              cs_out <= 1'b1;
            end
          end else begin
            cap_cnt <= cap_cnt + 12'd1;
          end
        end else if (active) begin
          // open the capture window after the second post-start edge: the
          // first capture (word 0 bit31) happens two edges after start
          cap_en <= 1'b1;
        end
      end
    end
  end

endmodule

`default_nettype wire
