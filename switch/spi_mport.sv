// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// STATUS: DRAFT — UNVERIFIED. Engine bit schedule reasoned but NOT simulated. Do not tape or assemble from this file.
//
// spi_mport.sv — switch-side SPI master port engine (v3, NET_SWITCH_PLAN.md).
// One instance per chip port. Mirrors the chip's net_ni link engine as the
// master: polls the chip, drains queued TX packets (the chip's CRC word is
// passed through for the fabric to verify), delivers queued packets with
// backpressure (the switch never writes while the polled rx_free mask is
// not fully free), and pushes NET_ID at link-up.
//
// Clocking: everything runs in the switch fabric clock, which IS the SCLK
// driven to the chip (sclk_out = clk). Chip position p (the p-th active
// sclk posedge) falls on engine edge j = 32k+p+1 for word k, so:
//   MOSI:  the value assigned at engine edge j is sampled by the chip at
//          its position p = j-1-32w (word w = (j-1)/32); word w's MOSI
//          register is loaded at edge 32w.
//   MISO:  the chip launches output bit (31-m) of word k at its posedge
//          32k+m = engine edge 32k+m+1; the capture flop at edge 32k+m+2
//          takes it. Captures run at every edge j>=2; word k's capture
//          completes at edge 32k+33 (cap_cnt % 32 == 31).
//
// The engine is word-dumb on purpose: it pulses rx_v per received data
// word (k >= 2) and lets the fabric parse the header, verify the CRC and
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
    input  wire [10:0] wr_total,     // WRITE frame words (2 + LEN+3)
    input  wire [31:0] tx_word,       // egress word for tx_widx (data idx)
    input  wire        cmd_poll,      // 1-clk pulses: start a frame
    input  wire        cmd_read,
    input  wire        cmd_write,
    input  wire        cmd_cfg,
    output reg  [10:0] tx_widx,       // data index of the word being loaded
    output reg  [31:0] rx_word,       // received data word (k >= 2)
    output reg         rx_v,          // 1-clk pulse per received data word
    output reg  [31:0] status,        // POLL response (chip word 2)
    output reg         status_v,      // 1-clk pulse
    output reg         tx_take,       // 1-clk pulse per WRITE data-word load
    output wire        busy
);
  localparam [1:0] OP_POLL = 2'd0, OP_READ = 2'd1, OP_WRITE = 2'd2, OP_CFG = 2'd3;

  logic [1:0]  op;
  logic        active;
  logic [11:0] j;            // engine edge counter (0 = first active sclk edge)
  logic [11:0] cap_cnt;      // captures done (increments at every edge j>=2)
  logic [31:0] mosi_word;    // word currently on the MOSI drive
  logic [30:0] miso_shr;     // capture shift register (31 prev bits + miso_in)
  logic [10:0] total;        // frame word count (READ: from header)
  logic        total_set;    // total valid (READ learns it at word 2)

  assign sclk_out = clk;
  assign busy = active;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      op <= 2'd0; active <= 1'b0; j <= 12'd0; cap_cnt <= 12'd0;
      mosi_word <= 32'd0; miso_shr <= 31'd0; total <= 11'd0;
      total_set <= 1'b0; tx_take <= 1'b0;
      mosi_out <= 1'b0; cs_out <= 1'b1;
      tx_widx <= 11'd0; rx_word <= 32'd0; rx_v <= 1'b0;
      status <= 32'd0; status_v <= 1'b0;
    end else begin
      rx_v <= 1'b0; status_v <= 1'b0; tx_take <= 1'b0;

      if (!active) begin
        cs_out <= 1'b1;
        if (cmd_poll || cmd_read || cmd_write || cmd_cfg) begin
          active    <= 1'b1;
          cs_out    <= 1'b0;
          j         <= 12'd0;
          cap_cnt   <= 12'd0;
          tx_widx   <= 11'd0;
          op        <= cmd_cfg   ? OP_CFG :
                       cmd_write ? OP_WRITE :
                       cmd_read  ? OP_READ : OP_POLL;
          // CMD word (word 0): bit31 driven now, chip samples at edge j=0
          mosi_word <= {30'b0, cmd_cfg ? OP_CFG : cmd_write ? OP_WRITE :
                        cmd_read ? OP_READ : OP_POLL};
          mosi_out  <= 1'b0;   // CMD bit31 = 0
          total     <= cmd_cfg ? 11'd4 :
                       cmd_poll ? 11'd3 :
                       cmd_write ? wr_total : 11'd3;  // READ: from header
          total_set <= !cmd_read;
        end
      end else begin
        j <= j + 12'd1;

        // MOSI word load: at j = 32w - 2 (30, 62, 94, ...), load word w while
        // still driving word (w-1)'s bit0; at j = 32w - 1, word w's bit31 drives.
        if (j[4:0] == 5'd30) begin
          mosi_word <= (op == OP_CFG && j == 12'd62) ? id_word :
                       (op == OP_CFG && j == 12'd94) ? {24'b0, id_errs} :
                       (op == OP_WRITE && j >= 12'd62) ? tx_word : 32'd0;
          if (op == OP_WRITE && j >= 12'd62) begin
            tx_take <= 1'b1;
            tx_widx <= tx_widx + 11'd1;
          end
        end
        // MOSI drive for chip edge j+1: bit = 31 - ((j + 1) % 32)
        mosi_out <= mosi_word[5'd31 - (j[4:0] + 5'd1)];

        // capture: every edge j >= 2 shifts one chip-launched bit
        if (j >= 12'd2) begin
          miso_shr <= {miso_shr[29:0], miso_in};
          if (cap_cnt[4:0] == 5'd31) begin
            // word (cap_cnt/32) complete: shr pre-edge + this capture
            cap_cnt <= cap_cnt + 12'd1;
            if (cap_cnt[11:5] >= 7'd2) begin   // data word (k >= 2)
              rx_word <= {miso_shr, miso_in};
              rx_v    <= 1'b1;
            end
            if (op == OP_POLL && cap_cnt[11:5] == 7'd2) begin
              status   <= {miso_shr, miso_in};
              status_v <= 1'b1;
            end
            // READ frame length from the header (word 2 = chip w0)
            if (op == OP_READ && cap_cnt[11:5] == 7'd2) begin
              logic [9:0] hdr_len;
              hdr_len   = ({miso_shr, miso_in}[9:0] > 10'(MAX_PAYLOAD_WORDS))
                          ? 10'(MAX_PAYLOAD_WORDS) : {miso_shr, miso_in}[9:0];
              total     <= 11'd5 + {1'b0, hdr_len};
              total_set <= 1'b1;
            end
          end else begin
            cap_cnt <= cap_cnt + 12'd1;
          end
          // frame end: completed words == total (READ: after header parsed)
          if ((cap_cnt[4:0] == 5'd31) && total_set &&
              ({5'b0, cap_cnt[11:5]} + 12'd1 >= {1'b0, total})) begin
            active <= 1'b0;
            cs_out <= 1'b1;
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
