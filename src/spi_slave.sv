// SPDX-FileCopyrightText: © 2025 Project Template Contributors
// SPDX-License-Identifier: Apache-2.0

// SPI slave, mode 0 (CPOL=0, CPHA=0), MSB-first (HOST_IF.md §2).
// Fixed 40-bit frames while spi_cs_n is low: 8-bit command byte (bit7 RnW,
// bits6:0 register address) + 32-bit data field. sclk/mosi/cs_n are
// asynchronous to clk: 2-FF synchronizers, edges detected in the chip-clk
// domain. Host must hold cs_n high >= 4 chip clocks between frames.
//
// Reads: the mailbox latches the register value via tx_load_i/tx_data_i when
// the command byte completes (byte8_o pulse); miso then shifts MSB-first on
// each sclk falling edge. Writes: the mailbox consumes rx_data_o on the
// frame_done_o pulse (a frame aborted by cs_n rising early stores nothing).
`default_nettype none

module spi_slave (
    input  wire        clk,
    input  wire        rst_n,

    // Pad-side signals (asynchronous to clk)
    input  wire        sclk_i,
    input  wire        mosi_i,
    input  wire        cs_n_i,

    // Read data path (from mailbox)
    input  wire [31:0] tx_data_i,
    input  wire        tx_load_i,   // pulse: latch tx_data_i, enable MISO
    output wire        miso_o,      // = tx_sr[31]
    output wire        miso_oe_o,   // bidir pad output enable

    // Decoded frame output (to mailbox)
    output reg         byte8_o,     // 1-clk pulse: command byte complete
    output reg         frame_done_o,// 1-clk pulse: full 40-bit frame received
    output wire        cmd_rnw_o,   // valid with byte8_o/frame_done_o
    output wire [ 6:0] cmd_addr_o,  // valid with byte8_o/frame_done_o
    output wire [31:0] rx_data_o    // valid with frame_done_o
);

  localparam int FRAME_BITS = 40;
  localparam int CNT_W      = $clog2(FRAME_BITS + 1);

  // --------------------------------------------------------------------
  // 2-FF synchronizers + edge detection (chip-clk domain)
  // --------------------------------------------------------------------
  logic [1:0] sclk_q, mosi_q, csn_q;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      sclk_q <= 2'b00; mosi_q <= 2'b00; csn_q <= 2'b11;
    end else begin
      sclk_q <= {sclk_q[0], sclk_i};
      mosi_q <= {mosi_q[0], mosi_i};
      csn_q  <= {csn_q[0], cs_n_i};
    end
  end

  // Edge detect on the (q0,q1) sync pair: reacts one chip-clock earlier
  // than a separate prev register would. The host must still keep the
  // sclk low phase >= 3 chip clocks so a fall is acted on before the
  // next rising edge (HOST_IF.md §2).
  wire sclk_rise =  sclk_q[0] & ~sclk_q[1];
  wire sclk_fall = ~sclk_q[0] &  sclk_q[1];
  wire csn_fall  =  csn_q[0] & ~csn_q[1];
  wire csn_active = ~csn_q[1];

  // --------------------------------------------------------------------
  // Frame shift register: 8-bit command byte, then 32-bit data field
  // --------------------------------------------------------------------
  logic [7:0]  cmd_sr;
  logic [31:0] data_sr;
  logic [CNT_W-1:0] bit_cnt;
  logic [31:0] tx_sr;
  logic        tx_active;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      cmd_sr <= 8'h00; data_sr <= 32'h0; bit_cnt <= '0;
      byte8_o <= 1'b0; frame_done_o <= 1'b0;
      tx_sr <= 32'h0; tx_active <= 1'b0;
    end else begin
      byte8_o     <= 1'b0;
      frame_done_o <= 1'b0;

      if (csn_fall) begin
        cmd_sr <= 8'h00; data_sr <= 32'h0; bit_cnt <= '0; tx_active <= 1'b0;
      end else if (csn_active) begin
        if (sclk_rise) begin
          if (bit_cnt < 6'd8) begin
            cmd_sr <= {cmd_sr[6:0], mosi_q[1]};
          end else begin
            data_sr <= {data_sr[30:0], mosi_q[1]};
          end
          bit_cnt <= bit_cnt + 6'd1;
          if (bit_cnt == 6'd7)               byte8_o     <= 1'b1;
          if (bit_cnt == 6'd39) frame_done_o <= 1'b1;
        end
        // Shift MISO out on the detected sclk fall. The fall of the last
        // command byte bit (bit_cnt==8 then) must not shift: the host has
        // not sampled the first data bit yet, and the shift would drop the
        // MSB just loaded by tx_load.
        if (sclk_fall && tx_active && bit_cnt >= 6'd9) begin
          tx_sr <= {tx_sr[30:0], 1'b0};
        end
      end

      // mailbox loads the read value when the command byte is decoded;
      // load wins over an in-flight shift
      if (tx_load_i) begin
        tx_sr    <= tx_data_i;
        tx_active <= 1'b1;
      end
    end
  end

  assign cmd_rnw_o  = cmd_sr[7];
  assign cmd_addr_o = cmd_sr[6:0];
  assign rx_data_o  = data_sr;

  assign miso_o    = tx_sr[31];
  assign miso_oe_o = tx_active;

endmodule

`default_nettype wire
