// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

// SPI slave, standard mode 0 (CPOL=0, CPHA=0), MSB-first (HOST_IF.md §2).
// Symmetric 48-bit (6-byte) frames while cs_n_i is low for BOTH reads and
// writes:
//   Byte 0   (bits 47..40): command byte {RnW, addr[6:0]}
//   Byte 1   (bits 39..32): pad/dummy byte (0x00 on write; 8-sclk CDC
//                           turnaround window on read)
//   Bytes 2..5 (bits 31..0): 32-bit data (MOSI on write, MISO on read)
//
// Clocking & CDC (matches src/net_spi_slave.sv):
//   - Shift registers run directly in the sclk_i domain (MOSI sampled on
//     posedge sclk_i, MISO launched/shifted on negedge sclk_i), allowing
//     sclk_i up to ~clk without per-bit oversampling.
//   - Synchronous frame-start reset via c_frame_tog/s_frame_seen (no async
//     cs_n reset): works for both free-running and frame-gated SPI masters as
//     long as cs_n_i stays high >= 6 clk cycles between frames.
//   - Whole command byte and completed 32-bit RX word cross to clk via 2-FF
//     toggle handshakes (s_cmd_req, s_done_req); read data crosses clk -> sclk
//     through quasi-static xc_tx_data during the 8-sclk dummy byte.
`default_nettype none

module host_spi_slave (
    input  wire        clk,
    input  wire        rst_n,

    // Pad-side signals (sclk_i is an asynchronous clock)
    input  wire        sclk_i,
    input  wire        mosi_i,
    input  wire        cs_n_i,

    // Read data path (clk domain, from mailbox)
    input  wire [31:0] tx_data_i,
    input  wire        tx_load_i,   // 1-clk pulse: latch tx_data_i into xc_tx_data
    output wire        miso_o,      // = s_tx_sr[31] (negedge sclk_i launched)
    output wire        miso_oe_o,   // bidir pad output enable (read data phase)

    // Decoded frame output (clk domain, to mailbox)
    output reg         byte8_o,     // 1-clk pulse: command byte complete
    output reg         frame_done_o,// 1-clk pulse: full 48-bit frame received
    output wire        cmd_rnw_o,   // valid with byte8_o / frame_done_o
    output wire [ 6:0] cmd_addr_o,  // valid with byte8_o / frame_done_o
    output wire [31:0] rx_data_o    // valid with frame_done_o
`ifdef FORMAL
    ,
    output wire [ 5:0] f_s_pos_cur,
    output wire        f_s_new_frame,
    output wire        f_c_frame_tog,
    output wire        f_s_frame_seen,
    output wire        f_s_tx_active,
    output wire        f_s_tx_epoch
`endif
);

  localparam int FRAME_BITS = 48;
  localparam int CNT_W      = $clog2(FRAME_BITS + 1);

  // ------------------------------------------------------------------
  // sclk_i domain: shift registers + per-frame toggle handoffs
  // ------------------------------------------------------------------
  logic [CNT_W-1:0] s_pos;
  logic             s_frame_seen;
  logic [7:0]       s_cmd_sr;     // quasi-static after bit 7 (next shift at next frame bit 0)
  logic [31:0]      s_data_sr;    // quasi-static after bit 47 (next shift at next frame bit 16)
  logic             s_cmd_req;    // toggle: byte 0 received
  logic             s_done_req;   // toggle: full 48-bit frame received
  logic             s_load_miso;  // set on bit 15 posedge for read frames
  logic             s_rd_data_en; // high across bit 15..46 posedges on reads
  logic [31:0]      s_tx_sr;      // negedge-launched MISO shift register
  logic             s_tx_active;
  logic             s_miso_oe_active;  // dedicated fanout-1 replica of s_tx_active for miso_oe_o
  logic             s_tx_epoch;   // frame epoch captured on read load (glitch-free OE)

  // clk -> sclk_i quasi-static handoffs
  logic [31:0]      xc_tx_data;
  logic             c_frame_tog;

  // Hard inv_8 under SYNTHESIS confines inputs[2].pad/Y (in_s max_fanout=1) to
  // a single load, preventing OpenROAD's 7-deep buf_3 fanout daisy-chain on cs_n_i.
  wire              s_active;
`ifdef SYNTHESIS
  (* keep *)
  gf180mcu_fd_sc_mcu7t5v0__inv_8 u_cs_inv (
      .I (cs_n_i),
      .ZN(s_active)
  );
`else
  assign s_active = !cs_n_i;
`endif
  wire              s_new_frame = (c_frame_tog != s_frame_seen);
  wire [CNT_W-1:0]  s_pos_cur   = s_new_frame ? '0 : s_pos;

  always_ff @(posedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_pos        <= '0;
      s_frame_seen <= 1'b0;
      s_cmd_sr     <= 8'h00;
      s_data_sr    <= 32'h0;
      s_cmd_req    <= 1'b0;
      s_done_req   <= 1'b0;
      s_load_miso  <= 1'b0;
      s_rd_data_en <= 1'b0;
      s_tx_epoch   <= 1'b0;
    end else if (s_active) begin
      if (s_new_frame) s_frame_seen <= c_frame_tog;

      if (s_pos_cur < CNT_W'(8)) begin
        s_cmd_sr <= {s_cmd_sr[6:0], mosi_i};
        if (s_pos_cur == CNT_W'(7)) s_cmd_req <= ~s_cmd_req;
      end else if (s_pos_cur >= CNT_W'(16) && s_pos_cur < CNT_W'(FRAME_BITS)) begin
        s_data_sr <= {s_data_sr[30:0], mosi_i};
        if (s_pos_cur == CNT_W'(FRAME_BITS - 1)) s_done_req <= ~s_done_req;
      end

      // Arm negedge MISO load at the end of dummy byte 1 (bit 15) on reads;
      // capture s_tx_epoch on posedge (half-cycle earlier) to keep xor2 off
      // the 12.5ns negedge->bidir_PAD[46] OE path (s_miso_oe_active is 0 until negedge).
      s_load_miso  <= (s_pos_cur == CNT_W'(15)) && s_cmd_sr[7];
      if ((s_pos_cur == CNT_W'(15)) && s_cmd_sr[7]) s_tx_epoch <= s_frame_seen;
      s_rd_data_en <= (s_pos_cur >= CNT_W'(15)) && (s_pos_cur < CNT_W'(FRAME_BITS - 1)) &&
                      s_cmd_sr[7];
      s_pos        <= (s_pos_cur < CNT_W'(FRAME_BITS)) ? (s_pos_cur + CNT_W'(1))
                                                       : CNT_W'(FRAME_BITS);
    end else begin
      // Free-running sclk while cs_n_i is high: clear frame state immediately
      s_pos        <= '0;
      s_load_miso  <= 1'b0;
      s_rd_data_en <= 1'b0;
    end
  end

  always_ff @(negedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_tx_sr     <= 32'h0;
    end else if (s_active) begin
      if (s_new_frame) begin
        s_tx_sr     <= 32'h0;
      end else if (s_load_miso) begin
        s_tx_sr     <= xc_tx_data;
      end else if (!s_rd_data_en) begin
        s_tx_sr     <= 32'h0;
      end else if (s_tx_active) begin
        s_tx_sr <= {s_tx_sr[30:0], 1'b0};
      end
    end else begin
      s_tx_sr     <= 32'h0;
    end
  end

  // Keep s_tx_active (32-bit shift enable) and s_miso_oe_active (fanout-1 pad OE)
  // as separate flip-flops so miso_oe_o does not ride the 32-FF buffer tree.
  (* keep *) always_ff @(negedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_tx_active <= 1'b0;
    end else if (s_active) begin
      if (s_new_frame)        s_tx_active <= 1'b0;
      else if (s_load_miso)   s_tx_active <= 1'b1;
      else if (!s_rd_data_en) s_tx_active <= 1'b0;
    end else begin
      s_tx_active <= 1'b0;
    end
  end

  (* keep *) always_ff @(negedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_miso_oe_active <= 1'b0;
    end else if (s_active) begin
      if (s_new_frame)        s_miso_oe_active <= 1'b0;
      else if (s_load_miso)   s_miso_oe_active <= 1'b1;
      else if (!s_rd_data_en) s_miso_oe_active <= 1'b0;
    end else begin
      s_miso_oe_active <= 1'b0;
    end
  end

  assign miso_o    = s_tx_sr[31];
  assign miso_oe_o = s_active && s_miso_oe_active && (s_tx_epoch == c_frame_tog);

  // ------------------------------------------------------------------
  // clk domain: 2-FF toggle & cs_n synchronizers + mailbox handoff
  // ------------------------------------------------------------------
  logic [1:0]  cs_sync, seen_sync, cmd_sync, done_sync;
  logic        cs_last, fr_end_d, cmd_last, done_last;
  logic [7:0]  cmd_r;
  logic [31:0] rx_r;

  wire fr_end   = !cs_last && cs_sync[1];
  wire cmd_evt  = (cmd_sync[1]  != cmd_last);
  wire done_evt = (done_sync[1] != done_last);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      cs_sync      <= 2'b11;
      cs_last      <= 1'b1;
      seen_sync    <= 2'b00;
      fr_end_d     <= 1'b0;
      c_frame_tog  <= 1'b0;
      cmd_sync     <= 2'b00;
      cmd_last     <= 1'b0;
      done_sync    <= 2'b00;
      done_last    <= 1'b0;
      cmd_r        <= 8'h00;
      rx_r         <= 32'h0;
      xc_tx_data   <= 32'h0;
      byte8_o      <= 1'b0;
      frame_done_o <= 1'b0;
    end else begin
      byte8_o      <= 1'b0;
      frame_done_o <= 1'b0;

      // Synchronous frame-epoch arm 1 clk after cs_n rise so seen_sync
      // reflects even a 1-bit aborted frame before c_frame_tog updates.
      cs_sync   <= {cs_sync[0], !s_active};
      cs_last   <= cs_sync[1];
      seen_sync <= {seen_sync[0], s_frame_seen};
      fr_end_d  <= fr_end;
      if (fr_end_d && cs_sync[1]) c_frame_tog <= ~seen_sync[1];

      cmd_sync  <= {cmd_sync[0],  s_cmd_req};
      done_sync <= {done_sync[0], s_done_req};

      if (cmd_evt) begin
        cmd_last <= cmd_sync[1];
        cmd_r    <= s_cmd_sr;
        byte8_o  <= 1'b1;
      end
      if (done_evt) begin
        done_last    <= done_sync[1];
        rx_r         <= s_data_sr;
        frame_done_o <= 1'b1;
      end

      if (tx_load_i) begin
        xc_tx_data <= tx_data_i;
      end
    end
  end

  assign cmd_rnw_o  = cmd_r[7];
  assign cmd_addr_o = cmd_r[6:0];
  assign rx_data_o  = rx_r;

`ifdef FORMAL
  assign f_s_pos_cur    = s_pos_cur;
  assign f_s_new_frame  = s_new_frame;
  assign f_c_frame_tog  = c_frame_tog;
  assign f_s_frame_seen = s_frame_seen;
  assign f_s_tx_active  = s_tx_active;
  assign f_s_tx_epoch   = s_tx_epoch;
`endif

  logic _unused_ok;
  assign _unused_ok = &{1'b0, s_tx_sr[30:0], 1'b1};

endmodule

`default_nettype wire
