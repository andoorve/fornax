// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/mailbox.sv (single-clock clk domain).
// Proves FIFO pointer/count integrity, SDRAM port stability & CORES_RUN
// isolation, RUN/HALT/DONE gating, CMD_NOP abort recovery, and sticky ERR.

`default_nettype none

module mailbox_props (
    input logic        clk,
    input logic        rst_n,
    input logic        byte8_i,
    input logic        frame_done_i,
    input logic        cmd_rnw_i,
    input logic [ 6:0] cmd_addr_i,
    input logic [31:0] rx_data_i,
    input logic        sd_ready,
    input logic [31:0] sd_dout,
    input logic        mem_rdy_i,
    input logic [31:0] net_cfg_rdata,
    input logic [31:0] net_ctrl_rdata,
    input logic        done_i
);

  localparam logic [6:0]  REG_DATA     = 7'h14;
  localparam logic [6:0]  REG_CMD      = 7'h08;
  localparam logic [7:0]  CMD_NOP      = 8'h01;
  localparam logic [7:0]  CMD_RUN      = 8'h04;
  localparam logic [7:0]  CMD_HALT     = 8'h05;
  localparam logic [7:0]  CMD_ACK      = 8'h06;
  localparam logic [7:0]  ERR_CMD_BUSY = 8'h02;
  localparam logic [27:0] PROG_END     = 28'h000_1000;
  localparam logic [1:0]  S_IDLE       = 2'd0;
  localparam logic [1:0]  S_R_WAITDATA = 2'd3;

  logic [31:0] tx_data_o;
  logic        tx_load_o;
  logic        sd_valid;
  logic [27:0] sd_addr;
  logic [31:0] sd_din;
  logic [ 3:0] sd_wmask;
  logic        sd_burst4;
  logic        net_we, net_sel;
  logic [31:0] net_wdata;
  logic        core_rst_n;
  logic [31:0] entry_pc;
  logic        busy;
  logic [ 7:0] err;
  logic [ 1:0] f_state;
  logic [ 3:0] f_fifo_cnt;
  logic [ 2:0] f_fifo_wp, f_fifo_rp;
  logic [27:0] f_arg0;

  mailbox dut (
      .clk           (clk),
      .rst_n         (rst_n),
      .byte8_i       (byte8_i),
      .frame_done_i  (frame_done_i),
      .cmd_rnw_i     (cmd_rnw_i),
      .cmd_addr_i    (cmd_addr_i),
      .rx_data_i     (rx_data_i),
      .tx_data_o     (tx_data_o),
      .tx_load_o     (tx_load_o),
      .sd_valid      (sd_valid),
      .sd_addr       (sd_addr),
      .sd_din        (sd_din),
      .sd_wmask      (sd_wmask),
      .sd_burst4     (sd_burst4),
      .sd_ready      (sd_ready),
      .sd_dout       (sd_dout),
      .mem_rdy_i     (mem_rdy_i),
      .net_we        (net_we),
      .net_sel       (net_sel),
      .net_wdata     (net_wdata),
      .net_cfg_rdata (net_cfg_rdata),
      .net_ctrl_rdata(net_ctrl_rdata),
      .core_rst_n    (core_rst_n),
      .entry_pc      (entry_pc),
      .done_i        (done_i),
      .busy          (busy),
      .err           (err),
      .f_state       (f_state),
      .f_fifo_cnt    (f_fifo_cnt),
      .f_fifo_wp     (f_fifo_wp),
      .f_fifo_rp     (f_fifo_rp),
      .f_arg0        (f_arg0)
  );

  // Reset once at cycle 0
  logic f_live = 1'b0;
  always_ff @(posedge clk) f_live <= 1'b1;
  always_comb assume (rst_n == f_live);

  // host_spi_slave contract: byte8_i (bit 7) and frame_done_i (bit 47) are
  // separated by 40 sclk cycles and can never pulse on the same clk cycle.
  always_comb assume (!(byte8_i && frame_done_i));

  // Track previous-cycle state for transition assertions
  logic        p_live = 1'b0;
  logic        p_sd_valid, p_sd_ready;
  logic [27:0] p_sd_addr;
  logic [31:0] p_sd_din;
  logic [ 3:0] p_sd_wmask;
  logic        p_core_rst_n, p_done, p_busy;
  logic [ 7:0] p_err;
  logic        p_frame_done, p_cmd_rnw;
  logic [ 6:0] p_cmd_addr;
  logic [ 7:0] p_rx_op;
  logic [27:0] p_arg0;

  always_ff @(posedge clk) begin
    p_live       <= f_live;
    p_sd_valid   <= sd_valid;
    p_sd_ready   <= sd_ready;
    p_sd_addr    <= sd_addr;
    p_sd_din     <= sd_din;
    p_sd_wmask   <= sd_wmask;
    p_core_rst_n <= core_rst_n;
    p_done       <= done_i;
    p_busy       <= busy;
    p_err        <= err;
    p_frame_done <= frame_done_i;
    p_cmd_rnw    <= cmd_rnw_i;
    p_cmd_addr   <= cmd_addr_i;
    p_rx_op      <= rx_data_i[7:0];
    p_arg0       <= f_arg0;
  end

  wire p_cmd_wr  = p_frame_done && !p_cmd_rnw && (p_cmd_addr == REG_CMD);
  wire p_nop_abt = p_cmd_wr && p_busy && (p_rx_op == CMD_NOP);

  always_comb
    if (f_live) begin
      // 1. FIFO count & pointer consistency
      assert (f_fifo_cnt <= 4'd8);
      assert (f_fifo_cnt[2:0] == (f_fifo_wp - f_fifo_rp));

      // 2. SDRAM port contract & CORES_RUN isolation
      assert (!sd_burst4);
      assert (!(core_rst_n && sd_valid));
      assert (!(core_rst_n && busy));
      assert (!(core_rst_n && (f_state != S_IDLE)));
      assert (!(core_rst_n && (f_fifo_cnt != 4'd0)));
      if (sd_valid) begin
        assert (sd_addr[1:0] == 2'b00);
        assert (sd_wmask == 4'h0 || sd_wmask == 4'hF);
      end

      // 3. Read window safety
      if (cmd_addr_i == REG_DATA && f_state != S_R_WAITDATA) assert (tx_data_o == 32'h0);
      assert (tx_load_o == (byte8_i && cmd_rnw_i));

      // 4. Transition checks
      if (p_live) begin
        // SDRAM request held stable until sd_ready
        if (p_sd_valid && !p_sd_ready) begin
          assert (sd_valid);
          assert (sd_addr == p_sd_addr);
          assert (sd_din == p_sd_din);
          assert (sd_wmask == p_sd_wmask);
        end

        // HALT only drops core_rst_n when done_i was high (and !busy)
        if (p_core_rst_n && !core_rst_n) begin
          assert (p_cmd_wr && !p_busy && (p_rx_op == CMD_HALT) && p_done);
        end

        // RUN only releases core_rst_n when !busy and arg0 < PROG_END
        if (!p_core_rst_n && core_rst_n) begin
          assert (p_cmd_wr && !p_busy && (p_rx_op == CMD_RUN) && (p_arg0 < PROG_END));
          assert (entry_pc == {4'b0000, p_arg0[25:0], 2'b00});
        end

        // CMD_NOP abort resets transfer state & FIFO, flags ERR_CMD_BUSY
        if (p_nop_abt) begin
          assert (f_state == S_IDLE);
          assert (f_fifo_cnt == 4'd0 && f_fifo_wp == 3'd0 && f_fifo_rp == 3'd0);
          assert (err == ERR_CMD_BUSY);
        end

        // Sticky error: only clears to 0 on CMD_NOP or CMD_ACK while !busy
        if (p_err != 8'h00 && err == 8'h00) begin
          assert (p_cmd_wr && !p_busy && (p_rx_op == CMD_NOP || p_rx_op == CMD_ACK));
        end
      end
    end

endmodule

`default_nettype wire
