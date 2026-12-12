// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

// Mailbox: host interface FSM per HOST_IF.md (V1, word-at-a-time).
//
// Clocked in the sdram_ctrl (2x) domain. NOT reset by HALT — the mailbox
// stays alive across RUN/HALT so the host can always regain control; only
// the external rst_n resets it.
//
// Frame handling (from host_spi_slave):
//   byte8_i     : command byte decoded; for reads (RnW=1) the mailbox
//                 combinationally drives tx_data_o/tx_load_o so the SPI
//                 slave can shift the register value out during the data
//                 phase.
//   frame_done_i: full frame received; for writes the 32-bit data field in
//                 rx_data_i is committed now.
//
// SDRAM port: same valid/ready handshake as the datapath bridge output.
// V1 muxing (chip_core): the mailbox owns the port while a transfer is in
// flight; cores are expected to be halted (HOST_IF.md boot sequence), so
// there is no arbitration in V1.
`default_nettype none

module mailbox #(
    parameter logic [31:0] ID_VAL = 32'h4652_4E58  // "FRNX"
) (
    input  wire        clk,
    input  wire        rst_n,

    // SPI slave interface
    input  wire        byte8_i,
    input  wire        frame_done_i,
    input  wire        cmd_rnw_i,
    input  wire [ 6:0] cmd_addr_i,
    input  wire [31:0] rx_data_i,
    output logic [31:0] tx_data_o,
    output wire        tx_load_o,

    // SDRAM request port (muxed with the datapath bridge in chip_core)
    output reg         sd_valid,
    output reg  [27:0] sd_addr,
    output reg  [31:0] sd_din,
    output reg  [ 3:0] sd_wmask,
    output wire        sd_burst4,   // V1: never burst
    input  wire        sd_ready,
    input  wire [31:0] sd_dout,
    input  wire        mem_rdy_i,   // SDRAM init complete (STATUS.MEM_RDY)

    // NET ring sideband (NET_RING.md §4/§6): host writes NET_CFG (0x20)
    // and NET_CTRL (0x24) directly, bypassing the SDRAM port. Reads
    // return the NI's current register values.
    output wire        net_we,      // 1-clk write pulse
    output wire        net_sel,     // 0 = NET_CFG, 1 = NET_CTRL
    output wire [31:0] net_wdata,
    input  wire [31:0] net_cfg_rdata,
    input  wire [31:0] net_ctrl_rdata,

    // Core-domain control
    output wire        core_rst_n,  // 1 = cores released (RUN), 0 = held (HALT)
    output wire [31:0] entry_pc,    // byte PC = RUN ARG0 (word addr) << 2
    input  wire        done_i,      // STATUS.DONE: cluster completion level (chip_core)

    // Observability (testbench/debug)
    output wire        busy,
    output wire [ 7:0] err
`ifdef FORMAL
    ,
    output wire [ 1:0] f_state,
    output wire [ 3:0] f_fifo_cnt,
    output wire [ 2:0] f_fifo_wp,
    output wire [ 2:0] f_fifo_rp,
    output wire [27:0] f_arg0
`endif
);

  // ------------------------------------------------------------------
  // Constants
  // ------------------------------------------------------------------
  localparam logic [6:0] REG_ID     = 7'h00;
  localparam logic [6:0] REG_STATUS = 7'h04;
  localparam logic [6:0] REG_CMD    = 7'h08;
  localparam logic [6:0] REG_ARG0   = 7'h0C;
  localparam logic [6:0] REG_ARG1   = 7'h10;
  localparam logic [6:0] REG_DATA   = 7'h14;
  localparam logic [6:0] REG_NETCFG = 7'h20;
  localparam logic [6:0] REG_NETCTL = 7'h24;

  localparam logic [7:0] CMD_NOP   = 8'h01;
  localparam logic [7:0] CMD_WRITE = 8'h02;
  localparam logic [7:0] CMD_READ  = 8'h03;
  localparam logic [7:0] CMD_RUN   = 8'h04;
  localparam logic [7:0] CMD_HALT  = 8'h05;
  localparam logic [7:0] CMD_ACK   = 8'h06;

  localparam logic [7:0] ERR_ILLEGAL  = 8'h01;  // illegal opcode (§6)
  localparam logic [7:0] ERR_CMD_BUSY = 8'h02;  // CMD while busy (§6)
  localparam logic [7:0] ERR_DIR      = 8'h03;  // DATA wrong direction/state (§6)
  localparam logic [7:0] ERR_ARG      = 8'h04;  // bad argument (§6)
  localparam logic [7:0] ERR_NO_XFER  = 8'h10;  // DATA with no transfer (§4.1)
  localparam logic [7:0] ERR_FIFO     = 8'h05;  // write FIFO overflow (§6)
  localparam logic [7:0] ERR_RUN      = 8'h06;  // RUN/HALT/SDRAM cmd conflict while CORES_RUN (§6)

  // Program region end (word addr): RUN entry must be below this (§6)
  localparam logic [27:0] PROG_END = 28'h000_1000;

  // ------------------------------------------------------------------
  // State
  // ------------------------------------------------------------------
  // State
  localparam logic [1:0] S_IDLE       = 2'd0;  // no transfer in flight
  localparam logic [1:0] S_W_WAIT     = 2'd1;  // WRITE: waiting for DATA write frames
  localparam logic [1:0] S_R_PRIME    = 2'd2;  // READ: prefetch read in flight
  localparam logic [1:0] S_R_WAITDATA = 2'd3;  // READ: word ready for DATA read frame

  logic [1:0]  state;
  logic [31:0] count;      // words left in the transfer
  logic [27:0] arg0;
  logic [31:0] arg1;
  logic [31:0] readback;   // prefetched word for DATA reads

  // DATA-write FIFO: the host streams one word per SPI frame, but SDRAM
  // service (init wait, forced refresh bursts) can stall longer than a
  // frame — words queue here between frame commit and SDRAM acceptance.
  // A word committed while the port is busy would otherwise be overwritten.
  localparam int FIFO_DEPTH = 8;
  logic [59:0] fifo_q [0:FIFO_DEPTH-1];   // {word addr, data}
  logic [ 3:0] fifo_cnt;
  logic [ 2:0] fifo_wp, fifo_rp;
  wire         fifo_full = (fifo_cnt == 4'd8);
  // ARG0 is a word address (HOST_IF.md §5); the SDRAM controller port is
  // byte-addressed (chip=addr[27:25], bank=addr[22:21], col=addr[10:2])
  wire [27:0] arg0_byte = {arg0[25:0], 2'b00};

  // Balanced 4x7-bit parallel-prefix incrementer for arg0+1 (avoids 28-deep
  // ripple AND chain on 2x clk_PAD; reused for both arg0++ and sd_addr+4).
  logic [2:0]  arg0_gp;
  logic [3:0]  arg0_gc;
  logic [27:0] arg0_next;
  always_comb begin
    arg0_gp[0] = &arg0[6:0];
    arg0_gp[1] = &arg0[13:7];
    arg0_gp[2] = &arg0[20:14];
    arg0_gc[0] = 1'b1;
    arg0_gc[1] = arg0_gp[0];
    arg0_gc[2] = arg0_gp[0] & arg0_gp[1];
    arg0_gc[3] = arg0_gp[0] & arg0_gp[1] & arg0_gp[2];
    for (int g = 0; g < 4; g++) begin
      arg0_next[g*7 + 0] = arg0[g*7 + 0] ^  arg0_gc[g];
      arg0_next[g*7 + 1] = arg0[g*7 + 1] ^ (arg0_gc[g] &  arg0[g*7 + 0]);
      arg0_next[g*7 + 2] = arg0[g*7 + 2] ^ (arg0_gc[g] & (&arg0[g*7 +: 2]));
      arg0_next[g*7 + 3] = arg0[g*7 + 3] ^ (arg0_gc[g] & (&arg0[g*7 +: 3]));
      arg0_next[g*7 + 4] = arg0[g*7 + 4] ^ (arg0_gc[g] & (&arg0[g*7 +: 4]));
      arg0_next[g*7 + 5] = arg0[g*7 + 5] ^ (arg0_gc[g] & (&arg0[g*7 +: 5]));
      arg0_next[g*7 + 6] = arg0[g*7 + 6] ^ (arg0_gc[g] & (&arg0[g*7 +: 6]));
    end
  end
  wire [27:0] arg0_next_byte = {arg0_next[25:0], 2'b00};

  logic       net_we_q;
  logic       net_sel_q;
  logic [31:0] net_wdata_q;
  assign net_we    = net_we_q;
  assign net_sel   = net_sel_q;
  assign net_wdata = net_wdata_q;
  logic [7:0]  err_q;
  logic        core_rst_n_q;
  logic [25:0] entry_w;

  // Single-writer FIFO bookkeeping: push (WRITE DATA frame) and pop (SDRAM
  // port free) can fire on the same cycle; fifo_cnt must have exactly ONE
  // update site, and a CMD_NOP abort must reset wp/rp together with cnt.
  wire cmd_frame  = frame_done_i && !cmd_rnw_i && (cmd_addr_i == REG_CMD);
  wire data_frame = frame_done_i && !cmd_rnw_i && (cmd_addr_i == REG_DATA);

  // busy while a transfer is in flight or SDRAM traffic is outstanding
  wire busy_c = (state != S_IDLE) || sd_valid || (fifo_cnt != 4'd0);

  wire nop_abort  = cmd_frame && busy_c && (rx_data_i[7:0] == CMD_NOP);
  wire fifo_push  = data_frame && (state == S_W_WAIT) && !fifo_full && !nop_abort;
  wire fifo_pop   = (fifo_cnt != 4'd0) && !sd_valid && !nop_abort;

  assign busy = busy_c;
  assign err  = err_q;
  assign core_rst_n = core_rst_n_q;
  assign entry_pc   = {4'b0000, entry_w, 2'b00};
  assign sd_burst4  = 1'b0;
`ifdef FORMAL
  assign f_state    = state;
  assign f_fifo_cnt = fifo_cnt;
  assign f_fifo_wp  = fifo_wp;
  assign f_fifo_rp  = fifo_rp;
  assign f_arg0     = arg0;
`endif


  // ------------------------------------------------------------------
  // Read data path: drive the SPI tx bus at the command-byte boundary
  // ------------------------------------------------------------------
  always_comb begin
    unique case (cmd_addr_i)
      REG_ID:     tx_data_o = ID_VAL;
      REG_STATUS: tx_data_o = {16'h0, err_q, 4'b0000, core_rst_n_q & done_i, mem_rdy_i, core_rst_n_q, busy_c};
      REG_ARG0:   tx_data_o = {4'b0000, arg0};
      REG_ARG1:   tx_data_o = arg1;
      // §4.1: DATA reads outside a served-transfer window return 0
      REG_DATA:   tx_data_o = (state == S_R_WAITDATA) ? readback : 32'h0;
      // NET ring registers (NET_RING.md §6, space extended)
      REG_NETCFG: tx_data_o = net_cfg_rdata;
      REG_NETCTL: tx_data_o = net_ctrl_rdata;
      default:    tx_data_o = 32'h0;
    endcase
  end

  assign tx_load_o = byte8_i && cmd_rnw_i;

  // ------------------------------------------------------------------
  // Command/frame FSM
  // ------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state        <= S_IDLE;
      count        <= 32'h0;
      arg0         <= 28'h0;
      arg1         <= 32'h0;
      readback     <= 32'h0;
      fifo_cnt     <= 4'h0;
      fifo_wp      <= 3'h0;
      fifo_rp      <= 3'h0;
      err_q        <= 8'h0;
      core_rst_n_q <= 1'b0;   // cores held until the host issues RUN
      entry_w      <= 26'h0;
      sd_valid     <= 1'b0;
      sd_addr      <= 28'h0;
      sd_din       <= 32'h0;
      sd_wmask     <= 4'h0;
      net_we_q     <= 1'b0;
      net_sel_q    <= 1'b0;
      net_wdata_q  <= 32'h0;
    end else begin
      net_we_q <= 1'b0;   // NET_CFG/NET_CTRL writes are single-cycle pulses

      // --------------------------------------------------------------
      // SDRAM handshake return
      // --------------------------------------------------------------
      if (sd_valid && sd_ready) begin
        sd_valid <= 1'b0;
        if (state == S_R_PRIME) begin
          readback <= sd_dout;
          state    <= S_R_WAITDATA;
        end
      end

      // Pop the next queued WRITE word when the SDRAM port is free
      if (fifo_pop) begin
        sd_valid <= 1'b1;
        sd_addr  <= fifo_q[fifo_rp][59:32];   // already byte address
        sd_din   <= fifo_q[fifo_rp][31:0];
        sd_wmask <= 4'hF;
        fifo_rp  <= fifo_rp + 3'd1;
      end

      // --------------------------------------------------------------
      // Command byte boundary (read frames / dispatch bookkeeping)
      // --------------------------------------------------------------
      if (byte8_i && cmd_rnw_i && cmd_addr_i == REG_DATA) begin
        if (state == S_R_WAITDATA) begin
          // host_spi_slave latches readback via tx_load_o on this posedge;
          // start prefetching word k+1 immediately so SDRAM latency overlaps
          // the remaining 40 sclk cycles (dummy byte + 32-bit shift-out).
          arg0  <= arg0_next;
          count <= count - 32'd1;
          if (count > 32'd1) begin
            state    <= S_R_PRIME;
            sd_valid <= 1'b1;
            sd_addr  <= arg0_next_byte;
            sd_wmask <= 4'h0;
            sd_din   <= 32'h0;
          end else begin
            state <= S_IDLE;
          end
        end else if (state == S_R_PRIME) begin
          // shortcut: host streamed a DATA read before the prefetch
          // returned; tx carries stale data. Err so the host re-issues.
          err_q <= ERR_DIR;
        end else if (state == S_W_WAIT) begin
          err_q <= ERR_DIR;   // DATA read during a WRITE
        end else begin
          err_q <= ERR_NO_XFER;
        end
      end

      // --------------------------------------------------------------
      // Full frame boundary
      // --------------------------------------------------------------
      if (frame_done_i) begin
        if (!cmd_rnw_i) begin
          unique case (cmd_addr_i)
            REG_CMD: begin
              if (busy_c && rx_data_i[7:0] == CMD_NOP) begin
                // §4 abort recovery: NOP while BUSY discards the in-flight
                // transfer (an incomplete word frame stored nothing anyway)
                // and flags ERR_CMD_BUSY; sd_valid stays up until the SDRAM
                // handshake returns so an outstanding request is not dropped.
                // fifo_cnt/wp/rp are cleared by the nop_abort block below.
                state <= S_IDLE;
                err_q <= ERR_CMD_BUSY;
              end else if (busy_c) begin
                err_q <= ERR_CMD_BUSY;
              end else begin
                unique case (rx_data_i[7:0])
                  CMD_NOP, CMD_ACK: err_q <= 8'h00;
                  CMD_HALT: begin
                    // DONE requires all lanes and their local transactions
                    // to be quiescent before reset or host port ownership.
                    if (core_rst_n_q && !done_i) begin
                      err_q <= ERR_RUN;
                    end else begin
                      core_rst_n_q <= 1'b0;
                    end
                  end
                  CMD_RUN: begin
                    if (core_rst_n_q) begin
                      err_q <= ERR_RUN;   // already running: HALT first
                    end else if (arg0 >= PROG_END) begin
                      err_q <= ERR_ARG;
                    end else begin
                      entry_w      <= arg0[25:0];
                      core_rst_n_q <= 1'b1;
                    end
                  end
                  CMD_WRITE: begin
                    if (core_rst_n_q) begin
                      err_q <= ERR_RUN;   // §6: WRITE needs cores halted (I$ reset on reload)
                    end else if (arg1 == 32'h0) begin
                      err_q <= ERR_ARG;
                    end else begin
                      state <= S_W_WAIT;
                      count <= arg1;
                    end
                  end
                  CMD_READ: begin
                    if (core_rst_n_q) begin
                      err_q <= ERR_RUN;   // §6: no host SDRAM access while CORES_RUN
                    end else if (arg1 == 32'h0) begin
                      err_q <= ERR_ARG;
                    end else begin
                      state    <= S_R_PRIME;
                      count    <= arg1;
                      sd_valid <= 1'b1;
                      sd_addr  <= arg0_byte;
                      sd_wmask <= 4'h0;
                      sd_din   <= 32'h0;
                    end
                  end
                  default: err_q <= ERR_ILLEGAL;
                endcase
              end
            end

            REG_ARG0: arg0 <= rx_data_i[27:0];
            REG_ARG1: arg1 <= rx_data_i;

            // NET ring registers (NET_RING.md §4): host-only bring-up
            // writes, sidebanded past the SDRAM port. Allowed in any
            // mailbox state; the NI enforces ENABLE=0 for NET_CFG.
            REG_NETCFG: begin
              net_we_q    <= 1'b1;
              net_sel_q   <= 1'b0;
              net_wdata_q <= rx_data_i;
            end
            REG_NETCTL: begin
              net_we_q    <= 1'b1;
              net_sel_q   <= 1'b1;
              net_wdata_q <= rx_data_i;
            end

            REG_DATA: begin
              if (state == S_W_WAIT) begin
                if (fifo_full) begin
                  // host outpaced the SDRAM drain: word lost, host must
                  // NOP-abort and re-issue the remaining transfer (§6)
                  err_q <= ERR_FIFO;
                end else if (fifo_push) begin
                  fifo_q[fifo_wp] <= {arg0_byte, rx_data_i};
                  fifo_wp  <= fifo_wp + 3'd1;
                end
                arg0  <= arg0_next;
                count <= count - 32'd1;
                if (count == 32'd1) state <= S_IDLE;
              end else if (state == S_R_PRIME || state == S_R_WAITDATA) begin
                err_q <= ERR_DIR;   // DATA write during a READ
              end else begin
                err_q <= ERR_NO_XFER;
              end
            end

            default: ; // writes to read-only registers are ignored
          endcase
        end
      end

      // ------------------------------------------------------------
      // FIFO count: exactly one update site (push/pop/abort)
      // ------------------------------------------------------------
      if (nop_abort) begin
        fifo_cnt <= 4'd0;
        fifo_wp  <= 3'd0;
        fifo_rp  <= 3'd0;
      end else begin
        fifo_cnt <= fifo_cnt + {3'b0, fifo_push} - {3'b0, fifo_pop};
      end
    end
  end

endmodule

`default_nettype wire
