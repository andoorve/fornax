// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/sdram_ctrl.sv.
//
// Bus-level SDRAM protocol checker: it watches only the pins, tracks one
// solver-chosen (chip C, bank B) and checks JEDEC-style timing, bank state,
// init sequence, refresh rate, address mapping and the host handshake.
// Because C/B are (* anyconst *) (or fixed per-task via MON_C/MON_B for fast
// symmetry-reduced PDR proofs), a PASS covers chip/bank timing and protocol.
//
// Timing values are the W9825G6KH-5 numbers (CL=2, BL=2).
// They are deliberately NOT taken from sdram_ctrl's own parameters.
//
// shortcut: cfg_* port tied off (as in chip_core); re-check if the cfg port is ever wired up.
// shortcut: read data (dout) is not checked; needs a symbolic memory model + negedge capture.
`default_nettype none

module sdram_ctrl_props #(
    parameter integer F_MAX         = 40,    // MHz, fastest clock: min-delay checks
    parameter integer F_MIN         = 20,    // MHz, slowest clock: refresh-rate check
    parameter integer TREFI_NS      = 7800,  // 64 ms / 8192 rows
    parameter integer TRC_NS        = 55,
    parameter integer TRAS_NS       = 40,
    parameter integer TRCD_NS       = 15,
    parameter integer TRP_NS        = 15,
    parameter integer TRFC_NS       = 55,    // = tRC on W9825G6KH
    parameter integer TWR_CK        = 2,
    parameter integer TRRD_CK       = 2,
    parameter integer TMRD_CK       = 2,
    parameter integer MAX_LATENCY   = 64,    // host request -> final ready, cycles
    parameter integer INIT_WAIT_CYC = 0,     // 0 = full 200 us; small value for fast formal
    parameter integer MON_C         = -1,    // -1 = (* anyconst *), 0..7 = fixed chip
    parameter integer MON_B         = -1,    // -1 = (* anyconst *), 0..3 = fixed bank
    // passed through to the DUT so refresh can be checked at a scaled interval
    parameter integer DUT_TREFI_NS  = TREFI_NS
) (
    input logic        clk,
    input logic        rst_n,
    input logic [27:0] addr,
    input logic [31:0] din,
    input logic [ 3:0] wmask,
    input logic        valid,
    input logic        burst4,
    input logic [15:0] sdram_dq_in
);
  localparam integer CL = 2, BL = 2;  // what the controller programs (CAS=2, BL=2)

  function automatic integer cyc(input integer ns);  // ceil(ns * F_MAX / 1000)
    cyc = (ns * F_MAX + 999) / 1000;
  endfunction

  localparam integer T_RC = cyc(TRC_NS);
  localparam integer T_RAS = cyc(TRAS_NS);
  localparam integer T_RCD = cyc(TRCD_NS);
  localparam integer T_RP = cyc(TRP_NS);
  localparam integer T_RFC = cyc(TRFC_NS);
  localparam integer T_REFI = (TREFI_NS * F_MIN) / 1000;  // floor: worst case
  localparam integer T_INIT = (INIT_WAIT_CYC > 0) ? INIT_WAIT_CYC : (200 * F_MAX);
  // MRS opcode: write burst = programmed BL, CL=2, sequential, BL=2
  localparam logic [12:0] MRS_VAL = 13'b000_0_00_010_0_001;

  // ---------------------------------------------------------------- DUT
  logic [31:0] dout, cfg_rdata;
  logic ready, init_done, cfg_done;
  logic sdram_clk, sdram_cke, sdram_csn, sdram_wen, sdram_rasn, sdram_casn, sdram_dq_oe;
  logic [1:0] sdram_dqm, sdram_ba;
  logic [12:0] sdram_addr;
  logic [2:0] sdram_cs_id;
  logic [15:0] sdram_dq_out;

  logic        f_mon_open;
  logic [12:0] f_mon_row;
  logic [ 4:0] f_mon_state, f_mon_ret_state;
  logic [ 3:0] f_mon_ref_credit;
  logic [15:0] f_mon_ref_timer;

  sdram_ctrl #(
      .TREFI_NS     (DUT_TREFI_NS),
      .INIT_WAIT_CYC(INIT_WAIT_CYC)
  ) dut (
      .clk,
      .rst_n,
      .addr,
      .din,
      .wmask,
      .valid,
      .burst4,
      .dout,
      .ready,
      .init_done,
      .cfg_wr   (1'b0),
      .cfg_rd   (1'b0),
      .cfg_addr (6'd0),
      .cfg_wdata(32'd0),
      .cfg_rdata,
      .cfg_done,
      .sdram_clk,
      .sdram_cke,
      .sdram_dqm,
      .sdram_addr,
      .sdram_ba,
      .sdram_csn,
      .sdram_cs_id,
      .sdram_wen,
      .sdram_rasn,
      .sdram_casn,
      .sdram_dq_in,
      .sdram_dq_out,
      .sdram_dq_oe,
      .f_mon_chip      (C),
      .f_mon_bank      (B),
      .f_mon_open      (f_mon_open),
      .f_mon_row       (f_mon_row),
      .f_mon_state     (f_mon_state),
      .f_mon_ret_state (f_mon_ret_state),
      .f_mon_ref_credit(f_mon_ref_credit),
      .f_mon_ref_timer (f_mon_ref_timer)
  );

  // ---------------------------------------------------------------- reset: once, at step 0
  logic f_live = 1'b0;
  always_ff @(posedge clk) f_live <= 1'b1;
  always_comb assume (rst_n == f_live);

  // ---------------------------------------------------------------- command decode
  wire [3:0] cmd = {sdram_csn, sdram_rasn, sdram_casn, sdram_wen};
  wire is_act = sdram_cke && cmd == 4'b0011;
  wire is_rd = sdram_cke && cmd == 4'b0101;
  wire is_wr = sdram_cke && cmd == 4'b0100;
  wire is_pre = sdram_cke && cmd == 4'b0010;
  wire is_ref = sdram_cke && cmd == 4'b0001;
  wire is_mrs = sdram_cke && cmd == 4'b0000;
  wire is_nop = cmd == 4'b0111 || sdram_csn;
  wire ap = sdram_addr[10];  // auto-precharge (RD/WR) / precharge-all (PRE)

  (* anyconst *) logic [2:0] C_any;
  (* anyconst *) logic [1:0] B_any;
  wire [2:0] C = (MON_C >= 0) ? 3'(MON_C) : C_any;
  wire [1:0] B = (MON_B >= 0) ? 2'(MON_B) : B_any;
  wire on_c = sdram_cs_id == C;
  wire on_cb = on_c && sdram_ba == B;

  // ---------------------------------------------------------------- host contract
  // Controller reads addr/din/wmask/burst4 throughout a transaction, so the host
  // must hold them (and valid) until the final ready (4th ready for burst4).
  logic [1:0] n_ready = 0;
  wire fin = ready && (!burst4 || n_ready == 2'd3);
  logic busy = 1'b0;  // valid was high last cycle and that request has not finished
  logic [27:0] addr_q;
  logic [31:0] din_q;
  logic [3:0] wmask_q;
  logic burst4_q;
  always_ff @(posedge clk) begin
    busy <= f_live && valid && !fin;
    {addr_q, din_q, wmask_q, burst4_q} <= {addr, din, wmask, burst4};
    if (!f_live || fin) n_ready <= 0;
    else if (ready) n_ready <= n_ready + 1'b1;
  end
  always_comb begin
    if (busy)
      assume (valid && addr == addr_q && din == din_q && wmask == wmask_q && burst4 == burst4_q);
    if (valid && burst4) assume (wmask == 0);  // burst4 is read-only (I$ refill)
  end

  // ---------------------------------------------------------------- per-(C,B) bank monitor
  // w_* count down to 0; a command is legal only once its counter reached 0.
  // Loading N-1 at command time t makes the counter hit 0 exactly at t+N.
  logic open = 1'b0;
  logic [12:0] row;
  logic [7:0] w_idle = 0;  // gates ACT / REF / MRS for bank B (tRC, tRP, auto-precharge)
  logic [7:0] w_rw = 0;  // gates READ / WRITE (tRCD)
  logic [7:0] w_pre = 0;  // gates PRE of an open bank (tRAS, tWR, read burst)
  logic [7:0] w_rrd = 0;  // chip C: ACT -> ACT any bank (tRRD)
  logic [7:0] w_ref = 0;  // chip C: REF -> any command (tRFC)
  logic [7:0] w_mrs = 0;  // chip C: MRS -> any command (tMRD)

  function automatic logic [7:0] tick(input logic [7:0] cur, input logic ev, input integer n);
    logic [7:0] d;
    d = (cur != 0) ? cur - 1'b1 : 8'd0;
    tick = (ev && 8'(n - 1) > d) ? 8'(n - 1) : d;
  endfunction

  always_ff @(posedge clk)
    if (f_live) begin
      w_idle <= tick(tick(tick(tick(w_idle,
          on_cb && is_act, T_RC),
          on_c && is_pre && (ap || sdram_ba == B), T_RP),
          on_cb && is_rd && ap, BL + T_RP),
          on_cb && is_wr && ap, BL - 1 + TWR_CK + T_RP);
      w_rw <= tick(w_rw, on_cb && is_act, T_RCD);
      w_pre <= tick(tick(tick(w_pre,
          on_cb && is_act, T_RAS),
          on_cb && is_rd, BL),
          on_cb && is_wr, BL - 1 + TWR_CK);
      w_rrd <= tick(w_rrd, on_c && is_act, TRRD_CK);
      w_ref <= tick(w_ref, on_c && is_ref, T_RFC);
      w_mrs <= tick(w_mrs, on_c && is_mrs, TMRD_CK);

      if (on_cb && is_act) begin
        open <= 1'b1;
        row  <= sdram_addr;
      end
      if ((on_cb && (is_rd || is_wr) && ap) || (on_c && is_pre && (ap || sdram_ba == B)))
        open <= 1'b0;
    end

  always_comb
    if (f_live) begin
      if (on_cb && is_act) assert (!open && w_idle == 0);  // tRC / tRP, bank idle
      if (on_c && is_act) assert (w_rrd == 0);  // tRRD
      if (on_cb && (is_rd || is_wr)) assert (open && w_rw == 0);  // bank active, tRCD
      if (on_c && is_pre && (ap || sdram_ba == B) && open) assert (w_pre == 0);  // tRAS, tWR
      if (on_c && (is_ref || is_mrs)) assert (!open && w_idle == 0);  // all banks idle
      if (on_c && !is_nop) assert (w_ref == 0 && w_mrs == 0);  // tRFC, tMRD
      if (on_c && is_mrs) assert (sdram_addr == MRS_VAL && sdram_ba == 2'b00);

      // Inductive helper assertions tying the pin-level bank monitor to the
      // controller's internal bank table (proved, never assumed — accelerates PDR).
      if (open && !(on_c && is_pre && ap))
        assert (f_mon_open && row == f_mon_row);
      if (!open && !(on_cb && is_act) &&
          !(f_mon_state == 5'd16 && f_mon_ret_state == 5'd7) &&
          f_mon_state != 5'd7 && f_mon_state != 5'd9 && f_mon_state != 5'd2)
        assert (!f_mon_open);
    end

  // ---------------------------------------------------------------- init sequence (chip C)
  logic [15:0] f_cyc = 0;  // cycles since reset, saturating at T_INIT
  logic seen_pre = 1'b0, seen_mrs = 1'b0;
  logic [1:0] n_ref = 0;
  always_ff @(posedge clk)
    if (f_live) begin
      if (f_cyc < 16'(T_INIT)) f_cyc <= f_cyc + 1'b1;
      if (on_c && is_pre && ap) seen_pre <= 1'b1;
      if (on_c && is_ref && seen_pre && n_ref != 2'd2) n_ref <= n_ref + 1'b1;
      if (on_c && is_mrs) seen_mrs <= 1'b1;
    end

  always_comb
    if (f_live) begin
      if (!sdram_cke) assert (is_nop);
      if (!is_nop) assert (f_cyc >= T_INIT);  // 200 us before first command
      if (on_c && (is_act || is_rd || is_wr)) assert (seen_mrs && n_ref == 2'd2);
      if (init_done) assert (seen_mrs && n_ref == 2'd2);
    end

  // ---------------------------------------------------------------- refresh rate (chip C)
  // One refresh owed every tREFI at the slowest clock; at most 8 may be postponed.
  // Early refreshes are not credited, which keeps the check sufficient.
  logic [15:0] refi_cnt = 0;
  logic [4:0] debt = 0;
  logic init_seen = 1'b0;
  always_ff @(posedge clk)
    if (f_live) begin
      if (init_done) init_seen <= 1'b1;
      if (init_seen) begin
        refi_cnt <= (refi_cnt == 16'(T_REFI - 1)) ? 16'd0 : refi_cnt + 1'b1;
        debt <= debt + 5'(refi_cnt == 16'(T_REFI - 1)) - 5'(on_c && is_ref && debt != 0);
      end
    end
`ifndef PROVE_SAFETY_ONLY
  always_comb
    if (f_live) begin
      assert (debt <= 5'd8);
      if (init_seen) begin
        assert ((refi_cnt + f_mon_ref_timer == 16'(T_REFI - 4)) ||
                (refi_cnt + f_mon_ref_timer == 16'(2 * T_REFI - 4)));
        assert (debt <= {1'b0, f_mon_ref_credit} + 5'd1);
      end
    end
`endif

  // ---------------------------------------------------------------- data bus
  logic [CL+BL:1] rd_hist = 0;  // rd_hist[k]: READ (any chip) issued k cycles ago
  logic wr_q = 1'b0;
  always_ff @(posedge clk) begin
    rd_hist <= {rd_hist[CL+BL-1:1], f_live && is_rd};
    wr_q    <= f_live && is_wr;
  end
  wire [CL+BL:0] rd_at = {rd_hist, is_rd};

  always_comb
    if (f_live) begin
      // write data and byte masks (DQM write latency 0)
      if (is_wr) assert (sdram_dq_oe && sdram_dq_out == din[15:0] && sdram_dqm == ~wmask[1:0]);
      if (wr_q) assert (sdram_dq_oe && sdram_dq_out == din[31:16] && sdram_dqm == ~wmask[3:2]);
      if (sdram_dq_oe) assert (is_wr || wr_q);
      // no driving DQ while an SDRAM may return read data
      if (sdram_dq_oe) assert (rd_hist == 0);
      // read data not masked (DQM read latency 2)
      for (int k = CL - 2; k <= CL + BL - 3; k++) if (rd_at[k]) assert (sdram_dqm == 2'b00);
    end

  // ---------------------------------------------------------------- address mapping + handshake
  logic [2:0] n_rd = 0;  // READ commands in the current transaction
  logic n_wr = 1'b0;
  logic [7:0] age = 0;
  always_ff @(posedge clk)
    if (!f_live || fin || !valid) begin
      n_rd <= 0;
      n_wr <= 1'b0;
      age  <= 0;
    end else begin
      n_rd <= n_rd + 3'(is_rd);
      n_wr <= n_wr | is_wr;
      if (init_done && age != 8'hFF) age <= age + 1'b1;
    end

  always_comb
    if (f_live) begin
      if (is_act || is_rd || is_wr)
        assert (valid && sdram_cs_id == addr[27:25] && sdram_ba == addr[22:21]);
      if (is_act) assert (sdram_addr == {addr[24:23], addr[20:10]});
      if (is_rd || is_wr) begin
        assert (sdram_addr[9] == 1'b0 && sdram_addr[0] == 1'b0 && sdram_addr[8:3] == addr[9:4]);
        assert (sdram_addr[2:1] == (burst4 ? n_rd[1:0] : addr[3:2]));
      end
      if (on_cb && (is_rd || is_wr)) assert (row == {addr[24:23], addr[20:10]});
      if (is_rd) assert (wmask == 0 && n_rd < (burst4 ? 3'd4 : 3'd1));
      if (is_wr) assert (wmask != 0 && !n_wr);
      // every ready answers a live request, and the commands really went out
      if (ready) assert (valid && init_done);
      if (fin && wmask != 0) assert (n_wr);
      if (fin && wmask == 0) assert (n_rd == (burst4 ? 3'd4 : 3'd1));
`ifndef PROVE_SAFETY_ONLY
      assert (age < MAX_LATENCY);
`endif
    end

endmodule

`default_nettype wire
