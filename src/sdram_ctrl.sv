// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

`default_nettype none

module sdram_ctrl #(

    parameter integer SDRAM_CLK_FREQ     = 40,  // MHz: FASTEST clock the SDRAM interface will run at
                                                // (sizes min-wait timings: WAIT_200US, tRP, tRCD, tRFC, tMRD).
    parameter integer SDRAM_MIN_CLK_FREQ = 20,  // MHz: SLOWEST clock the SDRAM interface will run at
                                                // (sizes max refresh interval tREFI; over-refreshing at
                                                // higher clocks is safe, under-refreshing loses data).

    parameter integer       TRP_NS   = 15,    // Verified
    parameter integer       TRCD_NS  = 15,    // Verified
    parameter integer       TCH_NS   = 2,     // Verified
    parameter logic   [2:0] CAS      = 3'd2,  // CAS Latency 2
    parameter integer       TRFC_NS  = 66,    // Datasheet TRC_NS = 55
    // parameter integer       TWR_NS   = 15, Deleted
    parameter integer       TREFI_NS = 7800,  // Verified

    parameter integer REF_CREDITS_MAX_DFLT  = 8,
    parameter integer REF_FORCE_THRESH_DFLT = 4,
    parameter integer REF_SOFT_THRESH_DFLT  = 1,

    parameter integer KEEP_OPEN_DFLT = 1,

    parameter integer READ_NEGEDGE_DFLT   = 1,
    parameter integer READ_EXTRA_CYC_DFLT = 0,
    parameter integer INIT_WAIT_CYC       = 0   // 0 = default 200 us at SDRAM_CLK_FREQ
) (
    input logic clk,
    input logic rst_n,

    input  logic [27:0] addr,
    input  logic [31:0] din,
    input  logic [ 3:0] wmask,
    input  logic        valid,
    input  logic        burst4,
    output logic [31:0] dout,
    output logic        ready,
    output logic        init_done,

    input  logic        cfg_wr,
    input  logic        cfg_rd,
    input  logic [ 5:0] cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_done,

    output logic        sdram_clk,
    output logic        sdram_cke,
    output logic [ 1:0] sdram_dqm,
    output logic [12:0] sdram_addr,
    output logic [ 1:0] sdram_ba,
    output logic        sdram_csn,
    output logic [ 2:0] sdram_cs_id,
    output logic        sdram_wen,
    output logic        sdram_rasn,
    output logic        sdram_casn,
    input  logic [15:0] sdram_dq_in,
    output logic [15:0] sdram_dq_out,
    output logic        sdram_dq_oe
`ifdef FORMAL
    ,
    input  logic [ 2:0] f_mon_chip,
    input  logic [ 1:0] f_mon_bank,
    output logic        f_mon_open,
    output logic [12:0] f_mon_row,
    output logic [ 4:0] f_mon_state,
    output logic [ 4:0] f_mon_ret_state,
    output logic [ 3:0] f_mon_ref_credit,
    output logic [15:0] f_mon_ref_timer
`endif
);

  function automatic integer ns2cyc(input integer ns, input integer f_mhz);
    integer num;
    begin
      num = ns * f_mhz + 999;
      ns2cyc = num / 1000;
      if (ns2cyc < 1) ns2cyc = 1;
    end
  endfunction

  localparam integer ONE_US_CYC = SDRAM_CLK_FREQ;
  localparam integer WAIT_200US = (INIT_WAIT_CYC > 0) ? INIT_WAIT_CYC : (200 * ONE_US_CYC);

  localparam integer TRP_CYC_DFLT = (ns2cyc(
      TRP_NS, SDRAM_CLK_FREQ
  ) < 2) ? 2 : ns2cyc(
      TRP_NS, SDRAM_CLK_FREQ
  );
  localparam integer TRCD_CYC_DFLT = (ns2cyc(
      TRCD_NS, SDRAM_CLK_FREQ
  ) < 2) ? 2 : ns2cyc(
      TRCD_NS, SDRAM_CLK_FREQ
  );
  localparam integer TCH_TMP_DFLT = ns2cyc(TCH_NS, SDRAM_CLK_FREQ);
  localparam integer TMRD_CYC_DFLT = (TCH_TMP_DFLT < 2) ? 2 : TCH_TMP_DFLT;
  localparam integer TRFC_CYC_DFLT = ns2cyc(TRFC_NS, SDRAM_CLK_FREQ);
  localparam integer TWR_CYC_DFLT = 2;  // Modified as datasheet uses cyc instead of ns
  localparam integer TDAL_CYC_DFLT = TWR_CYC_DFLT + TRP_CYC_DFLT;
  // Floor division guarantees refresh interval <= TREFI_NS at SDRAM_MIN_CLK_FREQ
  localparam integer TREFI_CYC_DFLT = (TREFI_NS * SDRAM_MIN_CLK_FREQ) / 1000;

  localparam logic [2:0] BURST_LENGTH = 3'b001;  // A[2:0]
  localparam logic ACCESS_TYPE = 1'b0;  // A[3:3]
  // CAS LATENCY A[6:4]
  localparam logic [1:0] OP_MODE = 2'b00;  // A[8:7] UNUSED
  localparam logic NO_WRITE_BURST = 1'b0;  // A[9:9]
  // BS[1:0] and A[12:10] should be 0

  logic [12:0] col_ap;
  logic [12:0] col_ko;
  // Column address: A[9] is unused on 9-bit-column parts (W9825G6KH) and must
  // not mirror row bit addr[10]; keep it 0 so 10-bit-column parts also work.
  assign col_ap = {3'b001, 1'b0, addr[9:2], 1'b0};
  assign col_ko = {3'b000, 1'b0, addr[9:2], 1'b0};

  initial begin
    $display("====================================================");
    $display("SDR SDRAM controller @%0d..%0d MHz (runtime configurable)", SDRAM_MIN_CLK_FREQ,
             SDRAM_CLK_FREQ);
    $display("Power-up wait               : %0d cycles (200 us)", WAIT_200US);

    $display("--- Default timing (ns -> cycles) -----------------");
    $display("tRP   = %0d ns -> %0d cycles", TRP_NS, TRP_CYC_DFLT);
    $display("tRCD  = %0d ns -> %0d cycles", TRCD_NS, TRCD_CYC_DFLT);
    $display("tRFC  = %0d ns -> %0d cycles", TRFC_NS, TRFC_CYC_DFLT);
    $display("tWR   = %0d cycles", TWR_CYC_DFLT);
    $display("tDAL  = tWR+tRP -> %0d cycles", TDAL_CYC_DFLT);
    $display("tMRD  = max(2, %0d) -> %0d cycles", TCH_TMP_DFLT, TMRD_CYC_DFLT);
    $display("tREFI = %0d ns -> %0d cycles", TREFI_NS, TREFI_CYC_DFLT);

    $display("--- Policy / scheduler (defaults) -----------------");
    $display("Row-open policy            : %s",
             (KEEP_OPEN_DFLT != 0) ? "KEEP OPEN" : "CLOSED PAGE");
    $display("Credit max/soft/force      : %0d / %0d / %0d", REF_CREDITS_MAX_DFLT,
             REF_SOFT_THRESH_DFLT, REF_FORCE_THRESH_DFLT);

    $display("Clocking (generic fallback): sdram_clk = ~clk; CAP_READ_NEGEDGE default=%0d",
             READ_NEGEDGE_DFLT);
    $display("See file header for the recommended PLL 0°/180° solution.");

    $display("--- Address mapping -------------------------------");
    $display("chip = addr[27:25] (8 chips, 256 MB total)");
    $display("bank = addr[22:21]");
    $display("row  = {addr[24:23], addr[20:10]}");
    $display("col  = {addr[9:2], A0=0} (BL=2)");
    $display("====================================================");
  end

  localparam logic [3:0] CMD_MRS = 4'b0000;
  localparam logic [3:0] CMD_ACT = 4'b0011;
  localparam logic [3:0] CMD_READ = 4'b0101;
  localparam logic [3:0] CMD_WRITE = 4'b0100;
  localparam logic [3:0] CMD_PRE = 4'b0010;
  localparam logic [3:0] CMD_REF = 4'b0001;
  localparam logic [3:0] CMD_NOP = 4'b0111;

  logic [3:0] command, command_nxt;
  logic cke, cke_nxt;
  logic [1:0] dqm, dqm_nxt;
  logic [12:0] saddr, saddr_nxt;
  logic [1:0] ba, ba_nxt;
  logic [2:0] cs_id, cs_id_nxt;
  logic [2:0] chip_cnt, chip_cnt_nxt;
  logic [15:0] dq, dq_nxt;
  logic oe, oe_nxt;

  assign sdram_clk                                      = ~clk;

  assign sdram_cke                                      = cke;
  assign sdram_addr                                     = saddr;
  assign sdram_dqm                                      = dqm;
  assign {sdram_csn, sdram_rasn, sdram_casn, sdram_wen} = command;
  assign sdram_ba                                       = ba;
  assign sdram_cs_id                                    = cs_id;
  assign sdram_dq_oe                                    = oe;
  assign sdram_dq_out                                   = dq;

  logic [15:0] dq_negedge;
  always_ff @(negedge clk) begin
    dq_negedge <= sdram_dq_in;
  end
  logic [15:0] dq_rd;

  logic [2:0] cap_cas_lat, cap_cas_lat_nxt;
  logic cap_read_negedge, cap_read_negedge_nxt;
  logic [3:0] cap_read_extra_cyc, cap_read_extra_cyc_nxt;
  assign dq_rd = (cap_read_negedge) ? dq_negedge : sdram_dq_in;

  localparam integer STATE_W = 5;
  localparam logic [STATE_W-1:0] RESET = 5'd0;
  localparam logic [STATE_W-1:0] ASSERT_CKE = 5'd1;
  localparam logic [STATE_W-1:0] INIT_PRE_ALL = 5'd2;
  localparam logic [STATE_W-1:0] INIT_REF0 = 5'd3;
  localparam logic [STATE_W-1:0] INIT_REF1 = 5'd4;
  localparam logic [STATE_W-1:0] INIT_MRS = 5'd5;
  localparam logic [STATE_W-1:0] IDLE = 5'd6;
  localparam logic [STATE_W-1:0] ACTIVATE = 5'd7;
  localparam logic [STATE_W-1:0] PRE_BANK = 5'd8;
  localparam logic [STATE_W-1:0] PRE_ALL = 5'd9;
  localparam logic [STATE_W-1:0] REFRESH = 5'd10;
  localparam logic [STATE_W-1:0] READ_CMD = 5'd11;
  localparam logic [STATE_W-1:0] READ_L = 5'd12;
  localparam logic [STATE_W-1:0] READ_H = 5'd13;
  localparam logic [STATE_W-1:0] WRITE_L = 5'd14;
  localparam logic [STATE_W-1:0] WRITE_H = 5'd15;
  localparam logic [STATE_W-1:0] WAIT_STATE = 5'd16;

  logic [STATE_W-1:0] state, state_nxt;
  logic [STATE_W-1:0] ret_state, ret_state_nxt;
  localparam integer WAIT_W = 16;
  logic [WAIT_W-1:0] wait_cnt, wait_cnt_nxt;

  logic        ready_nxt;
  logic [31:0] dout_nxt;
  logic update_ready, update_ready_nxt;
  logic init_done_nxt;
  logic [1:0] rd_beat_cnt, rd_beat_cnt_nxt;
  logic [1:0] cmd_beat_cnt, cmd_beat_cnt_nxt;
  logic cmd_phase, cmd_phase_nxt;

  logic [15:0] ref_timer, ref_timer_nxt;
  logic [3:0] ref_credit, ref_credit_nxt;

  logic [ 2:0] cur_chip_w;
  logic [ 1:0] cur_bank_w;
  logic [12:0] cur_row_w;
  assign cur_chip_w = addr[27:25];
  assign cur_bank_w = addr[22:21];
  assign cur_row_w  = {addr[24:23], addr[20:10]};

  localparam integer NUM_TOTAL_BANKS = 32;  // 8 chips x 4 banks
  logic [NUM_TOTAL_BANKS-1:0] bank_open_valid, bank_open_valid_nxt;
  logic [12:0] open_row          [0:NUM_TOTAL_BANKS-1];
  logic [12:0] open_row_nxt      [0:NUM_TOTAL_BANKS-1];

  // Partition 32-to-1 open_row / bank_open_valid mux into 4 per-bank 8-to-1 muxes
  // with explicit keep barriers so synthesis cannot merge cur_bank_w into the
  // 13-bit comparator tree before the final 4-to-1 bank select.
  (* keep *)logic [ 3:0] bank_open_by_bank;
  (* keep *)logic [ 3:0] row_match_by_bank;
  genvar gb;
  generate
    for (gb = 0; gb < 4; gb++) begin : gen_bank_hit
      (* keep *) logic [12:0] open_row_b;
      assign open_row_b            = open_row[{cur_chip_w, gb[1:0]}];
      assign bank_open_by_bank[gb] = bank_open_valid[{cur_chip_w, gb[1:0]}];
      assign row_match_by_bank[gb] = bank_open_by_bank[gb] && (open_row_b == cur_row_w);
    end
  endgenerate

  (* keep *)logic cur_bank_open;
  (* keep *)logic same_row_hit;
  assign cur_bank_open = bank_open_by_bank[cur_bank_w];
  assign same_row_hit  = row_match_by_bank[cur_bank_w];

  logic [15:0] tim_trp_cyc, tim_trp_cyc_nxt;
  logic [15:0] tim_trcd_cyc, tim_trcd_cyc_nxt;
  logic [15:0] tim_tmrd_cyc, tim_tmrd_cyc_nxt;
  logic [15:0] tim_trfc_cyc, tim_trfc_cyc_nxt;
  logic [15:0] tim_twr_cyc, tim_twr_cyc_nxt;
  logic [15:0] tim_tdal_cyc, tim_tdal_cyc_nxt;
  logic [15:0] tim_trefi_cyc, tim_trefi_cyc_nxt;

  logic pol_keep_open, pol_keep_open_nxt;

  logic [3:0] ref_credits_max, ref_credits_max_nxt;
  logic [3:0] ref_force_thresh, ref_force_thresh_nxt;
  logic [3:0] ref_soft_thresh, ref_soft_thresh_nxt;

  logic ctl_mrs_pulse, ctl_mrs_pulse_nxt;
  logic ctl_reinit_pulse, ctl_reinit_pulse_nxt;

  logic [31:0] cfg_rdata_nxt;
  logic        cfg_done_nxt;

  (* keep *)logic [ 7:0] act_chip_en;
  genvar gc;
  generate
    for (gc = 0; gc < 8; gc++) begin : gen_act_chip_en
      assign act_chip_en[gc] = (state == ACTIVATE) && pol_keep_open && (cur_chip_w == gc[2:0]);
    end
  endgenerate

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state           <= RESET;
      ret_state       <= RESET;
      ready           <= 1'b0;
      init_done       <= 1'b0;
      wait_cnt        <= 0;
      dout            <= 32'h0;
      command         <= CMD_NOP;
      dqm             <= 2'b11;
      dq              <= 16'h0;
      ba              <= 2'b00;
      cs_id           <= 3'd0;
      chip_cnt        <= 3'd0;
      oe              <= 1'b0;
      saddr           <= 13'h0;
      update_ready    <= 1'b0;
      rd_beat_cnt     <= 2'd0;
      cmd_beat_cnt    <= 2'd0;
      cmd_phase       <= 1'b0;
      cke             <= 1'b0;
      cfg_rdata       <= 32'h0;
      cfg_done        <= 1'b0;

      ref_timer       <= TREFI_CYC_DFLT[15:0];
      ref_credit      <= 4'd0;

      bank_open_valid <= '0;
      for (int i = 0; i < NUM_TOTAL_BANKS; i = i + 1) begin
        open_row[i] <= 13'h0000;
      end

      tim_trp_cyc        <= TRP_CYC_DFLT[15:0];
      tim_trcd_cyc       <= TRCD_CYC_DFLT[15:0];
      tim_tmrd_cyc       <= TMRD_CYC_DFLT[15:0];
      tim_trfc_cyc       <= TRFC_CYC_DFLT[15:0];
      tim_twr_cyc        <= TWR_CYC_DFLT[15:0];
      tim_tdal_cyc       <= TDAL_CYC_DFLT[15:0];
      tim_trefi_cyc      <= TREFI_CYC_DFLT[15:0];

      cap_cas_lat        <= CAS[2:0];
      pol_keep_open      <= (KEEP_OPEN_DFLT != 0);
      cap_read_negedge   <= (READ_NEGEDGE_DFLT != 0);
      cap_read_extra_cyc <= READ_EXTRA_CYC_DFLT[3:0];

      ref_credits_max    <= REF_CREDITS_MAX_DFLT[3:0];
      ref_force_thresh   <= REF_FORCE_THRESH_DFLT[3:0];
      ref_soft_thresh    <= REF_SOFT_THRESH_DFLT[3:0];

      ctl_mrs_pulse      <= 1'b0;
      ctl_reinit_pulse   <= 1'b0;

    end else begin
      state           <= state_nxt;
      ret_state       <= ret_state_nxt;
      init_done       <= init_done_nxt;
      ready           <= ready_nxt;
      wait_cnt        <= wait_cnt_nxt;
      dout            <= dout_nxt;
      command         <= command_nxt;
      dqm             <= dqm_nxt;
      dq              <= dq_nxt;
      ba              <= ba_nxt;
      cs_id           <= cs_id_nxt;
      chip_cnt        <= chip_cnt_nxt;
      oe              <= oe_nxt;
      saddr           <= saddr_nxt;
      update_ready    <= update_ready_nxt;
      rd_beat_cnt     <= rd_beat_cnt_nxt;
      cmd_beat_cnt    <= cmd_beat_cnt_nxt;
      cmd_phase       <= cmd_phase_nxt;
      cke             <= cke_nxt;

      ref_timer       <= ref_timer_nxt;
      ref_credit      <= ref_credit_nxt;

      bank_open_valid <= bank_open_valid_nxt;
      for (int i = 0; i < NUM_TOTAL_BANKS; i = i + 1) begin
        open_row[i] <= open_row_nxt[i];
      end

      tim_trp_cyc        <= tim_trp_cyc_nxt;
      tim_trcd_cyc       <= tim_trcd_cyc_nxt;
      tim_tmrd_cyc       <= tim_tmrd_cyc_nxt;
      tim_trfc_cyc       <= tim_trfc_cyc_nxt;
      tim_twr_cyc        <= tim_twr_cyc_nxt;
      tim_tdal_cyc       <= tim_tdal_cyc_nxt;
      tim_trefi_cyc      <= tim_trefi_cyc_nxt;

      cap_cas_lat        <= cap_cas_lat_nxt;
      pol_keep_open      <= pol_keep_open_nxt;
      cap_read_negedge   <= cap_read_negedge_nxt;
      cap_read_extra_cyc <= cap_read_extra_cyc_nxt;

      ref_credits_max    <= ref_credits_max_nxt;
      ref_force_thresh   <= ref_force_thresh_nxt;
      ref_soft_thresh    <= ref_soft_thresh_nxt;

      ctl_mrs_pulse      <= ctl_mrs_pulse_nxt;
      ctl_reinit_pulse   <= ctl_reinit_pulse_nxt;

      cfg_rdata          <= cfg_rdata_nxt;
      cfg_done           <= cfg_done_nxt;
    end
  end

  always_comb begin

    state_nxt           = state;
    init_done_nxt       = init_done;
    ret_state_nxt       = ret_state;
    ready_nxt           = 1'b0;
    wait_cnt_nxt        = wait_cnt;
    dout_nxt            = dout;
    command_nxt         = CMD_NOP;
    dqm_nxt             = dqm;
    cke_nxt             = cke;
    saddr_nxt           = saddr;
    ba_nxt              = ba;
    cs_id_nxt           = cs_id;
    chip_cnt_nxt        = chip_cnt;
    dq_nxt              = dq;
    oe_nxt              = 1'b0;
    update_ready_nxt    = update_ready;
    rd_beat_cnt_nxt     = rd_beat_cnt;
    cmd_beat_cnt_nxt    = cmd_beat_cnt;
    cmd_phase_nxt       = cmd_phase;

    bank_open_valid_nxt = bank_open_valid;
    for (int i = 0; i < NUM_TOTAL_BANKS; i = i + 1) begin
      open_row_nxt[i] = open_row[i];
    end

    // Refresh timer runs continuously (never paused during PRE_ALL/REFRESH)
    // with exact period tim_trefi_cyc so average rate never drifts past tREFI
    // at SDRAM_MIN_CLK_FREQ. Simultaneous timer expiry and REFRESH completion
    // cancel cleanly without losing a credit.
    ref_credit_nxt = ref_credit;
    if (ref_timer <= 16'd1) begin
      ref_timer_nxt = tim_trefi_cyc;
      if (ref_credit < ref_credits_max) ref_credit_nxt = ref_credit + 1'b1;
    end else begin
      ref_timer_nxt = ref_timer - 1'b1;
    end

    tim_trp_cyc_nxt        = tim_trp_cyc;
    tim_trcd_cyc_nxt       = tim_trcd_cyc;
    tim_tmrd_cyc_nxt       = tim_tmrd_cyc;
    tim_trfc_cyc_nxt       = tim_trfc_cyc;
    tim_twr_cyc_nxt        = tim_twr_cyc;
    tim_tdal_cyc_nxt       = tim_tdal_cyc;
    tim_trefi_cyc_nxt      = tim_trefi_cyc;

    cap_cas_lat_nxt        = cap_cas_lat;
    pol_keep_open_nxt      = pol_keep_open;
    cap_read_negedge_nxt   = cap_read_negedge;
    cap_read_extra_cyc_nxt = cap_read_extra_cyc;

    ref_credits_max_nxt    = ref_credits_max;
    ref_force_thresh_nxt   = ref_force_thresh;
    ref_soft_thresh_nxt    = ref_soft_thresh;

    ctl_mrs_pulse_nxt      = ctl_mrs_pulse;
    ctl_reinit_pulse_nxt   = ctl_reinit_pulse;

    cfg_done_nxt           = 1'b0;
    cfg_rdata_nxt          = cfg_rdata;

    if (cfg_wr) begin
      case (cfg_addr)
        6'h00:   tim_trp_cyc_nxt = cfg_wdata[15:0];
        6'h01:   tim_trcd_cyc_nxt = cfg_wdata[15:0];
        6'h02:   tim_tmrd_cyc_nxt = (cfg_wdata[15:0] < 16'd2) ? 16'd2 : cfg_wdata[15:0];
        6'h03:   tim_trfc_cyc_nxt = cfg_wdata[15:0];
        6'h04:   tim_twr_cyc_nxt = cfg_wdata[15:0];
        6'h05:   tim_tdal_cyc_nxt = cfg_wdata[15:0];
        6'h06:   tim_trefi_cyc_nxt = cfg_wdata[15:0];
        6'h07: begin
          cap_cas_lat_nxt   = cfg_wdata[2:0];
          ctl_mrs_pulse_nxt = 1'b1;
        end
        6'h08:   pol_keep_open_nxt = cfg_wdata[0];
        6'h09:   cap_read_negedge_nxt = cfg_wdata[0];
        6'h0A:   cap_read_extra_cyc_nxt = cfg_wdata[3:0];
        6'h0B:   ref_credits_max_nxt = cfg_wdata[3:0];
        6'h0C:   ref_force_thresh_nxt = cfg_wdata[3:0];
        6'h0D:   ref_soft_thresh_nxt = cfg_wdata[3:0];
        6'h10: begin
          if (cfg_wdata[0]) ctl_mrs_pulse_nxt = 1'b1;
          if (cfg_wdata[1]) ctl_reinit_pulse_nxt = 1'b1;
        end
        default: ;
      endcase
      cfg_done_nxt = 1'b1;
    end

    if (cfg_rd) begin
      case (cfg_addr)
        6'h00:   cfg_rdata_nxt = {16'h0, tim_trp_cyc};
        6'h01:   cfg_rdata_nxt = {16'h0, tim_trcd_cyc};
        6'h02:   cfg_rdata_nxt = {16'h0, tim_tmrd_cyc};
        6'h03:   cfg_rdata_nxt = {16'h0, tim_trfc_cyc};
        6'h04:   cfg_rdata_nxt = {16'h0, tim_twr_cyc};
        6'h05:   cfg_rdata_nxt = {16'h0, tim_tdal_cyc};
        6'h06:   cfg_rdata_nxt = {16'h0, tim_trefi_cyc};
        6'h07:   cfg_rdata_nxt = {29'h0, cap_cas_lat};
        6'h08:   cfg_rdata_nxt = {31'h0, pol_keep_open};
        6'h09:   cfg_rdata_nxt = {31'h0, cap_read_negedge};
        6'h0A:   cfg_rdata_nxt = {28'h0, cap_read_extra_cyc};
        6'h0B:   cfg_rdata_nxt = {28'h0, ref_credits_max};
        6'h0C:   cfg_rdata_nxt = {28'h0, ref_force_thresh};
        6'h0D:   cfg_rdata_nxt = {28'h0, ref_soft_thresh};
        6'h11:   cfg_rdata_nxt = {31'h0, init_done};
        default: cfg_rdata_nxt = 32'h0;
      endcase
      cfg_done_nxt = 1'b1;
    end

    case (state)
      RESET: begin
        cke_nxt       = 1'b0;
        chip_cnt_nxt  = 3'd0;
        wait_cnt_nxt  = WAIT_200US[WAIT_W-1:0];
        ret_state_nxt = ASSERT_CKE;
        state_nxt     = WAIT_STATE;
      end
      ASSERT_CKE: begin
        cke_nxt       = 1'b1;
        chip_cnt_nxt  = 3'd0;
        wait_cnt_nxt  = 2;
        ret_state_nxt = INIT_PRE_ALL;
        state_nxt     = WAIT_STATE;
      end
      INIT_PRE_ALL: begin
        command_nxt   = CMD_PRE;
        saddr_nxt[10] = 1'b1;
        cs_id_nxt     = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt        = 3'd0;
          wait_cnt_nxt        = tim_trp_cyc;
          bank_open_valid_nxt = '0;
          ret_state_nxt       = INIT_REF0;
          state_nxt           = WAIT_STATE;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end
      INIT_REF0: begin
        command_nxt = CMD_REF;
        cs_id_nxt   = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt  = 3'd0;
          wait_cnt_nxt  = tim_trfc_cyc;
          ret_state_nxt = INIT_REF1;
          state_nxt     = WAIT_STATE;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end
      INIT_REF1: begin
        command_nxt = CMD_REF;
        cs_id_nxt   = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt  = 3'd0;
          wait_cnt_nxt  = tim_trfc_cyc;
          ret_state_nxt = INIT_MRS;
          state_nxt     = WAIT_STATE;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end
      INIT_MRS: begin
        command_nxt = CMD_MRS;
        saddr_nxt   = {3'b000, NO_WRITE_BURST, OP_MODE, cap_cas_lat, ACCESS_TYPE, BURST_LENGTH};
        cs_id_nxt   = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt  = 3'd0;
          wait_cnt_nxt  = tim_tmrd_cyc;
          ret_state_nxt = IDLE;
          state_nxt     = WAIT_STATE;
          // Don't carry the init-period credit backlog into the first real accesses;
          // it otherwise drains as back-to-back refresh bursts right after init_done.
          ref_credit_nxt = 4'd0;
          ref_timer_nxt  = tim_trefi_cyc;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end
      IDLE: begin
        dqm_nxt          = 2'b11;
        update_ready_nxt = 1'b0;
        init_done_nxt    = 1'b1;

        if (ctl_reinit_pulse) begin
          ctl_reinit_pulse_nxt = 1'b0;
          cke_nxt              = 1'b0;
          chip_cnt_nxt         = 3'd0;
          wait_cnt_nxt         = WAIT_200US[WAIT_W-1:0];
          bank_open_valid_nxt  = '0;
          ret_state_nxt        = ASSERT_CKE;
          state_nxt            = WAIT_STATE;

        end else if (ctl_mrs_pulse) begin
          chip_cnt_nxt = 3'd0;
          if (bank_open_valid != '0) begin
            ret_state_nxt = INIT_MRS;
            state_nxt     = PRE_ALL;
          end else begin
            state_nxt = INIT_MRS;
          end
          ctl_mrs_pulse_nxt = 1'b0;

        end else if (ref_credit >= ref_force_thresh ||
                    (ref_credit >= ref_soft_thresh && !(valid && !ready))) begin
          chip_cnt_nxt = 3'd0;
          if (bank_open_valid != '0) begin
            ret_state_nxt = REFRESH;
            state_nxt     = PRE_ALL;
          end else begin
            state_nxt = REFRESH;
          end

        end else if (valid && !ready) begin
          ba_nxt        = cur_bank_w;
          cs_id_nxt     = cur_chip_w;
          // Pre-load wait_cnt_nxt = tim_trp_cyc and ret_state_nxt = ACTIVATE unconditionally
          // on valid && !ready in IDLE: both are only read in WAIT_STATE (row-conflict precharge);
          // if IDLE transitions to READ_CMD, WRITE_L, or ACTIVATE instead, those states overwrite
          // them before entering WAIT_STATE. Removes same_row_hit from wait_cnt and ret_state cones.
          wait_cnt_nxt  = tim_trp_cyc;
          ret_state_nxt = ACTIVATE;

          if (pol_keep_open) begin
            if (same_row_hit) begin
              if (wmask == 4'b0000) state_nxt = READ_CMD;
              else state_nxt = WRITE_L;
            end else begin
              if (cur_bank_open) begin
                command_nxt   = CMD_PRE;
                saddr_nxt[10] = 1'b0;
                ba_nxt        = cur_bank_w;
                cs_id_nxt     = cur_chip_w;
                state_nxt     = WAIT_STATE;
              end else begin
                state_nxt = ACTIVATE;
              end
            end

          end else begin
            state_nxt = ACTIVATE;
          end
        end
      end

      ACTIVATE: begin
        command_nxt   = CMD_ACT;
        ba_nxt        = cur_bank_w;
        cs_id_nxt     = cur_chip_w;
        saddr_nxt     = cur_row_w;
        wait_cnt_nxt  = tim_trcd_cyc;
        ret_state_nxt = (wmask == 4'b0000) ? READ_CMD : WRITE_L;

        for (int c = 0; c < 8; c++) begin
          if (act_chip_en[c]) begin
            open_row_nxt[{c[2:0], cur_bank_w}]        = cur_row_w;
            bank_open_valid_nxt[{c[2:0], cur_bank_w}] = 1'b1;
          end
        end
        state_nxt = WAIT_STATE;
      end

      READ_CMD: begin
        command_nxt = CMD_READ;
        dqm_nxt = 2'b00;
        ba_nxt = cur_bank_w;
        cs_id_nxt = cur_chip_w;
        saddr_nxt = burst4 ? {3'b000, 1'b0, addr[9:4], 3'b000} : (pol_keep_open ? col_ko : col_ap);
        rd_beat_cnt_nxt = 2'd0;
        cmd_beat_cnt_nxt = burst4 ? 2'd1 : 2'd0;
        cmd_phase_nxt = 1'b0;
        wait_cnt_nxt = 16'(cap_cas_lat) + 16'(cap_read_extra_cyc);
        ret_state_nxt = READ_L;
        state_nxt = WAIT_STATE;
      end

      READ_L: begin
        dqm_nxt        = 2'b00;
        dout_nxt[15:0] = dq_rd;
        state_nxt      = READ_H;
      end

      READ_H: begin
        dqm_nxt         = 2'b00;
        dout_nxt[31:16] = dq_rd;
        if (burst4 && (rd_beat_cnt != 2'd3)) begin
          ready_nxt       = 1'b1;
          rd_beat_cnt_nxt = rd_beat_cnt + 2'd1;
          state_nxt       = READ_L;
        end else begin
          rd_beat_cnt_nxt  = 2'd0;
          wait_cnt_nxt     = pol_keep_open ? 16'd1 : tim_trp_cyc;
          ready_nxt        = burst4;
          update_ready_nxt = !burst4;
          ret_state_nxt    = IDLE;
          state_nxt        = WAIT_STATE;
        end
      end

      WRITE_L: begin
        command_nxt = CMD_WRITE;
        dqm_nxt     = ~wmask[1:0];
        ba_nxt      = cur_bank_w;
        cs_id_nxt   = cur_chip_w;
        saddr_nxt   = pol_keep_open ? col_ko : col_ap;
        dq_nxt      = din[15:0];
        oe_nxt      = 1'b1;
        state_nxt   = WRITE_H;
      end

      WRITE_H: begin
        command_nxt      = CMD_NOP;
        dqm_nxt          = ~wmask[3:2];
        ba_nxt           = cur_bank_w;
        cs_id_nxt        = cur_chip_w;
        saddr_nxt        = pol_keep_open ? col_ko : col_ap;
        dq_nxt           = din[31:16];
        oe_nxt           = 1'b1;

        wait_cnt_nxt     = pol_keep_open ? tim_twr_cyc : tim_tdal_cyc;
        update_ready_nxt = 1'b1;
        ret_state_nxt    = IDLE;
        state_nxt        = WAIT_STATE;
      end

      PRE_BANK: begin
        // Unreachable (row-conflict precharge is fused into IDLE/WAIT_STATE);
        // kept as a safety landing state.
        command_nxt   = CMD_PRE;
        saddr_nxt[10] = 1'b0;
        cs_id_nxt     = cur_chip_w;
        wait_cnt_nxt  = tim_trp_cyc;
        ret_state_nxt = IDLE;
        state_nxt     = WAIT_STATE;
      end
      PRE_ALL: begin
        command_nxt   = CMD_PRE;
        saddr_nxt[10] = 1'b1;
        cs_id_nxt     = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt        = 3'd0;
          wait_cnt_nxt        = tim_trp_cyc;
          bank_open_valid_nxt = '0;
          state_nxt           = WAIT_STATE;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end

      REFRESH: begin
        command_nxt = CMD_REF;
        cs_id_nxt   = chip_cnt;
        if (chip_cnt == 3'd7) begin
          chip_cnt_nxt   = 3'd0;
          wait_cnt_nxt   = tim_trfc_cyc;
          ref_credit_nxt = (ref_credit_nxt != 0) ? (ref_credit_nxt - 1'b1) : 4'd0;
          ret_state_nxt  = IDLE;
          state_nxt      = WAIT_STATE;
        end else begin
          chip_cnt_nxt = chip_cnt + 3'd1;
        end
      end

      WAIT_STATE: begin
        command_nxt  = CMD_NOP;
        wait_cnt_nxt = wait_cnt - 1'b1;
        if (wait_cnt == 1) begin
          state_nxt = ret_state;
          if (ret_state == IDLE && update_ready) begin
            update_ready_nxt = 1'b0;
            ready_nxt        = 1'b1;
          end
        end
      end

      default: begin
        state_nxt = IDLE;
      end
    endcase

    if (cmd_beat_cnt != 2'd0) begin
      if (!cmd_phase) begin
        cmd_phase_nxt = 1'b1;
      end else begin
        command_nxt = CMD_READ;
        dqm_nxt = 2'b00;
        ba_nxt = cur_bank_w;
        cs_id_nxt = cur_chip_w;
        saddr_nxt = {
          2'b00, (!pol_keep_open && (cmd_beat_cnt == 2'd3)), 1'b0, addr[9:4], cmd_beat_cnt, 1'b0
        };
        cmd_phase_nxt = 1'b0;
        cmd_beat_cnt_nxt = cmd_beat_cnt + 2'd1;
      end
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, addr[1:0], cfg_wdata[31:16]};

`ifdef FORMAL
  assign f_mon_open       = bank_open_valid[{f_mon_chip, f_mon_bank}];
  assign f_mon_row        = open_row[{f_mon_chip, f_mon_bank}];
  assign f_mon_state      = state;
  assign f_mon_ret_state  = ret_state;
  assign f_mon_ref_credit = ref_credit;
  assign f_mon_ref_timer  = ref_timer;
`endif

endmodule

`default_nettype wire
