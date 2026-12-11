// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Clean-room behavioral SDR SDRAM simulation model matching the Winbond
// W9825G6KH-5 (4 banks x 8192 rows x 512 cols x 16-bit = 256 Mbit / 32 MB)
// JEDEC SDR SDRAM command protocol and AC timing checks.
//
// Exposes Bank0..Bank3 arrays and timing_errors counter for testbench
// inspection and backdoor verification.

`default_nettype none `timescale 1ns / 1ps

module W9825G6KH (
    inout  wire [15:0] Dq,
    input  wire [12:0] Addr,
    input  wire [ 1:0] Bs,
    input  wire        Clk,
    input  wire        Cke,
    input  wire        Cs_n,
    input  wire        Ras_n,
    input  wire        Cas_n,
    input  wire        We_n,
    input  wire [ 1:0] Dqm
);

  // W9825G6KH-5 (-5 speed grade, CL2/CL3) datasheet AC parameters (ns / ck)
  localparam realtime TRP_NS  = 15.0;  // Precharge command period
  localparam realtime TRCD_NS = 15.0;  // Active to Read/Write delay
  localparam realtime TRC_NS  = 55.0;  // Active to Active / Auto-Refresh cycle
  localparam realtime TRAS_NS = 40.0;  // Active to Precharge command
  localparam realtime TRRD_NS = 10.0;  // Active(a) to Active(b) delay
  localparam realtime TAC_NS  = 4.5;   // Access time from Clk (also gives >tOH hold)
  localparam realtime THZ_NS  = 4.5;   // Data-out high-Z time
  localparam integer  TMRD_CK = 2;     // LMR to command (clocks)
  localparam integer  TWR_CK  = 2;     // Write recovery time (clocks)

  localparam integer MEM_DEPTH = 4194304;  // 8192 rows x 512 cols per bank

  // Backing storage (exposed as Bank0..Bank3 for testbench inspection)
  reg [15:0] Bank0 [0:MEM_DEPTH-1];
  reg [15:0] Bank1 [0:MEM_DEPTH-1];
  reg [15:0] Bank2 [0:MEM_DEPTH-1];
  reg [15:0] Bank3 [0:MEM_DEPTH-1];

  integer timing_errors = 0;

  // Mode register state
  reg [2:0] cas_lat    = 3'd2;
  reg [3:0] burst_len  = 4'd1;
  reg       wr_single  = 1'b0;
  reg       lmr_done   = 1'b0;

  // Per-bank state & timestamps (initialized negative so first commands pass)
  reg        bank_open [0:3];
  reg [12:0] open_row  [0:3];
  realtime   t_act     [0:3];
  realtime   t_pre     [0:3];
  integer    wr_ck_ago [0:3];
  reg        ap_wr_pend[0:3];  // auto-precharge pending after write burst
  integer    ap_wr_cnt [0:3];

  realtime   t_act_any = -1e9;
  realtime   t_ref     = -1e9;
  integer    lmr_ck    = 100;

  // Active write burst state
  reg        wr_active = 1'b0;
  reg [1:0]  wr_bank   = 2'd0;
  reg [12:0] wr_row    = 13'd0;
  reg [8:0]  wr_col    = 9'd0;
  reg [3:0]  wr_rem    = 4'd0;
  reg        wr_ap     = 1'b0;

  // Active read burst generator + CAS pipeline (depth 4 covers CL=2 and CL=3)
  reg        rd_active = 1'b0;
  reg [1:0]  rd_bank   = 2'd0;
  reg [12:0] rd_row    = 13'd0;
  reg [8:0]  rd_col    = 9'd0;
  reg [3:0]  rd_rem    = 4'd0;
  reg        rd_ap     = 1'b0;

  reg        rd_pipe_v   [0:3];
  reg [15:0] rd_pipe_dat [0:3];
  reg [1:0]  dqm_d;

  // Driven DQ output with realistic tAC / tHZ delay
  reg [15:0] dq_drive = 16'hzzzz;
  assign Dq = dq_drive;

  integer bi;
  initial begin
    for (bi = 0; bi < 4; bi = bi + 1) begin
      bank_open[bi]  = 1'b0;
      open_row[bi]   = 13'd0;
      t_act[bi]      = -1e9;
      t_pre[bi]      = -1e9;
      wr_ck_ago[bi]  = 100;
      ap_wr_pend[bi] = 1'b0;
      ap_wr_cnt[bi]  = 0;
      rd_pipe_v[bi]  = 1'b0;
      rd_pipe_dat[bi] = 16'h0;
    end
    dqm_d = 2'b11;
  end

  function automatic [15:0] mem_read(input [1:0] b, input [12:0] r, input [8:0] c);
    begin
      case (b)
        2'd0:    mem_read = Bank0[{r, c}];
        2'd1:    mem_read = Bank1[{r, c}];
        2'd2:    mem_read = Bank2[{r, c}];
        default: mem_read = Bank3[{r, c}];
      endcase
    end
  endfunction

  task automatic mem_write(input [1:0] b, input [12:0] r, input [8:0] c,
                           input [15:0] data, input [1:0] mask);
    reg [15:0] cur;
    begin
      cur = mem_read(b, r, c);
      if (!mask[0]) cur[7:0]  = data[7:0];
      if (!mask[1]) cur[15:8] = data[15:8];
      case (b)
        2'd0:    Bank0[{r, c}] = cur;
        2'd1:    Bank1[{r, c}] = cur;
        2'd2:    Bank2[{r, c}] = cur;
        default: Bank3[{r, c}] = cur;
      endcase
    end
  endtask

  task automatic flag_err(input string msg);
    begin
      $display("[SDRAM TIMING/PROTO ERR] t=%0t: %0s", $time, msg);
      timing_errors = timing_errors + 1;
    end
  endtask

  localparam [2:0] CMD_LMR   = 3'b000;
  localparam [2:0] CMD_REF   = 3'b001;
  localparam [2:0] CMD_PRE   = 3'b010;
  localparam [2:0] CMD_ACT   = 3'b011;
  localparam [2:0] CMD_WRITE = 3'b100;
  localparam [2:0] CMD_READ  = 3'b101;
  localparam [2:0] CMD_NOP   = 3'b111;

  reg [2:0]  cmd;
  reg [15:0] next_dq;
  reg        next_rd_v;
  reg [15:0] next_rd_dat;
  integer    k;
  realtime   now_ns;

  always @(posedge Clk) begin
    if (Cke === 1'b1) begin
      now_ns = $realtime;

      // Advance clock-based recovery counters
      if (lmr_ck < 100) lmr_ck = lmr_ck + 1;
      for (k = 0; k < 4; k = k + 1) begin
        if (wr_ck_ago[k] < 100) wr_ck_ago[k] = wr_ck_ago[k] + 1;
        if (ap_wr_pend[k]) begin
          if (ap_wr_cnt[k] <= 1) begin
            ap_wr_pend[k] = 1'b0;
            bank_open[k]  = 1'b0;
            t_pre[k]      = now_ns;
          end else begin
            ap_wr_cnt[k] = ap_wr_cnt[k] - 1;
          end
        end
      end

      // Decode current command
      cmd = (Cs_n === 1'b0) ? {Ras_n, Cas_n, We_n} : CMD_NOP;

      // Check tMRD on any non-NOP command
      if (cmd != CMD_NOP && lmr_ck < TMRD_CK) begin
        flag_err("tMRD violation after LMR");
      end

      // Ongoing write burst continuation (may be overridden by new CMD below)
      if (wr_active && cmd != CMD_WRITE && cmd != CMD_READ &&
          !(cmd == CMD_PRE && (Addr[10] || Bs == wr_bank))) begin
        mem_write(wr_bank, wr_row, wr_col, Dq, Dqm);
        wr_ck_ago[wr_bank] = 0;
        wr_col = wr_col + 9'd1;
        wr_rem = wr_rem - 4'd1;
        if (wr_rem == 4'd0) begin
          wr_active = 1'b0;
          if (wr_ap) begin
            ap_wr_pend[wr_bank] = 1'b1;
            ap_wr_cnt[wr_bank]  = TWR_CK;
          end
        end
      end

      // Ongoing read burst feed into CAS pipeline (before new CMD override)
      next_rd_v   = 1'b0;
      next_rd_dat = 16'h0;
      if (rd_active && cmd != CMD_READ && cmd != CMD_WRITE &&
          !(cmd == CMD_PRE && (Addr[10] || Bs == rd_bank))) begin
        next_rd_v   = 1'b1;
        next_rd_dat = mem_read(rd_bank, rd_row, rd_col);
        rd_col = rd_col + 9'd1;
        rd_rem = rd_rem - 4'd1;
        if (rd_rem == 4'd0) begin
          rd_active = 1'b0;
          if (rd_ap) begin
            bank_open[rd_bank] = 1'b0;
            t_pre[rd_bank]     = now_ns;
          end
        end
      end

      // Execute new command
      case (cmd)
        CMD_LMR: begin
          for (k = 0; k < 4; k = k + 1) begin
            if (bank_open[k]) flag_err("LMR while bank open");
            if (now_ns - t_pre[k] < TRP_NS - 0.01) flag_err("tRP violation before LMR");
          end
          if (now_ns - t_ref < TRC_NS - 0.01) flag_err("tRFC violation before LMR");
          cas_lat   = Addr[6:4];
          wr_single = Addr[9];
          case (Addr[2:0])
            3'b000:  burst_len = 4'd1;
            3'b001:  burst_len = 4'd2;
            3'b010:  burst_len = 4'd4;
            3'b011:  burst_len = 4'd8;
            default: burst_len = 4'd1;
          endcase
          lmr_done = 1'b1;
          lmr_ck   = 0;
        end

        CMD_REF: begin
          for (k = 0; k < 4; k = k + 1) begin
            if (bank_open[k]) flag_err("AUTO REFRESH while bank open");
            if (now_ns - t_pre[k] < TRP_NS - 0.01) flag_err("tRP violation before REF");
          end
          if (now_ns - t_ref < TRC_NS - 0.01) flag_err("tRFC violation before REF");
          t_ref = now_ns;
        end

        CMD_PRE: begin
          if (Addr[10]) begin
            for (k = 0; k < 4; k = k + 1) begin
              if (bank_open[k]) begin
                if (now_ns - t_act[k] < TRAS_NS - 0.01) flag_err("tRAS violation before PRE ALL");
                if (wr_ck_ago[k] < TWR_CK) flag_err("tWR violation before PRE ALL");
                bank_open[k] = 1'b0;
              end
              t_pre[k] = now_ns;
            end
            wr_active = 1'b0;
            rd_active = 1'b0;
          end else begin
            if (bank_open[Bs]) begin
              if (now_ns - t_act[Bs] < TRAS_NS - 0.01) flag_err("tRAS violation before PRE");
              if (wr_ck_ago[Bs] < TWR_CK) flag_err("tWR violation before PRE");
              bank_open[Bs] = 1'b0;
            end
            t_pre[Bs] = now_ns;
            if (wr_active && wr_bank == Bs) wr_active = 1'b0;
            if (rd_active && rd_bank == Bs) rd_active = 1'b0;
          end
        end

        CMD_ACT: begin
          if (bank_open[Bs]) flag_err("ACTIVATE to already-open bank");
          if (now_ns - t_pre[Bs] < TRP_NS - 0.01) flag_err("tRP violation before ACT");
          if (now_ns - t_act[Bs] < TRC_NS - 0.01) flag_err("tRC violation before ACT");
          if (now_ns - t_ref < TRC_NS - 0.01) flag_err("tRFC violation before ACT");
          if (now_ns - t_act_any < TRRD_NS - 0.01) flag_err("tRRD violation before ACT");
          bank_open[Bs] = 1'b1;
          open_row[Bs]  = Addr;
          t_act[Bs]     = now_ns;
          t_act_any     = now_ns;
        end

        CMD_WRITE: begin
          if (!lmr_done) flag_err("WRITE before LMR");
          if (!bank_open[Bs]) flag_err("WRITE to closed bank");
          if (now_ns - t_act[Bs] < TRCD_NS - 0.01) flag_err("tRCD violation before WRITE");
          rd_active = 1'b0;
          // Beat 0 lands on this posedge
          mem_write(Bs, open_row[Bs], Addr[8:0], Dq, Dqm);
          wr_ck_ago[Bs] = 0;
          if ((wr_single ? 4'd1 : burst_len) > 4'd1) begin
            wr_active = 1'b1;
            wr_bank   = Bs;
            wr_row    = open_row[Bs];
            wr_col    = Addr[8:0] + 9'd1;
            wr_rem    = (wr_single ? 4'd1 : burst_len) - 4'd1;
            wr_ap     = Addr[10];
          end else begin
            wr_active = 1'b0;
            if (Addr[10]) begin
              ap_wr_pend[Bs] = 1'b1;
              ap_wr_cnt[Bs]  = TWR_CK;
            end
          end
        end

        CMD_READ: begin
          if (!lmr_done) flag_err("READ before LMR");
          if (!bank_open[Bs]) flag_err("READ to closed bank");
          if (now_ns - t_act[Bs] < TRCD_NS - 0.01) flag_err("tRCD violation before READ");
          wr_active   = 1'b0;
          next_rd_v   = 1'b1;
          next_rd_dat = mem_read(Bs, open_row[Bs], Addr[8:0]);
          if (burst_len > 4'd1) begin
            rd_active = 1'b1;
            rd_bank   = Bs;
            rd_row    = open_row[Bs];
            rd_col    = Addr[8:0] + 9'd1;
            rd_rem    = burst_len - 4'd1;
            rd_ap     = Addr[10];
          end else begin
            rd_active = 1'b0;
            if (Addr[10]) begin
              bank_open[Bs] = 1'b0;
              t_pre[Bs]     = now_ns;
            end
          end
        end

        default: ;  // NOP / DESELECT
      endcase

      // Shift CAS read pipeline & DQM read-mask pipeline (2-cycle DQM latency)
      for (k = 3; k > 0; k = k - 1) begin
        rd_pipe_v[k]   = rd_pipe_v[k-1];
        rd_pipe_dat[k] = rd_pipe_dat[k-1];
      end
      rd_pipe_v[0]   = next_rd_v;
      rd_pipe_dat[0] = next_rd_dat;

      // Drive DQ at CL-1 pipeline tap (CL=2 -> tap 1, CL=3 -> tap 2).
      // JEDEC read DQM latency is 2 clocks: Dqm sampled at edge T-1 (dqm_d)
      // masks the data driven after edge T for capture at edge T+1.
      next_dq = 16'hzzzz;
      if ((cas_lat == 3'd2 && rd_pipe_v[1]) || (cas_lat == 3'd3 && rd_pipe_v[2])) begin
        reg [15:0] raw_q;
        raw_q = (cas_lat == 3'd3) ? rd_pipe_dat[2] : rd_pipe_dat[1];
        next_dq[7:0]  = dqm_d[0] ? 8'hzz : raw_q[7:0];
        next_dq[15:8] = dqm_d[1] ? 8'hzz : raw_q[15:8];
      end

      dqm_d = Dqm;

      if (next_dq === 16'hzzzz) dq_drive <= #(THZ_NS) 16'hzzzz;
      else                      dq_drive <= #(TAC_NS) next_dq;
    end
  end

endmodule

`default_nettype wire
