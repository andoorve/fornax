// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Combinational equivalence proofs for 40 MHz RTL optimizations:
//   1. ALU (5-stage barrel SLL + shared lt_u) vs reference ALU
//   2. FPU S_A 27-bit barrel left shifter vs (v << sh)
//   3. Branch BEQ/BNE direct (rd1 == rd2) vs (alu_result == 0) under real decode
//   4. Cohort fall-through redirect bypass vs full cross_join redirect
//   5. Mailbox 4x7b parallel-prefix incrementer vs arg0+1 and {arg0[25:0],2'b00}+4

`default_nettype none
`include "core_defines.svh"

module opt_equiv_props (
    input logic [31:0] instr,
    input logic [31:0] pc,
    input logic [31:0] rd1,
    input logic [31:0] rd2,
    input logic [`ALU_CTRL_WIDTH-1:0] alu_op,
    input logic [26:0] fpu_v,
    input logic [ 4:0] fpu_sh,
    input logic [27:0] arg0,
    input logic [15:0] cohort_mask_q,
    input logic [ 3:0] lane_done_q,
    input logic [ 3:0] lane_complete_now,
    input logic [ 3:0] halted_next,
    input logic [ 3:0] core_br_taken,
    input logic [ 3:0] cohort_release,
    input logic [31:0] pc0, pc1, pc2, pc3,
    input logic [31:0] bt0, bt1, bt2, bt3,
    input logic [31:0] im0, im1, im2, im3
);

  // ------------------------------------------------------------------
  // 1. ALU equivalence
  // ------------------------------------------------------------------
  logic [31:0] alu_dut_res, alu_ref_res;
  alu u_alu_dut (
      .a         (rd1),
      .b         (rd2),
      .alucontrol(alu_op),
      .result    (alu_dut_res)
  );
  always_comb begin
    case (alu_op)
      `ALU_CTRL_AUIPC, `ALU_CTRL_ADD_ADDI: alu_ref_res = rd1 + rd2;
      `ALU_CTRL_SUB:                       alu_ref_res = rd1 - rd2;
      `ALU_CTRL_XOR_XORI:                  alu_ref_res = rd1 ^ rd2;
      `ALU_CTRL_OR_ORI:                    alu_ref_res = rd1 | rd2;
      `ALU_CTRL_AND_ANDI:                  alu_ref_res = rd1 & rd2;
      `ALU_CTRL_SLL_SLLI:                  alu_ref_res = rd1 << rd2[4:0];
      `ALU_CTRL_SRL_SRLI:                  alu_ref_res = rd1 >> rd2[4:0];
      `ALU_CTRL_SRA_SRAI:                  alu_ref_res = $signed(rd1) >>> rd2[4:0];
      `ALU_CTRL_SLT_SLTI:                  alu_ref_res = {31'b0, ($signed(rd1) < $signed(rd2))};
      `ALU_CTRL_SLTU_SLTIU:                alu_ref_res = {31'b0, (rd1 < rd2)};
      `ALU_CTRL_LUI:                       alu_ref_res = rd2;
      default:                             alu_ref_res = 32'b0;
    endcase
    assert (alu_dut_res == alu_ref_res);
  end

  // ------------------------------------------------------------------
  // 2. FPU S_A 27-bit barrel shifter equivalence
  // ------------------------------------------------------------------
  logic [26:0] s1, s2, s4, s8, s16;
  assign s1  = fpu_sh[0] ? {fpu_v[25:0], 1'b0}  : fpu_v;
  assign s2  = fpu_sh[1] ? {s1[24:0],    2'b0}  : s1;
  assign s4  = fpu_sh[2] ? {s2[22:0],    4'b0}  : s2;
  assign s8  = fpu_sh[3] ? {s4[18:0],    8'b0}  : s4;
  assign s16 = fpu_sh[4] ? {s8[10:0],    16'b0} : s8;
  always_comb assert (s16 == (fpu_v << fpu_sh));

  // ------------------------------------------------------------------
  // 3. Branch BEQ/BNE direct equality equivalence under real decode
  // ------------------------------------------------------------------
  logic [`ALU_CTRL_WIDTH-1:0] dec_alu_ctrl;
  logic [31:0] dec_imm;
  logic [ 4:0] dec_rs1, dec_rs2, dec_rd;
  logic [ 2:0] dec_f3;
  logic dec_rwen, dec_rs2_imm, dec_rs1_pc;
  logic dec_is_br, dec_is_jalr, dec_is_jal, dec_is_ld, dec_is_st;
  logic dec_is_sp, dec_is_fi, dec_is_coll, dec_is_fpu, dec_is_halt;
  logic [`COLL_OP_WIDTH-1:0] dec_coll_op;
  logic [`FP_OP_WIDTH-1:0]   dec_fpu_op;
  decode u_dec (
      .instr        (instr),
      .alu_ctrl     (dec_alu_ctrl),
      .imm          (dec_imm),
      .reg_s1       (dec_rs1),
      .reg_s2       (dec_rs2),
      .reg_d        (dec_rd),
      .funct3       (dec_f3),
      .reg_wen      (dec_rwen),
      .rs2_imm_sel  (dec_rs2_imm),
      .rs1_pc_sel   (dec_rs1_pc),
      .is_branch    (dec_is_br),
      .is_jalr      (dec_is_jalr),
      .is_jal       (dec_is_jal),
      .is_load      (dec_is_ld),
      .is_store     (dec_is_st),
      .is_scratchpad(dec_is_sp),
      .is_fence_i   (dec_is_fi),
      .is_coll      (dec_is_coll),
      .coll_op      (dec_coll_op),
      .is_fpu       (dec_is_fpu),
      .fpu_op       (dec_fpu_op),
      .is_halt      (dec_is_halt)
  );
  logic [31:0] br_alu_res;
  alu u_br_alu (
      .a         (dec_rs1_pc  ? pc      : rd1),
      .b         (dec_rs2_imm ? dec_imm : rd2),
      .alucontrol(dec_alu_ctrl),
      .result    (br_alu_res)
  );
  function automatic logic br_cond(input logic [2:0] f3, input logic eq, input logic lt);
    case (f3)
      `F3_BRANCH_BEQ:  br_cond = eq;
      `F3_BRANCH_BNE:  br_cond = !eq;
      `F3_BRANCH_BLT:  br_cond = lt;
      `F3_BRANCH_BGE:  br_cond = !lt;
      `F3_BRANCH_BLTU: br_cond = lt;
      `F3_BRANCH_BGEU: br_cond = !lt;
      default:         br_cond = 1'b0;
    endcase
  endfunction
  always_comb begin
    assert ((dec_is_br & br_cond(dec_f3, (rd1 == rd2), br_alu_res[0])) ==
            (dec_is_br & br_cond(dec_f3, (br_alu_res == 32'b0), br_alu_res[0])));
  end

  // ------------------------------------------------------------------
  // 4. Cohort redirect equivalence
  // ------------------------------------------------------------------
  logic [31:0] lpc [0:3], lbt [0:3], lim [0:3];
  assign lpc[0] = pc0; assign lpc[1] = pc1; assign lpc[2] = pc2; assign lpc[3] = pc3;
  assign lbt[0] = bt0; assign lbt[1] = bt1; assign lbt[2] = bt2; assign lbt[3] = bt3;
  assign lim[0] = im0; assign lim[1] = im1; assign lim[2] = im2; assign lim[3] = im3;

  logic [ 3:0] eff_br, rel_live, fall_park;
  logic [31:0] fall_pc [0:3], eff_npc [0:3];
  logic [15:0] pair_match, pair_new, fall_pair_ok, fall_join_pair;
  logic [ 3:0] cross_join, fall_join, old_fbt, new_fbt;
  genvar gc, gk;
  generate
    for (gc = 0; gc < 4; gc++) begin : g_c
      assign eff_br[gc]    = !lane_done_q[gc] && core_br_taken[gc];
      assign fall_pc[gc]   = lpc[gc] + 32'd4;
      assign fall_park[gc] = (lim[gc] == fall_pc[gc]);
      assign eff_npc[gc]   = eff_br[gc] ? lbt[gc] : fall_pc[gc];
      assign rel_live[gc]  = cohort_release[gc] && (lane_done_q[gc] || lane_complete_now[gc]) && !halted_next[gc];
      for (gk = 0; gk < 4; gk++) begin : g_k
        assign pair_match[gc*4 + gk] = (gc != gk) && rel_live[gc] && rel_live[gk] &&
            (eff_npc[gk] == eff_npc[gc]) && (eff_br[gk] == eff_br[gc]) &&
            (cohort_mask_q[gc*4 + gk] || ((lim[gc] == eff_npc[gc]) == (lim[gk] == eff_npc[gk])));
        assign pair_new[gc*4 + gk] = pair_match[gc*4 + gk] && !cohort_mask_q[gc*4 + gk];
        assign fall_pair_ok[gc*4 + gk] = (gc != gk) && !cohort_mask_q[gc*4 + gk] &&
            (fall_pc[gk] == fall_pc[gc]) && (fall_park[gc] == fall_park[gk]);
        assign fall_join_pair[gc*4 + gk] = fall_pair_ok[gc*4 + gk] &&
            rel_live[gc] && rel_live[gk] && !eff_br[gc] && !eff_br[gk];
      end
      assign cross_join[gc] = |pair_new[gc*4 +: 4];
      assign fall_join[gc]  = |fall_join_pair[gc*4 +: 4];
      assign old_fbt[gc]    = cohort_release[gc] && (eff_br[gc] || cross_join[gc]);
      assign new_fbt[gc]    = cohort_release[gc] && (eff_br[gc] || fall_join[gc]);
    end
  endgenerate
  always_comb assert (old_fbt == new_fbt);

  // ------------------------------------------------------------------
  // 5. Mailbox 4x7b parallel-prefix incrementer equivalence
  // ------------------------------------------------------------------
  logic [ 2:0] arg0_gp;
  logic [ 3:0] arg0_gc;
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
    assert (arg0_next == (arg0 + 28'd1));
    assert ({arg0_next[25:0], 2'b00} == ({arg0[25:0], 2'b00} + 28'd4));
  end

endmodule

`default_nettype wire
