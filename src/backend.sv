// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Decode + Execute + Writeback stage (backend.sv)

`default_nettype none
`include "core_defines.svh"

module backend (
    input logic clk,
    input logic rst_n,

    // From fetch
    input logic [31:0] inst,
    input logic [11:0] rf_rs1_lo,
    input logic [11:0] rf_rs2_lo,
    input logic [31:0] pc,

    // From ctlpath
    input logic       reg_wen,
    input logic [2:0] wb_sel,

    // Instruction valid (gates the FPU start handshake)
    input logic       inst_vld,

    // From LSU
    input logic [31:0] lsu_resp_data,

    // From collective interconnect
    input logic [31:0] coll_rdata,

    // To ctlpath / LSU / collective interconnect
    output logic [               2:0] funct3,
    output logic                      reg_wen_dec,
    output logic                      is_branch,
    output logic                      is_jal,
    output logic                      is_jalr,
    output logic                      is_load,
    output logic                      is_store,
    output logic                      is_scratchpad,
    output logic                      is_fence_i,
    output logic                      is_coll,
    output logic [`COLL_OP_WIDTH-1:0] coll_op,
    output logic [              31:0] coll_data,
    output logic [               5:0] coll_meta,
    output logic                      is_fpu,
    output logic                      fpu_busy,
    output logic                      fpu_done,
    output logic                      alu_zero,
    output logic                      is_halt,

    // To fetch
    output logic [31:0] branch_target,

    // To LSU
    output logic [31:0] lsu_addr,
    output logic [31:0] lsu_wdata
);

  logic [`ALU_CTRL_WIDTH-1:0] alu_ctrl;
  logic [               31:0] imm;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [                4:0] reg_s1;
  logic [                4:0] reg_s2;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [                4:0] reg_d;
  logic                       rs2_imm_sel;
  logic                       rs1_pc_sel;
  logic [`FP_OP_WIDTH-1:0]    fpu_op;

  decode u_decode (
      .instr        (inst),
      .alu_ctrl     (alu_ctrl),
      .imm          (imm),
      .reg_s1       (reg_s1),
      .reg_s2       (reg_s2),
      .reg_d        (reg_d),
      .funct3       (funct3),
      .reg_wen      (reg_wen_dec),
      .rs2_imm_sel  (rs2_imm_sel),
      .rs1_pc_sel   (rs1_pc_sel),
      .is_branch    (is_branch),
      .is_jalr      (is_jalr),
      .is_jal       (is_jal),
      .is_load      (is_load),
      .is_store     (is_store),
      .is_scratchpad(is_scratchpad),
      .is_fence_i   (is_fence_i),
      .is_coll      (is_coll),
      .coll_op      (coll_op),
      .is_fpu       (is_fpu),
      .fpu_op       (fpu_op),
      .is_halt      (is_halt)
  );

  logic [31:0] rd1;
  logic [31:0] rd2;
  logic [31:0] wb_data;

  register_file u_regfile (
      .clk      (clk),
      .we       (reg_wen),
      .A1_hi    (reg_s1[4:3]),
      .A2_hi    (reg_s2[4:3]),
      .A1_lo_rep(rf_rs1_lo),
      .A2_lo_rep(rf_rs2_lo),
      .A3       (reg_d),
      .wd       (wb_data),
      .rd1      (rd1),
      .rd2      (rd2)
  );

  logic [31:0] alu_a;
  logic [31:0] alu_b;
  logic [31:0] alu_result;

  assign alu_a = rs1_pc_sel ? pc : rd1;
  assign alu_b = rs2_imm_sel ? imm : rd2;

  alu u_alu (
      .a         (alu_a),
      .b         (alu_b),
      .alucontrol(alu_ctrl),
      .result    (alu_result)
  );

  // Zfinx FP unit: operands are raw bit patterns from the integer regfile
  logic [31:0] fpu_result;
  fpu #(.ENABLE_MUL(`FPU_ENABLE_MUL)) u_fpu (
      .clk    (clk),
      .rst_n  (rst_n),
      .start  (inst_vld & is_fpu),
      .fpu_op (fpu_op),
      .a      (rd1),
      .b      (rd2),
      .result (fpu_result),
      .done   (fpu_done),
      .busy   (fpu_busy)
  );

  // Branch condition resolved through the ALU:
  //   BEQ/BNE: ctrl=SUB,    eq = (rs1-rs2)==0
  //   BLT/BGE: ctrl=SLT,    result[0] = signed lt
  //   BLTU/BGEU: ctrl=SLTU, result[0] = unsigned lt
  logic br_cond_true;

  logic br_eq;
  assign br_eq = (alu_result == 32'b0);  // only meaningful when ctrl==SUB

  always_comb begin
    case (funct3)
      `F3_BRANCH_BEQ:  br_cond_true = br_eq;
      `F3_BRANCH_BNE:  br_cond_true = !br_eq;
      `F3_BRANCH_BLT:  br_cond_true = alu_result[0];
      `F3_BRANCH_BGE:  br_cond_true = !alu_result[0];
      `F3_BRANCH_BLTU: br_cond_true = alu_result[0];
      `F3_BRANCH_BGEU: br_cond_true = !alu_result[0];
      default:         br_cond_true = 1'b0;
    endcase
  end

  assign alu_zero = !br_cond_true;

  // Branch / jump target address:
  //   - FENCE.I: pc + 4
  //   - JALR:    (rs1 + imm) & ~1
  //   - BRANCH:  pc + imm
  //   - JAL:     pc + imm
  logic [31:0] pc_plus_imm;
  logic [31:0] pc_plus_4;

  assign pc_plus_imm = pc + imm;
  assign pc_plus_4 = pc + 32'd4;
  // Halt parks the fetch bus at the halt PC itself (redirection target = pc)
  assign branch_target = is_halt ? pc :
                         is_fence_i ? pc_plus_4 : (is_jalr ? {alu_result[31:1], 1'b0} : pc_plus_imm);

  // LSU address and store data
  assign lsu_addr = alu_result;
  assign lsu_wdata = rd2;

  // Collective interconnect operands (gated by is_coll to isolate rd1/rd2 from global collective crossbar)
  assign coll_data = is_coll ? rd1 : 32'd0;
  assign coll_meta = is_coll ? rd2[5:0] : 6'd0;

  // Writeback mux
  always_comb begin
    case (wb_sel)
      `WB_SEL_MEM:  wb_data = lsu_resp_data;
      `WB_SEL_PC4:  wb_data = pc_plus_4;
      `WB_SEL_COLL: wb_data = coll_rdata;
      `WB_SEL_FPU:  wb_data = fpu_result;
      default:      wb_data = alu_result;
    endcase
  end

endmodule

`default_nettype wire
