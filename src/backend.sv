// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// Decode + Execute + Writeback stage (backend.sv)

`default_nettype none
`include "core_defines.vh"

module backend (
    input wire clk,
    input wire rst_n,

    // From fetch
    input wire [31:0] inst,
    input wire [31:0] pc,

    // From ctlpath
    input wire       reg_wen,
    input wire [1:0] wb_sel,

    // From LSU
    input wire [31:0] lsu_resp_data,

    // To ctlpath / LSU
    output wire [2:0] funct3,
    output wire       reg_wen_dec,
    output wire       is_branch,
    output wire       is_jal,
    output wire       is_jalr,
    output wire       is_load,
    output wire       is_store,
    output wire       is_scratchpad,
    output wire       alu_zero,

    // To fetch
    output wire [31:0] branch_target,

    // To LSU
    output wire [31:0] lsu_addr,
    output wire [31:0] lsu_wdata
);

  wire [`ALU_CTRL_WIDTH-1:0] alu_ctrl;
  wire [               31:0] imm;
  wire [                4:0] reg_s1;
  wire [                4:0] reg_s2;
  wire [                4:0] reg_d;
  wire                       rs2_imm_sel;
  wire                       rs1_pc_sel;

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
      .is_scratchpad(is_scratchpad)
  );

  wire [31:0] rd1;
  wire [31:0] rd2;
  reg  [31:0] wb_data;

  register_file u_regfile (
      .clk(clk),
      .we (reg_wen),
      .A1 (reg_s1),
      .A2 (reg_s2),
      .A3 (reg_d),
      .wd (wb_data),
      .rd1(rd1),
      .rd2(rd2)
  );

  wire [31:0] alu_a = rs1_pc_sel ? pc : rd1;
  wire [31:0] alu_b = rs2_imm_sel ? imm : rd2;
  wire [31:0] alu_result;

  alu u_alu (
      .a         (alu_a),
      .b         (alu_b),
      .alucontrol(alu_ctrl),
      .result    (alu_result),
      .zero      (alu_zero)
  );

  // Branch / jump target address:
  //   - JALR:   (rs1 + imm) & ~1
  //   - BRANCH: pc + imm
  //   - JAL:    pc + imm
  wire [31:0] pc_plus_imm = pc + imm;
  wire [31:0] pc_plus_4 = pc + 32'd4;

  assign branch_target = is_jalr ? {alu_result[31:1], 1'b0} : pc_plus_imm;

  // LSU address and store data
  assign lsu_addr = alu_result;
  assign lsu_wdata = rd2;

  // Writeback mux
  always @* begin
    case (wb_sel)
      `WB_SEL_MEM: wb_data = lsu_resp_data;
      `WB_SEL_PC4: wb_data = pc_plus_4;
      default:     wb_data = alu_result;
    endcase
  end

endmodule

`default_nettype wire
