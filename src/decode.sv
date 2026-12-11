// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none
`include "core_defines.svh"

module decode (
    input logic [31:0] instr,

    output logic [`ALU_CTRL_WIDTH-1:0] alu_ctrl,
    output logic [               31:0] imm,

    output logic [4:0] reg_s1,
    output logic [4:0] reg_s2,
    output logic [4:0] reg_d,
    output logic [2:0] funct3,
    output logic       reg_wen,

    output logic rs2_imm_sel,  // 1: ALU operand B = immediate, 0: register rs2
    output logic rs1_pc_sel,   // 1: ALU operand A = PC,         0: register rs1

    output logic is_branch,
    output logic is_jalr,
    output logic is_jal,
    output logic is_load,
    output logic is_store,
    output logic is_scratchpad,
    output logic is_fence_i,
    output logic is_coll,
    output logic [`COLL_OP_WIDTH-1:0] coll_op,
    output logic is_fpu,
    output logic [`FP_OP_WIDTH-1:0] fpu_op,
    output logic is_halt
);

  assign reg_s1 = instr[19:15];
  assign reg_s2 = instr[24:20];
  assign reg_d  = instr[11:7];
  assign funct3 = instr[14:12];

  logic [6:0] opcode;
  assign opcode = instr[6:0];

  logic [6:0] funct7;
  assign funct7 = instr[31:25];

  logic [2:0] imm_src;

  extend imm_ext (
      .instr (instr[31:7]),
      .immsrc(imm_src),
      .immext(imm)
  );

  always_comb begin
    // Defaults
    reg_wen       = 1'b1;
    imm_src       = `IMMSRC_ITYPE;
    alu_ctrl      = `ALU_CTRL_ADD_ADDI;

    rs2_imm_sel   = 1'b0;
    rs1_pc_sel    = 1'b0;
    is_branch     = 1'b0;
    is_jalr       = 1'b0;
    is_jal        = 1'b0;
    is_load       = 1'b0;
    is_store      = 1'b0;
    is_scratchpad = 1'b0;
    is_fence_i    = 1'b0;
    is_coll       = 1'b0;
    coll_op       = `COLL_BARRIER;
    is_fpu        = 1'b0;
    fpu_op        = `FP_ADD;
    is_halt       = 1'b0;

    case (opcode)
      `OP_OP: begin
        case (funct3)
          `F3_OP_ADD:  alu_ctrl = (funct7 == `F7_SUB_SRA) ? `ALU_CTRL_SUB : `ALU_CTRL_ADD_ADDI;
          `F3_OP_SLL:  alu_ctrl = `ALU_CTRL_SLL_SLLI;
          `F3_OP_SLT:  alu_ctrl = `ALU_CTRL_SLT_SLTI;
          `F3_OP_SLTU: alu_ctrl = `ALU_CTRL_SLTU_SLTIU;
          `F3_OP_XOR:  alu_ctrl = `ALU_CTRL_XOR_XORI;
          `F3_OP_SR:   alu_ctrl = (funct7 == `F7_SUB_SRA) ? `ALU_CTRL_SRA_SRAI : `ALU_CTRL_SRL_SRLI;
          `F3_OP_OR:   alu_ctrl = `ALU_CTRL_OR_ORI;
          `F3_OP_AND:  alu_ctrl = `ALU_CTRL_AND_ANDI;
          default:     alu_ctrl = `ALU_CTRL_ADD_ADDI;
        endcase
      end
      `OP_OPIMM: begin
        rs2_imm_sel = 1'b1;
        case (funct3)
          `F3_IMM_ADD:  alu_ctrl = `ALU_CTRL_ADD_ADDI;
          `F3_IMM_SLL:  alu_ctrl = `ALU_CTRL_SLL_SLLI;
          `F3_IMM_SLT:  alu_ctrl = `ALU_CTRL_SLT_SLTI;
          `F3_IMM_SLTU: alu_ctrl = `ALU_CTRL_SLTU_SLTIU;
          `F3_IMM_XOR:  alu_ctrl = `ALU_CTRL_XOR_XORI;
          `F3_IMM_SR:   alu_ctrl = (funct7 == `F7_SRAI) ? `ALU_CTRL_SRA_SRAI : `ALU_CTRL_SRL_SRLI;
          `F3_IMM_OR:   alu_ctrl = `ALU_CTRL_OR_ORI;
          `F3_IMM_AND:  alu_ctrl = `ALU_CTRL_AND_ANDI;
          default:      alu_ctrl = `ALU_CTRL_ADD_ADDI;
        endcase
      end
      `OP_LOAD: begin
        is_load     = 1'b1;
        rs2_imm_sel = 1'b1;
        alu_ctrl    = `ALU_CTRL_ADD_ADDI;  // addr = rs1 + imm
      end
      `OP_LOAD_S: begin
        is_load       = 1'b1;
        is_scratchpad = 1'b1;
        rs2_imm_sel   = 1'b1;
        alu_ctrl      = `ALU_CTRL_ADD_ADDI;  // addr = rs1 + imm
      end
      `OP_STORE: begin
        is_store    = 1'b1;
        reg_wen     = 1'b0;
        imm_src     = `IMMSRC_STYPE;
        rs2_imm_sel = 1'b1;
        alu_ctrl    = `ALU_CTRL_ADD_ADDI;  // addr = rs1 + imm
      end
      `OP_STORE_S: begin
        is_store      = 1'b1;
        is_scratchpad = 1'b1;
        reg_wen       = 1'b0;
        imm_src       = `IMMSRC_STYPE;
        rs2_imm_sel   = 1'b1;
        alu_ctrl      = `ALU_CTRL_ADD_ADDI;  // addr = rs1 + imm
      end
      `OP_BRANCH: begin
        is_branch = 1'b1;
        reg_wen   = 1'b0;
        imm_src   = `IMMSRC_BTYPE;
        case (funct3)
          `F3_BRANCH_BEQ,
          `F3_BRANCH_BNE:  alu_ctrl = `ALU_CTRL_SUB;        // eq = (rs1-rs2)==0
          `F3_BRANCH_BLT,
          `F3_BRANCH_BGE:  alu_ctrl = `ALU_CTRL_SLT_SLTI;   // result[0] = signed lt
          `F3_BRANCH_BLTU,
          `F3_BRANCH_BGEU: alu_ctrl = `ALU_CTRL_SLTU_SLTIU; // result[0] = unsigned lt
          default:         alu_ctrl = `ALU_CTRL_ADD_ADDI;
        endcase
      end
      `OP_JAL: begin
        is_jal      = 1'b1;
        imm_src     = `IMMSRC_JTYPE;
        rs1_pc_sel  = 1'b1;  // target = PC + imm
        rs2_imm_sel = 1'b1;
        alu_ctrl    = `ALU_CTRL_ADD_ADDI;
      end
      `OP_JALR: begin
        is_jalr     = 1'b1;
        rs2_imm_sel = 1'b1;  // target = (rs1 + imm) & ~1
        alu_ctrl    = `ALU_CTRL_ADD_ADDI;
      end
      `OP_LUI: begin
        imm_src     = `IMMSRC_UTYPE;
        rs2_imm_sel = 1'b1;
        alu_ctrl    = `ALU_CTRL_LUI;  // ALU passes operand B through
      end
      `OP_AUIPC: begin
        imm_src     = `IMMSRC_UTYPE;
        rs1_pc_sel  = 1'b1;
        rs2_imm_sel = 1'b1;
        alu_ctrl    = `ALU_CTRL_AUIPC;  // PC + imm
      end
      `OP_FENCE: begin
        reg_wen    = 1'b0;
        is_fence_i = (funct3 == `F3_FENCE_I);
      end
      `OP_COLL: begin
        is_coll = 1'b1;
        coll_op = {funct7[1:0], funct3};
      end
      `OP_FP: begin
        // rs2[0] only carries the W/WU selector on fcvt (and only with
        // rs2[4:1] == 0); for other ops it is the register number's LSB and
        // must read as 0. An fcvt with rs2[4:1] != 0 is an illegal encoding.
        fpu_op = {funct7, funct3, 1'b0};
        if ((funct7 == `F7_FP_F2I) || (funct7 == `F7_FP_I2F)) begin
          if (instr[24:21] == 4'b0000) fpu_op[0] = instr[20];
          else                         fpu_op = 11'h602;  // illegal fcvt alias -> no-op
        end
        case (fpu_op)
          `FP_ADD, `FP_SUB, `ifdef FPU_HW_MUL `FP_MUL, `endif `FP_SGNJ, `FP_SGNJN, `FP_SGNJX,
          `FP_MIN, `FP_MAX, `FP_FLE, `FP_FLT, `FP_FEQ,
          `FP_F2IW, `FP_F2IWU, `FP_I2FW, `FP_I2FWU: begin  // all have rs2[0] masked to 0
            is_fpu  = 1'b1;
            reg_wen = 1'b1;
          end
          default: reg_wen = 1'b0;  // illegal FP encoding -> no-op
        endcase
      end
      `OP_HALT: begin
        // dedicated halt: exactly 0x0000007B stops the lane; any other
        // custom-3 word is an illegal encoding (no-op, no writeback)
        if (instr == 32'h0000_007B) begin
          reg_wen = 1'b0;
          is_halt = 1'b1;
        end else begin
          reg_wen = 1'b0;
        end
      end
      default: begin
        // Illegal/unimplemented opcode: safe no-op (no architectural write)
        reg_wen = 1'b0;
      end
    endcase
  end

endmodule

`default_nettype wire
