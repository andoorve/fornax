// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

`default_nettype none
`include "core_defines.svh"

module alu (
    input  logic [               31:0] a,
    input  logic [               31:0] b,
    input  logic [`ALU_CTRL_WIDTH-1:0] alucontrol,
    output logic [               31:0] result
);

  logic lt_u;
  logic lt_s;

  assign lt_u = (a < b);
  assign lt_s = (a[31] != b[31]) ? a[31] : lt_u;

  // Explicit 5-stage barrel left shifter: avoids Yosys unconditional `share`
  // pass merging u_alu.$shl with u_fpu.$shl into a cross-op supercell.
  logic [31:0] sll1, sll2, sll4, sll8, sll_res;
  assign sll1    = b[0] ? {a[30:0],    1'b0}  : a;
  assign sll2    = b[1] ? {sll1[29:0], 2'b0}  : sll1;
  assign sll4    = b[2] ? {sll2[27:0], 4'b0}  : sll2;
  assign sll8    = b[3] ? {sll4[23:0], 8'b0}  : sll4;
  assign sll_res = b[4] ? {sll8[15:0], 16'b0} : sll8;

  always_comb begin
    case (alucontrol)
      `ALU_CTRL_AUIPC, `ALU_CTRL_ADD_ADDI: result = a + b;
      `ALU_CTRL_SUB:                       result = a - b;
      `ALU_CTRL_XOR_XORI:                  result = a ^ b;
      `ALU_CTRL_OR_ORI:                    result = a | b;
      `ALU_CTRL_AND_ANDI:                  result = a & b;
      `ALU_CTRL_SLL_SLLI:                  result = sll_res;
      `ALU_CTRL_SRL_SRLI:                  result = a >> b[4:0];
      `ALU_CTRL_SRA_SRAI:                  result = $signed(a) >>> b[4:0];
      `ALU_CTRL_SLT_SLTI:                  result = {31'b0, lt_s};
      `ALU_CTRL_SLTU_SLTIU:                result = {31'b0, lt_u};
      `ALU_CTRL_LUI:                       result = b;
      default:                             result = 32'b0;
    endcase
  end

endmodule

`default_nettype wire
