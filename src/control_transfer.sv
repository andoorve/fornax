// RISC-V SiMPLE SV -- control transfer unit
// BSD 3-Clause License
// (c) 2017-2019, Arthur Matos, Marcus Vinicius Lamar, Universidade de Brasília,
//                Marek Materzok, University of Wrocław

`default_nettype none
`include "core_defines.svh"

module control_transfer (
    input  logic       result_equal_zero,
    input  logic       is_branch,
    input  logic [2:0] inst_funct3,
    output logic       take_branch
);

  // Note: alu.sv evaluates each branch comparison (BEQ, BNE, BLT, BGE,
  // BLTU, BGEU) directly into result[0] (1 = condition true) and drives
  // zero = !result[0]. Thus !result_equal_zero indicates condition true.
  always_comb begin
    case (inst_funct3)
      `F3_BRANCH_BEQ,
            `F3_BRANCH_BNE,
            `F3_BRANCH_BLT,
            `F3_BRANCH_BGE,
            `F3_BRANCH_BLTU,
            `F3_BRANCH_BGEU:
      take_branch = is_branch & !result_equal_zero;
      default: take_branch = 1'b0;
    endcase
  end

endmodule

`default_nettype wire
