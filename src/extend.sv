// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

`default_nettype none
`include "core_defines.svh"

module extend (
    input  logic [31:7] instr,
    input  logic [ 2:0] immsrc,
    output logic [31:0] immext
);

  always_comb begin
    case (immsrc)
      `IMMSRC_ITYPE: immext = {{20{instr[31]}}, instr[31:20]};
      `IMMSRC_STYPE: immext = {{20{instr[31]}}, instr[31:25], instr[11:7]};
      `IMMSRC_BTYPE: immext = {{20{instr[31]}}, instr[7:7], instr[30:25], instr[11:8], 1'b0};
      `IMMSRC_JTYPE: immext = {{12{instr[31]}}, instr[19:12], instr[20], instr[30:21], 1'b0};
      `IMMSRC_UTYPE: immext = {instr[31:12], 12'b0};
      default:       immext = 32'b0;
    endcase
  end

endmodule

`default_nettype wire
