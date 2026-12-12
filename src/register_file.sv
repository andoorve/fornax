// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

`default_nettype none

module register_file (
    input  logic        clk,
    input  logic        we,
    input  logic [ 1:0] A1_hi,
    input  logic [ 1:0] A2_hi,
    input  logic [11:0] A1_lo_rep,
    input  logic [11:0] A2_lo_rep,
    input  logic [ 4:0] A3,
    input  logic [31:0] wd,
    output logic [31:0] rd1,
    output logic [31:0] rd2
);
  logic [31:0] registers[1:31];

  always_ff @(posedge clk) begin
    if (we && A3 != 5'd0) begin
      registers[A3] <= wd;
    end
  end

  genvar s;
  generate
    for (s = 0; s < 4; s++) begin : gen_slice
      logic [4:0] a1_s, a2_s;
      assign a1_s = {A1_hi, A1_lo_rep[s*3 +: 3]};
      assign a2_s = {A2_hi, A2_lo_rep[s*3 +: 3]};
      assign rd1[s*8 +: 8] = (a1_s != 5'd0) ? registers[a1_s][s*8 +: 8] : 8'b0;
      assign rd2[s*8 +: 8] = (a2_s != 5'd0) ? registers[a2_s][s*8 +: 8] : 8'b0;
    end
  endgenerate

endmodule

`default_nettype wire
