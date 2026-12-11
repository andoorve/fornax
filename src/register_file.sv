// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

`default_nettype none

module register_file (
    input  logic        clk,
    input  logic        we,
    input  logic [ 4:0] A1,
    input  logic [ 4:0] A2,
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

  assign rd1 = (A1 != 5'd0) ? registers[A1] : 32'b0;
  assign rd2 = (A2 != 5'd0) ? registers[A2] : 32'b0;

endmodule

`default_nettype wire
