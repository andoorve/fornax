// SPDX-License-Identifier: Apache-2.0
/*
 * KianV RISC-V Linux/XV6 SoC
 * RISC-V SoC/ASIC Design
 *
 * Copyright (c) 2025 Hirosh Dabui <hirosh@dabui.de>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

`default_nettype none

module register_file (
    input  logic        clk,
    input  logic        we,
    input  logic [ 4:0] A1,
    input  logic [ 4:0] A1_hi,
    input  logic [ 4:0] A2,
    input  logic [ 4:0] A2_hi,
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

  always_comb begin
    if (A1 == 5'd0) rd1[15:0] = 16'b0;
    else rd1[15:0] = registers[A1][15:0];

    if (A1_hi == 5'd0) rd1[31:16] = 16'b0;
    else rd1[31:16] = registers[A1_hi][31:16];

    if (A2 == 5'd0) rd2[15:0] = 16'b0;
    else rd2[15:0] = registers[A2][15:0];

    if (A2_hi == 5'd0) rd2[31:16] = 16'b0;
    else rd2[31:16] = registers[A2_hi][31:16];
  end

endmodule

`default_nettype wire
