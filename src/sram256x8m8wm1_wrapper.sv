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

module sram256x8m8wm1_wrapper (
`ifdef USE_POWER_PINS
    inout  wire        VDD,
    inout  wire        VSS,
`endif
    input  logic       CLK,
    input  logic       CEN,
    input  logic       GWEN,
    input  logic [7:0] WEN,
    input  logic [7:0] A,
    input  logic [7:0] D,
    output logic [7:0] Q
);

`ifdef SRAM_gf180mcu_ocd_ip_sram
  `define GF180
`endif
`ifdef USE_POWER_PINS
  `define GF180
`endif

`ifdef GF180

  // Protect thin-oxide 3.3V SRAM data input pins (D[7:0]) with antenna diodes so
  // vertical Metal4 routing across back-to-back SRAM rows always passes KLayout ANT.16_i.
  genvar gd;
  generate
    for (gd = 0; gd < 8; gd++) begin : gen_ant_d
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__antenna u_ant_d (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .I  (D[gd])
      );
    end
  endgenerate

  (* keep *)
  gf180mcu_ocd_ip_sram__sram256x8m8wm1 u_prim (
`ifdef USE_POWER_PINS
      .VDD (VDD),
      .VSS (VSS),
`endif
      .CLK (CLK),
      .CEN (CEN),
      .GWEN(GWEN),
      .WEN (WEN),
      .A   (A),
      .D   (D),
      .Q   (Q)
  );

`else

  (* ram_style = "block" *)
  logic [7:0] mem   [0:255];
  logic [7:0] q_reg;
  assign Q = q_reg;

  always_ff @(posedge CLK) begin
    if (!CEN) begin
      if (!GWEN) begin  // write cycle: Q undefined
        for (int i = 0; i < 8; i = i + 1) if (!WEN[i]) mem[A][i] <= D[i];
        q_reg <= 8'hXX;
      end else begin  // read cycle
        q_reg <= mem[A];
      end
    end else begin
      q_reg <= 8'hXX;
    end
  end

`endif

endmodule

`default_nettype wire
