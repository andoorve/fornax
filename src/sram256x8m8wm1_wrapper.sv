// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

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
