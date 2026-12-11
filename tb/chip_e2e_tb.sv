// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
//
// chip_e2e_tb: Full-chip RTL end-to-end testbench (zero forces).
// Binds src/chip_core.sv to the pad-level harness in tb/chip_e2e_env.svh
// (2x W9825G6KH SDRAMs + async SPI mailbox host BFM + verified spi_mport
// NET loopback on input_PAD[5:3] + bidir_PAD[47]).

`define E2E_RTL_REGS
module chip_e2e_tb;

  `include "chip_e2e_env.svh"

  // Behavioral padring model connecting chip_core <-> pad wires (matches chip_top)
  wire [47:0] bidir_out, bidir_oe;
  genvar gp;
  generate
    for (gp = 0; gp < 48; gp++) begin : gen_pad
      assign bidir_pad[gp] = bidir_oe[gp] ? bidir_out[gp] : 1'bz;
    end
  endgenerate

  chip_core #(
      .NUM_INPUT_PADS (6),
      .NUM_BIDIR_PADS (48)
  ) dut (
      .clk      (clk),
      .rst_n    (rst_n),
      .input_in (input_pad),
      .input_pu (),
      .input_pd (),
      .bidir_in (bidir_pad),
      .bidir_out(bidir_out),
      .bidir_oe (bidir_oe),
      .bidir_cs (),
      .bidir_sl (),
      .bidir_ie (),
      .bidir_pu (),
      .bidir_pd ()
  );

  // Expose per-core x1..x31 as scalar wires so Icarus $dumpvars(0) includes
  // them in Surfer VCDs (Icarus omits unpacked register_file arrays).
  genvar gr_c, gr_r;
  generate
    for (gr_c = 0; gr_c < 4; gr_c++) begin : g_vcd_core
      for (gr_r = 1; gr_r < 32; gr_r++) begin : g_vcd_reg
        wire [31:0] x = dut.u_datapath.gen_core[gr_c].u_backend.u_regfile.registers[gr_r];
      end
    end
  endgenerate

endmodule

`default_nettype wire
