// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
//
// chip_gls_tb: Post-PnR Gate-Level Simulation (GLS) testbench for chip_top.nl.v.
// Reuses the exact same pad-level stimulus and golden checks as tb/chip_e2e_tb.sv
// (tb/chip_e2e_env.svh) with ZERO force statements.
//
// Modes:
//   - Zero-delay functional GLS: compile with -DFUNCTIONAL -Dfunctional
//   - SDF-annotated timing GLS : compile with -gspecify -DSDF_ANNOTATE and pass
//     +SDF=<path/to/chip_top__<corner>.sdf>

module chip_gls_tb;

  `include "chip_e2e_env.svh"

  wire clk_pad_w   = clk;
  wire rst_n_pad_w = rst_n;

  chip_top dut (
      .clk_PAD  (clk_pad_w),
      .rst_n_PAD(rst_n_pad_w),
      .input_PAD(input_pad),
      .bidir_PAD(bidir_pad)
  );

`ifdef SDF_ANNOTATE
  string sdf_path;
  initial begin
    if (!$value$plusargs("SDF=%s", sdf_path)) begin
      $fatal(1, "chip_gls_tb: -DSDF_ANNOTATE requires +SDF=<path>");
    end
    $display("--- Annotating SDF: %s ---", sdf_path);
    $sdf_annotate(sdf_path, dut);
    $display("--- SDF annotation done @ %0t ---", $time);
  end
`endif

endmodule

`default_nettype wire
