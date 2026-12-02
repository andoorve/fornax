`default_nettype none `timescale 1ns / 1ps
//
// chip_e2e_tb: Full-chip RTL end-to-end testbench (zero forces).
// Binds src/chip_core.sv to the pad-level harness in tb/chip_e2e_env.svh
// (4x W9825G6KH SDRAMs + async SPI mailbox host BFM + verified spi_mport
// NET loopback on pads 43..46).

module chip_e2e_tb;

  `include "chip_e2e_env.svh"

  // Behavioral padring model connecting chip_core <-> pad wires (matches chip_top)
  wire [51:0] bidir_out, bidir_oe;
  genvar gp;
  generate
    for (gp = 0; gp < 52; gp++) begin : gen_pad
      assign bidir_pad[gp] = bidir_oe[gp] ? bidir_out[gp] : 1'bz;
    end
  endgenerate

  chip_core #(
      .NUM_INPUT_PADS (2),
      .NUM_BIDIR_PADS (52)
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

endmodule

`default_nettype wire
