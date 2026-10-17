// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

module chip_core #(
    parameter integer NUM_INPUT_PADS,
    parameter integer NUM_BIDIR_PADS,
    parameter integer NUM_ANALOG_PADS
) (
`ifdef USE_POWER_PINS
    inout wire VDD,
    inout wire VSS,
`endif

    input logic clk,   // clock
    input logic rst_n, // reset (active low)

    input  logic [NUM_INPUT_PADS-1:0] input_in,  // Input value
    output logic [NUM_INPUT_PADS-1:0] input_pu,  // Pull-up
    output logic [NUM_INPUT_PADS-1:0] input_pd,  // Pull-down

    input  logic [NUM_BIDIR_PADS-1:0] bidir_in,   // Input value
    output logic [NUM_BIDIR_PADS-1:0] bidir_out,  // Output value
    output logic [NUM_BIDIR_PADS-1:0] bidir_oe,   // Output enable
    output logic [NUM_BIDIR_PADS-1:0] bidir_cs,   // Input type (0=CMOS Buffer, 1=Schmitt Trigger)
    output logic [NUM_BIDIR_PADS-1:0] bidir_sl,   // Slew rate (0=fast, 1=slow)
    output logic [NUM_BIDIR_PADS-1:0] bidir_ie,   // Input enable
    output logic [NUM_BIDIR_PADS-1:0] bidir_pu,   // Pull-up
    output logic [NUM_BIDIR_PADS-1:0] bidir_pd,   // Pull-down

    inout wire [NUM_ANALOG_PADS-1:0] analog_io  // Analog
);

  // Disable pull-up and enable pull-down on dedicated inputs
  assign input_pu = '0;
  assign input_pd = {(NUM_INPUT_PADS) {1'b1}};

  // SDRAM interface signals between datapath and sdram_ctrl
  logic [24:0] mem_addr;
  logic [31:0] mem_din;
  logic [ 3:0] mem_wmask;
  logic        mem_valid;
  logic [31:0] mem_dout;
  logic        mem_ready;
  logic        sdram_init_done;

  // External SDRAM pin signals
  logic        sdram_clk;
  logic        sdram_cke;
  logic [ 1:0] sdram_dqm;
  logic [12:0] sdram_addr;
  logic [ 1:0] sdram_ba;
  logic        sdram_csn;
  logic        sdram_wen;
  logic        sdram_rasn;
  logic        sdram_casn;
  logic [15:0] sdram_dq_in;
  logic [15:0] sdram_dq_out;
  logic        sdram_dq_oe;

  // Synchronize and buffer external reset to isolate rst_n_pad/Y from core fanout
  (* keep *)logic        rst_n_q1;
  (* keep *)logic        rst_n_datapath;
  (* keep *)logic        rst_n_sdram;

  always_ff @(posedge clk) begin
    rst_n_q1       <= rst_n;
    rst_n_datapath <= rst_n_q1;
    rst_n_sdram    <= rst_n_q1;
  end

  datapath u_datapath (
      .clk         (clk),
      .rst_n       (rst_n_datapath),
`ifdef USE_POWER_PINS
      .VDD         (VDD),
      .VSS         (VSS),
`endif
      .icache_flush(input_in[0]),
      .sdram_addr  (mem_addr),
      .sdram_din   (mem_din),
      .sdram_wmask (mem_wmask),
      .sdram_valid (mem_valid),
      .sdram_dout  (mem_dout),
      .sdram_ready (mem_ready)
  );

  sdram_ctrl u_sdram_ctrl (
      .clk         (clk),
      .rst_n       (rst_n_sdram),
      .addr        (mem_addr),
      .din         (mem_din),
      .wmask       (mem_wmask),
      .valid       (mem_valid),
      .dout        (mem_dout),
      .ready       (mem_ready),
      .init_done   (sdram_init_done),
      .cfg_wr      (1'b0),
      .cfg_rd      (1'b0),
      .cfg_addr    (6'd0),
      .cfg_wdata   (32'd0),
      .cfg_rdata   (),
      .cfg_done    (),
      .sdram_clk   (sdram_clk),
      .sdram_cke   (sdram_cke),
      .sdram_dqm   (sdram_dqm),
      .sdram_addr  (sdram_addr),
      .sdram_ba    (sdram_ba),
      .sdram_csn   (sdram_csn),
      .sdram_wen   (sdram_wen),
      .sdram_rasn  (sdram_rasn),
      .sdram_casn  (sdram_casn),
      .sdram_dq_in (sdram_dq_in),
      .sdram_dq_out(sdram_dq_out),
      .sdram_dq_oe (sdram_dq_oe)
  );

  // Bidir pad mapping:
  //   [15:0]  : sdram_dq[15:0] (bidirectional)
  //   [28:16] : sdram_addr[12:0]
  //   [30:29] : sdram_ba[1:0]
  //   [32:31] : sdram_dqm[1:0]
  //   [33]    : sdram_csn
  //   [34]    : sdram_rasn
  //   [35]    : sdram_casn
  //   [36]    : sdram_wen
  //   [37]    : sdram_cke
  //   [38]    : sdram_clk
  //   [39]    : sdram_init_done
  assign sdram_dq_in = bidir_in[15:0];

  logic [23:0] sdram_ctrl_pins;
  assign sdram_ctrl_pins = {
    sdram_init_done,
    sdram_clk,
    sdram_cke,
    sdram_wen,
    sdram_casn,
    sdram_rasn,
    sdram_csn,
    sdram_dqm,
    sdram_ba,
    sdram_addr
  };

  assign bidir_oe = {{(NUM_BIDIR_PADS - 16) {1'b1}}, {16{sdram_dq_oe}}};
  assign bidir_cs = '0;
  assign bidir_sl = '0;
  assign bidir_ie = ~bidir_oe;
  assign bidir_pu = '0;
  assign bidir_pd = '0;
  assign bidir_out = {{(NUM_BIDIR_PADS - 40) {1'b0}}, sdram_ctrl_pins, sdram_dq_out};

  logic _unused_ok;
  assign _unused_ok = &{1'b0, input_in[NUM_INPUT_PADS-1:1], bidir_in[NUM_BIDIR_PADS-1:16]};

endmodule

`default_nettype wire
