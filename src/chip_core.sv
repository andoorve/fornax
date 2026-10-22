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

    inout wire [NUM_ANALOG_PADS-1:0] analog  // Analog
);

  // Disable pull-up and enable pull-down on dedicated inputs
  assign input_pu = '0;
  assign input_pd = '1;

  // SDRAM interface signals between datapath (1x clk_cpu) and sdram_ctrl (2x clk)
  logic [27:0] mem_addr;
  logic [31:0] mem_din;
  logic [ 3:0] mem_wmask;
  logic        dp_mem_valid;
  logic [31:0] dp_mem_dout;
  logic        dp_mem_ready;
  logic        ctrl_mem_valid;
  logic [31:0] ctrl_mem_dout;
  logic        ctrl_mem_ready;
  logic        ready_hold;
  logic [31:0] dout_hold;
  logic        sdram_init_done;
  logic [31:0] cfg_rdata;
  logic        cfg_done;

  // External SDRAM pin signals
  logic        sdram_clk;
  logic        sdram_cke;
  logic [ 1:0] sdram_dqm;
  logic [12:0] sdram_addr;
  logic [ 1:0] sdram_ba;
  logic        sdram_csn;
  logic [ 2:0] sdram_cs_id;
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
  (* keep *)logic        clk_div_en;
  logic        clk_cpu;

  always_ff @(posedge clk) begin
    rst_n_q1       <= rst_n;
    rst_n_datapath <= rst_n_q1;
    rst_n_sdram    <= rst_n_q1;
    if (!rst_n_datapath) begin
      clk_div_en <= 1'b1;
    end else begin
      clk_div_en <= ~clk_div_en;
    end
  end

`ifdef __librelane__
  `define USE_GF180_ICG
`endif
`ifdef SYNTHESIS
  `define USE_GF180_ICG
`endif

`ifdef USE_GF180_ICG
  (* keep *)
  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_cpu_clk_gate (
`ifdef USE_POWER_PINS
      .VDD(VDD),
      .VSS(VSS),
      .VNW(VDD),
      .VPW(VSS),
`endif
      .CLK(clk),
      .E  (clk_div_en),
      .TE (1'b0),
      .Q  (clk_cpu)
  );
`else
  /* verilator lint_off LATCH */
  logic clk_gate_en_lat;
  always_latch begin
    if (!clk) clk_gate_en_lat = clk_div_en;
  end
  /* verilator lint_on LATCH */
  assign clk_cpu = clk & clk_gate_en_lat;
`endif

  // 1:2 clock-ratio handshake bridge (datapath @ 1x clk_cpu <-> sdram_ctrl @ 2x clk)
  logic                  req_valid_2x;
  (* keep *)logic [          27:0] req_addr_2x;
  (* keep *)logic [           2:0] req_chip_b_2x;
  logic [          31:0] req_din_2x;
  logic [           3:0] req_wmask_2x;
  logic                  rst_n_cpu;
  logic                  dp_ready_1x;
  logic [          31:0] dp_dout_1x;

`ifdef USE_GF180_ICG
  genvar gc_ff;
  generate
    for (gc_ff = 0; gc_ff < 3; gc_ff++) begin : gen_chip_ff
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_req_chip_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rst_n_sdram ? mem_addr[25+gc_ff] : 1'b0),
          .Q  (req_chip_b_2x[gc_ff])
      );
    end
  endgenerate
`else
  always_ff @(posedge clk) begin
    if (!rst_n_sdram) req_chip_b_2x <= 3'd0;
    else req_chip_b_2x <= mem_addr[27:25];
  end
`endif

  always_ff @(posedge clk) begin
    if (!rst_n_sdram) begin
      req_valid_2x <= 1'b0;
      req_addr_2x  <= 28'd0;
      req_din_2x   <= 32'd0;
      req_wmask_2x <= 4'd0;
      ready_hold   <= 1'b0;
      dout_hold    <= 32'd0;
    end else begin
      req_valid_2x <= dp_mem_valid && !dp_ready_1x;
      req_addr_2x  <= mem_addr;
      req_din_2x   <= mem_din;
      req_wmask_2x <= mem_wmask;
      if (!req_valid_2x) begin
        ready_hold <= 1'b0;
      end else if (ctrl_mem_ready) begin
        ready_hold <= 1'b1;
        dout_hold  <= ctrl_mem_dout;
      end
    end
  end

  always_ff @(posedge clk_cpu) begin
    rst_n_cpu <= rst_n_datapath;
    if (!rst_n_cpu) begin
      dp_ready_1x <= 1'b0;
      dp_dout_1x  <= 32'd0;
    end else begin
      dp_ready_1x <= ready_hold && !dp_ready_1x;
      dp_dout_1x  <= dout_hold;
    end
  end

  assign ctrl_mem_valid = req_valid_2x && !ready_hold;
  assign dp_mem_ready   = dp_ready_1x;
  assign dp_mem_dout    = dp_dout_1x;

  datapath u_datapath (
      .clk        (clk_cpu),
      .clk_2x     (clk),
      .clk_div_en (clk_div_en),
      .rst_n      (rst_n_datapath),
`ifdef USE_POWER_PINS
      .VDD        (VDD),
      .VSS        (VSS),
`endif
      .sdram_addr (mem_addr),
      .sdram_din  (mem_din),
      .sdram_wmask(mem_wmask),
      .sdram_valid(dp_mem_valid),
      .sdram_dout (dp_mem_dout),
      .sdram_ready(dp_mem_ready)
  );

  sdram_ctrl u_sdram_ctrl (
      .clk         (clk),
      .rst_n       (rst_n_sdram),
      .addr        ({req_chip_b_2x, req_addr_2x[24:0]}),
      .din         (req_din_2x),
      .wmask       (req_wmask_2x),
      .valid       (ctrl_mem_valid),
      .dout        (ctrl_mem_dout),
      .ready       (ctrl_mem_ready),
      .init_done   (sdram_init_done),
      .cfg_wr      (1'b0),
      .cfg_rd      (1'b0),
      .cfg_addr    (6'd0),
      .cfg_wdata   (32'd0),
      .cfg_rdata   (cfg_rdata),
      .cfg_done    (cfg_done),
      .sdram_clk   (sdram_clk),
      .sdram_cke   (sdram_cke),
      .sdram_dqm   (sdram_dqm),
      .sdram_addr  (sdram_addr),
      .sdram_ba    (sdram_ba),
      .sdram_csn   (sdram_csn),
      .sdram_cs_id (sdram_cs_id),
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
  //   [42:40] : sdram_cs_id[2:0]
  assign sdram_dq_in = bidir_in[15:0];

  logic [26:0] sdram_ctrl_pins;
  assign sdram_ctrl_pins = {
    sdram_cs_id,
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
  assign bidir_out = {{(NUM_BIDIR_PADS - 43) {1'b0}}, sdram_ctrl_pins, sdram_dq_out};

  logic _unused_ok;
  assign _unused_ok = &{
    1'b0, input_in, bidir_in[NUM_BIDIR_PADS-1:16], cfg_rdata, cfg_done, req_addr_2x[27:25]
  };

endmodule

`default_nettype wire
