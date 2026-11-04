// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// Fast Collective Interconnect for 4 cores (2-cycle registered-input shared ALU).
// A group (coll_meta[3:0] mask, 0 = all) fires once every member core requests the same mask;
// the lowest ready core leads and its op is applied. COLL_CORE_ID completes locally.

`default_nettype none

`include "core_defines.svh"

module collective #(
    parameter integer NUM_CORES = 4  // fixed: pairwise compare tree and masks assume 4
) (
    input  logic                                     clk,
    input  logic                                     rst_n,
    input  logic [NUM_CORES-1:0]                     inst_vld,
    input  logic [NUM_CORES-1:0]                     is_coll,
    input  logic [NUM_CORES-1:0][`COLL_OP_WIDTH-1:0] coll_op,
    input  logic [NUM_CORES-1:0][              31:0] coll_data,
    input  logic [NUM_CORES-1:0][               5:0] coll_meta,
    output logic [NUM_CORES-1:0][              31:0] coll_rdata,
    output logic [NUM_CORES-1:0]                     coll_ready
);

  initial begin
    if (NUM_CORES != 4) $fatal(1, "collective: NUM_CORES (%0d) must be 4.", NUM_CORES);
  end

  genvar c;

  logic [               3:0] coll_eff_mask    [0:NUM_CORES-1];
  logic [               1:0] coll_src_core    [0:NUM_CORES-1];
  logic [     NUM_CORES-1:0] coll_req;
  logic [     NUM_CORES-1:0] coll_group_rdy;
  logic [               1:0] coll_lead_core;
  logic [               3:0] coll_active_mask;
  logic [`COLL_OP_WIDTH-1:0] coll_active_op;
  logic [              31:0] coll_shared_res;

  (* keep *)logic [     NUM_CORES-1:0] coll_done_q;
  (* keep *)logic [               3:0] coll_mask_q;
  (* keep *)logic [`COLL_OP_WIDTH-1:0] coll_op_q;
  (* keep *)logic [              31:0] coll_data_q      [0:NUM_CORES-1];
  (* keep *)logic [               1:0] coll_src_q       [0:NUM_CORES-1];
  (* keep *)logic [              31:0] coll_cmp01_q;
  (* keep *)logic [              31:0] coll_cmp23_q;

  // Per-core pre-flipped comparator operands (depend only on local coll_op[c] and coll_data[c],
  // NOT on rd2/coll_meta/coll_group_rdy) so pairwise 32-bit comparisons ge_01 and ge_23 run
  // in parallel with rd2 regfile read and barrier matching in Stage 1.
  (* keep *)logic [              31:0] coll_cmp_in      [0:NUM_CORES-1];
  (* keep *)logic                      coll_ge_01;
  (* keep *)logic                      coll_ge_23;

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_coll_meta
      logic        c_signed_cmp;
      logic        c_min_cmp;
      logic [31:0] c_flip_mask;

      assign c_signed_cmp = (coll_op[c] == `COLL_MAX) || (coll_op[c] == `COLL_MIN);
      assign c_min_cmp = (coll_op[c] == `COLL_MIN) || (coll_op[c] == `COLL_MINU);
      assign c_flip_mask = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
      assign coll_cmp_in[c] = coll_data[c] ^ c_flip_mask;

      assign coll_eff_mask[c] = (coll_meta[c][3:0] == 4'b0000) ? 4'b1111 : coll_meta[c][3:0];
      assign coll_src_core[c] = coll_meta[c][5:4];
      assign coll_req[c]      = inst_vld[c] && is_coll[c] && (coll_op[c] != `COLL_CORE_ID) && !coll_done_q[c];
    end
  endgenerate

  assign coll_ge_01 = (coll_cmp_in[0] >= coll_cmp_in[1]);
  assign coll_ge_23 = (coll_cmp_in[2] >= coll_cmp_in[3]);

  always_comb begin
    for (int i = 0; i < NUM_CORES; i++) begin
      if (coll_req[i] && coll_eff_mask[i][i]) begin
        coll_group_rdy[i] = 1'b1;
        for (int k = 0; k < NUM_CORES; k++) begin
          if (coll_eff_mask[i][k] && (!coll_req[k] || (coll_eff_mask[k] != coll_eff_mask[i]))) begin
            coll_group_rdy[i] = 1'b0;
          end
        end
      end else begin
        coll_group_rdy[i] = 1'b0;
      end
    end

    if (coll_group_rdy[0]) begin
      coll_lead_core   = 2'd0;
      coll_active_mask = coll_eff_mask[0];
    end else if (coll_group_rdy[1]) begin
      coll_lead_core   = 2'd1;
      coll_active_mask = coll_eff_mask[1];
    end else if (coll_group_rdy[2]) begin
      coll_lead_core   = 2'd2;
      coll_active_mask = coll_eff_mask[2];
    end else if (coll_group_rdy[3]) begin
      coll_lead_core   = 2'd3;
      coll_active_mask = coll_eff_mask[3];
    end else begin
      coll_lead_core   = 2'd0;
      coll_active_mask = 4'b0000;
    end

    coll_active_op = coll_op[coll_lead_core];

    for (int i = 0; i < NUM_CORES; i++) begin
      if (coll_op[i] == `COLL_CORE_ID) begin
        coll_ready[i] = 1'b1;
      end else begin
        coll_ready[i] = coll_done_q[i];
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      coll_done_q  <= 4'b0000;
      coll_mask_q  <= 4'b0000;
      coll_op_q    <= {`COLL_OP_WIDTH{1'b0}};
      coll_cmp01_q <= 32'd0;
      coll_cmp23_q <= 32'd0;
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= 32'd0;
        coll_src_q[k]  <= 2'd0;
      end
    end else if (|coll_group_rdy) begin
      logic in_and_op;
      logic sel_c0;
      logic sel_c2;

      in_and_op = (coll_active_op == `COLL_AND);
      sel_c0    = coll_active_mask[0] && (!coll_active_mask[1] || coll_ge_01);
      sel_c2    = coll_active_mask[2] && (!coll_active_mask[3] || coll_ge_23);

      coll_done_q  <= coll_active_mask;
      coll_mask_q  <= coll_active_mask;
      coll_op_q    <= coll_active_op;
      coll_cmp01_q <= sel_c0 ? coll_cmp_in[0] : (coll_active_mask[1] ? coll_cmp_in[1] : 32'd0);
      coll_cmp23_q <= sel_c2 ? coll_cmp_in[2] : (coll_active_mask[3] ? coll_cmp_in[3] : 32'd0);
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= coll_active_mask[k] ? coll_data[k] : {32{in_and_op}};
        coll_src_q[k]  <= coll_src_core[k];
      end
    end else begin
      coll_done_q <= 4'b0000;
    end
  end

  always_comb begin
    logic        is_signed_cmp;
    logic        is_min_cmp;
    logic [31:0] flip_mask;
    logic        ge_final;
    logic        sel_01;
    logic [31:0] k_best;

    is_signed_cmp = (coll_op_q == `COLL_MAX) || (coll_op_q == `COLL_MIN);
    is_min_cmp    = (coll_op_q == `COLL_MIN) || (coll_op_q == `COLL_MINU);
    flip_mask     = {is_signed_cmp ^ is_min_cmp, {31{is_min_cmp}}};

    ge_final      = (coll_cmp01_q >= coll_cmp23_q);
    sel_01        = (|coll_mask_q[1:0]) && (!(|coll_mask_q[3:2]) || ge_final);
    k_best        = sel_01 ? coll_cmp01_q : coll_cmp23_q;

    case (coll_op_q)
      `COLL_BARRIER: coll_shared_res = {28'd0, coll_mask_q};
      `COLL_ADD:
      coll_shared_res = (coll_data_q[0] + coll_data_q[1]) + (coll_data_q[2] + coll_data_q[3]);
      `COLL_MAX, `COLL_MIN, `COLL_MAXU, `COLL_MINU: coll_shared_res = k_best ^ flip_mask;
      `COLL_XOR:
      coll_shared_res = (coll_data_q[0] ^ coll_data_q[1]) ^ (coll_data_q[2] ^ coll_data_q[3]);
      `COLL_OR:
      coll_shared_res = (coll_data_q[0] | coll_data_q[1]) | (coll_data_q[2] | coll_data_q[3]);
      `COLL_AND:
      coll_shared_res = (coll_data_q[0] & coll_data_q[1]) & (coll_data_q[2] & coll_data_q[3]);
      `COLL_BALLOT:
      coll_shared_res = {
        28'd0,
        coll_data_q[3] != 32'd0,
        coll_data_q[2] != 32'd0,
        coll_data_q[1] != 32'd0,
        coll_data_q[0] != 32'd0
      };
      `COLL_ALLGATHER_B:
      coll_shared_res = {
        coll_data_q[3][7:0], coll_data_q[2][7:0], coll_data_q[1][7:0], coll_data_q[0][7:0]
      };
      default: coll_shared_res = 32'd0;
    endcase

    for (int i = 0; i < NUM_CORES; i++) begin
      logic [1:0] s;
      s = coll_src_q[i];
      case (coll_op[i])
        `COLL_CORE_ID: coll_rdata[i] = {30'd0, i[1:0]};
        `COLL_SHUFFLE: coll_rdata[i] = coll_data_q[s];
        `COLL_SCATTER_B: coll_rdata[i] = {24'd0, coll_data_q[s][i*8+:8]};
        default: coll_rdata[i] = coll_shared_res;
      endcase
    end
  end

endmodule

`default_nettype wire
