// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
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

  // FP additions: NaN detection + coll.fadd sequential adder (one shared fpu instance,
  // fixed reduction tree (d0+d1) + (d2+d3) then combine -> bit-exact deterministic)
  localparam logic [2:0] FP_IDLE = 3'd0, FP_W01 = 3'd1, FP_W23 = 3'd2, FP_WFIN = 3'd3,
                         FP_DONE = 3'd4;
  logic [2:0]  fp_state_q;
  logic [31:0] fp_r01_q, fp_r23_q, fp_final_q;
  logic        fp_fpu_done;
  logic [31:0] fp_fpu_res;
  logic        fp_busy;
  logic        fp_free;
  logic        fp_start;
  logic        nan_any_q;

  assign fp_busy = (fp_state_q == FP_W01) || (fp_state_q == FP_W23) || (fp_state_q == FP_WFIN);
  assign fp_free = (fp_state_q == FP_IDLE) || (fp_state_q == FP_DONE);
  assign fp_start = fp_busy;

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
      logic        c_fp;
      logic [31:0] c_flip_mask;

      // FP max/min: key transform maps FP values to an unsigned-ascending order
      // (negatives -> ~x, positives -> x | 0x80000000); FMIN inverts the key so the
      // shared max-compare tree finds the minimum. NaN is handled by nan_any_q.
      assign c_fp        = (coll_op[c] == `COLL_FMAX) || (coll_op[c] == `COLL_FMIN);
      assign c_signed_cmp = (coll_op[c] == `COLL_MAX) || (coll_op[c] == `COLL_MIN);
      assign c_min_cmp   = (coll_op[c] == `COLL_MIN) || (coll_op[c] == `COLL_MINU);
      assign c_flip_mask = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
      assign coll_cmp_in[c] = c_fp ?
          ((coll_op[c] == `COLL_FMIN) ? ~fp_key(coll_data[c]) : fp_key(coll_data[c])) :
          (coll_data[c] ^ c_flip_mask);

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

    if (coll_group_rdy[0] && fp_free) begin
      coll_lead_core   = 2'd0;
      coll_active_mask = coll_eff_mask[0];
    end else if (coll_group_rdy[1] && fp_free) begin
      coll_lead_core   = 2'd1;
      coll_active_mask = coll_eff_mask[1];
    end else if (coll_group_rdy[2] && fp_free) begin
      coll_lead_core   = 2'd2;
      coll_active_mask = coll_eff_mask[2];
    end else if (coll_group_rdy[3] && fp_free) begin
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
      end else if (coll_op_q == `COLL_FADD) begin
        // Gate on the LATCHED group op: a member whose local op mismatches the
        // lead's (software error) must not deadlock waiting for an FP FSM that
        // never started, nor retire early with an integer result.
        coll_ready[i] = coll_done_q[i] && (fp_state_q == FP_DONE);
      end else begin
        coll_ready[i] = coll_done_q[i];
      end
    end
  end

  function automatic logic [31:0] fp_key(input logic [31:0] x);
    fp_key = x[31] ? ~x : (x | 32'h80000000);
  endfunction

  function automatic logic [31:0] fp_unkey(input logic [31:0] k);
    fp_unkey = k[31] ? {1'b0, k[30:0]} : ~k;
  endfunction

  // Shared single-precision adder for coll.fadd: 3 sequential fadds after group match
  fpu #(.ENABLE_MUL(0)) u_coll_fpu (
      .clk    (clk),
      .rst_n  (rst_n),
      .start  (fp_start),
      .fpu_op (`FP_ADD),
      .a      (fp_state_q == FP_W01 ? coll_data_q[0] :
               fp_state_q == FP_W23 ? coll_data_q[2] : fp_r01_q),
      .b      (fp_state_q == FP_W01 ? coll_data_q[1] :
               fp_state_q == FP_W23 ? coll_data_q[3] : fp_r23_q),
      .result (fp_fpu_res),
      .done   (fp_fpu_done),
      .busy   ()
  );

  // Non-participating cores contribute the op identity: FP max -> -inf, FP min -> +inf
  function automatic logic [31:0] fp_fill(input logic [`COLL_OP_WIDTH-1:0] op);
    case (op)
      `COLL_FMAX: fp_fill = 32'hFF800000;  // -inf
      `COLL_FMIN: fp_fill = 32'h7F800000;  // +inf
      default:    fp_fill = 32'h00000000;  // +0 (fadd) / legacy integer identities
    endcase
  endfunction

  logic [31:0] fill_val;
  logic        in_and_op;
  assign in_and_op = (coll_active_op == `COLL_AND);
  assign fill_val  = in_and_op ? 32'hFFFFFFFF : fp_fill(coll_active_op);

  logic        sel_c0, sel_c2;
  assign sel_c0 = coll_active_mask[0] && (!coll_active_mask[1] || coll_ge_01);
  assign sel_c2 = coll_active_mask[2] && (!coll_active_mask[3] || coll_ge_23);

  logic nan_0, nan_1, nan_2, nan_3;
  assign nan_0 = (&coll_data[0][30:23]) & |coll_data[0][22:0];
  assign nan_1 = (&coll_data[1][30:23]) & |coll_data[1][22:0];
  assign nan_2 = (&coll_data[2][30:23]) & |coll_data[2][22:0];
  assign nan_3 = (&coll_data[3][30:23]) & |coll_data[3][22:0];

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      coll_done_q  <= 4'b0000;
      coll_mask_q  <= 4'b0000;
      coll_op_q    <= {`COLL_OP_WIDTH{1'b0}};
      coll_cmp01_q <= 32'd0;
      coll_cmp23_q <= 32'd0;
      fp_state_q   <= FP_IDLE;
      fp_r01_q     <= 32'd0;
      fp_r23_q     <= 32'd0;
      fp_final_q   <= 32'd0;
      nan_any_q    <= 1'b0;
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= 32'd0;
        coll_src_q[k]  <= 2'd0;
      end
    end else if (|coll_group_rdy && fp_free) begin
      // Stage 1: group match -> latch operands and per-core pre-flipped compare values
      coll_done_q  <= coll_active_mask;
      coll_mask_q  <= coll_active_mask;
      coll_op_q    <= coll_active_op;
      coll_cmp01_q <= sel_c0 ? coll_cmp_in[0] : (coll_active_mask[1] ? coll_cmp_in[1] : 32'd0);
      coll_cmp23_q <= sel_c2 ? coll_cmp_in[2] : (coll_active_mask[3] ? coll_cmp_in[3] : 32'd0);
      nan_any_q    <= (coll_active_mask[0] & nan_0) | (coll_active_mask[1] & nan_1) |
                      (coll_active_mask[2] & nan_2) | (coll_active_mask[3] & nan_3);
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= coll_active_mask[k] ? coll_data[k] : fill_val;
        coll_src_q[k]  <= coll_src_core[k];
      end
      fp_state_q <= (coll_active_op == `COLL_FADD) ? FP_W01 : FP_IDLE;
    end else if (fp_busy) begin
      // coll.fadd sequence in progress: hold stage-1 state, run 3 sequential fadds
      if (fp_fpu_done) begin
        case (fp_state_q)
          FP_W01:  begin
            fp_r01_q   <= fp_fpu_res;
            fp_state_q <= FP_W23;
          end
          FP_W23:  begin
            fp_r23_q   <= fp_fpu_res;
            fp_state_q <= FP_WFIN;
          end
          default: begin  // FP_WFIN
            fp_final_q <= fp_fpu_res;
            fp_state_q <= FP_DONE;
          end
        endcase
      end
    end else begin
      coll_done_q <= 4'b0000;
      fp_state_q  <= FP_IDLE;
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
      `COLL_FMAX, `COLL_FMIN:
      coll_shared_res = nan_any_q ? `FP_CANON_NAN :
                        (coll_op_q == `COLL_FMIN) ? fp_unkey(~k_best) : fp_unkey(k_best);
      `COLL_FADD: coll_shared_res = fp_final_q;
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
        // Shuffle/scatter route only when the latched group op matches; a
        // mismatched-op member falls through to the group result.
        `COLL_SHUFFLE: coll_rdata[i] = (coll_op_q == `COLL_SHUFFLE) ? coll_data_q[s]
                                                                    : coll_shared_res;
        `COLL_SCATTER_B: coll_rdata[i] = (coll_op_q == `COLL_SCATTER_B)
                                           ? {24'd0, coll_data_q[s][i*8+:8]}
                                           : coll_shared_res;
        default: coll_rdata[i] = coll_shared_res;
      endcase
    end
  end

endmodule

`default_nettype wire
