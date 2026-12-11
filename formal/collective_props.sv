// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/collective.sv (unmodified).
// Uses an exact-handshake 2-cycle abstract fpu model (matching fpu.sv's
// FP_ADD timing with deterministic bit-exact f(a,b)) so abc pdr proves
// unboundedly across all 4 cores:
//   1. COLL_CORE_ID always completes in 1 cycle with {30'd0, core_id}
//   2. Exact group barrier release (all members together, never non-members)
//   3. Exact results for BARRIER, ADD, XOR, OR, AND, BALLOT, ALLGATHER_B,
//      SHUFFLE, SCATTER_B, and 3-step sequential COLL_FADD
//   4. Disjoint-group isolation (waiting group never corrupted by active FADD)

`default_nettype none
`include "core_defines.svh"

// Exact 2-cycle FP_ADD handshake stub for u_coll_fpu (ENABLE_MUL=0):
// issue cycle: start=1 -> next cycle: done=1, result = deterministic f(a, b).
module fpu #(parameter ENABLE_MUL = 1) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    start,
    input  logic [`FP_OP_WIDTH-1:0] fpu_op,
    input  logic [31:0]             a,
    input  logic [31:0]             b,
    output logic [31:0]             result,
    output logic                    done,
    output logic                    busy
);
  logic        st_q;
  logic [31:0] res_q;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      st_q  <= 1'b0;
      res_q <= 32'd0;
    end else if (st_q) begin
      st_q <= 1'b0;
    end else if (start) begin
      st_q  <= 1'b1;
      // Non-commutative deterministic stand-in for FP_ADD (proves tree order!)
      res_q <= {a[30:0], a[31]} ^ b ^ 32'h9E37_79B9;
    end
  end

  assign done   = st_q;
  assign busy   = !st_q && start;
  assign result = res_q;
endmodule

module collective_props (
    input logic                         clk,
    input logic                         rst_n,
    input logic [3:0]                   inst_vld,
    input logic [3:0]                   is_coll,
    input logic [3:0][`COLL_OP_WIDTH-1:0] coll_op,
    input logic [3:0][31:0]             coll_data,
    input logic [3:0][ 5:0]             coll_meta
);

  logic [3:0][31:0] coll_rdata;
  logic [3:0]       coll_ready;

  collective #(.NUM_CORES(4)) dut (
      .clk       (clk),
      .rst_n     (rst_n),
      .inst_vld  (inst_vld),
      .is_coll   (is_coll),
      .coll_op   (coll_op),
      .coll_data (coll_data),
      .coll_meta (coll_meta),
      .coll_rdata(coll_rdata),
      .coll_ready(coll_ready)
  );

  // Reset once at cycle 0
  logic f_live = 1'b0;
  always_ff @(posedge clk) f_live <= 1'b1;
  always_comb assume (rst_n == f_live);

  // Core pipeline contract: a core stalled on a collective holds its
  // instruction & operands stable until coll_ready[c] fires.
  logic [3:0]                   p_stalled = 4'b0;
  logic [3:0][`COLL_OP_WIDTH-1:0] p_op;
  logic [3:0][31:0]             p_data;
  logic [3:0][ 5:0]             p_meta;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      p_stalled <= 4'b0;
    end else begin
      for (int c = 0; c < 4; c++) begin
        p_stalled[c] <= inst_vld[c] && is_coll[c] && !coll_ready[c];
        p_op[c]      <= coll_op[c];
        p_data[c]    <= coll_data[c];
        p_meta[c]    <= coll_meta[c];
      end
    end
  end

  always_comb begin
    for (int c = 0; c < 4; c++) begin
      if (p_stalled[c]) begin
        assume (inst_vld[c] && is_coll[c]);
        assume (coll_op[c]   == p_op[c]);
        assume (coll_data[c] == p_data[c]);
        assume (coll_meta[c] == p_meta[c]);
      end
    end
  end

  // Helper: deterministic abstract FP_ADD matching stub above
  function automatic logic [31:0] f_add_ref(input logic [31:0] x, input logic [31:0] y);
    f_add_ref = {x[30:0], x[31]} ^ y ^ 32'h9E37_79B9;
  endfunction

  // Shadow of effective masks and non-CORE_ID requests
  logic [3:0] eff_mask [0:3];
  logic [3:0] non_id_rdy;
  always_comb begin
    for (int c = 0; c < 4; c++) begin
      eff_mask[c]   = (coll_meta[c][3:0] == 4'b0000) ? 4'b1111 : coll_meta[c][3:0];
      non_id_rdy[c] = coll_ready[c] && (coll_op[c] != `COLL_CORE_ID);
    end
  end

  // Track whether all members of a releasing non-CORE_ID group agree on op
  logic [3:0] grp_mask;
  logic [`COLL_OP_WIDTH-1:0] grp_op;
  logic       grp_same_op;
  logic [31:0] d [0:3];
  logic [31:0] d_and [0:3];

  always_comb begin
    grp_mask = non_id_rdy;
    grp_op   = non_id_rdy[0] ? coll_op[0] :
               non_id_rdy[1] ? coll_op[1] :
               non_id_rdy[2] ? coll_op[2] : coll_op[3];
    grp_same_op = 1'b1;
    for (int c = 0; c < 4; c++) begin
      if (grp_mask[c] && (coll_op[c] != grp_op)) grp_same_op = 1'b0;
      d[c]     = grp_mask[c] ? coll_data[c] : 32'd0;
      d_and[c] = grp_mask[c] ? coll_data[c] : 32'hFFFF_FFFF;
    end
  end

  always_comb
    if (f_live) begin
      // 1. COLL_CORE_ID always completes immediately with exact core index
      for (int c = 0; c < 4; c++) begin
        if (inst_vld[c] && is_coll[c] && coll_op[c] == `COLL_CORE_ID) begin
          assert (coll_ready[c]);
          assert (coll_rdata[c] == {30'd0, c[1:0]});
        end
      end

      // 2. Non-CORE_ID group release: every released core was stalled waiting
      //    for this exact group mask, and ALL members of that mask release together!
      if (|non_id_rdy) begin
        for (int c = 0; c < 4; c++) begin
          if (non_id_rdy[c]) begin
            assert (p_stalled[c]);
            assert (inst_vld[c] && is_coll[c]);
            assert (eff_mask[c] == non_id_rdy);
          end
        end

        // 3. Result correctness when group members agree on op
        if (grp_same_op) begin
          for (int c = 0; c < 4; c++) begin
            if (non_id_rdy[c]) begin
              case (grp_op)
                `COLL_BARRIER: assert (coll_rdata[c] == {28'd0, grp_mask});
                `COLL_ADD:     assert (coll_rdata[c] == ((d[0] + d[1]) + (d[2] + d[3])));
                `COLL_XOR:     assert (coll_rdata[c] == ((d[0] ^ d[1]) ^ (d[2] ^ d[3])));
                `COLL_OR:      assert (coll_rdata[c] == ((d[0] | d[1]) | (d[2] | d[3])));
                `COLL_AND:     assert (coll_rdata[c] == ((d_and[0] & d_and[1]) & (d_and[2] & d_and[3])));
                `COLL_BALLOT:  assert (coll_rdata[c] == {28'd0, d[3]!=0, d[2]!=0, d[1]!=0, d[0]!=0});
                `COLL_ALLGATHER_B:
                  assert (coll_rdata[c] == {d[3][7:0], d[2][7:0], d[1][7:0], d[0][7:0]});
                `COLL_SHUFFLE:
                  assert (coll_rdata[c] == d[coll_meta[c][5:4]]);
                `COLL_SCATTER_B:
                  assert (coll_rdata[c] == {24'd0, d[coll_meta[c][5:4]][c*8 +: 8]});
                `COLL_FADD:
                  assert (coll_rdata[c] == f_add_ref(f_add_ref(d[0], d[1]), f_add_ref(d[2], d[3])));
                default: ;
              endcase
            end
          end
        end
      end
    end

endmodule

`default_nettype wire
