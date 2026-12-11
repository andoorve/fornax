// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none
`include "core_defines.svh"

module ctlpath (
    // From fetch
    input logic inst_vld,

    // From backend (decode + execute)
    input logic [2:0] funct3,
    input logic       reg_wen_dec,
    input logic       is_branch,
    input logic       is_jal,
    input logic       is_jalr,
    input logic       is_load,
    input logic       is_store,
    input logic       is_fence_i,
    input logic       is_coll,
    input logic       coll_ready,
    input logic       is_fpu,
    input logic       fpu_busy,
    input logic       fpu_done,
    input logic       alu_zero,
    input logic       is_halt,

    // From LSU
    input logic lsu_req_ready,
    input logic lsu_resp_valid,
    input logic lsu_busy,

    // To fetch / icache
    output logic stall,
    output logic branch_taken,
    output logic icache_flush,

    // To backend (writeback)
    output logic       reg_wen,
    output logic [2:0] wb_sel,

    // To LSU
    output logic lsu_req_valid
);

  logic is_mem;
  logic take_branch;

  assign is_mem = is_load | is_store;

  // backend already resolves the branch condition per funct3; alu_zero = !condition
  assign take_branch = is_branch & ~alu_zero;

  // Hold fetch while a valid load/store, collective, or multi-cycle FP op is waiting
  assign stall = inst_vld & ((is_mem & ~lsu_resp_valid) | (is_coll & ~coll_ready) |
                             (is_fpu & fpu_busy));

  // Redirect fetch on taken branch, JAL, JALR, FENCE.I, or halt
  // (halt: backend parks the bus at the halt PC; the slot empties)
  assign branch_taken = inst_vld & (take_branch | is_jal | is_jalr | is_fence_i | is_halt);

  // Invalidate instruction cache on FENCE.I
  assign icache_flush = inst_vld & is_fence_i;

  // Issue request to LSU when a load/store is presented. Not qualified by
  // ~lsu_resp_valid: that would form a combinational loop through lsu.sv's
  // sp_store_1cyc -> resp_valid (SHARED_FETCH_PLAN.md §2). lsu.sv samples
  // req_valid only in S_IDLE, and sp_store_1cyc is qualified by req_valid
  // there, so a cohort-waiting lane (inst_vld_exec=0) never replays a
  // scratchpad store.
  assign lsu_req_valid = inst_vld & is_mem;

  // Commit architectural register write only when instruction retires
  assign reg_wen       = inst_vld & reg_wen_dec &
                         (is_mem ? lsu_resp_valid :
                          (is_coll ? coll_ready : (is_fpu ? fpu_done : 1'b1)));

  // Writeback source mux select
  always_comb begin
    if (is_coll) wb_sel = `WB_SEL_COLL;
    else if (is_fpu) wb_sel = `WB_SEL_FPU;
    else if (is_load) wb_sel = `WB_SEL_MEM;
    else if (is_jal | is_jalr) wb_sel = `WB_SEL_PC4;
    else wb_sel = `WB_SEL_ALU;
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, lsu_req_ready, lsu_busy, funct3};

endmodule

`default_nettype wire
