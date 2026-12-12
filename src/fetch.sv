// SPDX-FileCopyrightText: © 2025 Hirosh Dabui <hirosh@dabui.de>
// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Adapted from KianV RISC-V SoC for the Fornax 4-core GF180MCU cluster.

// 32-bit imem port.
//
// Structure — present bank + stream registers
//   * imem_addr_r : address driven on the imem bus (leads `want` by one word
//                   in stream; parks at `want` otherwise)
//   * aligned_r   : 1 = the word arriving next cycle is `want`. Derived, not
//                   tracked: the imem contract guarantees the arriving word
//                   is mem[imem_addr_r] (the read issued this cycle), so
//                   alignment is (imem_addr_r == want_next) — a comparison of
//                   fetch's own registers, self-correcting after any
//                   disturbance. This one bit is the pipe-vs-want distance
//                   state; see the icache header for why it cannot be
//                   relocated or removed.
//   * present     : inst_r / pc_r / vld_r — the word decode sees
//
// Contract with imem (certified ready, skew-1):
//   * imem_ready=1 => imem_rdata is the word for the address driven on the
//     previous cycle, stable while that address is held; after the address
//     changes, ready is low for >=1 cycle.
//
//   * stall: freeze the present slot; park the bus at `want` (rewind) so the
//     needed word is first in line at un-stall.
//   * branch_taken: redirect; the drain beat is suppressed by the imem's
//     cert gate, and alignment re-derives off the new target.
//   * Miss/flush: ready drops; the bus parks at `want` (rewind) and the
//     refill's word is delivered certified.

`default_nettype none

module fetch (
    input logic clk,
    input logic rst_n, // Sync active-low reset

    // From decode
    input logic        stall,         // hold: 1 = freeze present bank, 0 = accept word
    input logic        branch_taken,  // redirect
    input logic [31:0] branch_target,

    // Instruction memory
    output logic [31:0] imem_addr,
    input  logic [31:0] imem_rdata,
    input  logic        imem_ready,

    // To decode
    output logic        inst_vld,
    output logic [31:0] inst,
    output logic [11:0] rf_rs1_lo, // 4x3b replicated inst[17:15] for RF byte slices
    output logic [11:0] rf_rs2_lo, // 4x3b replicated inst[22:20] for RF byte slices
    output logic [31:0] pc,        // pc of the presented word
    input  wire  [31:0] entry_pc   // reset PC, latched from mailbox RUN
);
  // --- stream registers ---
  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  logic        aligned_r;    // 1 = the word arriving next cycle is `want`

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  logic [ 2:0] rs1_lo_r0, rs1_lo_r1, rs1_lo_r2, rs1_lo_r3;
  logic [ 2:0] rs2_lo_r0, rs2_lo_r1, rs2_lo_r2, rs2_lo_r3;
  logic [31:0] pc_r;  // Presented PC when vld_r=1; wanted PC when vld_r=0
  logic        vld_r;  // Presented word valid

  logic        can_accept;  // Present slot is empty or being consumed by decode
  logic        inst_latch_en;
  logic        rewind;
  logic [31:0] want;  // PC of the next word fetch needs to latch
  logic [31:0] want_next_nobr;
  logic        aligned_nobr;
  logic        aligned_br;
  logic        vld_next;
  (* keep *) logic [31:0] imem_addr_nobr;
  (* keep *) logic [31:0] pc_nobr;

  assign imem_addr  = imem_addr_r;
  assign inst_vld   = vld_r;
  assign inst       = inst_r;
  assign rf_rs1_lo  = {rs1_lo_r3, rs1_lo_r2, rs1_lo_r1, rs1_lo_r0};
  assign rf_rs2_lo  = {rs2_lo_r3, rs2_lo_r2, rs2_lo_r1, rs2_lo_r0};
  assign pc         = pc_r;

  assign can_accept    = !vld_r || !stall;
  assign want          = vld_r ? (pc_r + 32'd4) : pc_r;
  // branch_taken guards the latch: on the redirect cycle the pipe still
  // offers the pre-redirect stream's next word (the fall-through), which the
  // decoded branch abandons — taking it would label the wrong instruction.
  assign inst_latch_en  = imem_ready && can_accept && aligned_r && !branch_taken;
  assign want_next_nobr = (imem_ready && can_accept && aligned_r) ? (want + 32'd4) : want;
  assign aligned_nobr   = (imem_addr_r == want_next_nobr);
  assign aligned_br     = (imem_addr_r == branch_target);
  assign vld_next       = !branch_taken && (inst_latch_en || (vld_r && stall));

  // Bus park: when the consumer stalls or the pipe is not delivering, park
  // the bus at `want` so the needed word is first in line at un-stall (no-op
  // if already there). Only consumed when !branch_taken (via imem_addr_nobr),
  // so keeping branch_taken out of rewind keeps imem_addr_nobr off the branch cone.
  assign rewind = aligned_r && (imem_addr_r != want) &&
                  ((vld_r && stall) || !imem_ready);

  // Pre-compute non-branch next-state values so late-arriving branch_taken
  // only traverses a single final 2:1 mux stage at FF D pins. The bus
  // advances on accepted cycles, and — when parked exactly at `want` but not
  // yet offered — advances anyway to regain the one-word lead the 1-CPI
  // stream needs. The (addr == want) test makes that gain self-limiting: the
  // bus never runs past want+1-word, so a miss's rewind stays exact and no
  // speculative lines are fetched.
  assign imem_addr_nobr = rewind ? want :
                          (imem_ready && can_accept) ? (imem_addr_r + 32'd4) :
                          imem_addr_r;
  assign pc_nobr = (vld_r && !stall) ? (pc_r + 32'd4) : pc_r;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      inst_r      <= 32'h0000_0013;
      imem_addr_r <= entry_pc;
      pc_r        <= entry_pc;
      vld_r       <= 1'b0;
      aligned_r   <= 1'b1;  // bus parks at want (= entry_pc) from cycle 0
    end else begin
      if (inst_latch_en) begin
        inst_r <= imem_rdata;
      end
      // Redirect: clear the slot and re-point the bus at the target plainly.
      // The imem's cert gate suppresses the stale drain beat and alignment
      // re-derives off the new target; the penalty is a uniform 2 cycles
      // regardless of target distance.
      imem_addr_r <= branch_taken ? branch_target : imem_addr_nobr;
      pc_r        <= branch_taken ? branch_target : pc_nobr;
      vld_r       <= vld_next;
      aligned_r   <= branch_taken ? aligned_br : aligned_nobr;
    end
  end

  // Replicated low 3b of rs1/rs2 loaded in parallel with inst_r (reset NOP has
  // bits [17:15]=0 and [22:20]=0); (* keep *) on each block prevents opt_merge.
  (* keep *) always_ff @(posedge clk) begin
    if (!rst_n) begin
      rs1_lo_r0 <= 3'b000;
      rs2_lo_r0 <= 3'b000;
    end else if (inst_latch_en) begin
      rs1_lo_r0 <= imem_rdata[17:15];
      rs2_lo_r0 <= imem_rdata[22:20];
    end
  end
  (* keep *) always_ff @(posedge clk) begin
    if (!rst_n) begin
      rs1_lo_r1 <= 3'b000;
      rs2_lo_r1 <= 3'b000;
    end else if (inst_latch_en) begin
      rs1_lo_r1 <= imem_rdata[17:15];
      rs2_lo_r1 <= imem_rdata[22:20];
    end
  end
  (* keep *) always_ff @(posedge clk) begin
    if (!rst_n) begin
      rs1_lo_r2 <= 3'b000;
      rs2_lo_r2 <= 3'b000;
    end else if (inst_latch_en) begin
      rs1_lo_r2 <= imem_rdata[17:15];
      rs2_lo_r2 <= imem_rdata[22:20];
    end
  end
  (* keep *) always_ff @(posedge clk) begin
    if (!rst_n) begin
      rs1_lo_r3 <= 3'b000;
      rs2_lo_r3 <= 3'b000;
    end else if (inst_latch_en) begin
      rs1_lo_r3 <= imem_rdata[17:15];
      rs2_lo_r3 <= imem_rdata[22:20];
    end
  end

endmodule

`default_nettype wire
