// SPDX-License-Identifier: Apache-2.0
/*
 * KianV RISC-V Linux/XV6 SoC
 * RISC-V SoC/ASIC Design
 *
 * Copyright (c) 2025 Hirosh Dabui <hirosh@dabui.de>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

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
//   * imem_valid = can_accept: fetch can take a word this cycle.
//
//   * stall: freeze the present slot; park the bus at `want` (rewind) so the
//     needed word is first in line at un-stall.
//   * branch_taken: redirect; the drain beat is suppressed by the imem's
//     cert gate, and alignment re-derives off the new target.
//   * Miss/flush: ready drops; the bus parks at `want` (rewind) and the
//     refill's word is delivered certified.

`default_nettype none

module fetch #(
    parameter logic [31:0] RESET_VECTOR = 32'h0000_0000
) (
    input logic clk,
    input logic rst_n, // Sync active-low reset

    // From decode
    input logic        stall,         // hold: 1 = freeze present bank, 0 = accept word
    input logic        branch_taken,  // redirect
    input logic [31:0] branch_target,

    // Instruction memory
    output logic [31:0] imem_addr,
    output logic        imem_valid,
    input  logic [31:0] imem_rdata,
    input  logic        imem_ready,

    // To decode
    output logic        inst_vld,
    output logic [31:0] inst,
    output logic [31:0] pc         // pc of the presented word
);
  // --- stream registers ---
  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  logic        aligned_r;    // 1 = the word arriving next cycle is `want`

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  logic [31:0] pc_r;  // Presented PC when vld_r=1; wanted PC when vld_r=0
  logic        vld_r;  // Presented word valid

  logic        can_accept;  // Present slot is empty or being consumed by decode
  logic        inst_latch_en;
  logic        branch_latch;  // branch_taken and its target beat is being latched from the bus
  logic        rewind;
  logic [31:0] want;  // PC of the next word fetch needs to latch
  logic [31:0] want_next;
  logic        vld_next;
  (* keep *) logic [31:0] imem_addr_nobr;
  (* keep *) logic [31:0] pc_nobr;

  assign imem_addr  = imem_addr_r;
  assign imem_valid = can_accept;  // accept indication for the icache
  assign inst_vld   = vld_r;
  assign inst       = inst_r;
  assign pc         = pc_r;

  assign can_accept    = !(vld_r && stall);
  assign want          = vld_r ? (pc_r + 32'd4) : pc_r;
  // The redirect guards the latch: on a branch cycle the pipe still offers
  // the pre-redirect stream's next word (the fall-through), which the decoded
  // branch abandons — taking it would label the wrong instruction. Exception:
  // when the branch target IS the beat arriving now (target == want), that
  // beat is the target itself — latch it and the redirect is zero-bubble.
  assign inst_latch_en = imem_ready && can_accept && aligned_r &&
                         (!branch_taken || branch_target == want);
  assign branch_latch  = branch_taken && inst_latch_en;
  assign want_next     = inst_latch_en ? (want + 32'd4) :
                         branch_taken ? branch_target : want;
  assign vld_next      = inst_latch_en || (!branch_taken && (vld_r && stall));

  // Bus park: when the consumer stalls or the pipe is not delivering, park
  // the bus at `want` so the needed word is first in line at un-stall (no-op
  // if already there). The aligned qualifier only skips redundant parks.
  assign rewind = aligned_r && !branch_taken && (imem_addr_r != want) &&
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
      imem_addr_r <= RESET_VECTOR;
      pc_r        <= RESET_VECTOR;
      vld_r       <= 1'b0;
      aligned_r   <= 1'b1;  // bus parks at want (= RESET_VECTOR) from cycle 0
    end else begin
      if (inst_latch_en) begin
        inst_r <= imem_rdata;
      end
      // Redirect: if the target beat was just latched off the bus, the bus
      // simply keeps streaming (nobr advance). Else if the target IS the
      // in-flight read (bus leads want by one word), request target+4 — the
      // target's word arrives without a refetch and the lead is kept.
      // Otherwise re-point plainly; the target arrives one cycle later and
      // the imem's cert gate suppresses the stale drain beat.
      imem_addr_r <= branch_taken ? (branch_latch ? imem_addr_nobr :
                       (branch_target +
                         ((branch_target == imem_addr_r) ? 32'd4 : 32'd0))) :
                      imem_addr_nobr;
      pc_r        <= branch_taken ? branch_target : pc_nobr;
      vld_r       <= vld_next;
      aligned_r   <= (imem_addr_r == want_next);
    end
  end

endmodule

`default_nettype wire
