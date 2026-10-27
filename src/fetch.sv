// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V32 instruction fetch unit: fetches sequential 32-bit words from a
// 32-bit imem port.
//
// Structure — two register banks
//   * stream  : imem_addr_r    (address currently driven on the imem bus)
//               inflight_vld_r (1 if word arriving on imem_rdata matches want_pc)
//               addr_ahead_r   (1 if imem_addr_r is already at want_pc + 4)
//   * present : inst_r / pc_r / vld_r — the word decode sees (pc_r holds
//               want_pc while vld_r=0, and presented PC while vld_r=1)
//
// Mental model: define "want_pc" as the next PC fetch needs to latch into inst_r:
//   * When vld_r=0 (bubble): want_pc = pc_r
//   * When vld_r=1 (valid) : want_pc = pc_r + 4
//
// Instead of storing full 32-bit inflight_pc and want_pc registers and comparing
// them, the stream tracks their relationship with two booleans:
//   * inflight_vld_r : arriving imem_rdata matches want_pc
//   * addr_ahead_r   : imem_addr_r is at want_pc + 4 (0 means imem_addr_r == want_pc)
//
// Because imem has a 1-cycle latency, the stream runs one word ahead of the
// present bank in steady state (inflight_vld_r=1, addr_ahead_r=1). When the
// address changes (reset, branch, or rewind on stall), the first cycle has
// inflight_vld_r=0 so the stale imem_rdata word is ignored without a flush flag.
//
// Contract with imem
//   * The driven address is held while fetch waits for its word.
//   * For a stable address the 32-bit word appears after some cycles and is
//     held while the address is unchanged.
//   * After the address changes, the previous word is still presented for
//     one cycle (fetch rejects it via the pc match).
//   * imem_ready low: fetch freezes the stream (address held).
//
// Contract with decode
//   * The presented word {inst, pc} is held as long as inst_vld=1.
//   * !stall (with inst_vld): decode took the word; fetch presents the next
//     one (pc+4) as soon as it is ready. If no new word is ready yet,
//     inst_vld drops until it arrives.
//   * branch_taken: redirect to branch_target; beats stall.
//   * stall (with inst_vld): hold indefinitely. While decode holds, fetch
//     keeps want_pc_r queued on imem so it is ready on accept.
//
// Throughput: one new instruction every cycle in the sequential hit case
// (1-cycle imem latency); 1-2 cycle penalty on accept-after-hold and on
// branch redirect.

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
  // Stream pipeline state encoded as {inflight_vld, addr_ahead}:
  //   S_FILL  (2'b00): arriving imem_rdata is stale; imem_addr_r == want_pc
  //   S_HOLD  (2'b10): arriving imem_rdata is valid; imem_addr_r == want_pc (stalled)
  //   S_AHEAD (2'b11): arriving imem_rdata is valid; imem_addr_r == want_pc + 4 (streaming)
  localparam logic [1:0] S_FILL  = 2'b00;
  localparam logic [1:0] S_HOLD  = 2'b10;
  localparam logic [1:0] S_AHEAD = 2'b11;

  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  (* fsm_encoding = "none" *) logic [1:0] state_r;

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  logic [31:0] pc_r;  // Presented PC when vld_r=1; wanted PC when vld_r=0
  logic        vld_r;  // Presented word valid

  assign imem_addr  = imem_addr_r;
  assign imem_valid = 1'b1;  // Address always driven; data once settled
  assign inst_vld   = vld_r;
  assign inst       = inst_r;
  assign pc         = pc_r;

  logic        inflight_vld;  // 1 if word arriving on imem_rdata matches wanted PC
  logic        can_accept;    // Present slot is empty or being consumed by decode
  logic        got;           // Present slot ready AND arriving imem_rdata matches want_pc
  logic        inst_latch_en;
  (* keep *)logic [31:0] imem_addr_nobr;
  (* keep *)logic [31:0] pc_nobr;

  assign inflight_vld   = state_r[1];
  assign can_accept     = !vld_r || !stall;
  assign got            = can_accept && inflight_vld;
  assign inst_latch_en  = imem_ready && got;

  // Pre-compute non-branch next-state values so late-arriving branch_taken
  // only traverses a single final 2:1 mux stage at FF D pins.
  // When stalled (!can_accept), rewind imem_addr_r to pc_r+4 (want_pc) so the
  // next needed word is held on the imem bus until decode un-stalls.
  assign imem_addr_nobr = !imem_ready ? imem_addr_r :
                          (can_accept ? (imem_addr_r + 32'd4) : (pc_r + 32'd4));
  assign pc_nobr        = (vld_r && !stall) ? (pc_r + 32'd4) : pc_r;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      inst_r      <= 32'h0000_0013;
      imem_addr_r <= RESET_VECTOR;
      pc_r        <= RESET_VECTOR;
      vld_r       <= 1'b0;
      state_r     <= S_FILL;
    end else begin
      if (inst_latch_en) begin
        inst_r <= imem_rdata;
      end
      imem_addr_r <= branch_taken ? branch_target : imem_addr_nobr;
      pc_r        <= branch_taken ? branch_target : pc_nobr;
      vld_r       <= !branch_taken && (inst_latch_en || (vld_r && stall));
      if (branch_taken) begin
        state_r <= S_FILL;
      end else if (imem_ready) begin
        case (state_r)
          S_FILL:  state_r <= can_accept ? S_AHEAD : S_HOLD;
          S_HOLD:  state_r <= can_accept ? S_FILL  : S_HOLD;
          S_AHEAD: state_r <= can_accept ? S_AHEAD : S_FILL;
          default: state_r <= S_FILL;
        endcase
      end
    end
  end

endmodule

`default_nettype wire
