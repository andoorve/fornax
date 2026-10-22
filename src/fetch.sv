// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// RISC-V32 instruction fetch unit: fetches sequential 32-bit words from a
// 32-bit imem port.
//
// Structure — two register banks
//   * stream  : imem_addr_r   (address driven on the imem bus)
//               inflight_pc_r (pc of the word imem_rdata carries)
//               want_pc_r     (pc of the next word fetch must present)
//   * present : inst_r / pc_r / vld_r — the word decode sees
//
// The stream runs one word ahead of the present bank. imem_rdata is only
// latched when its tracked pc (inflight_pc_r) exactly equals want_pc_r.
// That match swallows every stale word — no flush flag needed. Stale
// data carries the previous address's pc, and the first cycle at a new
// address is always a mismatch (inflight = old pc), which is exactly the
// one imem holds the old word.
//
// Contract with imem
//   * The driven address is held while fetch waits for its word.
//   * For a stable address the 32-bit word appears within 1 cycle and is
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
    output logic [ 4:0] rs1_lo,
    output logic [ 4:0] rs1_hi,
    output logic [ 4:0] rs2_lo,
    output logic [ 4:0] rs2_hi,
    output logic [31:0] pc         // pc of the presented word
);
  // --- stream registers ---
  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  logic [31:0] inflight_pc_r;  // Pc of the word imem_rdata carries
  logic [31:0] want_pc_r;  // Pc of the next word to present

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  (* keep *)logic [ 4:0] rs1_lo_r;  // Dedicated low-half regfile A1 index (cuts inst_r[19:15] fanout)
  (* keep *)logic [ 4:0] rs1_hi_r;  // Dedicated high-half regfile A1 index
  (* keep *)logic [ 4:0] rs2_lo_r;  // Dedicated low-half regfile A2 index (cuts inst_r[24:20] fanout)
  (* keep *)logic [ 4:0] rs2_hi_r;  // Dedicated high-half regfile A2 index
  logic [31:0] pc_r;  // Pc of the presented word
  logic        vld_r;  // Presented word valid

  assign imem_addr  = imem_addr_r;
  assign imem_valid = 1'b1;  // Address always driven; data once settled
  assign inst_vld   = vld_r;
  assign inst       = inst_r;
  assign rs1_lo     = rs1_lo_r;
  assign rs1_hi     = rs1_hi_r;
  assign rs2_lo     = rs2_lo_r;
  assign rs2_hi     = rs2_hi_r;
  assign pc         = pc_r;

  logic        want;  // Present slot can take a new word
  logic        got;  // Arriving word is exactly the wanted word
  (* keep *)logic        got_raw;
  (* keep *)logic        re_steer_raw;
  (* keep *)logic        hold_raw;
  (* keep *)logic [31:0] want_pc_plus4;
  (* keep *)logic [31:0] imem_addr_plus4;
  (* keep *)logic [31:0] re_steer_addr;
  (* keep *)logic [31:0] next_stream_addr;
  (* keep *)logic [31:0] next_want_pc;

  assign want = !vld_r || !stall;
  assign got = want & (inflight_pc_r == want_pc_r);
  assign got_raw = imem_ready & got;
  assign re_steer_raw = imem_ready & !got & want;
  assign hold_raw = imem_ready & !want;
  assign want_pc_plus4 = want_pc_r + 32'd4;
  assign imem_addr_plus4 = imem_addr_r + 32'd4;
  assign re_steer_addr = (imem_addr_r == want_pc_r) ? want_pc_plus4 : want_pc_r;
  assign next_stream_addr = got_raw ? imem_addr_plus4 : (re_steer_raw ? re_steer_addr : (hold_raw ? want_pc_r : imem_addr_r));
  assign next_want_pc = got_raw ? want_pc_plus4 : want_pc_r;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      imem_addr_r <= RESET_VECTOR;
      want_pc_r   <= RESET_VECTOR;
      inst_r      <= 32'h0000_0013;
      rs1_lo_r    <= 5'd0;
      rs1_hi_r    <= 5'd0;
      rs2_lo_r    <= 5'd0;
      rs2_hi_r    <= 5'd0;
      pc_r        <= RESET_VECTOR;
      vld_r       <= 1'b0;
    end else if (branch_taken) begin
      vld_r       <= 1'b0;
      imem_addr_r <= branch_target;
      want_pc_r   <= branch_target;
    end else begin
      imem_addr_r <= next_stream_addr;
      want_pc_r   <= next_want_pc;
      if (got_raw) begin
        // Latch the wanted word and keep the stream warm.
        inst_r   <= imem_rdata;
        rs1_lo_r <= imem_rdata[19:15];
        rs1_hi_r <= imem_rdata[19:15];
        rs2_lo_r <= imem_rdata[24:20];
        rs2_hi_r <= imem_rdata[24:20];
        pc_r     <= want_pc_r;
        vld_r    <= 1'b1;
      end else if (want) begin
        // Either re-steering on imem_ready or stream frozen (!imem_ready): drop vld_r.
        vld_r <= 1'b0;
      end
    end
  end

  // Track the pc of the arriving word: the address driven on the last ready cycle.
  always_ff @(posedge clk) begin
    if (!rst_n) inflight_pc_r <= ~RESET_VECTOR;
    else if (imem_ready) inflight_pc_r <= imem_addr_r;
    else if (branch_taken) inflight_pc_r <= ~branch_target;
  end

endmodule

`default_nettype wire
