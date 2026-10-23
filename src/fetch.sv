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
    input logic rst_n,  // Sync active-low reset
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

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
  logic [31:0] pc_r;  // Pc of the presented word
  logic        vld_r;  // Presented word valid

  assign imem_addr  = imem_addr_r;
  assign imem_valid = 1'b1;  // Address always driven; data once settled
  assign inst_vld   = vld_r;
  assign inst       = inst_r;
  assign pc         = pc_r;

  logic        want;  // Present slot can take a new word
  logic        got;  // Arriving word is exactly the wanted word
  logic        got_en;
  logic        re_steer_en;
  logic        hold_en;
  (* keep *)logic [31:0] want_pc_plus4;
  (* keep *)logic [31:0] imem_addr_plus4;
  (* keep *)logic [31:0] re_steer_addr;
  logic        inst_latch_en;

  assign want            = !vld_r || !stall;
  assign got             = want & (inflight_pc_r == want_pc_r);
  assign got_en          = !branch_taken & got;
  assign re_steer_en     = !branch_taken & !got & want;
  assign hold_en         = !branch_taken & !want;
  assign want_pc_plus4   = want_pc_r + 32'd4;
  assign imem_addr_plus4 = imem_addr_r + 32'd4;
  assign re_steer_addr   = (imem_addr_r == want_pc_r) ? want_pc_plus4 : want_pc_r;
  // Latch inst_r / pc_r / u_rs*_ff whenever imem_ready & got is true:
  // If branch_taken=1 on the same cycle, vld_r is cleared to 0 so the present slot is
  // invalid anyway; omitting !branch_taken removes 240+ FF loads from branch_taken.
  assign inst_latch_en   = imem_ready & got;

  // Dedicated high-drive flip-flops (dffq_4) for rs1/rs2 regfile read indices:
  // Prevents Yosys opt_merge from collapsing them into inst_r (dffq_1) and gives
  // each 16-bit half of the register file its own 4x-drive register output.
`ifdef __librelane__
  `define USE_GF180_FETCH_BUF
`endif
`ifdef SYNTHESIS
  `define USE_GF180_FETCH_BUF
`endif

`ifdef USE_GF180_FETCH_BUF
  genvar gi;
  generate
    for (gi = 0; gi < 5; gi++) begin : gen_rs_ff
      logic rs1_lo_d, rs1_hi_d, rs2_lo_d, rs2_hi_d;
      assign rs1_lo_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[15+gi] : rs1_lo[gi]);
      assign rs1_hi_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[15+gi] : rs1_hi[gi]);
      assign rs2_lo_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[20+gi] : rs2_lo[gi]);
      assign rs2_hi_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[20+gi] : rs2_hi[gi]);

      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs1_lo_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs1_lo_d),
          .Q  (rs1_lo[gi])
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs1_hi_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs1_hi_d),
          .Q  (rs1_hi[gi])
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs2_lo_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs2_lo_d),
          .Q  (rs2_lo[gi])
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs2_hi_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs2_hi_d),
          .Q  (rs2_hi[gi])
      );
    end
  endgenerate
`else
  assign rs1_lo = inst_r[19:15];
  assign rs1_hi = inst_r[19:15];
  assign rs2_lo = inst_r[24:20];
  assign rs2_hi = inst_r[24:20];
  logic _unused_fetch_en;
  assign _unused_fetch_en = &{1'b0, inst_latch_en};
`endif

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      imem_addr_r <= RESET_VECTOR;
      want_pc_r   <= RESET_VECTOR;
      inst_r      <= 32'h0000_0013;
      pc_r        <= RESET_VECTOR;
      vld_r       <= 1'b0;
    end else if (branch_taken) begin
      vld_r       <= 1'b0;
      imem_addr_r <= branch_target;
      want_pc_r   <= branch_target;
    end else if (imem_ready) begin
      if (got_en) begin
        // Latch the wanted word and keep the stream warm.
        inst_r      <= imem_rdata;
        pc_r        <= want_pc_r;
        vld_r       <= 1'b1;
        want_pc_r   <= want_pc_plus4;
        imem_addr_r <= imem_addr_plus4;
      end else if (re_steer_en) begin
        // Slot free, arriving word not the wanted one (stale or
        // stream ran ahead): re-steer. If imem_addr_r is already
        // want_pc_r, it is being fetched now so advance to want_pc_r+4.
        vld_r       <= 1'b0;
        imem_addr_r <= re_steer_addr;
      end else if (hold_en) begin
        // Decode holding: hold next wanted address on imem so it is
        // ready as soon as decode accepts.
        imem_addr_r <= want_pc_r;
      end
    end else if (want) begin
      // !imem_ready: stream frozen; drop vld_r if decode accepted word.
      vld_r <= 1'b0;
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
