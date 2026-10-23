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
    output logic [31:0] pc         // pc of the presented word
);
  // --- stream registers ---
  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  logic [31:0] inflight_pc_r;  // Pc of the word imem_rdata carries
  logic [31:0] want_pc_r;  // Pc of the next word to present

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  logic [ 4:0] rs1_q;
  logic [ 4:0] rs2_q;
  logic [31:0] pc_r;  // Pc of the presented word
  logic        vld_r;  // Presented word valid

  assign imem_addr  = imem_addr_r;
  assign imem_valid = 1'b1;  // Address always driven; data once settled
  assign inst_vld   = vld_r;
  assign inst       = {inst_r[31:25], rs2_q, rs1_q, inst_r[14:0]};
  assign pc         = pc_r;

  logic        want;  // Present slot can take a new word
  logic        got;  // Arriving word is exactly the wanted word
  logic        re_steer_en;
  (* keep *)logic [31:0] want_pc_plus4;
  (* keep *)logic [31:0] imem_addr_plus4;
  (* keep *)logic [31:0] re_steer_addr;
  logic        inst_latch_en;
  (* keep *)logic [31:0] imem_addr_nobr;
  (* keep *)logic [31:0] want_pc_nobr;
  (* keep *)logic [31:0] pc_nobr;
  (* keep *)logic [31:0] inflight_pc_nobr;

  assign want            = !vld_r || !stall;
  assign got             = want & (inflight_pc_r == want_pc_r);
  assign re_steer_en     = !got & want;
  assign want_pc_plus4   = want_pc_r + 32'd4;
  assign imem_addr_plus4 = imem_addr_r + 32'd4;
  assign re_steer_addr   = (imem_addr_r == want_pc_r) ? want_pc_plus4 : want_pc_r;
  // Latch inst_r / rs1_q / rs2_q whenever imem_ready & got is true:
  // If branch_taken=1 on the same cycle, vld_r is cleared to 0 so the present slot is
  // invalid anyway; omitting !branch_taken removes FF loads from branch_taken.
  assign inst_latch_en   = imem_ready & got;

  // Pre-compute non-branch next-state values from early imem_ready/got/want signals
  // so late-arriving branch_taken only traverses a single final 2:1 mux stage at FF D pins
  // instead of cascading through branch_taken -> !branch_taken -> got_en/imem_addr_en buffer trees.
  assign imem_addr_nobr = !imem_ready ? imem_addr_r :
                          (got ? imem_addr_plus4 : (re_steer_en ? re_steer_addr : want_pc_r));
  assign want_pc_nobr   = inst_latch_en ? want_pc_plus4 : want_pc_r;
  assign pc_nobr        = inst_latch_en ? want_pc_r : pc_r;
  assign inflight_pc_nobr = imem_ready ? imem_addr_r : inflight_pc_r;

  // Dedicated single 4x-drive flip-flops (dffq_4) for inst[19:15] (rs1) and inst[24:20] (rs2)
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
      logic rs1_d, rs2_d;
      assign rs1_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[15+gi] : rs1_q[gi]);
      assign rs2_d = !rst_n ? 1'b0 : (inst_latch_en ? imem_rdata[20+gi] : rs2_q[gi]);

      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs1_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs1_d),
          .Q  (rs1_q[gi])
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_rs2_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk),
          .D  (rs2_d),
          .Q  (rs2_q[gi])
      );
    end
  endgenerate
`else
  assign rs1_q = inst_r[19:15];
  assign rs2_q = inst_r[24:20];
`endif

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      inst_r <= 32'h0000_0013;
    end else if (inst_latch_en) begin
      inst_r <= imem_rdata;
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      imem_addr_r <= RESET_VECTOR;
      want_pc_r   <= RESET_VECTOR;
      pc_r        <= RESET_VECTOR;
      vld_r       <= 1'b0;
    end else begin
      imem_addr_r <= branch_taken ? branch_target : imem_addr_nobr;
      want_pc_r   <= branch_taken ? branch_target : want_pc_nobr;
      pc_r        <= branch_taken ? pc_r : pc_nobr;
      if (branch_taken) begin
        vld_r <= 1'b0;
      end else if (imem_ready) begin
        if (got) vld_r <= 1'b1;
        else if (re_steer_en) vld_r <= 1'b0;
      end else if (want) begin
        vld_r <= 1'b0;
      end
    end
  end

  // Track the pc of the arriving word: the address driven on the last ready cycle.
  always_ff @(posedge clk) begin
    if (!rst_n) inflight_pc_r <= ~RESET_VECTOR;
    else inflight_pc_r <= (branch_taken && !imem_ready) ? ~branch_target : inflight_pc_nobr;
  end

`ifdef USE_GF180_FETCH_BUF
  logic _unused_inst_r_rs;
  assign _unused_inst_r_rs = &{1'b0, inst_r[24:15]};
`endif

endmodule

`default_nettype wire
