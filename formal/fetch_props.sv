// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/fetch.sv (single-clock clk domain).
// Drives fetch with an arbitrary skew-1 certified instruction memory
// (imem_ready=1 => imem_rdata == prev_imem_addr ^ SALT) and proves unboundedly
// that fetch never presents a mismatched (pc, inst) pair, honors redirects and
// stalls, and never speculates past want + 4.

`default_nettype none

module fetch_props (
    input logic        clk,
    input logic        rst_n,
    input logic        stall,
    input logic        branch_taken,
    input logic [31:0] branch_target,
    input logic        imem_ready,
    input logic [31:0] entry_pc
);

  (* anyconst *) logic [31:0] SALT;

  logic [31:0] imem_addr;
  logic [31:0] imem_rdata;
  logic        inst_vld;
  logic [31:0] inst;
  logic [19:0] rf_rs1_rep;
  logic [19:0] rf_rs2_rep;
  logic [31:0] pc;

  // Skew-1 certified imem model:
  //   - ready must be 0 if imem_addr changed on the previous edge (1-cycle SRAM latency)
  //   - when ready is 1, rdata is the exact instruction for prev_imem_addr
  logic [31:0] prev_imem_addr = 32'd0;
  logic        prev_valid     = 1'b0;
  logic        f_live         = 1'b0;

  always_ff @(posedge clk) begin
    f_live         <= 1'b1;
    prev_imem_addr <= imem_addr;
    prev_valid     <= f_live;
  end

  assign imem_rdata = prev_imem_addr ^ SALT;

  always_comb begin
    assume (rst_n == f_live);
    // Word-aligned reset & redirect targets (RV32I)
    assume (entry_pc[1:0] == 2'b00);
    assume (branch_target[1:0] == 2'b00);
    // Skew-1 contract: no ready on cycle 0/1 or after an address change
    if (!prev_valid) assume (!imem_ready);
  end

  // Track whether address changed at the previous clock edge
  logic [31:0] prev2_imem_addr = 32'd0;
  always_ff @(posedge clk) prev2_imem_addr <= prev_imem_addr;
  // Note: fetch.sv contract is: imem_ready=1 => imem_rdata is mem[prev_imem_addr],
  // which holds even when imem_addr changes on the SAME cycle (since prev_imem_addr
  // is the address driven BEFORE the edge). That is already exact via imem_rdata = prev_imem_addr ^ SALT!

  fetch dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .stall        (stall),
      .branch_taken (branch_taken),
      .branch_target(branch_target),
      .imem_addr    (imem_addr),
      .imem_rdata   (imem_rdata),
      .imem_ready   (imem_ready),
      .inst_vld     (inst_vld),
      .inst         (inst),
      .rf_rs1_rep   (rf_rs1_rep),
      .rf_rs2_rep   (rf_rs2_rep),
      .pc           (pc),
      .entry_pc     (entry_pc)
  );

  // Previous-cycle snapshots for transition checks
  logic        p_live = 1'b0;
  logic        p_stall, p_br_taken, p_vld;
  logic [31:0] p_br_target, p_pc, p_inst;

  always_ff @(posedge clk) begin
    p_live      <= f_live;
    p_stall     <= stall;
    p_br_taken  <= branch_taken;
    p_br_target <= branch_target;
    p_vld       <= inst_vld;
    p_pc        <= pc;
    p_inst      <= inst;
  end

  wire [31:0] want = inst_vld ? (pc + 32'd4) : pc;

  always_comb
    if (f_live) begin
      // 1. Core correctness: every presented instruction matches its PC
      if (inst_vld) assert (inst == (pc ^ SALT));
      // 1b. Replicated 5b RF select bits always match inst[19:15] / inst[24:20]
      assert (rf_rs1_rep == {4{inst[19:15]}});
      assert (rf_rs2_rep == {4{inst[24:20]}});

      // 2. Word alignment preserved
      assert (pc[1:0] == 2'b00);
      assert (imem_addr[1:0] == 2'b00);

      // 3. No runaway speculation: imem bus stays at want or want+4
      assert (imem_addr == want || imem_addr == (want + 32'd4));

      // 4. Transition checks
      if (p_live) begin
        if (p_br_taken) begin
          assert (!inst_vld);
          assert (pc == p_br_target);
          assert (imem_addr == p_br_target);
        end else if (p_vld && p_stall) begin
          assert (inst_vld);
          assert (pc == p_pc);
          assert (inst == p_inst);
        end else if (p_vld && !p_stall) begin
          assert (pc == (p_pc + 32'd4));
        end
      end
    end

endmodule

`default_nettype wire
