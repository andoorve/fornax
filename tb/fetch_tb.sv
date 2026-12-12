// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

module fetch_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic        stall = 1'b0;
  logic        branch_taken = 1'b0;
  logic [31:0] branch_target = 32'd0;

  logic [31:0] imem_addr;
  logic [31:0] imem_rdata = 32'd0;
  logic        imem_ready;      // final ready into the DUT
  logic        imem_rdy_en = 1'b1;  // tb-driven backpressure gate

  // Certified-ready model: rdata is always word(pend) (implicit reads);
  // ready = the pipe has a word. Offer filtering is the fetch's job
  // (its alignment derivation rejects drain beats and pipe repeats).
  logic [31:0] m_pend = 32'h0;
  logic        m_pend_rd = 1'b0;  // no certified word before the first read completes

  logic        inst_vld;
  logic [31:0] inst;
  logic [19:0] rf_rs1_rep, rf_rs2_rep;
  logic [31:0] pc;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      imem_rdata <= 32'd0;
      m_pend     <= 32'h0;
      m_pend_rd  <= 1'b0;
    end else begin
      imem_rdata <= 32'hA000_0000 | imem_addr;
      m_pend     <= imem_addr;
      m_pend_rd  <= 1'b1;
    end
  end
  logic        m_rdy;
  always_comb begin
    m_rdy = m_pend_rd;
  end
  assign imem_ready = m_rdy & imem_rdy_en;

  fetch #(
  ) u_dut (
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
      .entry_pc     (32'h0000_0000)
  );

  integer errors = 0;

  task expect_retire(input logic [31:0] exp_pc);
    begin
      @(negedge clk);
      while (!inst_vld) begin
        @(posedge clk);
        @(negedge clk);
      end
      if (pc !== exp_pc || inst !== (32'hA000_0000 | exp_pc) ||
          rf_rs1_rep !== {4{inst[19:15]}} || rf_rs2_rep !== {4{inst[24:20]}}) begin
        $display("FAIL retire: got pc=%h inst=%h rs1=%h rs2=%h, exp pc=%h inst=%h",
                 pc, inst, rf_rs1_rep, rf_rs2_rep, exp_pc, 32'hA000_0000 | exp_pc);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  task expect_retire_next_cycle(input logic [31:0] exp_pc);
    begin
      @(negedge clk);
      if (!inst_vld || pc !== exp_pc || inst !== (32'hA000_0000 | exp_pc)) begin
        $display("FAIL 1-cpi retire: vld=%b got pc=%h inst=%h, exp pc=%h", inst_vld, pc, inst,
                 exp_pc);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  initial begin
    $dumpfile("tb/fetch_tb.vcd");
    $dumpvars(0, fetch_tb);
    $display("--- Running fetch_tb ---");
    rst_n = 1'b0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    imem_rdy_en <= 1'b1;

    // 1. Sequential stream; 1-CPI once warm (PC = 0, 4, 8, 12). The very
    // first retire edge may carry one bubble from the cold skew-0 bus.
    expect_retire(32'h00);
    expect_retire(32'h04);
    expect_retire_next_cycle(32'h08);
    expect_retire_next_cycle(32'h0C);

    // 2. Stall hold on PC = 0x10 for 3 cycles (S_AHEAD -> S_FILL -> S_HOLD), then resume
    @(negedge clk);
    while (!inst_vld) begin
      @(posedge clk);
      @(negedge clk);
    end
    stall = 1'b1;
    repeat (3) begin
      @(posedge clk);
      @(negedge clk);
      if (!inst_vld || pc !== 32'h10 || inst !== 32'hA000_0010) begin
        $display("FAIL stall hold: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
        errors = errors + 1;
      end
    end
    stall = 1'b0;
    @(posedge clk);  // accept 0x10

    // Because 0x14 was held on imem in S_HOLD, 0x14 is latched immediately on
    // the un-stall edge (zero bubble after 0x10!), followed by 1 bubble while
    // S_FILL -> S_AHEAD refills the pipeline for 0x18, then 1-CPI to 0x1C.
    expect_retire_next_cycle(32'h14);
    expect_retire(32'h18);
    expect_retire_next_cycle(32'h1C);

    // 3. Branch redirect to 0x200
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0200;
    @(posedge clk);
    branch_taken <= 1'b0;

    expect_retire(32'h200);
    expect_retire_next_cycle(32'h204);

    // 4. imem_ready = 0 backpressure:
    // Set imem_ready = 0 immediately after 0x204 retires; 0x208 is already in
    // present bank and retires on the next cycle, then inst_vld drops to 0.
    imem_rdy_en <= 1'b0;
    expect_retire_next_cycle(32'h208);
    repeat (3) begin
      @(negedge clk);
      if (inst_vld !== 1'b0) begin
        $display("FAIL imem_ready=0 did not deassert inst_vld");
        errors = errors + 1;
      end
      @(posedge clk);
    end
    imem_rdy_en <= 1'b1;
    // A ready=0 gap drains the imem pipe (the in-flight word is untrusted and
    // re-read): resume costs one ramp cycle; strict 1-CPI from the word after.
    expect_retire(32'h20C);
    expect_retire(32'h210);

    // 5. Exactly 1-cycle stall: sync on 0x214's presentation cycle, stall it.
    @(negedge clk);
    begin
      int guard;
      guard = 0;
      while ((!inst_vld || pc !== 32'h214) && guard < 50) begin
        @(negedge clk);
        guard = guard + 1;
      end
      if (guard >= 50) begin
        $display("FAIL 1cyc stall sync: never saw pc=214 (pc=%h vld=%b)", pc, inst_vld);
        errors = errors + 1;
      end
      stall = 1'b1;
    end
    @(posedge clk);
    @(negedge clk);
    if (!inst_vld || pc !== 32'h214 || inst !== 32'hA000_0214) begin
      $display("FAIL 1cyc stall hold: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
      errors = errors + 1;
    end
    stall = 1'b0;
    @(posedge clk);  // accept 0x214
    expect_retire(32'h218);       // ramp after stall rewind
    expect_retire(32'h21C);
    expect_retire_next_cycle(32'h220);

    // 6. Alternating 1-cycle stalls on consecutive instructions (0x224..0x22C):
    // sync on each instruction's presentation cycle, stall exactly that cycle.
    for (int i = 0; i < 3; i++) begin
      logic [31:0] exp_a;
      exp_a = 32'h224 + (i * 32'd4);
      @(negedge clk);
      begin
        int guard;
        guard = 0;
        while ((!inst_vld || pc !== exp_a) && guard < 50) begin
          @(negedge clk);
          guard = guard + 1;
        end
        if (guard >= 50) begin
          $display("FAIL alternating stall %0d sync: never saw pc=%h", i, exp_a);
          errors = errors + 1;
        end
        stall = 1'b1;
      end
      @(posedge clk);
      @(negedge clk);
      if (!inst_vld || pc !== exp_a || inst !== (32'hA000_0000 | exp_a)) begin
        $display("FAIL alternating stall %0d: vld=%b pc=%h", i, inst_vld, pc);
        errors = errors + 1;
      end
      stall = 1'b0;
      @(posedge clk);
    end
    expect_retire(32'h230);

    // 7. Branch while stall = 1 (branch_taken must override stall)
    @(negedge clk);
    while (!inst_vld)
      @(negedge clk);
    stall = 1'b1;
    @(posedge clk);
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0300;
    @(posedge clk);
    branch_taken <= 1'b0;
    stall = 1'b0;
    expect_retire(32'h300);
    expect_retire_next_cycle(32'h304);

    // 8. Branch while imem_ready = 0 (branch during in-flight icache miss).
    // Under the certified contract the stale-refill rejection is the icache's
    // certification job (covered in icache_tb); fetch presents the first
    // certified word after the redirect, which is the branch target.
    @(negedge clk);
    imem_rdy_en   <= 1'b0;
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0400;
    @(posedge clk);
    branch_taken <= 1'b0;
    repeat (2) begin
      @(negedge clk);
      if (inst_vld !== 1'b0) begin
        $display("FAIL branch during miss: inst_vld=%b while imem_ready=0", inst_vld);
        errors = errors + 1;
      end
      @(posedge clk);
    end
    imem_rdy_en <= 1'b1;
    // Ramp: the bus rewound to the target during the gap; resume latches the
    // target, then one dup-reject cycle, then 1-CPI.
    expect_retire(32'h400);
    expect_retire(32'h404);

    // 9. Simultaneous stall = 1 and imem_ready = 0 (sync on 0x408 first)
    @(negedge clk);
    begin
      int guard;
      guard = 0;
      while ((!inst_vld || pc !== 32'h408) && guard < 50) begin
        @(negedge clk);
        guard = guard + 1;
      end
      if (guard >= 50) begin
        $display("FAIL stall+gap sync: never saw pc=408 (pc=%h vld=%b)", pc, inst_vld);
        errors = errors + 1;
      end
      stall   = 1'b1;
      imem_rdy_en <= 1'b0;
    end
    repeat (3) begin
      @(posedge clk);
      @(negedge clk);
      if (!inst_vld || pc !== 32'h408 || inst !== 32'hA000_0408) begin
        $display("FAIL stall+!imem_ready: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
        errors = errors + 1;
      end
    end
    stall = 1'b0;
    imem_rdy_en <= 1'b1;
    @(posedge clk);  // accept 0x408
    // One ramp cycle after the stall+ready=0 gap (pipe drained), then 1-CPI.
    expect_retire(32'h40C);
    expect_retire(32'h410);
    expect_retire_next_cycle(32'h414);

    // 10. Back-to-back branches + stall asserted during bubble (inst_vld=0)
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0500;
    @(posedge clk);
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0600;
    stall = 1'b1;  // stall high during bubble (vld_r=0): must still latch 0x600
    @(posedge clk);
    branch_taken <= 1'b0;
    repeat (2) @(posedge clk);  // allow 0x600 to latch into present slot while stall=1
    @(negedge clk);
    if (!inst_vld || pc !== 32'h600 || inst !== 32'hA000_0600) begin
      $display("FAIL stall-during-bubble: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
      errors = errors + 1;
    end
    stall = 1'b0;
    @(posedge clk);  // accept 0x600
    expect_retire(32'h604);
    expect_retire_next_cycle(32'h608);

    // 11. Branch to next sequential (target == want, the beat arriving this
    // cycle). Regression for the alignment analysis: the on-bus target beat
    // is discarded with the rest of the stale stream and the uniform 2-cycle
    // redirect applies. (This is the case the want_q contract variant
    // mis-suppressed.)
    @(negedge clk);
    while (!inst_vld)
      @(negedge clk);
    begin : b2n
      logic [31:0] tgt;
      tgt = pc + 32'd4;
      branch_taken  <= 1'b1;
      branch_target <= tgt;
      @(posedge clk);
      branch_taken <= 1'b0;
      // Tolerant spacing: uniform 2-cycle redirect, content correctness is
      // what this test pins down.
      expect_retire(tgt);
      expect_retire(tgt + 32'd4);
      expect_retire_next_cycle(tgt + 32'd8);
    end

    // 12. Branch skipping one instruction (B -> B+8). Regression: the
    // target is NOT the beat arriving this cycle (it is the in-flight read),
    // so the redirect re-points plainly; the target retires after one gap
    // and the duplicated re-read beat is rejected at a second gap before
    // 1-CPI resumes. (The other case that killed the want_q variants.)
    @(negedge clk);
    while (!inst_vld)
      @(negedge clk);
    begin : skip1
      logic [31:0] tgt;
      tgt = pc + 32'd8;
      branch_taken  <= 1'b1;
      branch_target <= tgt;
      @(posedge clk);
      branch_taken <= 1'b0;
      expect_retire(tgt);                    // 1 gap: target arrives the cycle after the redirect
      expect_retire(tgt + 32'd4);            // 1 more gap: dup re-read beat rejected
      expect_retire_next_cycle(tgt + 32'd8); // 1-CPI resume
    end

    // 13. Branch skipping two instructions (B -> B+12). Regression: the
    // target is NOT the in-flight read (it is in-flight+4); the redirect
    // must re-point the bus at the target plainly — requesting target+4
    // would skip the target's fetch entirely and hang the stream.
    @(negedge clk);
    while (!inst_vld)
      @(negedge clk);
    begin : skip2
      logic [31:0] tgt;
      tgt = pc + 32'd12;
      branch_taken  <= 1'b1;
      branch_target <= tgt;
      @(posedge clk);
      branch_taken <= 1'b0;
      expect_retire(tgt);                    // in-flight beat rejected
      expect_retire_next_cycle(tgt + 32'd4); // 1-CPI resume
    end

    if (errors == 0) $display("fetch_tb: ALL PASS");
    else begin
      $display("fetch_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
