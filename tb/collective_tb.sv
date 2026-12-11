// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module collective_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic [3:0]                     inst_vld = '0;
  logic [3:0]                     is_coll = '0;
  logic [3:0][`COLL_OP_WIDTH-1:0] coll_op = '0;
  logic [3:0][              31:0] coll_data = '0;
  logic [3:0][               5:0] coll_meta = '0;
  logic [3:0][              31:0] coll_rdata;
  logic [3:0]                     coll_ready;

  collective u_dut (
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

  integer      errors = 0;
  logic [31:0] exp      [0:3];
  logic [3:0][1:0] src = '0;  // shuffle/scatter source core per core (meta[5:4])

  // Add cores in `who` as requesters of the already-set op/data/meta (like a stalled core holding its
  // instruction), check each core's result the cycle it sees coll_ready, and retire it on
  // the next edge. Fails if any core is still waiting after 20 cycles.
  task automatic run(input logic [3:0] who, input logic [8*24:1] name);
    logic   [3:0] pending;
    logic   [3:0] retire;
    integer       n;
    begin
      @(negedge clk);
      inst_vld = inst_vld | who;  // cores already waiting stay waiting
      is_coll  = is_coll | who;
      pending  = who;
      n        = 0;
      while (pending != 0 && n < 20) begin
        #1;
        retire = pending & coll_ready;
        for (int i = 0; i < 4; i++) begin
          if (retire[i] && coll_rdata[i] !== exp[i]) begin
            $display("FAIL %0s core%0d: got=%h exp=%h", name, i, coll_rdata[i], exp[i]);
            errors = errors + 1;
          end
        end
        @(posedge clk);
        #1;
        inst_vld = inst_vld & ~retire;
        is_coll  = is_coll & ~retire;
        pending  = pending & ~retire;
        n        = n + 1;
        // Return right after the retiring edge so the next run() issues back-to-back,
        // like a core whose next instruction is also a collective.
        if (pending != 0) @(negedge clk);
      end
      if (pending != 0) begin
        $display("FAIL %0s: cores %b never ready", name, pending);
        errors   = errors + 1;
        inst_vld = '0;
        is_coll  = '0;
      end
    end
  endtask

  // Same op on all cores, mask in meta[3:0] (0 = all), shuffle/scatter source in meta[5:4]
  task automatic set_all(input logic [`COLL_OP_WIDTH-1:0] op, input logic [3:0] mask);
    coll_op   = {4{op}};
    coll_meta = {{src[3], mask}, {src[2], mask}, {src[1], mask}, {src[0], mask}};
  endtask

  task automatic set_data(input logic [31:0] d0, d1, d2, d3);
    coll_data = {d3, d2, d1, d0};
  endtask

  task automatic set_exp(input logic [31:0] e0, e1, e2, e3);
    exp[0] = e0;
    exp[1] = e1;
    exp[2] = e2;
    exp[3] = e3;
  endtask

  task automatic expect_idle(input integer cycles, input logic [3:0] who,
                             input logic [8*24:1] name);
    repeat (cycles) begin
      @(negedge clk);
      #1;
      if ((coll_ready & who) != 0) begin
        $display("FAIL %0s: ready=%b early", name, coll_ready);
        errors = errors + 1;
      end
    end
  endtask

  initial begin
    $display("--- Running collective_tb ---");
    repeat (3) @(posedge clk);
    rst_n = 1'b1;

    // CORE_ID: local, no group needed
    set_all(`COLL_CORE_ID, 4'b0000);
    set_exp(0, 1, 2, 3);
    run(4'b0100, "core_id_single");
    run(4'b1111, "core_id_all");

    // Reductions across all cores (mask 0 = all)
    set_data(32'd10, 32'd20, 32'd30, 32'd40);
    set_all(`COLL_ADD, 4'b0000);
    set_exp(100, 100, 100, 100);
    run(4'b1111, "add_all");

    set_data(-32'sd5, 32'd3, 32'd7, -32'sd100);
    set_all(`COLL_MAX, 4'b1111);
    set_exp(7, 7, 7, 7);
    run(4'b1111, "max");
    set_all(`COLL_MIN, 4'b1111);
    set_exp(-100, -100, -100, -100);
    run(4'b1111, "min");
    set_all(`COLL_MAXU, 4'b1111);
    set_exp(-5, -5, -5, -5);
    run(4'b1111, "maxu");
    set_all(`COLL_MINU, 4'b1111);
    set_exp(3, 3, 3, 3);
    run(4'b1111, "minu");

    // Partial masks: non-members must not leak in (zero pad for MAX, ones pad for AND)
    set_data(32'd99, -32'sd7, 32'd99, -32'sd2);
    set_all(`COLL_MAX, 4'b1010);
    exp[1] = -2;
    exp[3] = -2;
    run(4'b1010, "max_mask_1010_neg");
    set_all(`COLL_MINU, 4'b0001);
    exp[0] = 99;
    run(4'b0001, "minu_single_core");

    set_data(32'hF0F0_00FF, 32'h0, 32'h0FF0_00F0, 32'h0);
    set_all(`COLL_AND, 4'b0101);
    exp[0] = 32'h00F0_00F0;
    exp[2] = 32'h00F0_00F0;
    run(4'b0101, "and_mask_0101");
    set_all(`COLL_OR, 4'b0101);
    exp[0] = 32'hFFF0_00FF;
    exp[2] = 32'hFFF0_00FF;
    run(4'b0101, "or_mask_0101");
    set_all(`COLL_XOR, 4'b0101);
    exp[0] = 32'hFF00_000F;
    exp[2] = 32'hFF00_000F;
    run(4'b0101, "xor_mask_0101");

    // BARRIER returns the group mask
    set_all(`COLL_BARRIER, 4'b0000);
    set_exp(32'hF, 32'hF, 32'hF, 32'hF);
    run(4'b1111, "barrier_all");
    set_all(`COLL_BARRIER, 4'b0110);
    exp[1] = 32'h6;
    exp[2] = 32'h6;
    run(4'b0110, "barrier_0110");

    // BALLOT / ALLGATHER_B
    set_data(32'd0, 32'd5, 32'd0, 32'h8000_0000);
    set_all(`COLL_BALLOT, 4'b0000);
    set_exp(32'hA, 32'hA, 32'hA, 32'hA);
    run(4'b1111, "ballot");
    set_data(32'hAAAA_AA11, 32'hBBBB_BB22, 32'hCCCC_CC33, 32'hDDDD_DD44);
    set_all(`COLL_ALLGATHER_B, 4'b0000);
    set_exp(32'h4433_2211, 32'h4433_2211, 32'h4433_2211, 32'h4433_2211);
    run(4'b1111, "allgather_b");

    // SHUFFLE / SCATTER_B: core i reads from src core (i+1)%4 via meta[5:4]
    src = {2'd0, 2'd3, 2'd2, 2'd1};
    set_all(`COLL_SHUFFLE, 4'b0000);
    set_exp(32'hBBBB_BB22, 32'hCCCC_CC33, 32'hDDDD_DD44, 32'hAAAA_AA11);
    run(4'b1111, "shuffle");
    set_data(32'h0302_0100, 32'h1312_1110, 32'h2322_2120, 32'h3332_3130);
    set_all(`COLL_SCATTER_B, 4'b0000);
    set_exp(32'h10, 32'h21, 32'h32, 32'h03);
    run(4'b1111, "scatter_b");
    src = '0;

    // Two disjoint groups at once, different ops: {0,1} ADD and {2,3} XOR
    set_data(32'd1, 32'd2, 32'h0F, 32'hF0);
    coll_op   = {`COLL_XOR, `COLL_XOR, `COLL_ADD, `COLL_ADD};
    coll_meta = {6'b00_1100, 6'b00_1100, 6'b00_0011, 6'b00_0011};
    set_exp(3, 3, 32'hFF, 32'hFF);
    run(4'b1111, "two_groups");

    // Barrier semantics: core 0 waits until core 1 arrives
    set_data(32'd4, 32'd6, 32'd0, 32'd0);
    set_all(`COLL_ADD, 4'b0011);
    @(negedge clk);
    inst_vld = 4'b0001;
    is_coll  = 4'b0001;
    expect_idle(4, 4'b0001, "early_core0");
    exp[0] = 10;
    exp[1] = 10;
    run(4'b0011, "late_core1");

    // Mask mismatch: core 1 alone (mask 0010) fires, core 0 (mask 0011) keeps waiting
    set_data(32'd1, 32'd8, 32'd0, 32'd0);
    coll_op[0]   = `COLL_ADD;
    coll_op[1]   = `COLL_ADD;
    coll_meta[0] = 6'b00_0011;
    coll_meta[1] = 6'b00_0010;
    exp[1]       = 8;
    @(negedge clk);
    inst_vld = 4'b0001;
    is_coll  = 4'b0001;
    run(4'b0010, "mismatch_core1_alone");
    expect_idle(4, 4'b0001, "mismatch_core0_waits");
    inst_vld = '0;
    is_coll  = '0;

    // is_coll without inst_vld must not count as a request
    set_data(32'd1, 32'd1, 32'd1, 32'd1);
    set_all(`COLL_ADD, 4'b0000);
    @(negedge clk);
    is_coll = 4'b1111;
    expect_idle(3, 4'b1111, "no_inst_vld");
    is_coll = '0;

    // ---------------- FP collectives ----------------
    // fmax: all four participating
    set_data(32'h3FC00000, 32'h40000000, 32'hBF800000, 32'hFF800000);  // 1.5 2.0 -1.0 -inf
    set_all(`COLL_FMAX, 4'b0000);
    set_exp(32'h40000000, 32'h40000000, 32'h40000000, 32'h40000000);  // 2.0
    run(4'b1111, "fmax_all");

    // fmin: same data -> -inf wins
    set_all(`COLL_FMIN, 4'b0000);
    set_exp(32'hFF800000, 32'hFF800000, 32'hFF800000, 32'hFF800000);
    run(4'b1111, "fmin_all");

    // fmax with NaN participant -> canonical NaN
    set_data(32'h3FC00000, 32'h7FC00000, 32'h40000000, 32'hBF800000);
    set_all(`COLL_FMAX, 4'b0000);
    set_exp(32'h7FC00000, 32'h7FC00000, 32'h7FC00000, 32'h7FC00000);
    run(4'b1111, "fmax_nan");

    // fmin partial mask: cores 0,1 only (3.0, -2.5) -> -2.5; non-members must not leak
    set_data(32'h40400000, 32'hC0200000, 32'h7FC00000, 32'h3F800000);
    set_all(`COLL_FMIN, 4'b0011);
    exp[0] = 32'hC0200000;
    exp[1] = 32'hC0200000;
    run(4'b0011, "fmin_mask");

    // fadd all four: 1.5 + 2.25 + (-0.5) + 10.0 = 13.25
    set_data(32'h3FC00000, 32'h40100000, 32'hBF000000, 32'h41200000);
    set_all(`COLL_FADD, 4'b0000);
    set_exp(32'h41540000, 32'h41540000, 32'h41540000, 32'h41540000);
    run(4'b1111, "fadd_all");

    // fadd with NaN participant -> canonical NaN
    set_data(32'h3FC00000, 32'hFFC00000, 32'h40000000, 32'h3F800000);
    set_all(`COLL_FADD, 4'b0000);
    set_exp(32'h7FC00000, 32'h7FC00000, 32'h7FC00000, 32'h7FC00000);
    run(4'b1111, "fadd_nan");

    // fadd partial mask: cores 0,1 only; cores 2,3 (+inf fill) must not leak
    set_data(32'h3F800000, 32'h40000000, 32'h7F800000, 32'h7F800000);
    set_all(`COLL_FADD, 4'b0011);
    exp[0] = 32'h40400000;  // 3.0
    exp[1] = 32'h40400000;
    run(4'b0011, "fadd_mask");

    // fmax/fmin on negative floats (sign-magnitude ordering regression)
    set_data(32'hC0000000, 32'hBF800000, 32'hC0200000, 32'hBF000000);  // -2 -1 -2.5 -0.5
    set_all(`COLL_FMAX, 4'b0000);
    set_exp(32'hBF000000, 32'hBF000000, 32'hBF000000, 32'hBF000000);  // -0.5
    run(4'b1111, "fmax_negatives");
    set_all(`COLL_FMIN, 4'b0000);
    set_exp(32'hC0200000, 32'hC0200000, 32'hC0200000, 32'hC0200000);  // -2.5
    run(4'b1111, "fmin_negatives");

    // concurrent disjoint groups: FADD {0,1} + integer ADD {2,3} at once
    set_data(32'h3F800000, 32'h40000000, 32'd10, 32'd20);
    coll_op   = {`COLL_ADD, `COLL_ADD, `COLL_FADD, `COLL_FADD};
    coll_meta = {6'b00_1100, 6'b00_1100, 6'b00_0011, 6'b00_0011};
    exp[0] = 32'h40400000;  // 1+2 = 3
    exp[1] = 32'h40400000;
    exp[2] = 32'd30;
    exp[3] = 32'd30;
    run(4'b1111, "concurrent_fadd_add");

    // fadd determinism: NON-ASSOCIATIVE data — fixed tree (d0+d1)+(d2+d3) gives
    // a different result than any sequential order, so an order-dependent
    // implementation fails these checks
    set_data(32'h4B189680, 32'hCB189680, 32'h3F800000, 32'h3F800000);  // 1e7 -1e7 1 1
    set_all(`COLL_FADD, 4'b0000);
    set_exp(32'h40000000, 32'h40000000, 32'h40000000, 32'h40000000);  // (1e7-1e7)+(1+1) = 2
    run(4'b1111, "fadd_det_all_at_once");
    @(negedge clk);
    inst_vld = 4'b1000;  // core 3 arrives first
    is_coll  = 4'b1000;
    #1;
    @(negedge clk);
    inst_vld[1] = 1'b1;  // then core 1
    is_coll[1]  = 1'b1;
    #1;
    run(4'b0101, "fadd_det_core3_first");
    @(negedge clk);
    inst_vld = 4'b0110;  // cores 1,2 first
    is_coll  = 4'b0110;
    #1;
    run(4'b1001, "fadd_det_mid_pair_first");

    if (errors == 0) $display("collective_tb: ALL PASS");
    else begin
      $display("collective_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
