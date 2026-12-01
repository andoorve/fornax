// SPDX-License-Identifier: Apache-2.0
//
// fpu_tb: directed vector tests for the Zfinx FP unit. Expected results are
// hand-encoded binary32 bit patterns (IEEE-754), covering normals, +-0, +-inf,
// NaN, overflow, underflow/FTZ, RNE ties, and fcvt saturation boundaries.

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module fpu_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic        start = 1'b0;
  logic [`FP_OP_WIDTH-1:0] fpu_op = `FP_ADD;
  logic [31:0] a = 32'b0, b = 32'b0;
  logic [31:0] result;
  logic        done, busy;

  fpu u_dut (
      .clk(clk), .rst_n(rst_n), .start(start), .fpu_op(fpu_op),
      .a(a), .b(b), .result(result), .done(done), .busy(busy)
  );

  integer errors = 0;

  // Multi-cycle op: present operands at a negedge (issue cycle), wait ncyc cycles,
  // sample result in the done cycle. Checks done is low until the last cycle.
  task automatic run_multi(input logic [`FP_OP_WIDTH-1:0] op, input logic [31:0] xa,
                           input logic [31:0] xb, input integer ncyc,
                           input logic [31:0] exp, input logic [8*24:1] name);
    begin
      @(negedge clk);
      fpu_op = op; a = xa; b = xb; start = 1'b1;
      #1;
      if (done !== 1'b0) begin
        $display("FAIL %0s: done asserted in issue cycle", name);
        errors = errors + 1;
      end
      repeat (ncyc - 1) @(posedge clk);
      #1;
      if (done !== 1'b1) begin
        $display("FAIL %0s: done not high at cycle %0d (got %h exp %h)", name, ncyc, result, exp);
        errors = errors + 1;
      end
      if (result !== exp) begin
        $display("FAIL %0s: got %h exp %h", name, result, exp);
        errors = errors + 1;
      end
      @(posedge clk);
      #1;
      start = 1'b0;
    end
  endtask

  // Single-cycle op: combinational result in the issue cycle
  task automatic run_single(input logic [`FP_OP_WIDTH-1:0] op, input logic [31:0] xa,
                            input logic [31:0] xb, input logic [31:0] exp,
                            input logic [8*24:1] name);
    begin
      @(negedge clk);
      fpu_op = op; a = xa; b = xb; start = 1'b1;
      #1;
      if (done !== 1'b1 || busy !== 1'b0) begin
        $display("FAIL %0s: done=%b busy=%b (expected done=1 busy=0)", name, done, busy);
        errors = errors + 1;
      end
      if (result !== exp) begin
        $display("FAIL %0s: got %h exp %h", name, result, exp);
        errors = errors + 1;
      end
      @(posedge clk);
      #1;
      start = 1'b0;
    end
  endtask

  localparam logic [31:0] P1_0  = 32'h3F800000;  // +1.0
  localparam logic [31:0] P1_5  = 32'h3FC00000;  // +1.5
  localparam logic [31:0] P2_0  = 32'h40000000;  // +2.0
  localparam logic [31:0] P2_25 = 32'h40100000;  // +2.25
  localparam logic [31:0] P3_0  = 32'h40400000;  // +3.0
  localparam logic [31:0] P3_5  = 32'h40600000;  // +3.5
  localparam logic [31:0] P3_75 = 32'h40700000;  // +3.75
  localparam logic [31:0] P5_0  = 32'h40A00000;  // +5.0
  localparam logic [31:0] N1_0  = 32'hBF800000;  // -1.0
  localparam logic [31:0] N1_5  = 32'hBFC00000;  // -1.5
  localparam logic [31:0] N2_0  = 32'hC0000000;  // -2.0
  localparam logic [31:0] N2_5  = 32'hC0200000;  // -2.5
  localparam logic [31:0] PZERO = 32'h00000000;
  localparam logic [31:0] NZERO = 32'h80000000;
  localparam logic [31:0] PINF  = 32'h7F800000;
  localparam logic [31:0] NINF  = 32'hFF800000;
  localparam logic [31:0] PNAN  = 32'h7FC00000;  // canonical quiet NaN
  localparam logic [31:0] QNAN  = 32'h7FA00000;  // some other quiet NaN
  localparam logic [31:0] MINN  = 32'h7F7FFFFF;  // largest finite
  localparam logic [31:0] TINY  = 32'h00800000;  // smallest normal
  localparam logic [31:0] SUBN  = 32'h00000001;  // smallest subnormal (flushed)

  initial begin
    $display("--- Running fpu_tb ---");
    repeat (3) @(posedge clk);
    rst_n = 1'b1;

    // ---------------- fadd (2 cycles) ----------------
    run_multi(`FP_ADD, P1_5, P2_25, 2, P3_75, "fadd 1.5+2.25");
    run_multi(`FP_ADD, P1_0, N1_0, 2, PZERO, "fadd 1.0+(-1.0) = +0");
    run_multi(`FP_ADD, NZERO, NZERO, 2, NZERO, "fadd -0+-0 = -0");
    run_multi(`FP_ADD, PZERO, NZERO, 2, PZERO, "fadd +0+-0 = +0");
    run_multi(`FP_ADD, PINF, NINF, 2, PNAN, "fadd inf-inf = NaN");
    run_multi(`FP_ADD, PINF, P1_0, 2, PINF, "fadd inf+1 = inf");
    run_multi(`FP_ADD, QNAN, P1_0, 2, PNAN, "fadd NaN+1 = canonical NaN");
    run_multi(`FP_ADD, 32'hFFC00000, P1_0, 2, PNAN, "fadd -NaN+1 = canonical NaN");
    run_multi(`FP_ADD, MINN, MINN, 2, PINF, "fadd overflow -> inf");
    run_multi(`FP_ADD, TINY, N1_0, 2, N1_0, "fadd tiny + -1 (align)");
    run_multi(`FP_ADD, SUBN, P1_0, 2, P1_0, "fadd subnormal flushed");
    run_multi(`FP_ADD, 32'h3F800000, 32'h33800000, 2, P1_0, "fadd RNE tie down");
    run_multi(`FP_ADD, 32'h3F800001, 32'h33800000, 2, 32'h3F800002, "fadd RNE tie up");
    run_multi(`FP_ADD, P2_0, N1_5, 2, 32'h3F000000, "fadd 2.0-1.5 = 0.5");

    // ---------------- fsub (2 cycles) ----------------
    run_multi(`FP_SUB, P2_25, P1_5, 2, 32'h3F400000, "fsub 2.25-1.5 = 0.75");
    run_multi(`FP_SUB, P1_0, P1_0, 2, PZERO, "fsub 1-1 = +0");
    run_multi(`FP_SUB, NZERO, PZERO, 2, NZERO, "fsub -0-+0 = -0");
    run_multi(`FP_SUB, PINF, PINF, 2, PNAN, "fsub inf-inf = NaN");

    // ---------------- fmul (5 cycles) ----------------
    run_multi(`FP_MUL, P1_5, P2_0, 5, P3_0, "fmul 1.5*2.0 = 3.0");
    run_multi(`FP_MUL, N2_5, P1_5, 5, 32'hC0700000, "fmul -2.5*1.5 = -3.75");
    run_multi(`FP_MUL, P1_0, N1_0, 5, N1_0, "fmul 1*-1 = -1");
    run_multi(`FP_MUL, PINF, PZERO, 5, PNAN, "fmul inf*0 = NaN");
    run_multi(`FP_MUL, NINF, N2_0, 5, PINF, "fmul -inf*-2 = inf");
    run_multi(`FP_MUL, MINN, P2_0, 5, PINF, "fmul overflow -> inf");
    run_multi(`FP_MUL, TINY, 32'h3E800000, 5, PZERO, "fmul underflow -> FTZ 0");
    run_multi(`FP_MUL, N2_0, PZERO, 5, NZERO, "fmul -2*0 = -0");
    run_multi(`FP_MUL, QNAN, P2_0, 5, PNAN, "fmul NaN*2 = canonical NaN");
    // 0.1 * 10.0 -> 1.0 (rounding through the product)
    run_multi(`FP_MUL, 32'h3DCCCCCD, 32'h41200000, 5, P1_0, "fmul 0.1*10 = 1.0");

    // ---------------- fcvt int -> float (2 cycles) ----------------
    run_multi(`FP_I2FW, 32'd5, 32'b0, 2, P5_0, "fcvt.s.w 5 -> 5.0");
    run_multi(`FP_I2FW, -32'd3, 32'b0, 2, 32'hC0400000, "fcvt.s.w -3 -> -3.0");
    run_multi(`FP_I2FW, 32'd0, 32'b0, 2, PZERO, "fcvt.s.w 0 -> +0");
    run_multi(`FP_I2FW, 32'h80000000, 32'b0, 2, 32'hCF000000, "fcvt.s.w -2^31");
    run_multi(`FP_I2FW, 32'h7FFFFFFF, 32'b0, 2, 32'h4F000000, "fcvt.s.w 2^31-1 (rounds)");
    run_multi(`FP_I2FWU, 32'hFFFFFFFF, 32'b0, 2, 32'h4F800000, "fcvt.s.wu 2^32-1");
    run_multi(`FP_I2FWU, 32'd7, 32'b0, 2, 32'h40E00000, "fcvt.s.wu 7 -> 7.0");

    // ---------------- fcvt float -> int (2 cycles) ----------------
    run_multi(`FP_F2IW, P3_75, 32'b0, 2, 32'd4, "fcvt.w.s 3.75 -> 4 (RNE up)");
    run_multi(`FP_F2IW, 32'h40100000, 32'b0, 2, 32'd2, "fcvt.w.s 2.25 -> 2 (RNE down)");
    run_multi(`FP_F2IW, 32'h40000000, 32'b0, 2, 32'd2, "fcvt.w.s 2.0 -> 2 (exact)");
    run_multi(`FP_F2IW, N2_5, 32'b0, 2, -32'd2, "fcvt.w.s -2.5 -> -2 (RNE even)");
    run_multi(`FP_F2IW, PINF, 32'b0, 2, 32'h7FFFFFFF, "fcvt.w.s +inf -> sat max");
    run_multi(`FP_F2IW, NINF, 32'b0, 2, 32'h80000000, "fcvt.w.s -inf -> sat min");
    run_multi(`FP_F2IW, QNAN, 32'b0, 2, 32'd0, "fcvt.w.s NaN -> 0");
    run_multi(`FP_F2IW, MINN, 32'b0, 2, 32'h7FFFFFFF, "fcvt.w.s overflow -> sat max");
    run_multi(`FP_F2IW, 32'hCF000001, 32'b0, 2, 32'h80000000, "fcvt.w.s < -2^31 -> sat min");
    run_multi(`FP_F2IW, 32'h3EFFFFFF, 32'b0, 2, 32'd0, "fcvt.w.s 0.499 -> 0");
    run_multi(`FP_F2IWU, P3_75, 32'b0, 2, 32'd4, "fcvt.wu.s 3.75 -> 4");
    run_multi(`FP_F2IWU, N2_5, 32'b0, 2, 32'd0, "fcvt.wu.s negative -> 0");
    run_multi(`FP_F2IWU, 32'h4F800000, 32'b0, 2, 32'hFFFFFFFF, "fcvt.wu.s 2^32 -> sat max");

    // ---------------- single-cycle ops ----------------
    run_single(`FP_SGNJ, P2_0, N1_0, N2_0, "fsgnj 2.0 <- sign(-1)");
    run_single(`FP_SGNJN, P2_0, N1_0, P2_0, "fsgnjn 2.0 <- !sign(-1)");
    run_single(`FP_SGNJX, N1_0, N1_0, P1_0, "fsgnjx -1 ^ -1 = +1");
    run_single(`FP_MIN, P1_5, P2_0, P1_5, "fmin 1.5,2.0");
    run_single(`FP_MAX, P1_5, P2_0, P2_0, "fmax 1.5,2.0");
    run_single(`FP_MIN, P1_5, QNAN, PNAN, "fmin with NaN -> canonical");
    run_single(`FP_MAX, P1_5, QNAN, PNAN, "fmax with NaN -> canonical");
    run_single(`FP_FLE, P1_5, P2_0, 32'd1, "fle 1.5<=2.0");
    run_single(`FP_FLE, P2_0, P1_5, 32'd0, "fle 2.0<=1.5");
    run_single(`FP_FLT, N2_5, P1_5, 32'd1, "flt -2.5<1.5");
    run_single(`FP_FLT, P1_5, N2_5, 32'd0, "flt 1.5<-2.5");
    run_single(`FP_FEQ, P1_5, P2_0, 32'd0, "feq 1.5==2.0");
    run_single(`FP_FEQ, PZERO, NZERO, 32'd1, "feq +0==-0");
    run_single(`FP_FEQ, P1_5, QNAN, 32'd0, "feq with NaN");

    // Back-to-back dependent multi-cycle ops (no-forwarding contract)
    run_multi(`FP_ADD, P1_5, P2_0, 2, P3_5, "chain1 1.5+2.0");
    run_multi(`FP_ADD, P3_5, P3_5, 2, 32'h40E00000, "chain2 3.5+3.5 = 7.0");

    if (errors == 0) $display("fpu_tb: ALL PASS");
    else begin
      $display("fpu_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
