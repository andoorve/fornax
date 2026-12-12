// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

module register_file_tb;
  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic        we = 1'b0;
  logic [ 4:0] A1 = 5'd0;
  logic [ 4:0] A2 = 5'd0;
  logic [ 4:0] A3 = 5'd0;
  logic [31:0] wd = 32'd0;
  logic [31:0] rd1;
  logic [31:0] rd2;

  register_file u_dut (
      .clk      (clk),
      .we       (we),
      .A1_hi    (A1[4:3]),
      .A2_hi    (A2[4:3]),
      .A1_lo_rep({4{A1[2:0]}}),
      .A2_lo_rep({4{A2[2:0]}}),
      .A3       (A3),
      .wd       (wd),
      .rd1      (rd1),
      .rd2      (rd2)
  );

  integer i, errors = 0;

  initial begin
    $dumpfile("tb/register_file_tb.vcd");
    $dumpvars(0, register_file_tb);
    $display("--- Running register_file_tb ---");

    // 1. x0 must always read 0 even after write attempt
    @(negedge clk);
    we = 1'b1;
    A3 = 5'd0;
    wd = 32'hDEAD_BEEF;
    @(posedge clk);
    #1;
    A1 = 5'd0;
    A2 = 5'd0;
    #1;
    if (rd1 !== 32'd0 || rd2 !== 32'd0) begin
      $display("FAIL x0 write protection: rd1=%h rd2=%h", rd1, rd2);
      errors = errors + 1;
    end

    // 2. Write unique pattern to x1..x31
    for (i = 1; i < 32; i = i + 1) begin
      @(negedge clk);
      we = 1'b1;
      A3 = i[4:0];
      wd = 32'hA500_0000 | (i * 32'h0101);
      @(posedge clk);
    end
    @(negedge clk);
    we = 1'b0;

    // 3. Read back via both ports
    for (i = 1; i < 32; i = i + 1) begin
      A1 = i[4:0];
      A2 = (32 - i);
      #1;
      if (rd1 !== (32'hA500_0000 | (i * 32'h0101))) begin
        $display("FAIL rd1[x%0d]: got %h", i, rd1);
        errors = errors + 1;
      end
      if (rd2 !== (32'hA500_0000 | ((32 - i) * 32'h0101))) begin
        $display("FAIL rd2[x%0d]: got %h", 32 - i, rd2);
        errors = errors + 1;
      end
    end

    // 4. Verify we=0 does not overwrite
    @(negedge clk);
    we = 1'b0;
    A3 = 5'd5;
    wd = 32'hFFFF_FFFF;
    @(posedge clk);
    #1;
    A1 = 5'd5;
    #1;
    if (rd1 === 32'hFFFF_FFFF) begin
      $display("FAIL we=0 overwrote x5");
      errors = errors + 1;
    end

    if (errors == 0) $display("register_file_tb: ALL PASS");
    else begin
      $display("register_file_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
