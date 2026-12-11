// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module alu_tb;
  logic [               31:0] a;
  logic [               31:0] b;
  logic [`ALU_CTRL_WIDTH-1:0] alucontrol;
  logic [               31:0] result;

  alu u_dut (
      .a         (a),
      .b         (b),
      .alucontrol(alucontrol),
      .result    (result)
  );

  integer errors = 0;

  task check_op(input logic [`ALU_CTRL_WIDTH-1:0] op, input logic [31:0] in_a,
                input logic [31:0] in_b, input logic [31:0] exp_res, input logic [8*24:1] name);
    begin
      a          = in_a;
      b          = in_b;
      alucontrol = op;
      #1;
      if (result !== exp_res) begin
        $display("FAIL %0s: a=%h b=%h got res=%h, exp res=%h", name, in_a, in_b, result, exp_res);
        errors = errors + 1;
      end
    end
  endtask

  initial begin
    $dumpfile("tb/alu_tb.vcd");
    $dumpvars(0, alu_tb);
    $display("--- Running alu_tb ---");
    check_op(`ALU_CTRL_ADD_ADDI, 32'h0000_0015, 32'h0000_002A, 32'h0000_003F, "ADD");
    check_op(`ALU_CTRL_AUIPC, 32'h0000_1000, 32'h0002_0000, 32'h0002_1000, "AUIPC");
    check_op(`ALU_CTRL_SUB, 32'h0000_0050, 32'h0000_0020, 32'h0000_0030, "SUB");
    check_op(`ALU_CTRL_XOR_XORI, 32'hAAAA_5555, 32'hFFFF_0000, 32'h5555_5555, "XOR");
    check_op(`ALU_CTRL_OR_ORI, 32'hA0A0_0000, 32'h0505_1234, 32'hA5A5_1234, "OR");
    check_op(`ALU_CTRL_AND_ANDI, 32'hFFFF_0F0F, 32'h1234_5678, 32'h1234_0608, "AND");
    check_op(`ALU_CTRL_SLL_SLLI, 32'h0000_0003, 32'd4, 32'h0000_0030, "SLL");
    check_op(`ALU_CTRL_SRL_SRLI, 32'h8000_0010, 32'd4, 32'h0800_0001, "SRL");
    check_op(`ALU_CTRL_SRA_SRAI, 32'h8000_0010, 32'd4, 32'hF800_0001, "SRA_neg");
    check_op(`ALU_CTRL_SRA_SRAI, 32'h4000_0010, 32'd4, 32'h0400_0001, "SRA_pos");
    check_op(`ALU_CTRL_SLT_SLTI, 32'hFFFF_FFFF, 32'h0000_0001, 32'h0000_0001, "SLT_true");
    check_op(`ALU_CTRL_SLT_SLTI, 32'h0000_0001, 32'hFFFF_FFFF, 32'h0000_0000, "SLT_false");
    check_op(`ALU_CTRL_SLTU_SLTIU, 32'h0000_0001, 32'hFFFF_FFFF, 32'h0000_0001, "SLTU_true");
    check_op(`ALU_CTRL_SLTU_SLTIU, 32'hFFFF_FFFF, 32'h0000_0001, 32'h0000_0000, "SLTU_false");
    check_op(`ALU_CTRL_LUI, 32'hDEAD_BEEF, 32'h1234_5000, 32'h1234_5000, "LUI");

    if (errors == 0) $display("alu_tb: ALL PASS");
    else begin
      $display("alu_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
