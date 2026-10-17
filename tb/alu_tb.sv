`default_nettype none
`timescale 1ns / 1ps
`include "core_defines.svh"

module alu_tb;
  reg  [31:0]                 a;
  reg  [31:0]                 b;
  reg  [`ALU_CTRL_WIDTH-1:0]  alucontrol;
  wire [31:0]                 result;
  wire                        zero;

  alu u_dut (
      .a         (a),
      .b         (b),
      .alucontrol(alucontrol),
      .result    (result),
      .zero      (zero)
  );

  integer errors = 0;

  task check_op(
      input [`ALU_CTRL_WIDTH-1:0] op,
      input [31:0]                in_a,
      input [31:0]                in_b,
      input [31:0]                exp_res,
      input                       exp_zero,
      input [8*24:1]              name
  );
    begin
      a          = in_a;
      b          = in_b;
      alucontrol = op;
      #1;
      if (result !== exp_res || zero !== exp_zero) begin
        $display("FAIL %0s: a=%h b=%h got res=%h zero=%b, exp res=%h zero=%b",
                 name, in_a, in_b, result, zero, exp_res, exp_zero);
        errors = errors + 1;
      end
    end
  endtask

  initial begin
    $dumpfile("tb/alu_tb.vcd");
    $dumpvars(0, alu_tb);
    $display("--- Running alu_tb ---");
    check_op(`ALU_CTRL_ADD_ADDI,   32'h0000_0015, 32'h0000_002A, 32'h0000_003F, 1'b0, "ADD");
    check_op(`ALU_CTRL_AUIPC,      32'h0000_1000, 32'h0002_0000, 32'h0002_1000, 1'b1, "AUIPC");
    check_op(`ALU_CTRL_SUB,        32'h0000_0050, 32'h0000_0020, 32'h0000_0030, 1'b1, "SUB");
    check_op(`ALU_CTRL_XOR_XORI,   32'hAAAA_5555, 32'hFFFF_0000, 32'h5555_5555, 1'b0, "XOR");
    check_op(`ALU_CTRL_OR_ORI,     32'hA0A0_0000, 32'h0505_1234, 32'hA5A5_1234, 1'b1, "OR");
    check_op(`ALU_CTRL_AND_ANDI,   32'hFFFF_0F0F, 32'h1234_5678, 32'h1234_0608, 1'b1, "AND");
    check_op(`ALU_CTRL_SLL_SLLI,   32'h0000_0003, 32'd4,         32'h0000_0030, 1'b1, "SLL");
    check_op(`ALU_CTRL_SRL_SRLI,   32'h8000_0010, 32'd4,         32'h0800_0001, 1'b0, "SRL");
    check_op(`ALU_CTRL_SRA_SRAI,   32'h8000_0010, 32'd4,         32'hF800_0001, 1'b0, "SRA_neg");
    check_op(`ALU_CTRL_SRA_SRAI,   32'h4000_0010, 32'd4,         32'h0400_0001, 1'b0, "SRA_pos");
    check_op(`ALU_CTRL_SLT_SLTI,   32'hFFFF_FFFF, 32'h0000_0001, 32'h0000_0001, 1'b0, "SLT_true");
    check_op(`ALU_CTRL_SLT_SLTI,   32'h0000_0001, 32'hFFFF_FFFF, 32'h0000_0000, 1'b1, "SLT_false");
    check_op(`ALU_CTRL_SLTU_SLTIU, 32'h0000_0001, 32'hFFFF_FFFF, 32'h0000_0001, 1'b0, "SLTU_true");
    check_op(`ALU_CTRL_SLTU_SLTIU, 32'hFFFF_FFFF, 32'h0000_0001, 32'h0000_0000, 1'b1, "SLTU_false");
    check_op(`ALU_CTRL_LUI,        32'hDEAD_BEEF, 32'h1234_5000, 32'h1234_5000, 1'b1, "LUI");
    check_op(`ALU_CTRL_BEQ,        32'h1234_5678, 32'h1234_5678, 32'h0000_0001, 1'b0, "BEQ_true");
    check_op(`ALU_CTRL_BEQ,        32'h1234_5678, 32'h1234_5679, 32'h0000_0000, 1'b1, "BEQ_false");
    check_op(`ALU_CTRL_BNE,        32'h1234_5678, 32'h1234_5679, 32'h0000_0001, 1'b0, "BNE_true");
    check_op(`ALU_CTRL_BGE,        32'h0000_0000, 32'hFFFF_FFFF, 32'h0000_0001, 1'b0, "BGE_true");
    check_op(`ALU_CTRL_BGEU,       32'hFFFF_FFFF, 32'h0000_0001, 32'h0000_0001, 1'b0, "BGEU_true");
    check_op(`ALU_CTRL_BLT,        32'h8000_0000, 32'h7FFF_FFFF, 32'h0000_0001, 1'b0, "BLT_true");
    check_op(`ALU_CTRL_BLTU,       32'h8000_0000, 32'h7FFF_FFFF, 32'h0000_0000, 1'b1, "BLTU_false");

    if (errors == 0) $display("alu_tb: ALL PASS");
    else begin
      $display("alu_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
