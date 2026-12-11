// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module decode_tb;
  logic [               31:0] instr;
  logic [`ALU_CTRL_WIDTH-1:0] alu_ctrl;
  logic [               31:0] imm;
  logic [4:0] reg_s1, reg_s2, reg_d;
  logic [2:0] funct3;
  logic reg_wen, rs2_imm_sel, rs1_pc_sel;
  logic is_branch, is_jalr, is_jal, is_load, is_store, is_scratchpad, is_fence_i, is_coll;
  logic [`COLL_OP_WIDTH-1:0] coll_op;
  logic is_fpu;
  logic [`FP_OP_WIDTH-1:0] fpu_op;
  logic is_halt;

  decode u_dut (
      .instr        (instr),
      .alu_ctrl     (alu_ctrl),
      .imm          (imm),
      .reg_s1       (reg_s1),
      .reg_s2       (reg_s2),
      .reg_d        (reg_d),
      .funct3       (funct3),
      .reg_wen      (reg_wen),
      .rs2_imm_sel  (rs2_imm_sel),
      .rs1_pc_sel   (rs1_pc_sel),
      .is_branch    (is_branch),
      .is_jalr      (is_jalr),
      .is_jal       (is_jal),
      .is_load      (is_load),
      .is_store     (is_store),
      .is_scratchpad(is_scratchpad),
      .is_fence_i   (is_fence_i),
      .is_coll      (is_coll),
      .coll_op      (coll_op),
      .is_fpu       (is_fpu),
      .fpu_op       (fpu_op),
      .is_halt      (is_halt)
  );

  integer errors = 0;

  task check_dec(input logic [31:0] in_inst, input logic [`ALU_CTRL_WIDTH-1:0] exp_alu,
                 input logic [31:0] exp_imm, input logic exp_wen, input logic exp_rs1_pc,
                 input logic exp_rs2_imm,
                 input logic [5:0] exp_flags,  // {branch, jal, jalr, load, store, sp}
                 input logic [8*20:1] name);
    logic [5:0] got_flags;
    begin
      instr = in_inst;
      #1;
      got_flags = {is_branch, is_jal, is_jalr, is_load, is_store, is_scratchpad};
      if (alu_ctrl !== exp_alu || imm !== exp_imm || reg_wen !== exp_wen ||
          rs1_pc_sel !== exp_rs1_pc || rs2_imm_sel !== exp_rs2_imm || got_flags !== exp_flags ||
          is_coll !== 1'b0) begin
        $display("FAIL %0s: alu=%h/%h imm=%h/%h wen=%b/%b flags=%b/%b is_coll=%b", name, alu_ctrl,
                 exp_alu, imm, exp_imm, reg_wen, exp_wen, got_flags, exp_flags, is_coll);
        errors = errors + 1;
      end
    end
  endtask

  task check_coll(input logic [`COLL_OP_WIDTH-1:0] exp_op, input logic [8*20:1] name);
    begin
      instr = {{5'd0, exp_op[4:3]}, 5'd2, 5'd1, exp_op[2:0], 5'd3, `OP_COLL};
      #1;
      if (is_coll !== 1'b1 || coll_op !== exp_op || reg_wen !== 1'b1 ||
          reg_s1 !== 5'd1 || reg_s2 !== 5'd2 || reg_d !== 5'd3 ||
          is_branch || is_jal || is_jalr || is_load || is_store || is_scratchpad || is_fence_i) begin
        $display("FAIL %0s: is_coll=%b coll_op=%h/%h wen=%b", name, is_coll, coll_op, exp_op,
                 reg_wen);
        errors = errors + 1;
      end
    end
  endtask

  task check_fp(input logic [6:0] f7, input logic [2:0] f3, input logic rs2_0,
                input logic [8*20:1] name);
    begin
      instr = {f7, 4'd0, rs2_0, 5'd1, f3, 5'd3, `OP_FP};
      #1;
      if (is_fpu !== 1'b1 || fpu_op !== {f7, f3, rs2_0} || reg_wen !== 1'b1 ||
          reg_s1 !== 5'd1 || reg_d !== 5'd3 || is_coll) begin
        $display("FAIL %0s: is_fpu=%b fpu_op=%h wen=%b", name, is_fpu, fpu_op, reg_wen);
        errors = errors + 1;
      end
    end
  endtask

  task check_fp_illegal(input logic [6:0] f7, input logic [2:0] f3, input logic [8*20:1] name);
    begin
      instr = {f7, 5'd0, 5'd1, f3, 5'd3, `OP_FP};
      #1;
      if (is_fpu !== 1'b0 || reg_wen !== 1'b0) begin
        $display("FAIL %0s: is_fpu=%b wen=%b (expected no-op)", name, is_fpu, reg_wen);
        errors = errors + 1;
      end
    end
  endtask

  initial begin
    $dumpfile("tb/decode_tb.vcd");
    $dumpvars(0, decode_tb);
    $display("--- Running decode_tb ---");
    // R-type: all 10 RV32I operations
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_ADD, 5'd3, `OP_OP}, `ALU_CTRL_ADD_ADDI, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "ADD");
    check_dec({7'h20, 5'd2, 5'd1, `F3_OP_ADD, 5'd3, `OP_OP}, `ALU_CTRL_SUB, 32'h0000_0402, 1'b1,
              1'b0, 1'b0, 6'b000000, "SUB");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_SLL, 5'd3, `OP_OP}, `ALU_CTRL_SLL_SLLI, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "SLL");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_SLT, 5'd3, `OP_OP}, `ALU_CTRL_SLT_SLTI, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "SLT");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_SLTU, 5'd3, `OP_OP}, `ALU_CTRL_SLTU_SLTIU, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "SLTU");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_XOR, 5'd3, `OP_OP}, `ALU_CTRL_XOR_XORI, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "XOR");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_SR, 5'd3, `OP_OP}, `ALU_CTRL_SRL_SRLI, 32'h0000_0002, 1'b1,
              1'b0, 1'b0, 6'b000000, "SRL");
    check_dec({7'h20, 5'd2, 5'd1, `F3_OP_SR, 5'd3, `OP_OP}, `ALU_CTRL_SRA_SRAI, 32'h0000_0402, 1'b1,
              1'b0, 1'b0, 6'b000000, "SRA");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_OR, 5'd3, `OP_OP}, `ALU_CTRL_OR_ORI, 32'h0000_0002, 1'b1,
              1'b0, 1'b0, 6'b000000, "OR");
    check_dec({7'h00, 5'd2, 5'd1, `F3_OP_AND, 5'd3, `OP_OP}, `ALU_CTRL_AND_ANDI, 32'h0000_0002,
              1'b1, 1'b0, 1'b0, 6'b000000, "AND");

    // I-type OPIMM: all 9 RV32I immediate operations
    check_dec({12'hFF0, 5'd4, `F3_IMM_ADD, 5'd5, `OP_OPIMM}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFF0,
              1'b1, 1'b0, 1'b1, 6'b000000, "ADDI");
    check_dec({12'h004, 5'd4, `F3_IMM_SLL, 5'd5, `OP_OPIMM}, `ALU_CTRL_SLL_SLLI, 32'h0000_0004,
              1'b1, 1'b0, 1'b1, 6'b000000, "SLLI");
    check_dec({12'hFF0, 5'd4, `F3_IMM_SLT, 5'd5, `OP_OPIMM}, `ALU_CTRL_SLT_SLTI, 32'hFFFF_FFF0,
              1'b1, 1'b0, 1'b1, 6'b000000, "SLTI");
    check_dec({12'hFF0, 5'd4, `F3_IMM_SLTU, 5'd5, `OP_OPIMM}, `ALU_CTRL_SLTU_SLTIU, 32'hFFFF_FFF0,
              1'b1, 1'b0, 1'b1, 6'b000000, "SLTIU");
    check_dec({12'h0FF, 5'd4, `F3_IMM_XOR, 5'd5, `OP_OPIMM}, `ALU_CTRL_XOR_XORI, 32'h0000_00FF,
              1'b1, 1'b0, 1'b1, 6'b000000, "XORI");
    check_dec({12'h004, 5'd4, `F3_IMM_SR, 5'd5, `OP_OPIMM}, `ALU_CTRL_SRL_SRLI, 32'h0000_0004, 1'b1,
              1'b0, 1'b1, 6'b000000, "SRLI");
    check_dec({12'h404, 5'd4, `F3_IMM_SR, 5'd5, `OP_OPIMM}, `ALU_CTRL_SRA_SRAI, 32'h0000_0404, 1'b1,
              1'b0, 1'b1, 6'b000000, "SRAI");
    check_dec({12'h0F0, 5'd4, `F3_IMM_OR, 5'd5, `OP_OPIMM}, `ALU_CTRL_OR_ORI, 32'h0000_00F0, 1'b1,
              1'b0, 1'b1, 6'b000000, "ORI");
    check_dec({12'h0F0, 5'd4, `F3_IMM_AND, 5'd5, `OP_OPIMM}, `ALU_CTRL_AND_ANDI, 32'h0000_00F0,
              1'b1, 1'b0, 1'b1, 6'b000000, "ANDI");

    // Load (SDRAM & Scratchpad): all width encodings
    check_dec({12'd20, 5'd1, `F3_LOAD_W, 5'd6, `OP_LOAD}, `ALU_CTRL_ADD_ADDI, 32'd20, 1'b1, 1'b0,
              1'b1, 6'b000100, "LW");
    check_dec({12'd20, 5'd1, `F3_LOAD_B, 5'd6, `OP_LOAD}, `ALU_CTRL_ADD_ADDI, 32'd20, 1'b1, 1'b0,
              1'b1, 6'b000100, "LB");
    check_dec({12'd20, 5'd1, `F3_LOAD_H, 5'd6, `OP_LOAD}, `ALU_CTRL_ADD_ADDI, 32'd20, 1'b1, 1'b0,
              1'b1, 6'b000100, "LH");
    check_dec({12'd20, 5'd1, `F3_LOAD_BU, 5'd6, `OP_LOAD}, `ALU_CTRL_ADD_ADDI, 32'd20, 1'b1, 1'b0,
              1'b1, 6'b000100, "LBU");
    check_dec({12'd20, 5'd1, `F3_LOAD_HU, 5'd6, `OP_LOAD}, `ALU_CTRL_ADD_ADDI, 32'd20, 1'b1, 1'b0,
              1'b1, 6'b000100, "LHU");
    check_dec({12'hFFC, 5'd1, `F3_LOAD_W, 5'd6, `OP_LOAD_S}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFFC,
              1'b1, 1'b0, 1'b1, 6'b000101, "LWS");
    check_dec({12'hFFC, 5'd1, `F3_LOAD_B, 5'd6, `OP_LOAD_S}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFFC,
              1'b1, 1'b0, 1'b1, 6'b000101, "LBS");
    check_dec({12'hFFC, 5'd1, `F3_LOAD_HU, 5'd6, `OP_LOAD_S}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFFC,
              1'b1, 1'b0, 1'b1, 6'b000101, "LHUS");

    // Store (SDRAM & Scratchpad): SW x2, -8(x1) & SWS x2, 16(x1)
    check_dec({7'h7F, 5'd2, 5'd1, `F3_STORE_W, 5'h18, `OP_STORE}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFF8,
              1'b0, 1'b0, 1'b1, 6'b000010, "SW");
    check_dec({7'h7F, 5'd2, 5'd1, `F3_STORE_B, 5'h18, `OP_STORE}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFF8,
              1'b0, 1'b0, 1'b1, 6'b000010, "SB");
    check_dec({7'h7F, 5'd2, 5'd1, `F3_STORE_H, 5'h18, `OP_STORE}, `ALU_CTRL_ADD_ADDI, 32'hFFFF_FFF8,
              1'b0, 1'b0, 1'b1, 6'b000010, "SH");
    check_dec({7'h00, 5'd2, 5'd1, `F3_STORE_W, 5'h10, `OP_STORE_S}, `ALU_CTRL_ADD_ADDI, 32'd16,
              1'b0, 1'b0, 1'b1, 6'b000011, "SWS");
    check_dec({7'h00, 5'd2, 5'd1, `F3_STORE_B, 5'h10, `OP_STORE_S}, `ALU_CTRL_ADD_ADDI, 32'd16,
              1'b0, 1'b0, 1'b1, 6'b000011, "SBS");

    // Branch: all 6 RV32I branch operations + default funct3
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BEQ, 4'hE, 1'b1, `OP_BRANCH}, `ALU_CTRL_SUB,
              32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BEQ");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BNE, 4'hE, 1'b1, `OP_BRANCH}, `ALU_CTRL_SUB,
              32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BNE");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BLT, 4'hE, 1'b1, `OP_BRANCH}, `ALU_CTRL_SLT_SLTI,
              32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BLT");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BGE, 4'hE, 1'b1, `OP_BRANCH}, `ALU_CTRL_SLT_SLTI,
              32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BGE");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BLTU, 4'hE, 1'b1, `OP_BRANCH},
              `ALU_CTRL_SLTU_SLTIU, 32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BLTU");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, `F3_BRANCH_BGEU, 4'hE, 1'b1, `OP_BRANCH},
              `ALU_CTRL_SLTU_SLTIU, 32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BGEU");
    check_dec({1'b1, 6'h3F, 5'd2, 5'd1, 3'h2, 4'hE, 1'b1, `OP_BRANCH}, `ALU_CTRL_ADD_ADDI,
              32'hFFFF_FFFC, 1'b0, 1'b0, 1'b0, 6'b100000, "BR_DFLT");

    // JAL x1, +16  &  JALR x1, 8(x2)
    check_dec({1'b0, 10'd8, 1'b0, 8'd0, 5'd1, `OP_JAL}, `ALU_CTRL_ADD_ADDI, 32'd16, 1'b1, 1'b1,
              1'b1, 6'b010000, "JAL");
    check_dec({12'd8, 5'd2, 3'h0, 5'd1, `OP_JALR}, `ALU_CTRL_ADD_ADDI, 32'd8, 1'b1, 1'b0, 1'b1,
              6'b001000, "JALR");

    // LUI & AUIPC & FENCE / FENCE.I & default opcode
    check_dec({20'h12345, 5'd7, `OP_LUI}, `ALU_CTRL_LUI, 32'h1234_5000, 1'b1, 1'b0, 1'b1, 6'b000000,
              "LUI");
    check_dec({20'hABCDE, 5'd8, `OP_AUIPC}, `ALU_CTRL_AUIPC, 32'hABCD_E000, 1'b1, 1'b1, 1'b1,
              6'b000000, "AUIPC");
    check_dec({12'd0, 5'd0, `F3_FENCE, 5'd0, `OP_FENCE}, `ALU_CTRL_ADD_ADDI, 32'd0, 1'b0, 1'b0,
              1'b0, 6'b000000, "FENCE");
    if (is_fence_i !== 1'b0) begin
      $display("FAIL FENCE: is_fence_i=%b exp 0", is_fence_i);
      errors = errors + 1;
    end
    check_dec({12'd0, 5'd0, `F3_FENCE_I, 5'd0, `OP_FENCE}, `ALU_CTRL_ADD_ADDI, 32'd0, 1'b0, 1'b0,
              1'b0, 6'b000000, "FENCE_I");
    if (is_fence_i !== 1'b1) begin
      $display("FAIL FENCE_I: is_fence_i=%b exp 1", is_fence_i);
      errors = errors + 1;
    end
    check_dec({12'd0, 5'd0, 3'd0, 5'd0, 7'h7F}, `ALU_CTRL_ADD_ADDI, 32'd0, 1'b0, 1'b0, 1'b0,
              6'b000000, "DEFAULT_OP");  // illegal opcode -> safe no-op (reg_wen=0)

    // Collective instructions (OP_COLL = 7'h5B): all 14 operations
    check_coll(`COLL_BARRIER, "COLL_BARRIER");
    check_coll(`COLL_ADD, "COLL_ADD");
    check_coll(`COLL_MAX, "COLL_MAX");
    check_coll(`COLL_MIN, "COLL_MIN");
    check_coll(`COLL_XOR, "COLL_XOR");
    check_coll(`COLL_OR, "COLL_OR");
    check_coll(`COLL_AND, "COLL_AND");
    check_coll(`COLL_SHUFFLE, "COLL_SHUFFLE");
    check_coll(`COLL_CORE_ID, "COLL_CORE_ID");
    check_coll(`COLL_BALLOT, "COLL_BALLOT");
    check_coll(`COLL_MAXU, "COLL_MAXU");
    check_coll(`COLL_MINU, "COLL_MINU");
    check_coll(`COLL_ALLGATHER_B, "COLL_ALLGATHER_B");
    check_coll(`COLL_SCATTER_B, "COLL_SCATTER_B");
    check_coll(`COLL_FADD, "COLL_FADD");
    check_coll(`COLL_FMAX, "COLL_FMAX");
    check_coll(`COLL_FMIN, "COLL_FMIN");

    // FP decode (OP_FP = 7'h53): all valid encodings + illegal no-ops
    check_fp(`F7_FP_ADD, 3'h0, 1'b0, "FADD_S");
    check_fp(`F7_FP_SUB, 3'h0, 1'b0, "FSUB_S");
`ifdef FPU_HW_MUL
    check_fp(`F7_FP_MUL, 3'h0, 1'b0, "FMUL_S");
`else
    check_fp_illegal(`F7_FP_MUL, 3'h0, "FMUL_S disabled");
`endif
    check_fp(`F7_FP_SGNJ, 3'h0, 1'b0, "FSGNJ_S");
    check_fp(`F7_FP_SGNJ, 3'h1, 1'b0, "FSGNJN_S");
    check_fp(`F7_FP_SGNJ, 3'h2, 1'b0, "FSGNJX_S");
    check_fp(`F7_FP_MIN, 3'h0, 1'b0, "FMIN_S");
    check_fp(`F7_FP_MIN, 3'h1, 1'b0, "FMAX_S");
    check_fp(`F7_FP_CMP, 3'h0, 1'b0, "FLE_S");
    check_fp(`F7_FP_CMP, 3'h1, 1'b0, "FLT_S");
    check_fp(`F7_FP_CMP, 3'h2, 1'b0, "FEQ_S");
    check_fp(`F7_FP_F2I, 3'h0, 1'b0, "FCVT_W_S");
    check_fp(`F7_FP_F2I, 3'h0, 1'b1, "FCVT_WU_S");
    check_fp(`F7_FP_I2F, 3'h0, 1'b0, "FCVT_S_W");
    check_fp(`F7_FP_I2F, 3'h0, 1'b1, "FCVT_S_WU");
    check_fp_illegal(7'h0C, 3'h0, "F DIV not implemented");   // FDIV funct7 -> no-op
    check_fp_illegal(7'h14, 3'h2, "FMIN bad funct3");         // FMIN funct7, f3=2 -> no-op
    check_fp_illegal(7'h68, 3'h1, "FCVT bad rm");             // FCVT rm != RNE -> no-op
    // fcvt with rs2[4:1] != 0: illegal alias -> no-op (reg_wen=0)
    instr = {7'h60, 5'd2, 5'd1, 3'h0, 5'd3, `OP_FP};  // fcvt.w.s with rs2=2
    #1;
    if (is_fpu !== 1'b0 || reg_wen !== 1'b0) begin
      $display("FAIL fcvt rs2 alias: is_fpu=%b wen=%b (expected no-op)", is_fpu, reg_wen);
      errors = errors + 1;
    end
    // non-fcvt FP op with rs2[0]=1: rs2[0] must be masked to 0 in fpu_op
    instr = {7'h00, 5'd9, 5'd8, 3'h0, 5'd3, `OP_FP};  // fadd with rs2=9 (rs2[0]=1)
    #1;
    if (is_fpu !== 1'b1 || fpu_op !== {7'h00, 3'h0, 1'b0} || reg_wen !== 1'b1) begin
      $display("FAIL fadd rs2[0] mask: is_fpu=%b fpu_op=%h wen=%b", is_fpu, fpu_op, reg_wen);
      errors = errors + 1;
    end

    // Halt (OP_HALT = 7'h7B): exact 0x0000007B only; other custom-3 words keep default
    instr = 32'h0000_007B;
    #1;
    if (is_halt !== 1'b1 || reg_wen !== 1'b0 || is_branch !== 1'b0) begin
      $display("FAIL HALT decode: is_halt=%b reg_wen=%b is_branch=%b", is_halt, reg_wen, is_branch);
      errors = errors + 1;
    end
    instr = 32'h0000_00FB;  // OP_HALT with rd=1 -> illegal encoding, no-op
    #1;
    if (is_halt !== 1'b0 || reg_wen !== 1'b0) begin
      $display("FAIL non-HALT OP_HALT decode: is_halt=%b reg_wen=%b", is_halt, reg_wen);
      errors = errors + 1;
    end

    if (errors == 0) $display("decode_tb: ALL PASS");
    else begin
      $display("decode_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
