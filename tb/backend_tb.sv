// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module backend_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic [31:0] inst = 32'h0000_0013;
  logic [31:0] pc = 32'd0;
  logic        reg_wen = 1'b0;
  logic [2:0] wb_sel = `WB_SEL_ALU;
  logic [31:0] lsu_resp_data = 32'd0;
  logic [31:0] coll_rdata = 32'd0;

  logic [ 2:0] funct3;
  logic
      reg_wen_dec,
      is_branch,
      is_jal,
      is_jalr,
      is_load,
      is_store,
      is_scratchpad,
      is_fence_i,
      is_coll,
      alu_zero;
  logic [`COLL_OP_WIDTH-1:0] coll_op;
  logic [31:0] coll_data;
  logic [5:0] coll_meta;
  logic [31:0] branch_target, lsu_addr, lsu_wdata;
  logic        inst_vld = 1'b0;
  logic        is_fpu;
  logic        fpu_busy, fpu_done;
  logic        is_halt;

  backend u_dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .inst         (inst),
      .rf_rs1_lo    ({4{inst[17:15]}}),
      .rf_rs2_lo    ({4{inst[22:20]}}),
      .pc           (pc),
      .inst_vld     (inst_vld),
      .reg_wen      (reg_wen),
      .wb_sel       (wb_sel),
      .lsu_resp_data(lsu_resp_data),
      .coll_rdata   (coll_rdata),
      .funct3       (funct3),
      .reg_wen_dec  (reg_wen_dec),
      .is_branch    (is_branch),
      .is_jal       (is_jal),
      .is_jalr      (is_jalr),
      .is_load      (is_load),
      .is_store     (is_store),
      .is_scratchpad(is_scratchpad),
      .is_fence_i   (is_fence_i),
      .is_coll      (is_coll),
      .coll_op      (coll_op),
      .coll_data    (coll_data),
      .coll_meta    (coll_meta),
      .is_fpu       (is_fpu),
      .fpu_busy     (fpu_busy),
      .fpu_done     (fpu_done),
      .alu_zero     (alu_zero),
      .is_halt      (is_halt),
      .branch_target(branch_target),
      .lsu_addr     (lsu_addr),
      .lsu_wdata    (lsu_wdata)
  );

  integer errors = 0;

  task check32(input logic [31:0] got, input logic [31:0] exp, input logic [8*24:1] name);
    begin
      if (got !== exp) begin
        $display("FAIL %0s: got %h exp %h", name, got, exp);
        errors = errors + 1;
      end
    end
  endtask
  // fpu_run: present an FP inst with inst_vld, gate reg_wen on fpu_done (as ctlpath does)
  task automatic fpu_run(input logic [31:0] i, input integer ncyc,
                           input logic [8*24:1] name);
      begin
        @(negedge clk);
        inst = i;
        inst_vld = 1'b1;
        wb_sel = `WB_SEL_FPU;
        reg_wen = (ncyc == 1);
        #1;
        if (ncyc == 1) begin
          if (fpu_done !== 1'b1) begin
            $display("FAIL %0s: single-cycle op done not asserted", name);
            errors = errors + 1;
          end
        end else begin
          if (fpu_done !== 1'b0) begin
            $display("FAIL %0s: fpu_done asserted too early", name);
            errors = errors + 1;
          end
          repeat (ncyc - 1) @(posedge clk);
          @(negedge clk);
          reg_wen = 1'b1;
          #1;
          if (fpu_done !== 1'b1) begin
            $display("FAIL %0s: fpu_done not asserted after %0d cycles", name, ncyc);
            errors = errors + 1;
          end
        end
        @(posedge clk);
        #1;
        inst_vld = 1'b0;
        reg_wen  = 1'b0;
      end
    endtask

  task automatic rdback(input logic [4:0] r, input logic [31:0] exp,
                          input logic [8*24:1] name);
      begin
        @(negedge clk);
        inst = {7'h00, 5'd0, r, `F3_OP_ADD, 5'd0, `OP_OP};
        reg_wen = 1'b0;
        #1;
        check32(lsu_addr, exp, name);
        @(posedge clk);
      end
    endtask


  initial begin
    $dumpfile("tb/backend_tb.vcd");
    $dumpvars(0, backend_tb);
    $display("--- Running backend_tb ---");
    rst_n = 1'b0;
    repeat (2) @(posedge clk);
    rst_n = 1'b1;

    // 1. ADDI x1, x0, 100
    @(negedge clk);
    pc = 32'h100;
    inst = {12'd100, 5'd0, `F3_IMM_ADD, 5'd1, `OP_OPIMM};
    wb_sel = `WB_SEL_ALU;
    reg_wen = 1'b1;
    @(posedge clk);
    #1;

    // 2. LUI x2, 0x12345 -> x2 = 0x12345000
    @(negedge clk);
    pc = 32'h104;
    inst = {20'h12345, 5'd2, `OP_LUI};
    wb_sel = `WB_SEL_ALU;
    reg_wen = 1'b1;
    @(posedge clk);
    #1;

    // 3. ADD x3, x1, x2 -> x3 = 0x12345064
    @(negedge clk);
    pc = 32'h108;
    inst = {7'h00, 5'd2, 5'd1, `F3_OP_ADD, 5'd3, `OP_OP};
    wb_sel = `WB_SEL_ALU;
    reg_wen = 1'b1;
    #1;
    check32(lsu_addr, 32'h1234_5064, "ADD x3 = x1 + x2");
    @(posedge clk);
    #1;

    // 4. SW x3, 16(x1) -> lsu_addr = 116, lsu_wdata = 0x12345064
    @(negedge clk);
    pc = 32'h10C;
    inst = {7'h00, 5'd3, 5'd1, `F3_STORE_W, 5'd16, `OP_STORE};
    reg_wen = 1'b0;
    #1;
    check32(lsu_addr, 32'd116, "SW lsu_addr");
    check32(lsu_wdata, 32'h1234_5064, "SW lsu_wdata");
    @(posedge clk);
    #1;

    // 5. LW x4, 0(x1) with lsu_resp_data = 0xCAFE_BABE
    @(negedge clk);
    pc = 32'h110;
    inst = {12'd0, 5'd1, `F3_LOAD_W, 5'd4, `OP_LOAD};
    lsu_resp_data = 32'hCAFE_BABE;
    wb_sel = `WB_SEL_MEM;
    reg_wen = 1'b1;
    @(posedge clk);
    #1;

    // 6. JALR x5, 7(x1) -> branch_target = (100 + 7) & ~1 = 106, x5 = pc + 4 = 0x118
    @(negedge clk);
    pc = 32'h114;
    inst = {12'd7, 5'd1, 3'h0, 5'd5, `OP_JALR};
    wb_sel = `WB_SEL_PC4;
    reg_wen = 1'b1;
    #1;
    check32(branch_target, 32'd106, "JALR branch_target LSB clear");
    @(posedge clk);
    #1;

    // Verify x4 and x5 by reading them in SUB x0, x4, x5
    @(negedge clk);
    inst = {7'h00, 5'd5, 5'd4, `F3_OP_ADD, 5'd0, `OP_OP};
    reg_wen = 1'b0;
    #1;
    check32(lsu_addr, 32'hCAFE_BABE + 32'h118, "x4 + x5 readback");
    check32(lsu_wdata, 32'h0000_0118, "x5 PC+4 readback");

    // 7. FENCE.I -> is_fence_i = 1, reg_wen_dec = 0, branch_target = pc + 4
    @(negedge clk);
    pc   = 32'h118;
    inst = {12'h010, 5'd1, `F3_FENCE_I, 5'd0, `OP_FENCE};
    #1;
    check32(branch_target, 32'h0000_011C, "FENCE.I branch_target PC+4");
    if (is_fence_i !== 1'b1 || reg_wen_dec !== 1'b0) begin
      $display("FAIL FENCE.I flags: is_fence_i=%b reg_wen_dec=%b", is_fence_i, reg_wen_dec);
      errors = errors + 1;
    end

    // 8. OP_COLL writeback & operand check (COLL_ADD x6, x1, x5 & COLL_SCATTER_B x0, x6, x1)
    @(negedge clk);
    pc         = 32'h11C;
    inst       = {7'h00, 5'd5, 5'd1, 3'h1, 5'd6, `OP_COLL};
    coll_rdata = 32'hDEAD_BEEF;
    wb_sel     = `WB_SEL_COLL;
    reg_wen    = 1'b1;
    #1;
    check32(coll_data, 32'd100, "COLL_ADD coll_data = x1");
    if (is_coll !== 1'b1 || coll_op !== `COLL_ADD || coll_meta !== 6'h18) begin
      $display("FAIL COLL_ADD decode: is_coll=%b op=%h meta=%h", is_coll, coll_op, coll_meta);
      errors = errors + 1;
    end
    @(posedge clk);
    #1;
    // Test funct7[0]=1 collective (COLL_SCATTER_B) writing to x0 (x0 must remain 0)
    @(negedge clk);
    pc         = 32'h120;
    inst       = {7'h01, 5'd1, 5'd6, 3'h5, 5'd0, `OP_COLL};
    coll_rdata = 32'hFFFF_FFFF;
    wb_sel     = `WB_SEL_COLL;
    reg_wen    = 1'b1;
    #1;
    check32(coll_data, 32'hDEAD_BEEF, "COLL_SCATTER_B coll_data = x6");
    if (is_coll !== 1'b1 || coll_op !== `COLL_SCATTER_B || coll_meta !== 6'h24) begin
      $display("FAIL COLL_SCATTER_B decode: is_coll=%b op=%h meta=%h", is_coll, coll_op, coll_meta);
      errors = errors + 1;
    end
    @(posedge clk);
    #1;
    @(negedge clk);
    inst    = {7'h00, 5'd0, 5'd6, `F3_OP_ADD, 5'd0, `OP_OP};
    reg_wen = 1'b0;
    #1;
    check32(lsu_addr, 32'hDEAD_BEEF, "WB_SEL_COLL x6 + x0 readback");

    // 9. Direct rd1/rd2 branch comparator (BEQ, BNE, BLT, BGE, BLTU, BGEU)
    // x1 = 100 (0x0000_0064), x6 = 0xDEAD_BEEF (negative signed, large unsigned)
    @(negedge clk);
    inst = {1'b0, 6'h0, 5'd1, 5'd1, `F3_BRANCH_BEQ, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BEQ taken (x1 == x1): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd6, 5'd1, `F3_BRANCH_BNE, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BNE taken (x1 != x6): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd1, 5'd6, `F3_BRANCH_BLT, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BLT taken (signed x6 < x1): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd6, 5'd1, `F3_BRANCH_BGE, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BGE taken (signed x1 >= x6): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd6, 5'd1, `F3_BRANCH_BLTU, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BLTU taken (unsigned x1 < x6): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd1, 5'd6, `F3_BRANCH_BGEU, 5'h0, `OP_BRANCH};
    #1;
    if (alu_zero !== 1'b0) begin
      $display("FAIL BGEU taken (unsigned x6 >= x1): alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {1'b0, 6'h0, 5'd1, 5'd1, 3'h2, 5'h0, `OP_BRANCH};  // reserved funct3
    #1;
    if (alu_zero !== 1'b1) begin
      $display("FAIL invalid branch funct3 not taken: alu_zero=%b", alu_zero);
      errors = errors + 1;
    end

    // 10. Zfinx FP: preload patterns via LUI/ADDI, run single- and multi-cycle ops.
    // Readback pattern: ADD x0, Rd, x0 puts Rd on lsu_addr.
    reg_wen = 1'b1;
    wb_sel  = `WB_SEL_ALU;
    @(negedge clk);
    inst = {20'h3FC00, 5'd8, `OP_LUI};   // x8 = 1.5f
    @(posedge clk);
    @(negedge clk);
    inst = {20'h40000, 5'd9, `OP_LUI};   // x9 = 2.0f
    @(posedge clk);
    @(negedge clk);
    inst = {20'h40700, 5'd11, `OP_LUI};  // x11 = 3.75f
    @(posedge clk);
    @(negedge clk);
    inst = {12'd5, 5'd0, `F3_IMM_ADD, 5'd13, `OP_OPIMM};  // x13 = 5
    @(posedge clk);
    @(negedge clk);
    inst = {20'h7FC00, 5'd18, `OP_LUI};  // x18 = NaN
    @(posedge clk);

    // Single-cycle ops (done in issue cycle)
    fpu_run({7'h10, 5'd8, 5'd9, 3'h0, 5'd20, `OP_FP}, 1, "fsgnj");  // sign(x8)+ onto 2.0 -> 2.0
    rdback(5'd20, 32'h40000000, "fsgnj result");
    fpu_run({7'h14, 5'd9, 5'd8, 3'h0, 5'd21, `OP_FP}, 1, "fmin");  // min(1.5, 2.0) = 1.5
    rdback(5'd21, 32'h3FC00000, "fmin result");
    fpu_run({7'h14, 5'd9, 5'd8, 3'h1, 5'd22, `OP_FP}, 1, "fmax");  // max = 2.0
    rdback(5'd22, 32'h40000000, "fmax result");
    fpu_run({7'h50, 5'd9, 5'd8, 3'h2, 5'd23, `OP_FP}, 1, "feq");  // 1.5 == 2.0 -> 0
    rdback(5'd23, 32'd0, "feq result");
    fpu_run({7'h50, 5'd9, 5'd8, 3'h1, 5'd24, `OP_FP}, 1, "flt");  // 1.5 < 2.0 -> 1
    rdback(5'd24, 32'd1, "flt result");
    fpu_run({7'h50, 5'd9, 5'd9, 3'h0, 5'd25, `OP_FP}, 1, "fle");  // 2.0 <= 2.0 -> 1
    rdback(5'd25, 32'd1, "fle result");
    fpu_run({7'h14, 5'd9, 5'd18, 3'h0, 5'd19, `OP_FP}, 1, "fmin_nan");  // one NaN -> other operand (FP_PLAN 1.2)
    rdback(5'd19, 32'h40000000, "fmin_nan result");

    // Multi-cycle ops
    fpu_run({7'h00, 5'd9, 5'd8, 3'h0, 5'd10, `OP_FP}, 2, "fadd_2cyc");  // 1.5+2.0 = 3.5
    rdback(5'd10, 32'h40600000, "fadd result");
`ifdef FPU_HW_MUL
    fpu_run({7'h08, 5'd9, 5'd8, 3'h0, 5'd26, `OP_FP}, 5, "fmul_5cyc");  // 1.5*2.0 = 3.0
    rdback(5'd26, 32'h40400000, "fmul result");
`endif
    fpu_run({7'h68, 5'd0, 5'd13, 3'h0, 5'd14, `OP_FP}, 2, "fcvt_s_w");  // 5 -> 5.0f
    rdback(5'd14, 32'h40A00000, "fcvt.s.w result");
    fpu_run({7'h60, 5'd0, 5'd11, 3'h0, 5'd15, `OP_FP}, 2, "fcvt_w_s");  // 3.75 -> 4
    rdback(5'd15, 32'd4, "fcvt.w.s result");
    fpu_run({7'h00, 5'd18, 5'd8, 3'h0, 5'd27, `OP_FP}, 2, "fadd_nan");  // NaN + 1.5 -> canonical
    rdback(5'd27, 32'h7FC00000, "fadd_nan result");

    // Back-to-back dependent multi-cycle FP (no-forwarding check)
    fpu_run({7'h00, 5'd9, 5'd8, 3'h0, 5'd28, `OP_FP}, 2, "dep1");     // x28 = 3.5
    fpu_run({7'h00, 5'd28, 5'd28, 3'h0, 5'd28, `OP_FP}, 2, "dep2");   // x28 = 7.0
    rdback(5'd28, 32'h40E00000, "dependent fadd chain");
    // FSUB 1.5 - 2.0 = -0.5
    fpu_run({7'h04, 5'd9, 5'd8, 3'h0, 5'd29, `OP_FP}, 2, "fsub_neg");
    rdback(5'd29, 32'hBF000000, "fsub 1.5-2.0=-0.5");

    // 11. Not-taken branch + AUIPC + JAL + HALT target checks
    @(negedge clk);
    pc   = 32'h200;
    inst = {1'b0, 6'h0, 5'd6, 5'd1, `F3_BRANCH_BEQ, 5'h0, `OP_BRANCH};  // x1 != x6 -> not taken
    #1;
    if (alu_zero !== 1'b1) begin
      $display("FAIL BEQ not-taken: alu_zero=%b", alu_zero);
      errors = errors + 1;
    end
    inst = {20'h00010, 5'd30, `OP_AUIPC};  // pc(0x200) + 0x10000 = 0x10200
    #1;
    check32(lsu_addr, 32'h0001_0200, "AUIPC pc+imm");
    inst = {1'b0, 10'd8, 1'b0, 8'd0, 5'd30, `OP_JAL};  // JAL +16 -> 0x210
    #1;
    check32(branch_target, 32'h0000_0210, "JAL branch_target");
    inst = 32'h0000_007B;  // HALT parks target at pc (0x200)
    #1;
    check32(branch_target, 32'h0000_0200, "HALT parks at PC");
    if (is_halt !== 1'b1) begin
      $display("FAIL HALT is_halt=%b", is_halt);
      errors = errors + 1;
    end

    if (errors == 0) $display("backend_tb: ALL PASS");
    else begin
      $display("backend_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
