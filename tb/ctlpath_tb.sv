`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module ctlpath_tb;
  logic       inst_vld = 1'b0;
  logic [2:0] funct3 = 3'd0;
  logic       reg_wen_dec = 1'b0;
  logic       is_branch = 1'b0;
  logic       is_jal = 1'b0;
  logic       is_jalr = 1'b0;
  logic       is_load = 1'b0;
  logic       is_store = 1'b0;
  logic       is_fence_i = 1'b0;
  logic       is_halt = 1'b0;
  logic       is_coll = 1'b0;
  logic       coll_ready = 1'b0;
  logic       is_fpu = 1'b0;
  logic       fpu_busy = 1'b0;
  logic       fpu_done = 1'b0;
  logic       alu_zero = 1'b0;
  logic       lsu_req_ready = 1'b1;
  logic       lsu_resp_valid = 1'b0;
  logic       lsu_busy = 1'b0;

  logic       stall;
  logic       branch_taken;
  logic       icache_flush;
  logic       reg_wen;
  logic [2:0] wb_sel;
  logic       lsu_req_valid;

  ctlpath u_dut (
      .inst_vld      (inst_vld),
      .funct3        (funct3),
      .reg_wen_dec   (reg_wen_dec),
      .is_branch     (is_branch),
      .is_jal        (is_jal),
      .is_jalr       (is_jalr),
      .is_load       (is_load),
      .is_store      (is_store),
      .is_fence_i    (is_fence_i),
      .is_halt       (is_halt),
      .is_coll       (is_coll),
      .coll_ready    (coll_ready),
      .is_fpu        (is_fpu),
      .fpu_busy      (fpu_busy),
      .fpu_done      (fpu_done),
      .alu_zero      (alu_zero),
      .lsu_req_ready (lsu_req_ready),
      .lsu_resp_valid(lsu_resp_valid),
      .lsu_busy      (lsu_busy),
      .stall         (stall),
      .branch_taken  (branch_taken),
      .icache_flush  (icache_flush),
      .reg_wen       (reg_wen),
      .wb_sel        (wb_sel),
      .lsu_req_valid (lsu_req_valid)
  );

  integer errors = 0;

  task check_ctl(input logic exp_stall, input logic exp_br, input logic exp_wen,
                 input logic [2:0] exp_wb, input logic exp_lsu_req, input logic [8*24:1] name);
    begin
      #1;
      if (stall !== exp_stall || branch_taken !== exp_br || reg_wen !== exp_wen ||
          wb_sel !== exp_wb || lsu_req_valid !== exp_lsu_req) begin
        $display("FAIL %0s: stall=%b/%b br=%b/%b wen=%b/%b wb=%d/%d lsu=%b/%b", name, stall,
                 exp_stall, branch_taken, exp_br, reg_wen, exp_wen, wb_sel, exp_wb, lsu_req_valid,
                 exp_lsu_req);
        errors = errors + 1;
      end
    end
  endtask

  initial begin
    $dumpfile("tb/ctlpath_tb.vcd");
    $dumpvars(0, ctlpath_tb);
    $display("--- Running ctlpath_tb ---");

    // 1. Bubble (inst_vld = 0) -> no side effects
    inst_vld = 0;
    reg_wen_dec = 1;
    is_jal = 1;
    is_load = 1;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_MEM, 1'b0, "bubble");

    // 2. ALU instruction
    inst_vld = 1;
    reg_wen_dec = 1;
    is_jal = 0;
    is_load = 0;
    is_store = 0;
    is_branch = 0;
    check_ctl(1'b0, 1'b0, 1'b1, `WB_SEL_ALU, 1'b0, "alu_op");

    // 3. All 6 branch funct3 taken (alu_zero=0) & not-taken (alu_zero=1) + invalid funct3
    is_branch = 1;
    reg_wen_dec = 0;
    funct3 = `F3_BRANCH_BEQ;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "beq_taken");
    funct3   = `F3_BRANCH_BEQ;
    alu_zero = 1;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_ALU, 1'b0, "beq_not_taken");
    funct3   = `F3_BRANCH_BNE;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "bne_taken");
    funct3   = `F3_BRANCH_BLT;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "blt_taken");
    funct3   = `F3_BRANCH_BGE;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "bge_taken");
    funct3   = `F3_BRANCH_BLTU;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "bltu_taken");
    funct3   = `F3_BRANCH_BGEU;
    alu_zero = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "bgeu_taken");
    funct3   = 3'h2;
    alu_zero = 1;  // backend forces alu_zero=1 for invalid funct3
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_ALU, 1'b0, "br_invalid_f3");
    is_branch = 0;

    // 4. JAL / JALR
    is_jal = 1;
    reg_wen_dec = 1;
    check_ctl(1'b0, 1'b1, 1'b1, `WB_SEL_PC4, 1'b0, "jal");
    is_jal  = 0;
    is_jalr = 1;
    check_ctl(1'b0, 1'b1, 1'b1, `WB_SEL_PC4, 1'b0, "jalr");
    is_jalr = 0;

    // 5. Load in-flight (lsu_resp_valid = 0) vs completed (lsu_resp_valid = 1)
    is_load = 1;
    reg_wen_dec = 1;
    lsu_resp_valid = 0;
    check_ctl(1'b1, 1'b0, 1'b0, `WB_SEL_MEM, 1'b1, "load_wait");
    lsu_resp_valid = 1;
    // lsu_req_valid now stays asserted while the instruction is presented
    // (unqualified by lsu_resp_valid): lsu.sv samples req_valid only in
    // S_IDLE and qualifies sp_store_1cyc with req_valid, so the repeated
    // assertion is benign and loop-free (SHARED_FETCH_PLAN.md §2).
    check_ctl(1'b0, 1'b0, 1'b1, `WB_SEL_MEM, 1'b1, "load_done");
    is_load = 0;
    lsu_resp_valid = 0;

    // 6. Store in-flight vs completed
    is_store = 1;
    reg_wen_dec = 0;
    lsu_resp_valid = 0;
    check_ctl(1'b1, 1'b0, 1'b0, `WB_SEL_ALU, 1'b1, "store_wait");
    lsu_resp_valid = 1;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_ALU, 1'b1, "store_done");
    is_store = 0;
    lsu_resp_valid = 0;

    // 7. FENCE.I -> branch_taken = 1, icache_flush = 1, reg_wen = 0
    is_fence_i = 1;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "fence_i");
    if (icache_flush !== 1'b1) begin
      $display("FAIL fence_i: icache_flush=%b exp 1", icache_flush);
      errors = errors + 1;
    end
    inst_vld = 0;
    #1;
    if (icache_flush !== 1'b0) begin
      $display("FAIL fence_i bubble: icache_flush=%b exp 0", icache_flush);
      errors = errors + 1;
    end
    is_fence_i  = 0;

    // 8. Collective wait (coll_ready = 0) vs ready (coll_ready = 1) vs bubble (inst_vld = 0)
    inst_vld    = 0;
    is_coll     = 1;
    reg_wen_dec = 1;
    coll_ready  = 0;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_COLL, 1'b0, "coll_bubble");
    inst_vld   = 1;
    coll_ready = 0;
    check_ctl(1'b1, 1'b0, 1'b0, `WB_SEL_COLL, 1'b0, "coll_wait");
    coll_ready = 1;
    check_ctl(1'b0, 1'b0, 1'b1, `WB_SEL_COLL, 1'b0, "coll_ready");
    reg_wen_dec = 0;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_COLL, 1'b0, "coll_no_wen");
    is_coll    = 0;
    coll_ready = 0;

    // 9. FP: multi-cycle op stalls while busy, retires on done; single-cycle (done=1,
    //    busy=0) behaves like the ALU path
    is_fpu     = 1;
    reg_wen_dec = 1;
    fpu_busy   = 1;
    fpu_done   = 0;
    check_ctl(1'b1, 1'b0, 1'b0, `WB_SEL_FPU, 1'b0, "fpu_wait");
    fpu_done   = 1;
    fpu_busy   = 0;
    check_ctl(1'b0, 1'b0, 1'b1, `WB_SEL_FPU, 1'b0, "fpu_done");
    fpu_busy   = 1;
    fpu_done   = 1;
    check_ctl(1'b1, 1'b0, 1'b1, `WB_SEL_FPU, 1'b0, "fpu_done_while_busy");
    inst_vld   = 0;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_FPU, 1'b0, "fpu_bubble");
    inst_vld   = 1;
    is_fpu     = 0;
    fpu_busy   = 0;
    fpu_done   = 0;

    // 10. Halt -> branch_taken = 1, no stall, no reg_wen; suppressed on bubble
    is_halt     = 1;
    reg_wen_dec = 0;
    check_ctl(1'b0, 1'b1, 1'b0, `WB_SEL_ALU, 1'b0, "halt");
    inst_vld = 0;
    check_ctl(1'b0, 1'b0, 1'b0, `WB_SEL_ALU, 1'b0, "halt_bubble");
    inst_vld = 1;
    is_halt  = 0;

    if (errors == 0) $display("ctlpath_tb: ALL PASS");
    else begin
      $display("ctlpath_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
