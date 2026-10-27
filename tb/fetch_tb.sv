`default_nettype none `timescale 1ns / 1ps

module fetch_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic        stall = 1'b0;
  logic        branch_taken = 1'b0;
  logic [31:0] branch_target = 32'd0;

  logic [31:0] imem_addr;
  logic        imem_valid;
  logic [31:0] imem_rdata = 32'd0;
  logic        imem_ready = 1'b1;

  logic        inst_vld;
  logic [31:0] inst;
  logic [31:0] pc;

  // 1-cycle synchronous instruction memory model:
  // returns 0xA000_0000 | addr_sampled_on_posedge
  always_ff @(posedge clk) begin
    if (!rst_n) imem_rdata <= 32'd0;
    else if (imem_valid && imem_ready) imem_rdata <= 32'hA000_0000 | imem_addr;
  end

  fetch #(
      .RESET_VECTOR(32'h0000_0000)
  ) u_dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .stall        (stall),
      .branch_taken (branch_taken),
      .branch_target(branch_target),
      .imem_addr    (imem_addr),
      .imem_valid   (imem_valid),
      .imem_rdata   (imem_rdata),
      .imem_ready   (imem_ready),
      .inst_vld     (inst_vld),
      .inst         (inst),
      .pc           (pc)
  );

  integer errors = 0;

  task expect_retire(input logic [31:0] exp_pc);
    begin
      @(negedge clk);
      while (!inst_vld) begin
        @(posedge clk);
        @(negedge clk);
      end
      if (pc !== exp_pc || inst !== (32'hA000_0000 | exp_pc)) begin
        $display("FAIL retire: got pc=%h inst=%h, exp pc=%h inst=%h", pc, inst, exp_pc,
                 32'hA000_0000 | exp_pc);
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

    // 1. Sequential stream + 1-CPI zero-bubble throughput check: PC = 0, 4, 8, 12
    expect_retire(32'h00);
    expect_retire_next_cycle(32'h04);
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
    imem_ready <= 1'b0;
    expect_retire_next_cycle(32'h208);
    repeat (3) begin
      @(negedge clk);
      if (inst_vld !== 1'b0) begin
        $display("FAIL imem_ready=0 did not deassert inst_vld");
        errors = errors + 1;
      end
      @(posedge clk);
    end
    imem_ready <= 1'b1;
    expect_retire(32'h20C);
    expect_retire_next_cycle(32'h210);

    // 5. Exactly 1-cycle stall (S_AHEAD -> S_FILL -> S_AHEAD, never entering S_HOLD)
    @(negedge clk);
    if (!inst_vld || pc !== 32'h214) begin
      $display("FAIL pre-1cyc-stall: vld=%b pc=%h", inst_vld, pc);
      errors = errors + 1;
    end
    stall = 1'b1;
    @(posedge clk);
    @(negedge clk);
    if (!inst_vld || pc !== 32'h214 || inst !== 32'hA000_0214) begin
      $display("FAIL 1cyc stall hold: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
      errors = errors + 1;
    end
    stall = 1'b0;
    @(posedge clk);  // accept 0x214
    expect_retire(32'h218);
    expect_retire_next_cycle(32'h21C);

    // 6. Alternating 1-cycle stalls on consecutive instructions (0x220, 0x224, 0x228)
    for (int i = 0; i < 3; i++) begin
      logic [31:0] exp_a;
      exp_a = 32'h220 + (i * 32'd4);
      @(negedge clk);
      while (!inst_vld) begin
        @(posedge clk);
        @(negedge clk);
      end
      stall = 1'b1;
      @(posedge clk);
      @(negedge clk);
      if (!inst_vld || pc !== exp_a || inst !== (32'hA000_0000 | exp_a)) begin
        $display("FAIL alternating stall %0d: vld=%b pc=%h", i, inst_vld, pc);
        errors = errors + 1;
      end
      stall = 1'b0;
      @(posedge clk);
    end
    expect_retire(32'h22C);

    // 7. Branch while stall = 1 (branch_taken must override stall)
    @(negedge clk);
    while (!inst_vld) begin
      @(posedge clk);
      @(negedge clk);
    end
    stall = 1'b1;
    @(posedge clk);
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0300;
    @(posedge clk);
    branch_taken  <= 1'b0;
    stall          = 1'b0;
    expect_retire(32'h300);
    expect_retire_next_cycle(32'h304);

    // 8. Branch while imem_ready = 0 (branch during in-flight icache miss):
    // Stale refill completion on first imem_ready=1 cycle must be ignored.
    @(negedge clk);
    imem_ready    <= 1'b0;
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0400;
    @(posedge clk);
    branch_taken  <= 1'b0;
    repeat (2) begin
      @(negedge clk);
      if (inst_vld !== 1'b0) begin
        $display("FAIL branch during miss: inst_vld=%b while imem_ready=0", inst_vld);
        errors = errors + 1;
      end
      @(posedge clk);
    end
    // Simulate stale refill word arriving on the cycle imem_ready returns high
    imem_rdata <= 32'hDEAD_BEEF;
    imem_ready <= 1'b1;
    @(negedge clk);
    if (inst_vld !== 1'b0) begin
      $display("FAIL stale refill not ignored");
      errors = errors + 1;
    end
    @(posedge clk);
    expect_retire(32'h400);
    expect_retire_next_cycle(32'h404);

    // 9. Simultaneous stall = 1 and imem_ready = 0
    @(negedge clk);
    while (!inst_vld) begin
      @(posedge clk);
      @(negedge clk);
    end
    stall      = 1'b1;
    imem_ready <= 1'b0;
    repeat (3) begin
      @(posedge clk);
      @(negedge clk);
      if (!inst_vld || pc !== 32'h408 || inst !== 32'hA000_0408) begin
        $display("FAIL stall+!imem_ready: vld=%b pc=%h inst=%h", inst_vld, pc, inst);
        errors = errors + 1;
      end
    end
    stall      = 1'b0;
    imem_ready <= 1'b1;
    @(posedge clk);  // accept 0x408
    expect_retire(32'h40C);
    expect_retire_next_cycle(32'h410);

    // 10. Back-to-back branches + stall asserted during bubble (inst_vld=0)
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0500;
    @(posedge clk);
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0600;
    stall          = 1'b1;  // stall high during bubble (vld_r=0): must still latch 0x600
    @(posedge clk);
    branch_taken  <= 1'b0;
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

    if (errors == 0) $display("fetch_tb: ALL PASS");
    else begin
      $display("fetch_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
