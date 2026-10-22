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
  logic [4:0] rs1_lo, rs1_hi, rs2_lo, rs2_hi;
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
      .rs1_lo       (rs1_lo),
      .rs1_hi       (rs1_hi),
      .rs2_lo       (rs2_lo),
      .rs2_hi       (rs2_hi),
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

  initial begin
    $dumpfile("tb/fetch_tb.vcd");
    $dumpvars(0, fetch_tb);
    $display("--- Running fetch_tb ---");
    rst_n = 1'b0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;

    // 1. Sequential stream: PC = 0, 4, 8, 12
    expect_retire(32'h00);
    expect_retire(32'h04);
    expect_retire(32'h08);
    expect_retire(32'h0C);

    // 2. Stall hold on PC = 0x10 for 3 cycles, then resume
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

    // Next must be 0x14, 0x18 without skipping or repeating
    expect_retire(32'h14);
    expect_retire(32'h18);

    // 3. Branch redirect to 0x200
    @(negedge clk);
    branch_taken  <= 1'b1;
    branch_target <= 32'h0000_0200;
    @(posedge clk);
    branch_taken <= 1'b0;

    expect_retire(32'h200);
    expect_retire(32'h204);

    // 4. imem_ready = 0 backpressure:
    // Set imem_ready = 0 immediately after 0x204 retires; 0x208 is already in
    // present bank and retires on the next cycle, then inst_vld drops to 0.
    imem_ready <= 1'b0;
    expect_retire(32'h208);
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
    expect_retire(32'h210);

    if (errors == 0) $display("fetch_tb: ALL PASS");
    else begin
      $display("fetch_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
