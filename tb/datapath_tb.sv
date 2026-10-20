`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module datapath_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic [27:0] sdram_addr;
  logic [31:0] sdram_din;
  logic [ 3:0] sdram_wmask;
  logic        sdram_valid;
  logic [31:0] sdram_dout = 32'd0;
  logic        sdram_ready = 1'b0;

  datapath #(
      .RESET_VECTOR(32'h0000_0000)
  ) u_dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .sdram_addr (sdram_addr),
      .sdram_din  (sdram_din),
      .sdram_wmask(sdram_wmask),
      .sdram_valid(sdram_valid),
      .sdram_dout (sdram_dout),
      .sdram_ready(sdram_ready)
  );

  // Unified instruction + data SDRAM model (2-cycle latency)
  logic [31:0] mem             [0:255];
  logic [ 1:0] wait_cnt = 2'd0;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      sdram_ready <= 1'b0;
      sdram_dout  <= 32'd0;
      wait_cnt    <= 2'd0;
    end else begin
      sdram_ready <= 1'b0;
      if (sdram_valid && !sdram_ready) begin
        if (wait_cnt == 2'd2) begin
          sdram_ready <= 1'b1;
          wait_cnt    <= 2'd0;
          if (sdram_wmask == 4'b0000) begin
            sdram_dout <= mem[sdram_addr[9:2]];
          end else begin
            if (sdram_wmask[0]) mem[sdram_addr[9:2]][7:0] <= sdram_din[7:0];
            if (sdram_wmask[1]) mem[sdram_addr[9:2]][15:8] <= sdram_din[15:8];
            if (sdram_wmask[2]) mem[sdram_addr[9:2]][23:16] <= sdram_din[23:16];
            if (sdram_wmask[3]) mem[sdram_addr[9:2]][31:24] <= sdram_din[31:24];
          end
        end else begin
          wait_cnt <= wait_cnt + 2'd1;
        end
      end else begin
        wait_cnt <= 2'd0;
      end
    end
  end

  integer i, cycles, errors = 0;

  task check_reg(input logic [4:0] r, input logic [31:0] exp, input logic [8*24:1] name);
    logic [31:0] got;
    begin
      got = (r == 0) ? 32'd0 : u_dut.u_backend.u_regfile.registers[r];
      if (got !== exp) begin
        $display("FAIL %0s (x%0d): got %h exp %h", name, r, got, exp);
        errors = errors + 1;
      end else begin
        $display("PASS %0s (x%0d): %h", name, r, got);
      end
    end
  endtask

  initial begin
    $dumpfile("tb/datapath_tb.vcd");
    $dumpvars(0, datapath_tb);
    $display("--- Running datapath_tb ---");
    for (i = 0; i < 256; i = i + 1) mem[i] = 32'h0000_0013;  // NOP

    // Program @ 0x00:
    // 0x00: ADDI x1, x0, 5
    mem[0]  = {12'd5, 5'd0, `F3_IMM_ADD, 5'd1, `OP_OPIMM};
    // 0x04: ADDI x2, x0, 0
    mem[1]  = {12'd0, 5'd0, `F3_IMM_ADD, 5'd2, `OP_OPIMM};
    // 0x08: ADD  x2, x2, x1  (loop target: sum 5..1 = 15)
    mem[2]  = {7'h00, 5'd1, 5'd2, `F3_OP_ADD, 5'd2, `OP_OP};
    // 0x0C: ADDI x1, x1, -1
    mem[3]  = {12'hFFF, 5'd1, `F3_IMM_ADD, 5'd1, `OP_OPIMM};
    // 0x10: BNE  x1, x0, -8  (offset = -8 = 0x1FF8 -> imm[12]=1, imm[11]=1, imm[10:5]=6'h3F, imm[4:1]=4'hC)
    mem[4]  = {1'b1, 6'h3F, 5'd0, 5'd1, `F3_BRANCH_BNE, 4'hC, 1'b1, `OP_BRANCH};
    // 0x14: SWS  x2, 32(x0)  (scratchpad store word @ byte 32)
    mem[5]  = {7'd1, 5'd2, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE_S};
    // 0x18: LWS  x3, 32(x0)  (scratchpad load word @ byte 32 -> x3 = 15)
    mem[6]  = {12'd32, 5'd0, `F3_LOAD_W, 5'd3, `OP_LOAD_S};
    // 0x1C: LUI  x4, 0x12345 (x4 = 0x12345000)
    mem[7]  = {20'h12345, 5'd4, `OP_LUI};
    // 0x20: ADD  x4, x4, x3  (x4 = 0x1234500F)
    mem[8]  = {7'h00, 5'd3, 5'd4, `F3_OP_ADD, 5'd4, `OP_OP};
    // 0x24: SW   x4, 256(x0) (SDRAM store word @ byte 256 = mem[64])
    mem[9]  = {7'd8, 5'd4, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE};
    // 0x28: LW   x5, 256(x0) (SDRAM load word @ byte 256 -> x5 = 0x1234500F)
    mem[10] = {12'd256, 5'd0, `F3_LOAD_W, 5'd5, `OP_LOAD};
    // 0x2C: JAL  x6, +8      (jump to 0x34, x6 = 0x30)
    mem[11] = {1'b0, 10'd4, 1'b0, 8'd0, 5'd6, `OP_JAL};
    // 0x30: ADDI x5, x0, 999 (skipped)
    mem[12] = {12'd999, 5'd0, `F3_IMM_ADD, 5'd5, `OP_OPIMM};
    // 0x34: Self-modifying code + FENCE.I test:
    //       0x38 is executed once (cached in I$ as ADDI x7, x0, 1), then overwritten
    //       in SDRAM with ADDI x7, x0, 42, followed by FENCE.I and jump back to 0x38.
    // 0x34: LW   x8, 260(x0) (load replacement instruction ADDI x7, x0, 42 from mem[65])
    mem[13] = {12'd260, 5'd0, `F3_LOAD_W, 5'd8, `OP_LOAD};
    // 0x38: ADDI x7, x0, 1   (cached on pass 1; overwritten with ADDI x7, x0, 42 for pass 2)
    mem[14] = {12'd1, 5'd0, `F3_IMM_ADD, 5'd7, `OP_OPIMM};
    // 0x3C: ADDI x9, x0, 42
    mem[15] = {12'd42, 5'd0, `F3_IMM_ADD, 5'd9, `OP_OPIMM};
    // 0x40: BEQ  x7, x9, +16 (if x7 == 42, jump to halt @ 0x50)
    mem[16] = {1'b0, 6'd0, 5'd9, 5'd7, `F3_BRANCH_BEQ, 4'd8, 1'b0, `OP_BRANCH};
    // 0x44: SW   x8, 56(x0)  (overwrite instruction @ 0x38 = mem[14])
    mem[17] = {7'd1, 5'd8, 5'd0, `F3_STORE_W, 5'd24, `OP_STORE};
    // 0x48: FENCE.I          (invalidate I$ so 0x38 is refetched from SDRAM)
    mem[18] = {12'd0, 5'd0, `F3_FENCE_I, 5'd0, `OP_FENCE};
    // 0x4C: JAL  x0, -20     (jump back to 0x38; -20 = 0x1FFEC)
    mem[19] = {1'b1, 10'h3F6, 1'b1, 8'hFF, 5'd0, `OP_JAL};
    // 0x50: BEQ  x0, x0, 0   (halt spin loop)
    mem[20] = {1'b0, 6'd0, 5'd0, 5'd0, `F3_BRANCH_BEQ, 4'd0, 1'b0, `OP_BRANCH};

    // Replacement instruction stored in data memory @ byte 260 (mem[65]): ADDI x7, x0, 42
    mem[65] = {12'd42, 5'd0, `F3_IMM_ADD, 5'd7, `OP_OPIMM};

    rst_n   = 1'b0;
    repeat (4) @(posedge clk);
    rst_n  = 1'b1;

    // Wait until CPU reaches halt PC (0x50) and retires it
    cycles = 0;
    while (!(u_dut.inst_vld && u_dut.pc == 32'h0000_0050) && cycles < 500) begin
      @(posedge clk);
      cycles = cycles + 1;
    end
    repeat (2) @(posedge clk);

    check_reg(5'd1, 32'd0, "loop counter x1");
    check_reg(5'd2, 32'd15, "loop sum x2");
    check_reg(5'd3, 32'd15, "scratchpad LWS x3");
    check_reg(5'd4, 32'h1234_500F, "LUI+ADD x4");
    check_reg(5'd5, 32'h1234_500F, "SDRAM LW x5");
    check_reg(5'd6, 32'h0000_0030, "JAL link x6");
    check_reg(5'd7, 32'd42, "FENCE.I SMC x7");

    if (mem[64] !== 32'h1234_500F) begin
      $display("FAIL SDRAM mem[64]: got %h exp 1234500f", mem[64]);
      errors = errors + 1;
    end

    if (errors == 0) $display("datapath_tb: ALL PASS (%0d cycles)", cycles);
    else begin
      $display("datapath_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
