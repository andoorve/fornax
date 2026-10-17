`default_nettype none
`timescale 1ns / 1ps
`include "core_defines.svh"

module datapath_tb;
  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  always #5 clk = ~clk;

  reg         icache_flush = 1'b0;
  wire [24:0] sdram_addr;
  wire [31:0] sdram_din;
  wire [ 3:0] sdram_wmask;
  wire        sdram_valid;
  reg  [31:0] sdram_dout  = 32'd0;
  reg         sdram_ready = 1'b0;

  datapath #(
      .RESET_VECTOR(32'h0000_0000)
  ) u_dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .icache_flush(icache_flush),
      .sdram_addr  (sdram_addr),
      .sdram_din   (sdram_din),
      .sdram_wmask (sdram_wmask),
      .sdram_valid (sdram_valid),
      .sdram_dout  (sdram_dout),
      .sdram_ready (sdram_ready)
  );

  // Unified instruction + data SDRAM model (2-cycle latency)
  reg [31:0] mem [0:255];
  reg [ 1:0] wait_cnt = 2'd0;

  always @(posedge clk) begin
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
            if (sdram_wmask[0]) mem[sdram_addr[9:2]][ 7: 0] <= sdram_din[ 7: 0];
            if (sdram_wmask[1]) mem[sdram_addr[9:2]][15: 8] <= sdram_din[15: 8];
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

  task check_reg(input [4:0] r, input [31:0] exp, input [8*24:1] name);
    reg [31:0] got;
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
    for (i = 0; i < 256; i = i + 1) mem[i] = 32'h0000_0013; // NOP

    // Program @ 0x00:
    // 0x00: ADDI x1, x0, 5
    mem[0]  = {12'd5,   5'd0, `F3_IMM_ADD, 5'd1, `OP_OPIMM};
    // 0x04: ADDI x2, x0, 0
    mem[1]  = {12'd0,   5'd0, `F3_IMM_ADD, 5'd2, `OP_OPIMM};
    // 0x08: ADD  x2, x2, x1  (loop target: sum 5..1 = 15)
    mem[2]  = {7'h00,   5'd1, 5'd2, `F3_OP_ADD, 5'd2, `OP_OP};
    // 0x0C: ADDI x1, x1, -1
    mem[3]  = {12'hFFF, 5'd1, `F3_IMM_ADD, 5'd1, `OP_OPIMM};
    // 0x10: BNE  x1, x0, -8  (offset = -8 = 0x1FF8 -> imm[12]=1, imm[11]=1, imm[10:5]=6'h3F, imm[4:1]=4'hC)
    mem[4]  = {1'b1, 6'h3F, 5'd0, 5'd1, `F3_BRANCH_BNE, 4'hC, 1'b1, `OP_BRANCH};
    // 0x14: SWS  x2, 32(x0)  (scratchpad store word @ byte 32)
    mem[5]  = {7'd1, 5'd2, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE_S};
    // 0x18: LWS  x3, 32(x0)  (scratchpad load word @ byte 32 -> x3 = 15)
    mem[6]  = {12'd32,  5'd0, `F3_LOAD_W,  5'd3, `OP_LOAD_S};
    // 0x1C: LUI  x4, 0x12345 (x4 = 0x12345000)
    mem[7]  = {20'h12345, 5'd4, `OP_LUI};
    // 0x20: ADD  x4, x4, x3  (x4 = 0x1234500F)
    mem[8]  = {7'h00,   5'd3, 5'd4, `F3_OP_ADD, 5'd4, `OP_OP};
    // 0x24: SW   x4, 256(x0) (SDRAM store word @ byte 256 = mem[64])
    mem[9]  = {7'd8, 5'd4, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE};
    // 0x28: LW   x5, 256(x0) (SDRAM load word @ byte 256 -> x5 = 0x1234500F)
    mem[10] = {12'd256, 5'd0, `F3_LOAD_W,  5'd5, `OP_LOAD};
    // 0x2C: JAL  x6, +8      (jump to 0x34, x6 = 0x30)
    mem[11] = {1'b0, 10'd4, 1'b0, 8'd0, 5'd6, `OP_JAL};
    // 0x30: ADDI x5, x0, 999 (skipped)
    mem[12] = {12'd999, 5'd0, `F3_IMM_ADD, 5'd5, `OP_OPIMM};
    // 0x34: BEQ  x0, x0, 0   (halt spin loop)
    mem[13] = {1'b0, 6'd0, 5'd0, 5'd0, `F3_BRANCH_BEQ, 4'd0, 1'b0, `OP_BRANCH};

    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n = 1'b1;

    // Wait until CPU reaches halt PC (0x34) and retires it; pulse icache_flush mid-run
    cycles = 0;
    while (!(u_dut.inst_vld && u_dut.pc == 32'h0000_0034) && cycles < 500) begin
      @(posedge clk);
      if (cycles == 25) icache_flush <= 1'b1;
      else              icache_flush <= 1'b0;
      cycles = cycles + 1;
    end
    repeat (2) @(posedge clk);

    check_reg(5'd1, 32'd0,          "loop counter x1");
    check_reg(5'd2, 32'd15,         "loop sum x2");
    check_reg(5'd3, 32'd15,         "scratchpad LWS x3");
    check_reg(5'd4, 32'h1234_500F,  "LUI+ADD x4");
    check_reg(5'd5, 32'h1234_500F,  "SDRAM LW x5");
    check_reg(5'd6, 32'h0000_0030,  "JAL link x6");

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
