`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module prog_tb;
  localparam integer MEM_WORDS = 4096;

  // 2x clock (clk_2x) and 1x gated CPU clock (clk) matching chip_core.sv
  logic clk_2x = 1'b0;
  logic rst_n = 1'b0;
  logic clk_div_en = 1'b1;
  logic clk_gate_en_lat = 1'b1;
  logic clk;

  always #2.5 clk_2x = ~clk_2x;

  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else clk_div_en <= ~clk_div_en;
  end

  always @(*) begin
    if (!clk_2x) clk_gate_en_lat = clk_div_en;
  end

  assign clk = clk_2x & clk_gate_en_lat;

  logic [27:0] sdram_addr;
  logic [31:0] sdram_din;
  logic [ 3:0] sdram_wmask;
  logic        sdram_valid;
  logic        sdram_burst4;
  logic [31:0] sdram_dout = 32'd0;
  logic        sdram_ready = 1'b0;

  datapath #(
      .RESET_VECTOR(32'h0000_0000)
  ) u_dut (
      .clk         (clk),
      .clk_2x      (clk_2x),
      .clk_div_en  (clk_div_en),
      .rst_n       (rst_n),
      .sdram_addr  (sdram_addr),
      .sdram_din   (sdram_din),
      .sdram_wmask (sdram_wmask),
      .sdram_valid (sdram_valid),
      .sdram_burst4(sdram_burst4),
      .sdram_dout  (sdram_dout),
      .sdram_ready (sdram_ready)
  );

  // Per-core SDRAM bank model:
  //   - bank = sdram_addr[22:21] (Core 0..3)
  //   - word = sdram_addr[13:2]  (4096 words = 16 KB per core bank)
  logic [31:0] mem               [0:3][0:MEM_WORDS-1];
  logic [ 1:0] wait_cnt = 2'd0;
  logic [ 1:0] burst_beat = 2'd0;
  logic [ 1:0] req_bank;
  logic [11:0] req_word;

  assign req_bank = sdram_addr[22:21];
  assign req_word = sdram_addr[13:2];

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      sdram_ready <= 1'b0;
      sdram_dout  <= 32'd0;
      wait_cnt    <= 2'd0;
      burst_beat  <= 2'd0;
    end else begin
      sdram_ready <= 1'b0;
      if (sdram_valid && sdram_burst4 && (burst_beat != 2'd0)) begin
        sdram_ready <= 1'b1;
        sdram_dout  <= mem[req_bank][{req_word[11:2], burst_beat}];
        burst_beat  <= burst_beat + 2'd1;
      end else if (sdram_valid && !sdram_ready) begin
        if (wait_cnt == 2'd1) begin
          sdram_ready <= 1'b1;
          wait_cnt    <= 2'd0;
          if (sdram_wmask == 4'b0000) begin
            sdram_dout <= mem[req_bank][sdram_burst4?{req_word[11:2], 2'b00} : req_word];
            burst_beat <= sdram_burst4 ? 2'd1 : 2'd0;
          end else begin
            if (sdram_wmask[0]) mem[req_bank][req_word][7:0] <= sdram_din[7:0];
            if (sdram_wmask[1]) mem[req_bank][req_word][15:8] <= sdram_din[15:8];
            if (sdram_wmask[2]) mem[req_bank][req_word][23:16] <= sdram_din[23:16];
            if (sdram_wmask[3]) mem[req_bank][req_word][31:24] <= sdram_din[31:24];
          end
        end else begin
          wait_cnt <= wait_cnt + 2'd1;
        end
      end else begin
        wait_cnt   <= 2'd0;
        burst_beat <= 2'd0;
      end
    end
  end

  logic [31:0] core_regs[0:3][0:31];
  always_comb begin
    for (int r = 0; r < 32; r++) begin
      core_regs[0][r] = (r == 0) ? 32'd0 : u_dut.gen_core[0].u_backend.u_regfile.registers[r];
      core_regs[1][r] = (r == 0) ? 32'd0 : u_dut.gen_core[1].u_backend.u_regfile.registers[r];
      core_regs[2][r] = (r == 0) ? 32'd0 : u_dut.gen_core[2].u_backend.u_regfile.registers[r];
      core_regs[3][r] = (r == 0) ? 32'd0 : u_dut.gen_core[3].u_backend.u_regfile.registers[r];
    end
  end

  // Latch when each core reaches a self-branch halt (beq x0, x0, 0 or jal x0, 0)
  logic [3:0] core_halted;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      core_halted <= 4'b0000;
    end else begin
      for (int c = 0; c < 4; c++) begin
        if (u_dut.inst_vld[c] &&
            (u_dut.inst[c] == 32'h0000_0063 || u_dut.inst[c] == 32'h0000_006f)) begin
          core_halted[c] <= 1'b1;
        end
      end
    end
  end

  logic [31:0] prog[0:MEM_WORDS-1];
  string hex_file, vcd_file, core_hex;
  integer b, i, r, cycles, max_cycles;

  task load_bank(input integer bank, input string filename);
    begin
      for (i = 0; i < MEM_WORDS; i = i + 1) prog[i] = 32'h0000_0013;
      $readmemh(filename, prog);
      for (i = 0; i < MEM_WORDS; i = i + 1) mem[bank][i] = prog[i];
    end
  endtask

  initial begin
    if ($value$plusargs("VCD=%s", vcd_file)) begin
      $dumpfile(vcd_file);
      $dumpvars(0, prog_tb);
    end

    if (!$value$plusargs("MAX_CYCLES=%d", max_cycles)) begin
      max_cycles = 10000;
    end

    // Initialize SDRAM banks to NOP (addi x0, x0, 0)
    for (b = 0; b < 4; b = b + 1) begin
      for (i = 0; i < MEM_WORDS; i = i + 1) begin
        mem[b][i] = 32'h0000_0013;
      end
    end

    if ($value$plusargs("HEX=%s", hex_file)) begin
      $display("Loading program '%0s' into all 4 core banks...", hex_file);
      for (i = 0; i < MEM_WORDS; i = i + 1) prog[i] = 32'h0000_0013;
      $readmemh(hex_file, prog);
      for (b = 0; b < 4; b = b + 1) begin
        for (i = 0; i < MEM_WORDS; i = i + 1) mem[b][i] = prog[i];
      end
    end else begin
      $display("ERROR: No program specified. Pass +HEX=<path.hex>");
      $fatal(1);
    end

    // Optional per-core MPMD overrides (+HEX0=..., +HEX1=..., +HEX2=..., +HEX3=...)
    if ($value$plusargs("HEX0=%s", core_hex)) load_bank(0, core_hex);
    if ($value$plusargs("HEX1=%s", core_hex)) load_bank(1, core_hex);
    if ($value$plusargs("HEX2=%s", core_hex)) load_bank(2, core_hex);
    if ($value$plusargs("HEX3=%s", core_hex)) load_bank(3, core_hex);

    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n  = 1'b1;

    cycles = 0;
    while (core_halted != 4'b1111 && cycles < max_cycles) begin
      @(posedge clk);
      cycles = cycles + 1;
    end
    repeat (4) @(posedge clk);

    if (core_halted != 4'b1111) begin
      $display("TIMEOUT after %0d cycles (halted mask = %b)", cycles, core_halted);
    end else begin
      $display("HALTED all 4 cores in %0d cycles", cycles);
    end

    $display("------------------------------------------------------------");
    $display("Reg  | Core 0     | Core 1     | Core 2     | Core 3");
    $display("-----+------------+------------+------------+------------");
    $display("PC   | 0x%08x | 0x%08x | 0x%08x | 0x%08x", u_dut.pc[0], u_dut.pc[1], u_dut.pc[2],
             u_dut.pc[3]);
    for (r = 0; r < 32; r = r + 1) begin
      if (core_regs[0][r] != 0 || core_regs[1][r] != 0 ||
          core_regs[2][r] != 0 || core_regs[3][r] != 0) begin
        $display("x%-2d  | 0x%08x | 0x%08x | 0x%08x | 0x%08x", r, core_regs[0][r], core_regs[1][r],
                 core_regs[2][r], core_regs[3][r]);
      end
    end
    $display("------------------------------------------------------------");

    if (core_halted != 4'b1111) $fatal(1);
    $finish;
  end
endmodule
`default_nettype wire
