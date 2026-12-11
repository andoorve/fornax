// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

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
      .sdram_ready (sdram_ready),
      .entry_pc    (32'h0000_0000),
      .cores_halted(),
      .quiescent  ()
  );

  // Per-core SDRAM bank model:
  //   - bank = sdram_addr[22:21] (Core 0..3)
  //   - word = sdram_addr[13:2]  (4096 words = 16 KB per core bank)
  logic [31:0] mem               [0:3][0:MEM_WORDS-1];
  logic [31:0] mem_init          [0:3][0:MEM_WORDS-1];
  logic [31:0] bank              [0:MEM_WORDS-1];
  integer fd;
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

  // Unpacked mirror for the register table readback (see end-of-sim display)
  logic [31:0] core_regs[0:3][0:31];
  always_comb begin
    for (int r = 0; r < 32; r++) begin
      core_regs[0][r] = (r == 0) ? 32'd0 : u_dut.gen_core[0].u_backend.u_regfile.registers[r];
      core_regs[1][r] = (r == 0) ? 32'd0 : u_dut.gen_core[1].u_backend.u_regfile.registers[r];
      core_regs[2][r] = (r == 0) ? 32'd0 : u_dut.gen_core[2].u_backend.u_regfile.registers[r];
      core_regs[3][r] = (r == 0) ? 32'd0 : u_dut.gen_core[3].u_backend.u_regfile.registers[r];
    end
  end

  // Latch when each core presents the dedicated halt (0x0000007B).
  // Legacy self-branch encodings are ordinary branches and must not count.
  logic [3:0] core_halted;
  integer halt_cycle[0:3];
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      core_halted <= 4'b0000;
    end else begin
      for (int c = 0; c < 4; c++) begin
        if (u_dut.inst_vld[c] && u_dut.inst[c] == 32'h0000_007B) begin
          core_halted[c] <= 1'b1;
        end
      end
    end
  end

  logic [31:0] prog[0:MEM_WORDS-1];
  string hex_file, vcd_file, core_hex, mem_file;
  integer b, i, r, cycles, max_cycles, found, sdram_first;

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
      // Icarus drops unpacked arrays from VCD; dump each register individually
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[1]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[2]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[3]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[4]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[5]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[6]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[7]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[8]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[9]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[10]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[11]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[12]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[13]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[14]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[15]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[16]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[17]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[18]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[19]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[20]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[21]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[22]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[23]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[24]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[25]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[26]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[27]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[28]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[29]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[30]);
      $dumpvars(0, u_dut.gen_core[0].u_backend.u_regfile.registers[31]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[1]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[2]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[3]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[4]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[5]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[6]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[7]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[8]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[9]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[10]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[11]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[12]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[13]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[14]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[15]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[16]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[17]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[18]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[19]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[20]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[21]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[22]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[23]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[24]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[25]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[26]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[27]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[28]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[29]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[30]);
      $dumpvars(0, u_dut.gen_core[1].u_backend.u_regfile.registers[31]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[1]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[2]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[3]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[4]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[5]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[6]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[7]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[8]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[9]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[10]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[11]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[12]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[13]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[14]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[15]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[16]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[17]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[18]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[19]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[20]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[21]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[22]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[23]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[24]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[25]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[26]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[27]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[28]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[29]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[30]);
      $dumpvars(0, u_dut.gen_core[2].u_backend.u_regfile.registers[31]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[1]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[2]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[3]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[4]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[5]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[6]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[7]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[8]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[9]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[10]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[11]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[12]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[13]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[14]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[15]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[16]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[17]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[18]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[19]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[20]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[21]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[22]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[23]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[24]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[25]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[26]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[27]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[28]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[29]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[30]);
      $dumpvars(0, u_dut.gen_core[3].u_backend.u_regfile.registers[31]);
      $dumpvars(0, u_dut.u_collective.coll_data_q[0]);
      $dumpvars(0, u_dut.u_collective.coll_src_q[0]);
      $dumpvars(0, u_dut.u_collective.coll_data_q[1]);
      $dumpvars(0, u_dut.u_collective.coll_src_q[1]);
      $dumpvars(0, u_dut.u_collective.coll_data_q[2]);
      $dumpvars(0, u_dut.u_collective.coll_src_q[2]);
      $dumpvars(0, u_dut.u_collective.coll_data_q[3]);
      $dumpvars(0, u_dut.u_collective.coll_src_q[3]);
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

    // Snapshot initial memory so end-of-sim can report what the run changed
    for (b = 0; b < 4; b = b + 1)
      for (i = 0; i < MEM_WORDS; i = i + 1) mem_init[b][i] = mem[b][i];

    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n  = 1'b1;

    cycles = 0;
    sdram_first = 0;
    for (int c = 0; c < 4; c++) halt_cycle[c] = 0;
    while (core_halted != 4'b1111 && cycles < max_cycles) begin
      @(posedge clk);
      cycles = cycles + 1;
      // First completed SDRAM handshake = memory subsystem ready
      if (sdram_first == 0 && sdram_valid && sdram_ready) sdram_first = cycles;
      for (int c = 0; c < 4; c++)
        if (core_halted[c] && halt_cycle[c] == 0) halt_cycle[c] = cycles;
    end
    repeat (4) @(posedge clk);

    if (core_halted != 4'b1111) begin
      $display("TIMEOUT after %0d cycles (halted mask = %b)", cycles, core_halted);
    end else begin
      $display("First SDRAM handshake at cycle %0d", sdram_first);
      for (int c = 0; c < 4; c++)
        $display("Core %0d halted at cycle %0d (%0d after first SDRAM handshake)", c, halt_cycle[c],
                 halt_cycle[c] - sdram_first);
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

    // Memory state: SDRAM words that changed during the run
    found = 0;
    for (b = 0; b < 4; b = b + 1)
      for (i = 0; i < MEM_WORDS; i = i + 1)
        if (mem[b][i] !== mem_init[b][i]) begin
          if (!found) begin
            $display("SDRAM words changed during run:");
            found = 1;
          end
          $display("bank %0d word 0x%03x (addr 0x%08x): 0x%08x -> 0x%08x", b, i, (b << 21) | (i << 2),
                   mem_init[b][i], mem[b][i]);
        end
    if (!found) $display("SDRAM: no words changed during run");

    // Optional full memory image: +MEMDUMP=<prefix> writes <prefix>.bank{0..3}.hex
    // shortcut: annotated "addr data" lines, not $readmemh-compatible, re-read needs parse
    if ($value$plusargs("MEMDUMP=%s", mem_file)) begin
      for (b = 0; b < 4; b = b + 1) begin
        fd = $fopen($sformatf("%s.bank%0d.hex", mem_file, b), "w");
        for (i = 0; i < MEM_WORDS; i = i + 1)
          $fdisplay(fd, "%08h %08h", (b << 21) | (i << 2), mem[b][i]);
        $fclose(fd);
      end
      $display("Wrote full SDRAM banks to %s.bank{0..3}.hex", mem_file);
    end

    if (core_halted != 4'b1111) $fatal(1);
    $finish;
  end
endmodule
`default_nettype wire
