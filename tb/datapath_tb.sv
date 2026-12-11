// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

module datapath_tb;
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
      .NUM_CORES(4)
  ) u_dut (
      .clk         (clk),
      .clk_2x      (clk_2x),
      .clk_div_en  (clk_div_en),
      .rst_n       (rst_n),
      .entry_pc    (32'h0000_0000),
      .sdram_addr  (sdram_addr),
      .sdram_din   (sdram_din),
      .sdram_wmask (sdram_wmask),
      .sdram_valid (sdram_valid),
      .sdram_burst4(sdram_burst4),
      .sdram_dout  (sdram_dout),
      .sdram_ready (sdram_ready),
      .net_req_valid(),
      .net_req_core(),
      .net_req_we   (),
      .net_req_addr (),
      .net_req_wdata(),
      .net_resp     (1'b0),
      .net_rdata    (32'h0),
      .cores_halted(),
      .quiescent    ()
  );

  // Per-core SDRAM bank model:
  //   - bank = sdram_addr[22:21] (Core 0..3)
  //   - chip = sdram_addr[27:25] (Chip 0..7, mapped from local_addr[25:23])
  //   - word = sdram_addr[10:2]  (512 words per bank to cover PC >= 0x200 MPMD + SMC region)
  logic [31:0] mem               [0:3] [0:511];
  logic [31:0] last_chip_seen    [0:3];
  logic [ 1:0] wait_cnt = 2'd0;
  logic [ 1:0] burst_beat = 2'd0;
  logic [ 1:0] req_bank;
  logic [ 2:0] req_chip;
  logic [ 8:0] req_word;

  assign req_bank = sdram_addr[22:21];
  assign req_chip = sdram_addr[27:25];
  assign req_word = sdram_addr[10:2];

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      sdram_ready <= 1'b0;
      sdram_dout  <= 32'd0;
      wait_cnt    <= 2'd0;
      burst_beat  <= 2'd0;
      for (int c = 0; c < 4; c++) last_chip_seen[c] <= 32'd0;
    end else begin
      sdram_ready <= 1'b0;
      if (sdram_valid && sdram_burst4 && (burst_beat != 2'd0)) begin
        sdram_ready <= 1'b1;
        sdram_dout  <= mem[req_bank][{req_word[8:2], burst_beat}];
        burst_beat  <= burst_beat + 2'd1;
      end else if (sdram_valid && !sdram_ready) begin
        if (wait_cnt == 2'd1) begin
          sdram_ready <= 1'b1;
          wait_cnt    <= 2'd0;
          if (sdram_wmask == 4'b0000) begin
            sdram_dout <= mem[req_bank][sdram_burst4?{req_word[8:2], 2'b00} : req_word];
            burst_beat <= sdram_burst4 ? 2'd1 : 2'd0;
          end else begin
            if (req_word == 9'd65) last_chip_seen[req_bank] <= {29'd0, req_chip};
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

  function automatic [31:0] enc_coll(input logic [3:0] op, input logic [4:0] rd,
                                     input logic [4:0] rs1, input logic [4:0] rs2);
    begin
      enc_coll = {{6'd0, op[3]}, rs2, rs1, op[2:0], rd, `OP_COLL};
    end
  endfunction

  logic [31:0] core_regs[0:3][0:31];
  always_comb begin
    for (int r = 0; r < 32; r++) begin
      core_regs[0][r] = (r == 0) ? 32'd0 : u_dut.gen_core[0].u_backend.u_regfile.registers[r];
      core_regs[1][r] = (r == 0) ? 32'd0 : u_dut.gen_core[1].u_backend.u_regfile.registers[r];
      core_regs[2][r] = (r == 0) ? 32'd0 : u_dut.gen_core[2].u_backend.u_regfile.registers[r];
      core_regs[3][r] = (r == 0) ? 32'd0 : u_dut.gen_core[3].u_backend.u_regfile.registers[r];
    end
  end

  integer b, i, cycles, errors = 0;

  task check_reg(input integer c, input logic [4:0] r, input logic [31:0] exp,
                 input logic [8*32:1] name);
    logic [31:0] got;
    begin
      got = core_regs[c][r];
      if (got !== exp) begin
        $display("FAIL Core %0d %0s (x%0d): got %h exp %h", c, name, r, got, exp);
        errors = errors + 1;
      end else begin
        $display("PASS Core %0d %0s (x%0d): %h", c, name, r, got);
      end
    end
  endtask

  logic [31:0] prog[0:511];

  initial begin
    $dumpfile("tb/datapath_tb.vcd");
    $dumpvars(0, datapath_tb);
    $display("--- Running 4-Core datapath_tb ---");

    for (i = 0; i < 512; i = i + 1) prog[i] = 32'h0000_0013;  // NOP

    // -----------------------------------------------------------------------
    // 4-Core SPMD + MPMD + Collective Interconnect Verification Program
    // -----------------------------------------------------------------------
    // 0x00 (0):  COLL_CORE_ID x1, x0, x0      -> x1 = core_id (0, 1, 2, 3)
    prog[0]   = enc_coll(`COLL_CORE_ID, 5'd1, 5'd0, 5'd0);
    // 0x04 (1):  ADDI x2, x1, 1               -> x2 = 1, 2, 3, 4
    prog[1]   = {12'd1, 5'd1, `F3_IMM_ADD, 5'd2, `OP_OPIMM};
    // 0x08 (2):  SLLI x3, x2, 3               -> x3 = 8, 16, 24, 32
    prog[2]   = {12'd3, 5'd2, `F3_IMM_SLL, 5'd3, `OP_OPIMM};
    // 0x0C (3):  SLLI x4, x2, 1               -> x4 = 2, 4, 6, 8
    prog[3]   = {12'd1, 5'd2, `F3_IMM_SLL, 5'd4, `OP_OPIMM};
    // 0x10 (4):  ADD  x3, x3, x4              -> x3 = 10, 20, 30, 40
    prog[4]   = {7'h00, 5'd4, 5'd3, `F3_OP_ADD, 5'd3, `OP_OP};
    // 0x14 (5):  SWS  x3, 32(x0)              -> store to private 1KB SMEM @ 32
    prog[5]   = {7'd1, 5'd3, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE_S};
    // 0x18 (6):  LWS  x5, 32(x0)              -> load from private 1KB SMEM -> x5 = 10, 20, 30, 40
    prog[6]   = {12'd32, 5'd0, `F3_LOAD_W, 5'd5, `OP_LOAD_S};

    // Asymmetric delay loop (x2 = 1..4 iterations) so cores arrive at barrier on different cycles
    // 0x1C (7):  ADDI x2, x2, -1
    prog[7]   = {12'hFFF, 5'd2, `F3_IMM_ADD, 5'd2, `OP_OPIMM};
    // 0x20 (8):  BNE  x2, x0, -4              -> loop back to 0x1C (-4 = 0x1FFC)
    prog[8]   = {1'b1, 6'h3F, 5'd0, 5'd2, `F3_BRANCH_BNE, 4'hE, 1'b1, `OP_BRANCH};

    // All-4-cores reductions (mask = x0 => 4'b1111)
    // 0x24 (9):  COLL_ADD x6, x5, x0          -> x6 = 10 + 20 + 30 + 40 = 100 (0x64)
    prog[9]   = enc_coll(`COLL_ADD, 5'd6, 5'd5, 5'd0);
    // 0x28 (10): ADDI x7, x5, -25             -> x7 = -15, -5, +5, +15
    prog[10]  = {12'hFE7, 5'd5, `F3_IMM_ADD, 5'd7, `OP_OPIMM};
    // 0x2C (11): COLL_MAX  x8, x7, x0         -> signed max = +15 (0x0000_000F)
    prog[11]  = enc_coll(`COLL_MAX, 5'd8, 5'd7, 5'd0);
    // 0x30 (12): COLL_MIN  x9, x7, x0         -> signed min = -15 (0xFFFF_FFF1)
    prog[12]  = enc_coll(`COLL_MIN, 5'd9, 5'd7, 5'd0);
    // 0x34 (13): COLL_MAXU x10, x7, x0        -> unsigned max = -5 (0xFFFF_FFFB)
    prog[13]  = enc_coll(`COLL_MAXU, 5'd10, 5'd7, 5'd0);
    // 0x38 (14): COLL_MINU x11, x7, x0        -> unsigned min = +5 (0x0000_0005)
    prog[14]  = enc_coll(`COLL_MINU, 5'd11, 5'd7, 5'd0);

    // Bitwise collectives (XOR, OR, AND)
    // 0x3C (15): ADDI x12, x0, 1
    prog[15]  = {12'd1, 5'd0, `F3_IMM_ADD, 5'd12, `OP_OPIMM};
    // 0x40 (16): SLL  x12, x12, x1            -> x12 = 1, 2, 4, 8
    prog[16]  = {7'h00, 5'd1, 5'd12, `F3_OP_SLL, 5'd12, `OP_OP};
    // 0x44 (17): COLL_OR  x13, x12, x0        -> x13 = 0x0F
    prog[17]  = enc_coll(`COLL_OR, 5'd13, 5'd12, 5'd0);
    // 0x48 (18): COLL_XOR x14, x5, x0         -> x14 = 10 ^ 20 ^ 30 ^ 40 = 40 (0x28)
    prog[18]  = enc_coll(`COLL_XOR, 5'd14, 5'd5, 5'd0);
    // 0x4C (19): XORI x15, x12, 255           -> x15 = 0xFE, 0xFD, 0xFB, 0xF7
    prog[19]  = {12'd255, 5'd12, `F3_IMM_XOR, 5'd15, `OP_OPIMM};
    // 0x50 (20): COLL_AND x16, x15, x0        -> x16 = 0xF0
    prog[20]  = enc_coll(`COLL_AND, 5'd16, 5'd15, 5'd0);

    // Sub-group masked collectives: Cores 0-1 use mask=4'b0011 (3), Cores 2-3 use mask=4'b1100 (12)
    // Tests unmasked identity values:
    //   - COLL_MAX on {-15, -5} (Cores 0-1) must return -5 (0xFFFF_FFFB), proving unmasked = -2^31
    //   - COLL_MIN on {+5, +15} (Cores 2-3) must return +5 (0x0000_0005), proving unmasked = +2^31-1
    //   - COLL_MINU on {+5, +15} (Cores 2-3) must return +5, proving unmasked = 0xFFFF_FFFF
    //   - COLL_AND on {0xFE, 0xFD} (0-1) -> 0xFC; {0xFB, 0xF7} (2-3) -> 0xF3, proving unmasked = 0xFFFF_FFFF
    // 0x54 (21): SRLI x17, x1, 1              -> x17 = 0 (Cores 0-1), 1 (Cores 2-3)
    prog[21]  = {12'd1, 5'd1, `F3_IMM_SR, 5'd17, `OP_OPIMM};
    // 0x58 (22): SLLI x17, x17, 1             -> x17 = 0 (Cores 0-1), 2 (Cores 2-3)
    prog[22]  = {12'd1, 5'd17, `F3_IMM_SLL, 5'd17, `OP_OPIMM};
    // 0x5C (23): ADDI x18, x0, 3              -> x18 = 3 (4'b0011)
    prog[23]  = {12'd3, 5'd0, `F3_IMM_ADD, 5'd18, `OP_OPIMM};
    // 0x60 (24): SLL  x18, x18, x17           -> x18 = 3 (Cores 0-1), 12 (Cores 2-3)
    prog[24]  = {7'h00, 5'd17, 5'd18, `F3_OP_SLL, 5'd18, `OP_OP};
    // 0x64 (25): COLL_ADD  x19, x5, x18       -> Cores 0-1: 30, Cores 2-3: 70
    prog[25]  = enc_coll(`COLL_ADD, 5'd19, 5'd5, 5'd18);
    // 0x68 (26): COLL_MAX  x2,  x7, x18       -> Cores 0-1: -5 (0xFFFF_FFFB), Cores 2-3: +15 (0x0F)
    prog[26]  = enc_coll(`COLL_MAX, 5'd2, 5'd7, 5'd18);
    // 0x6C (27): COLL_MIN  x3,  x7, x18       -> Cores 0-1: -15 (0xFFFF_FFF1), Cores 2-3: +5 (0x05)
    prog[27]  = enc_coll(`COLL_MIN, 5'd3, 5'd7, 5'd18);
    // 0x70 (28): COLL_MINU x4,  x7, x18       -> Cores 0-1: 0xFFFF_FFF1, Cores 2-3: +5 (0x05)
    prog[28]  = enc_coll(`COLL_MINU, 5'd4, 5'd7, 5'd18);
    // 0x74 (29): COLL_AND  x17, x15, x18      -> Cores 0-1: 0xFC, Cores 2-3: 0xF3
    prog[29]  = enc_coll(`COLL_AND, 5'd17, 5'd15, 5'd18);

    // ALLGATHER_B & SCATTER_B (both all-4 and subgroup masked)
    // 0x78 (30): ADDI x20, x1, 160            -> x20 = 0xA0, 0xA1, 0xA2, 0xA3
    prog[30]  = {12'd160, 5'd1, `F3_IMM_ADD, 5'd20, `OP_OPIMM};
    // 0x7C (31): COLL_ALLGATHER_B x21, x20, x0 -> x21 = 0xA3A2_A1A0
    prog[31]  = enc_coll(`COLL_ALLGATHER_B, 5'd21, 5'd20, 5'd0);
    // 0x80 (32): ADDI x22, x0, 6'h2F          -> src_core = 2, mask = 4'b1111 (0x2F = 47)
    prog[32]  = {12'd47, 5'd0, `F3_IMM_ADD, 5'd22, `OP_OPIMM};
    // 0x84 (33): ADD  x23, x21, x1            -> on Core 2: 0xA3A2_A1A2
    prog[33]  = {7'h00, 5'd1, 5'd21, `F3_OP_ADD, 5'd23, `OP_OP};
    // 0x88 (34): COLL_SCATTER_B x24, x23, x22 -> Core 0: 0xA2, Core 1: 0xA1, Core 2: 0xA2, Core 3: 0xA3
    prog[34]  = enc_coll(`COLL_SCATTER_B, 5'd24, 5'd23, 5'd22);
    // 0x8C (35): COLL_ALLGATHER_B x23, x20, x18 -> subgroup: Cores 0-1 = 0x0000_A1A0, Cores 2-3 = 0xA3A2_0000
    prog[35]  = enc_coll(`COLL_ALLGATHER_B, 5'd23, 5'd20, 5'd18);

    // SHUFFLE (butterfly swap src = c ^ 1), BALLOT, BARRIER
    // 0x90 (36): XORI x25, x1, 1              -> partner = 1, 0, 3, 2
    prog[36]  = {12'd1, 5'd1, `F3_IMM_XOR, 5'd25, `OP_OPIMM};
    // 0x94 (37): SLLI x25, x25, 4             -> {partner, 4'b0000}
    prog[37]  = {12'd4, 5'd25, `F3_IMM_SLL, 5'd25, `OP_OPIMM};
    // 0x98 (38): COLL_SHUFFLE x26, x5, x25    -> x26 = 20, 10, 40, 30
    prog[38]  = enc_coll(`COLL_SHUFFLE, 5'd26, 5'd5, 5'd25);
    // 0x9C (39): ANDI x27, x1, 1              -> odd core predicate = 0, 1, 0, 1
    prog[39]  = {12'd1, 5'd1, `F3_IMM_AND, 5'd27, `OP_OPIMM};
    // 0xA0 (40): COLL_BALLOT x28, x27, x0     -> x28 = 4'b1010 (0x0A)
    prog[40]  = enc_coll(`COLL_BALLOT, 5'd28, 5'd27, 5'd0);
    // 0xA4 (41): COLL_BALLOT x27, x27, x18    -> subgroup ballot: Cores 0-1 = 4'b0010 (2), Cores 2-3 = 4'b1000 (8)
    prog[41]  = enc_coll(`COLL_BALLOT, 5'd27, 5'd27, 5'd18);
    // 0xA8 (42): COLL_BARRIER x29, x0, x0     -> x29 = 4'b1111 (0x0F)
    prog[42]  = enc_coll(`COLL_BARRIER, 5'd29, 5'd0, 5'd0);

    // Per-core SDRAM bank isolation (SW + LW @ byte 256 = word 64)
    // + Multi-chip address mapping (local_addr[25:23] = c -> sdram_addr[27:25] = c)
    // 0xAC (43): SW   x26, 256(x0)            -> mem[c][64] = 20, 10, 40, 30
    prog[43]  = {7'd8, 5'd26, 5'd0, `F3_STORE_W, 5'd0, `OP_STORE};
    // 0xB0 (44): LW   x30, 256(x0)            -> x30 = 20, 10, 40, 30
    prog[44]  = {12'd256, 5'd0, `F3_LOAD_W, 5'd30, `OP_LOAD};
    // 0xB4 (45): SLLI x12, x1, 23             -> x12 = c << 23 (selects SDRAM chip c!)
    prog[45]  = {12'd23, 5'd1, `F3_IMM_SLL, 5'd12, `OP_OPIMM};
    // 0xB8 (46): SW   x20, 260(x12)           -> store 0xA0+c to chip c, bank c, word 65
    prog[46]  = {7'd8, 5'd20, 5'd12, `F3_STORE_W, 5'd4, `OP_STORE};

    // Sub-word SMEM byte write (SBS) into byte 1 of SMEM @ 32 (which holds 10, 20, 30, 40)
    // 0xBC (47): SBS  x20, 33(x0)             -> SMEM[32][15:8] = 0xA0 + c
    prog[47]  = {7'd1, 5'd20, 5'd0, `F3_STORE_B, 5'd1, `OP_STORE_S};
    // 0xC0 (48): LHUS x12, 32(x0)             -> x12 = {(8'hA0 + c), x5[7:0]}
    prog[48]  = {12'd32, 5'd0, `F3_LOAD_HU, 5'd12, `OP_LOAD_S};

    // Stagger cores by (c * 4) loop iterations before jumping to 0x200 so Even and Odd
    // cores execute FENCE.I at different times while their partner core is streaming!
    // 0xC4 (49): SLLI x25, x1, 2              -> x25 = 0, 4, 8, 12
    prog[49]  = {12'd2, 5'd1, `F3_IMM_SLL, 5'd25, `OP_OPIMM};
    // 0xC8 (50): ADDI x25, x25, 1             -> x25 = 1, 5, 9, 13
    prog[50]  = {12'd1, 5'd25, `F3_IMM_ADD, 5'd25, `OP_OPIMM};
    // 0xCC (51): ADDI x25, x25, -1
    prog[51]  = {12'hFFF, 5'd25, `F3_IMM_ADD, 5'd25, `OP_OPIMM};
    // 0xD0 (52): BNE  x25, x0, -4             -> loop back to 0xCC (-4 = 0x1FFC)
    prog[52]  = {1'b1, 6'h3F, 5'd0, 5'd25, `F3_BRANCH_BNE, 4'hE, 1'b1, `OP_BRANCH};
    // 0xD4 (53): JALR x0, 512(x0)             -> jump across 512B boundary to 0x200 (word 128)
    prog[53]  = {12'd512, 5'd0, 3'h0, 5'd0, `OP_JALR};

    // High-PC region @ 0x200 (word 128):
    // 0x200 (128): LW   x15, 264(x0)          -> load replacement instruction from mem[c][66]
    prog[128] = {12'd264, 5'd0, `F3_LOAD_W, 5'd15, `OP_LOAD};
    // 0x204 (129): ADDI x31, x0, 1            -> cached on pass 1; overwritten with ADDI x31, x0, (100+c)
    prog[129] = {12'd1, 5'd0, `F3_IMM_ADD, 5'd31, `OP_OPIMM};
    // 0x208 (130): ADDI x22, x0, 100          -> x22 = 100 (shared code image:
    // the replacement instruction is fetched from bank 0 for every core)
    prog[130] = {12'd100, 5'd0, `F3_IMM_ADD, 5'd22, `OP_OPIMM};
    // 0x20C (131): BEQ  x31, x22, +16         -> if x31 == 100+c, jump to halt @ 0x21C (word 135)
    prog[131] = {1'b0, 6'd0, 5'd22, 5'd31, `F3_BRANCH_BEQ, 4'd8, 1'b0, `OP_BRANCH};
    // 0x210 (132): SW   x15, 516(x0)          -> overwrite instruction @ 0x204 (byte 516 = word 129)
    prog[132] = {7'd16, 5'd15, 5'd0, `F3_STORE_W, 5'd4, `OP_STORE};
    // 0x214 (133): FENCE.I                    -> flush shared I$ so 0x204 is refetched from SDRAM
    prog[133] = {12'd0, 5'd0, `F3_FENCE_I, 5'd0, `OP_FENCE};
    // 0x218 (134): JAL  x0, -20               -> jump back to 0x204 (-20 = 0x1FFEC)
    prog[134] = {1'b1, 10'h3F6, 1'b1, 8'hFF, 5'd0, `OP_JAL};
    // 0x21C (135): BEQ  x0, x0, 0             -> halt spin loop
    prog[135] = {1'b0, 6'd0, 5'd0, 5'd0, `F3_BRANCH_BEQ, 4'd0, 1'b0, `OP_BRANCH};

    for (b = 0; b < 4; b = b + 1) begin
      for (i = 0; i < 512; i = i + 1) begin
        mem[b][i] = prog[i];
      end
      // Shared-image replacement instruction @ word 66 (byte 264): the I$
      // refills from bank 0 only, so every core must see the SAME replacement
      // word at a given address (ISA.md shared-image contract).
      mem[b][66] = {12'd100, 5'd0, `F3_IMM_ADD, 5'd31, `OP_OPIMM};
    end

    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n  = 1'b1;

    // Wait until all 4 cores reach halt PC (0x21C)
    cycles = 0;
    while (!(u_dut.pc[0] == 32'h0000_021C && u_dut.pc[1] == 32'h0000_021C &&
             u_dut.pc[2] == 32'h0000_021C && u_dut.pc[3] == 32'h0000_021C) &&
           cycles < 3000) begin
      @(posedge clk);
      cycles = cycles + 1;
    end
    repeat (4) @(posedge clk);
    if (cycles >= 3000) begin
      $display("FAIL timeout waiting for halt PC");
      errors = errors + 1;
    end

    for (b = 0; b < 4; b = b + 1) begin
      check_reg(b, 5'd1, b[31:0], "COLL_CORE_ID");
      check_reg(b, 5'd5, (b + 1) * 10, "Private SMEM LWS");
      check_reg(b, 5'd6, 32'd100, "COLL_ADD all-4");
      check_reg(b, 5'd8, 32'h0000_000F, "COLL_MAX signed all-4");
      check_reg(b, 5'd9, 32'hFFFF_FFF1, "COLL_MIN signed all-4");
      check_reg(b, 5'd10, 32'hFFFF_FFFB, "COLL_MAXU unsigned all-4");
      check_reg(b, 5'd11, 32'h0000_0005, "COLL_MINU unsigned all-4");
      check_reg(b, 5'd13, 32'h0000_000F, "COLL_OR all-4");
      check_reg(b, 5'd14, 32'h0000_0028, "COLL_XOR all-4");
      check_reg(b, 5'd16, 32'h0000_00F0, "COLL_AND all-4");
      check_reg(b, 5'd19, (b < 2) ? 32'd30 : 32'd70, "COLL_ADD subgroup");
      check_reg(b, 5'd2, (b < 2) ? 32'hFFFF_FFFB : 32'h0000_000F, "COLL_MAX subgroup identity");
      check_reg(b, 5'd3, (b < 2) ? 32'hFFFF_FFF1 : 32'h0000_0005, "COLL_MIN subgroup identity");
      check_reg(b, 5'd4, (b < 2) ? 32'hFFFF_FFF1 : 32'h0000_0005, "COLL_MINU subgroup identity");
      check_reg(b, 5'd17, (b < 2) ? 32'h0000_00FC : 32'h0000_00F3, "COLL_AND subgroup identity");
      check_reg(b, 5'd21, 32'hA3A2_A1A0, "COLL_ALLGATHER_B all-4");
      check_reg(b, 5'd23, (b < 2) ? 32'h0000_A1A0 : 32'hA3A2_0000, "COLL_ALLGATHER_B subgroup");
      check_reg(b, 5'd28, 32'h0000_000A, "COLL_BALLOT all-4");
      check_reg(b, 5'd27, (b < 2) ? 32'h0000_0002 : 32'h0000_0008, "COLL_BALLOT subgroup");
      check_reg(b, 5'd29, 32'h0000_000F, "COLL_BARRIER");
      check_reg(b, 5'd12, ((32'hA0 + b) << 8) | ((b + 1) * 10), "SMEM SBS+LHUS subword");
      check_reg(b, 5'd31, 32'd100, "High-PC 0x204 SMC + FENCE.I (shared image)");
    end

    // Check per-core SCATTER_B, SHUFFLE, and private SDRAM bank + multi-chip routing
    check_reg(0, 5'd24, 32'h0000_00A2, "COLL_SCATTER_B");
    check_reg(1, 5'd24, 32'h0000_00A1, "COLL_SCATTER_B");
    check_reg(2, 5'd24, 32'h0000_00A2, "COLL_SCATTER_B");
    check_reg(3, 5'd24, 32'h0000_00A3, "COLL_SCATTER_B");

    check_reg(0, 5'd26, 32'd20, "COLL_SHUFFLE butterfly");
    check_reg(1, 5'd26, 32'd10, "COLL_SHUFFLE butterfly");
    check_reg(2, 5'd26, 32'd40, "COLL_SHUFFLE butterfly");
    check_reg(3, 5'd26, 32'd30, "COLL_SHUFFLE butterfly");

    check_reg(0, 5'd30, 32'd20, "Per-Core SDRAM LW");
    check_reg(1, 5'd30, 32'd10, "Per-Core SDRAM LW");
    check_reg(2, 5'd30, 32'd40, "Per-Core SDRAM LW");
    check_reg(3, 5'd30, 32'd30, "Per-Core SDRAM LW");

    for (b = 0; b < 4; b = b + 1) begin
      if (last_chip_seen[b] !== b[31:0] || mem[b][65] !== (32'hA0 + b[31:0])) begin
        $display("FAIL Core %0d multi-chip SDRAM mapping: chip=%0d data=%h", b, last_chip_seen[b],
                 mem[b][65]);
        errors = errors + 1;
      end
    end

    if (errors == 0) $display("datapath_tb: ALL PASS (%0d cycles)", cycles);
    else begin
      $display("datapath_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #20_000_000;
    $display("[FAIL] datapath_tb timeout");
    $fatal(1);
  end
endmodule
`default_nettype wire
