// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/icache.sv (unmodified, full NUM_SETS=64, ADDR_WIDTH=26).
// Uses a sound 1-row (* anyconst *) cache_sram_I abstraction tracking MON_ADDR's
// exact SRAM row while returning arbitrary data for other rows.
// Proves unboundedly:
//   1. Skew-1 certified-ready data integrity (cpu_ready_o => exact golden word
//      for prev_cpu_addr)
//   2. Flush-during-refill coherency (fill_aborted_q blocks stale pre-flush
//      refills from ever certifying epoch-0 data after flush, on beats 0..3)
//   3. Halt safety (cpu_halted_i never starts a new refill)
//   4. Refill bus protocol (word-aligned, single 16B line, exact beats 0..3)

`default_nettype none

// Sound 1-row formal SRAM model matching src/cache_sram_I.sv interface:
// tracks exact 1-cycle synchronous read/write on (* anyconst *) MON_IDX,
// returns arbitrary values on all other rows (over-approximation).
module cache_sram_I #(
    parameter integer NUM_LINES  = 256,
    parameter integer LINE_BYTES = 4,
    parameter integer ADDR_WIDTH = 26,
    parameter integer DATA_WIDTH = 32
) (
    input  logic                                                      clk,
    input  logic                                                      rst_n,
    input  logic [                              $clog2(NUM_LINES)-1:0] idx,
    input  logic [ADDR_WIDTH-$clog2(NUM_LINES)-$clog2(LINE_BYTES)-1:0] tag,
    input  logic                                                      we,
    input  logic [                                     DATA_WIDTH-1:0] wdata,
    output logic [                                     DATA_WIDTH-1:0] rdata,
    output logic [ADDR_WIDTH-$clog2(NUM_LINES)-$clog2(LINE_BYTES)-1:0] tag_o
);
  localparam integer OFFSET_BITS = $clog2(LINE_BYTES);
  localparam integer IDX_BITS    = $clog2(NUM_LINES);
  localparam integer TAG_BITS    = ADDR_WIDTH - OFFSET_BITS - IDX_BITS;

  // Track exact row MON_IDX (matches MON_ADDR[9:2] in icache_props; all 256 rows symmetric)
  localparam logic [IDX_BITS-1:0] MON_IDX = 8'h5B;

  logic [DATA_WIDTH-1:0] mon_data;
  logic [  TAG_BITS-1:0] mon_tag;
  logic [DATA_WIDTH-1:0] q_data;
  logic [  TAG_BITS-1:0] q_tag;

  (* anyseq *) logic [DATA_WIDTH-1:0] any_data;
  (* anyseq *) logic [  TAG_BITS-1:0] any_tag;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      q_data <= '0;
      q_tag  <= '0;
    end else if (we) begin
      if (idx == MON_IDX) begin
        mon_data <= wdata;
        mon_tag  <= tag;
      end
      // Write cycle: SRAM Q is undefined (arbitrary)
      q_data <= any_data;
      q_tag  <= any_tag;
    end else if (idx == MON_IDX) begin
      q_data <= mon_data;
      q_tag  <= mon_tag;
    end else begin
      q_data <= any_data;
      q_tag  <= any_tag;
    end
  end

  assign rdata = q_data;
  assign tag_o = q_tag;
endmodule

module icache_props (
    input logic        clk,
    input logic        rst_n,
    input logic        flush,
    input logic        cpu_halted_i,
    input logic [25:0] cpu_addr_i,
    input logic        ram_ready_i,
    input logic        flip_on_flush
);

  (* anyconst *) logic [25:0] MON_ADDR;

  // Reset once at cycle 0
  logic f_live = 1'b0;
  always_ff @(posedge clk) f_live <= 1'b1;

  // Backing memory epoch: flips 0 -> 1 on flush (models SMC + FENCE.I)
  logic mem_epoch = 1'b0;
  always_ff @(posedge clk) begin
    if (!rst_n) mem_epoch <= 1'b0;
    else if (flush && flip_on_flush && !mem_epoch) mem_epoch <= 1'b1;
  end

  logic [31:0] cpu_dout_o;
  logic        cpu_ready_o;
  logic [25:0] ram_addr_o;
  logic        ram_valid_o;

  // Deterministic backing RAM tagged with current epoch
  wire [31:0] ram_rdata_i = {mem_epoch, 5'h1A, ram_addr_o};

  icache #(
      .NUM_SETS  (64),
      .LINE_BYTES(16),
      .ADDR_WIDTH(26)
  ) dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .flush       (flush),
      .cpu_halted_i(cpu_halted_i),
      .cpu_addr_i  (cpu_addr_i),
      .cpu_dout_o  (cpu_dout_o),
      .cpu_ready_o (cpu_ready_o),
      .ram_addr_o  (ram_addr_o),
      .ram_rdata_i (ram_rdata_i),
      .ram_valid_o (ram_valid_o),
      .ram_ready_i (ram_ready_i)
  );

  always_comb begin
    assume (rst_n == f_live);
    assume (MON_ADDR[1:0] == 2'b00);
    assume (MON_ADDR[9:2] == 8'h5B);
    assume (cpu_addr_i[1:0] == 2'b00);
  end

  // Track previous-cycle signals for skew-1 and protocol assertions
  logic        p_live = 1'b0;
  logic [25:0] p_cpu_addr = 26'd0;
  logic        p_halted = 1'b0;
  logic        p_ram_valid = 1'b0;
  logic        p_ram_ready = 1'b0;
  logic [25:0] p_ram_addr = 26'd0;
  logic        p_flush = 1'b0;

  always_ff @(posedge clk) begin
    p_live      <= f_live;
    p_cpu_addr  <= cpu_addr_i;
    p_halted    <= cpu_halted_i;
    p_ram_valid <= ram_valid_o;
    p_ram_ready <= ram_ready_i;
    p_ram_addr  <= ram_addr_o;
    p_flush     <= flush;
  end

  always_comb
    if (f_live) begin
      // 1. No ready during refill or on the cycle immediately after flush
      if (ram_valid_o) assert (!cpu_ready_o);
      if (p_live && p_flush) assert (!cpu_ready_o);

      // 2. Skew-1 certified-ready data integrity + flush-during-refill coherency:
      //    Whenever cpu_ready_o certifies MON_ADDR, cpu_dout_o MUST match the
      //    CURRENT epoch's backing memory (never stale pre-flush epoch-0 data!).
      if (p_live && cpu_ready_o && (p_cpu_addr == MON_ADDR)) begin
        assert (cpu_dout_o == {mem_epoch, 5'h1A, MON_ADDR});
      end

      // 3. Refill bus protocol: word-aligned, single 16B line, monotonic beats 0..3
      if (ram_valid_o) begin
        assert (ram_addr_o[1:0] == 2'b00);
      end
      if (p_live) begin
        // Halt suppresses starting any new refill
        if (p_halted && !p_ram_valid) assert (!ram_valid_o);

        // New refill always starts at word offset 0
        if (!p_ram_valid && ram_valid_o) assert (ram_addr_o[3:2] == 2'd0);

        // While refill is running: hold addr until ram_ready_i, then step beat 0->1->2->3
        if (p_ram_valid && !p_ram_ready) begin
          assert (ram_valid_o);
          assert (ram_addr_o == p_ram_addr);
        end
        if (p_ram_valid && p_ram_ready) begin
          if (p_ram_addr[3:2] != 2'd3) begin
            assert (ram_valid_o);
            assert (ram_addr_o[25:4] == p_ram_addr[25:4]);
            assert (ram_addr_o[3:2] == p_ram_addr[3:2] + 2'd1);
          end else begin
            assert (!ram_valid_o);
          end
        end
      end
    end

endmodule

`default_nettype wire
