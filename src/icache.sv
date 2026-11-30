// SPDX-License-Identifier: Apache-2.0
/*
 * KianV RISC-V Linux/XV6 SoC
 * RISC-V SoC/ASIC Design
 *
 * Copyright (c) 2025 Hirosh Dabui <hirosh@dabui.de>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

// Direct-mapped instruction cache, 32-bit imem port, line-refill from DRAM.
//
// Contract with the fetch unit (certified ready, skew-1):
//   * cpu_ready_o=1 => cpu_dout_o is the word read from SRAM for cpu*_addr_i
//     driven on the previous cycle, and it stays stable while that address is
//     held. After the driven address changes, ready is low for >=1 cycle.
//   * Every address driven on an active cpu*_addr_i is an implicit read request.
//     A halted port cannot start new misses; already-started fills complete.
//     Flow control otherwise lives on the consumer's bus behavior (hold/rewind).
//   * The SRAM read port is never enabled explicitly: reads happen every
//     cycle, so certification is a property of the read pipeline, checked by
//     comparing the row tag coming out against the tag of the address whose
//     read is in flight (pend*_q). Per-word tags also disambiguate the two
//     TDM ports sharing one 2x-clocked SRAM.
//
// Misses: certification fails on an invalid/mismatching line while fetch's
// address lineage continues ({pend, pend+4}) -> capture the line, stream
// WORDS_PER_LINE beats from DRAM into the SRAM rows, then serve. Fetch
// rewinds its bus to `want` on the ready drop, so the first post-refill SRAM
// read is exactly the word it is waiting for (+1 cycle vs a bypass beat).

`default_nettype none

module icache #(
    parameter integer NUM_SETS   = 64,
    parameter integer LINE_BYTES = 16,
    parameter integer ADDR_WIDTH = 32,

    parameter integer HASH_ON     = 0,
    parameter integer HASH_MODE   = 2,
    parameter integer HASH_XOR_LO = 0,
    parameter integer HASH_XOR_HI = 1,
    parameter integer TDM_DUAL    = 0
) (
    input logic clk,
    input logic clk_2x,
    input logic clk_div_en,
    input logic hold_clk_div_en,
    input logic rst_n,
    input logic rst_n_2x,
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

    // Port 0 (Even core in TDM mode, or sole core when TDM_DUAL=0)
    input  logic                  flush,
    input  logic                  cpu_halted_i,
    input  logic [ADDR_WIDTH-1:0] cpu_addr_i,
    output logic [          31:0] cpu_dout_o,
    output logic                  cpu_ready_o,

    output logic [ADDR_WIDTH-1:0] ram_addr_o,
    input  logic [          31:0] ram_rdata_i,
    output logic                  ram_valid_o,
    input  logic                  ram_ready_i,

    // Port 1 (Odd core in TDM mode; unused when TDM_DUAL=0)
    input  logic                  flush1_i,
    input  logic                  cpu1_halted_i,
    input  logic [ADDR_WIDTH-1:0] cpu1_addr_i,
    output logic [          31:0] cpu1_dout_o,
    output logic                  cpu1_ready_o,

    output logic [ADDR_WIDTH-1:0] ram1_addr_o,
    input  logic [          31:0] ram1_rdata_i,
    output logic                  ram1_valid_o,
    input  logic                  ram1_ready_i
);

  localparam integer WORDS_PER_LINE = LINE_BYTES / 4;
  localparam integer WORD_OFF_BITS = (WORDS_PER_LINE > 1) ? $clog2(WORDS_PER_LINE) : 1;
  localparam integer SRAM_ROWS = NUM_SETS * WORDS_PER_LINE;
  localparam integer OFFSET_BITS = $clog2(LINE_BYTES);
  localparam integer SET_BITS = $clog2(NUM_SETS);
  localparam integer IDX_BITS = $clog2(SRAM_ROWS);
  localparam integer TAG_BITS = ADDR_WIDTH - OFFSET_BITS - SET_BITS;
  localparam logic [ADDR_WIDTH-1:0] WORD_STEP = 'd4;

  logic [ADDR_WIDTH-1:0] sram_addr;
  logic                  sram_clk;
  logic                  sram_we;
  logic [          31:0] sram_wdata;

  localparam integer HASH_WIDTH = (HASH_XOR_HI >= HASH_XOR_LO) ? (HASH_XOR_HI - HASH_XOR_LO + 1) : 0;

  logic _unused_sram_addr;
  assign _unused_sram_addr = &{1'b0, sram_addr[1:0], cpu_addr_i[1:0], cpu1_addr_i[1:0]};

  function automatic [SET_BITS-1:0] fold_tag_to_idx(input logic [TAG_BITS-1:0] t);
    logic [SET_BITS-1:0] f;
    begin
      f = '0;
      for (int i = 0; i < TAG_BITS; i = i + 1) f[i%SET_BITS] = f[i%SET_BITS] ^ t[i];
      fold_tag_to_idx = f;
    end
  endfunction

  function automatic [SET_BITS-1:0] rot1(input logic [SET_BITS-1:0] x);
    begin
      rot1 = {x[0], x[SET_BITS-1:1]};
    end
  endfunction

  function automatic [SET_BITS-1:0] calc_idx(input logic [ADDR_WIDTH-1:OFFSET_BITS] a);
    logic [SET_BITS-1:0] r_idx;
    logic [TAG_BITS-1:0] r_tag;
    logic [SET_BITS-1:0] r_mask;
    logic [SET_BITS-1:0] r_fold;
    begin
      r_idx = a[OFFSET_BITS+SET_BITS-1 : OFFSET_BITS];
      r_tag = a[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS];
      r_mask = ((HASH_ON != 0) && (HASH_MODE == 1) && (HASH_WIDTH > 0)) ?
               SET_BITS'(r_tag[HASH_XOR_HI:HASH_XOR_LO]) : '0;
      r_fold = fold_tag_to_idx(r_tag);
      calc_idx = (HASH_ON == 0) ? r_idx : (HASH_MODE == 2) ?
          (r_idx ^ r_fold ^ rot1(r_fold)) : (HASH_MODE == 1) ? (r_idx ^ r_mask) : r_idx;
    end
  endfunction

  // TDM: ports have separate address spaces, so each owns half the sets. The set-index MSB
  // becomes the port id and the displaced address bit moves into the tag; ram*_addr_o undo it.
  localparam integer PART_BIT = OFFSET_BITS + SET_BITS - 1;
  // Dropped bits are intentional: top addr bit (part_addr) and port id (unpart_addr).
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic [ADDR_WIDTH-1:0] part_addr(input logic [ADDR_WIDTH-1:0] a, input logic id);
    part_addr = {a[ADDR_WIDTH-2:PART_BIT], id, a[PART_BIT-1:0]};
  endfunction
  function automatic [ADDR_WIDTH-1:0] unpart_addr(input logic [ADDR_WIDTH-1:0] a);
    unpart_addr = {1'b0, a[ADDR_WIDTH-1:PART_BIT+1], a[PART_BIT-1:0]};
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  logic [ADDR_WIDTH-1:0] cpu0_addr;
  assign cpu0_addr = (TDM_DUAL == 0) ? cpu_addr_i : part_addr(cpu_addr_i, 1'b0);

  logic [TAG_BITS-1:0] tag;
  logic [IDX_BITS-1:0] idx;
  assign idx = {calc_idx(sram_addr[ADDR_WIDTH-1:OFFSET_BITS]), sram_addr[OFFSET_BITS-1:2]};
  assign tag = sram_addr[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS];

  initial begin
    if ((SRAM_ROWS % 256) != 0)
      $fatal(1, "icache: SRAM_ROWS (%0d) should be a multiple of 256 for SRAM tiling.", SRAM_ROWS);
    if ((LINE_BYTES < 4) || ((LINE_BYTES & (LINE_BYTES - 1)) != 0))
      $fatal(1, "icache: LINE_BYTES (%0d) must be a power of 2 >= 4.", LINE_BYTES);
    if ((HASH_ON != 0) && HASH_MODE == 1) begin
      if (HASH_XOR_HI < HASH_XOR_LO) $fatal(1, "icache: HASH_XOR_HI < HASH_XOR_LO.");
      if (HASH_WIDTH > TAG_BITS) $fatal(1, "icache: XOR slice wider than TAG bits.");
      if (HASH_WIDTH > SET_BITS) $fatal(1, "icache: XOR slice wider than set index width.");
    end
    if ((TDM_DUAL != 0) && (HASH_ON != 0))
      $fatal(1, "icache: HASH_ON scrambles the TDM port-id set bit; not supported with TDM_DUAL.");
  end

  logic [        31:0] cache_rdata;
  logic [TAG_BITS-1:0] cache_tag_out;
  logic                cache_we;
  logic [        31:0] cache_wdata;

  cache_sram_I #(
      .NUM_LINES (SRAM_ROWS),
      .LINE_BYTES(4),
      .ADDR_WIDTH(ADDR_WIDTH),
      .DATA_WIDTH(32)
  ) cache_I (
      .clk  (sram_clk),
      .rst_n(TDM_DUAL == 0 ? rst_n : rst_n_2x),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .idx  (idx),
      .tag  (tag),
      .we   (sram_we),
      .wdata(sram_wdata),
      .rdata(cache_rdata),
      .tag_o(cache_tag_out)
  );

  logic [     NUM_SETS-1:0] valid0;
  logic [   ADDR_WIDTH-1:0] addr_q;  // Refill target word (== fetch's want at miss trigger)
  logic [WORD_OFF_BITS-1:0] fill_cnt;
  logic                     p0_last_beat;

  logic [     SET_BITS-1:0] p0_saved_idx;
  assign p0_saved_idx = calc_idx(addr_q[ADDR_WIDTH-1:OFFSET_BITS]);
  assign p0_last_beat = (fill_cnt == WORD_OFF_BITS'(WORDS_PER_LINE - 1));

  localparam logic S_STREAM = 1'b0, S_MREQ = 1'b1;

  // -------------------------------------------------------------------------
  // Port 0: skew-1 certification pipeline.
  // pend0_q = the address whose SRAM word is on the bus this cycle (the read
  // issued last cycle). ready certifies dout against it; a certification
  // failure while fetch's address lineage continues ({pend, pend+4}) is a miss.
  // -------------------------------------------------------------------------
  logic [ADDR_WIDTH-1:0] pend0_q;
  logic [ADDR_WIDTH-1:0] pend0_p4_q;
  logic                  pend0_rd_q;     // That slot was a CPU read, not a fill write
  logic                  pend0_valid_q;  // Its line was valid at read time
  logic                  flush_q;

  logic                  p0_cert;        // Completed inside the generate (TDM samples at 2x)
  logic                  p0_cont;
  logic                  p0_miss;


  logic                  state, next_state;
  logic                  fill_aborted_q;  // flush-during-refill abort (single-port mode)

  // Flush during an in-flight S_MREQ refill must not let that refill
  // repopulate the cache with pre-flush data (SHARED_FETCH_PLAN.md §2).
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      fill_aborted_q <= 1'b0;
    end else if (flush && (state == S_MREQ)) begin
      fill_aborted_q <= 1'b1;
    end else if ((state != S_MREQ) || (p0_last_beat && ram_ready_i)) begin
      fill_aborted_q <= 1'b0;
    end
  end

  assign p0_cont = (cpu0_addr == pend0_q) || (cpu0_addr == pend0_p4_q);
  // The cache serves the line at the currently driven address; a miss is
  // never triggered for a lineage the consumer has abandoned (an address held
  // is always a request; refilling it early is a useful prefetch).
  // Except during flush: the flush invalidates exactly the line a stale
  // trigger would refill, so starting one there wastes a full DRAM burst and
  // delays the consumer's real (post-redirect) request behind it.
  assign p0_miss = (state == S_STREAM) && !flush && !cpu_halted_i &&
                   p0_cont && pend0_rd_q && !p0_cert;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state         <= S_STREAM;
      addr_q        <= '0;
      fill_cnt      <= '0;
      pend0_q       <= '0;
      pend0_p4_q    <= '0;
      pend0_rd_q    <= 1'b0;
      pend0_valid_q <= 1'b0;
      flush_q       <= 1'b0;
    end else begin
      state <= next_state;
      if (p0_miss) addr_q <= pend0_q;
      if (state != S_MREQ) begin
        fill_cnt <= '0;
      end else if (ram_ready_i) begin
        fill_cnt <= fill_cnt + 1'b1;
      end
      pend0_q       <= cpu0_addr;
      pend0_p4_q    <= cpu0_addr + WORD_STEP;
      pend0_rd_q    <= (state != S_MREQ);
      // Account for a fill completing this very cycle (valid0 writes at the
      // same edge): without this, the first post-refill sample reads the old
      // valid0 and spuriously re-triggers the miss.
      pend0_valid_q <= valid0[calc_idx(cpu0_addr[ADDR_WIDTH-1:OFFSET_BITS])] ||
                       (cache_we && p0_last_beat && !fill_aborted_q && !flush &&
                        (p0_saved_idx == calc_idx(cpu0_addr[ADDR_WIDTH-1:OFFSET_BITS])));
      flush_q       <= flush;
    end
  end

  always_comb begin
    next_state = state;
    if (state == S_MREQ) begin
      if (ram_ready_i && p0_last_beat) next_state = S_STREAM;
    end else if (p0_miss) begin
      next_state = S_MREQ;
    end
  end

  logic [ADDR_WIDTH-1:0] p0_fill_addr;
  assign p0_fill_addr = {addr_q[ADDR_WIDTH-1:OFFSET_BITS], fill_cnt, 2'b00};

  always_comb begin
    ram_valid_o = (state == S_MREQ);
    cache_we    = (state == S_MREQ) && ram_ready_i;
    cache_wdata = ram_rdata_i;
  end

  assign ram_addr_o = (TDM_DUAL == 0) ? p0_fill_addr : unpart_addr(p0_fill_addr);

  logic [ADDR_WIDTH-1:0] p0_sram_addr;
  assign p0_sram_addr = (state == S_MREQ) ? p0_fill_addr : cpu0_addr;

  // Port-0 data: single-port serves straight from the SRAM output; TDM holds
  // the word sampled in port 0's dout phase (the shared output carries port 1's
  // word at the clk sampling edge). p0_dout_q lives in the TDM branch only.

  generate
    if (TDM_DUAL == 0) begin : g_single_port
      // Flush-during-refill race fix (SHARED_FETCH_PLAN.md §2): flush clears
      // valid0 immediately, but the already-running S_MREQ refill is gated by
      // fill_aborted_q (module scope) so its last beat neither sets valid0 nor
      // completes pend0_valid_q with pre-flush data.
      always_ff @(posedge clk) begin
        if (!rst_n || flush) begin
          valid0 <= '0;
        end else if (cache_we && p0_last_beat && !fill_aborted_q) begin
          valid0[p0_saved_idx] <= 1'b1;
        end
      end

      assign sram_clk     = clk;
      assign sram_addr    = p0_sram_addr;
      assign sram_we      = cache_we;
      assign sram_wdata   = cache_wdata;

      assign p0_cert      = pend0_rd_q && pend0_valid_q && !flush_q &&
                            (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);

      assign cpu_ready_o  = (state == S_STREAM) && p0_cert;
      assign cpu_dout_o   = cache_rdata;

      assign cpu1_dout_o  = 32'b0;
      assign cpu1_ready_o = 1'b0;
      assign ram1_addr_o  = '0;
      assign ram1_valid_o = 1'b0;

      logic _unused_tdm;
      assign _unused_tdm = &{1'b0, cpu1_addr_i, flush1_i, cpu1_halted_i,
          clk_2x, clk_div_en, hold_clk_div_en, rst_n_2x,
          ram1_rdata_i, ram1_ready_i, addr_q[OFFSET_BITS-1:0]};
    end else begin : g_tdm_dual
      // Port 0's word appears on the shared SRAM output during the half cycle
      // after its slot (hold_clk_div_en == 0); hold the certification there.
      logic p1_we_q;
      logic p0_cert_c;
      logic [31:0] p0_dout_q;


      assign p0_cert_c = pend0_rd_q && pend0_valid_q && !flush_q &&
                         (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);

      always_ff @(posedge clk_2x) begin
        if (!rst_n_2x) begin
          p0_cert   <= 1'b0;
          p0_dout_q <= 32'b0;
        // Skip sampling when port 0's own write (executed at the half-B edge)
        // corrupts the shared output during this sampling half; the held value
        // (previous slot's certified word) is the right one to keep.
        end else if (!hold_clk_div_en && !cache_we) begin
          p0_cert   <= p0_cert_c;
          p0_dout_q <= cache_rdata;
        end
      end

      // Port 1: full mirror of port 0, with complementary hold phase. Port 1's
      // word appears on the shared output during hold_clk_div_en == 1 halves
      // (the posedge clk edge samples the div=0 half, i.e. port 1's read
      // result); hold cert + data there like port 0 does.
      logic [   ADDR_WIDTH-1:0] cpu1_addr;
      logic [   ADDR_WIDTH-1:0] pend1_q;
      logic [   ADDR_WIDTH-1:0] pend1_p4_q;
      logic                     pend1_rd_q;
      logic                     pend1_valid_q;
      logic                     flush1_q;
      logic [   ADDR_WIDTH-1:0] addr1_q;
      logic [WORD_OFF_BITS-1:0] fill1_cnt;
      logic [WORD_OFF_BITS-1:0] p1_w_off_q;
      logic [             31:0] p1_wdata_q;
      logic                     p1_last_beat;
      logic                     p1_cert;
      logic                     p1_cont;
      logic                     p1_miss;
      logic                     state1, next_state1;
      logic                     cache1_we;

      assign cpu1_addr = part_addr(cpu1_addr_i, 1'b1);

      logic        p1_cert_c;
      logic [31:0] p1_dout_q;

      assign p1_cont  = (cpu1_addr == pend1_q) || (cpu1_addr == pend1_p4_q);
      assign p1_cert_c = pend1_rd_q && pend1_valid_q && !flush1_q &&
                         (cache_tag_out == pend1_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);
      // Miss decision uses the coherent half-edge snapshot: pend1_* are
      // registered at the half-edge that executed this op, and cert_c
      // certifies that same op's result (on the bus during the div=1 half).
      assign p1_miss  = (state1 == S_STREAM) && !flush1_i && !cpu1_halted_i &&
                        p1_cont && pend1_rd_q && !p1_cert_c;
      assign p1_last_beat = (fill1_cnt == WORD_OFF_BITS'(WORDS_PER_LINE - 1));

      logic [     SET_BITS-1:0] p1_saved_idx;
      assign p1_saved_idx = calc_idx(addr1_q[ADDR_WIDTH-1:OFFSET_BITS]);

      logic _unused_addr_low;
      assign _unused_addr_low = &{1'b0, addr_q[OFFSET_BITS-1:0], addr1_q[OFFSET_BITS-1:0]};

      // Each flush clears only its own port's half (set-index MSB = port id); clears win over sets.
      always_ff @(posedge clk) begin
        if (!rst_n) begin
          valid0 <= '0;
        end else begin
          if (cache_we && p0_last_beat) valid0[p0_saved_idx] <= 1'b1;
          if (cache1_we && p1_last_beat) valid0[p1_saved_idx] <= 1'b1;
          if (flush) valid0[NUM_SETS/2-1:0] <= '0;
          if (flush1_i) valid0[NUM_SETS-1:NUM_SETS/2] <= '0;
        end
      end

      always_ff @(posedge clk) begin
        if (!rst_n) begin
          state1         <= S_STREAM;
          addr1_q        <= '0;
          fill1_cnt      <= '0;
          p1_w_off_q     <= '0;
          p1_wdata_q     <= 32'b0;
          p1_we_q        <= 1'b0;
        end else begin
          state1 <= next_state1;
          p1_we_q <= cache1_we;
          if (p1_miss) addr1_q <= pend1_q;
          if (state1 != S_MREQ) begin
            fill1_cnt <= '0;
          end else if (ram1_ready_i) begin
            fill1_cnt <= fill1_cnt + 1'b1;
          end
          if (cache1_we) begin
            p1_wdata_q <= ram1_rdata_i;
            p1_w_off_q <= fill1_cnt;
          end
        end
      end

      // Port 1's slot is the div=0 half of each 1x cycle; its SRAM op executes
      // at the half-edge that ends that half. Registering the request metadata
      // at that same edge keeps {pend1_q, rd, valid, flush} coherent with the
      // op whose result sits on the bus during the following div=1 half — so
      // cert_c, sampled at the next 1x posedge, pairs the row tag with the
      // address actually read. (Registering these at the 1x posedge instead
      // made cert_c compare the next line's row tag against the previous
      // cycle's pend: X leaks at line crossings and hits mis-certify.)
      always_ff @(posedge clk_2x) begin
        if (!rst_n_2x) begin
          pend1_q       <= '0;
          pend1_p4_q    <= '0;
          pend1_rd_q    <= 1'b0;
          pend1_valid_q <= 1'b0;
          flush1_q      <= 1'b0;
        end else if (!hold_clk_div_en) begin
          pend1_q       <= cpu1_addr;
          pend1_p4_q    <= cpu1_addr + WORD_STEP;
          // A write-replay slot occupies the SRAM port: no read that cycle.
          pend1_rd_q    <= (state1 != S_MREQ) && !p1_we_q;
          pend1_valid_q <= valid0[calc_idx(cpu1_addr[ADDR_WIDTH-1:OFFSET_BITS])] ||
                           (cache1_we && p1_last_beat &&
                            (p1_saved_idx == calc_idx(cpu1_addr[ADDR_WIDTH-1:OFFSET_BITS])));
          flush1_q      <= flush1_i;
        end
      end

      // Held port-1 word + cert: latched at the 1x posedge off the shared SRAM
      // output, which carries port 1's word during the div=1 half. Skip when
      // port 1's own write-replay corrupts that output.
      always_ff @(posedge clk_2x) begin
        if (!rst_n_2x) begin
          p1_cert   <= 1'b0;
          p1_dout_q <= 32'b0;
        end else if (hold_clk_div_en && !p1_we_q) begin
          p1_cert   <= p1_cert_c;
          p1_dout_q <= cache_rdata;
        end
      end

      always_comb begin
        next_state1 = state1;
        if (state1 == S_MREQ) begin
          if (ram1_ready_i && p1_last_beat) next_state1 = S_STREAM;
        end else if (p1_miss) begin
          next_state1 = S_MREQ;
        end
      end

      logic [ADDR_WIDTH-1:0] p1_fill_addr;
      logic [ADDR_WIDTH-1:0] p1_sram_addr;
      assign p1_fill_addr = {addr1_q[ADDR_WIDTH-1:OFFSET_BITS], fill1_cnt, 2'b00};
      assign p1_sram_addr = p1_we_q ? {addr1_q[ADDR_WIDTH-1:OFFSET_BITS], p1_w_off_q, 2'b00} : cpu1_addr;

      always_comb begin
        ram1_valid_o  = (state1 == S_MREQ);
        cache1_we     = (state1 == S_MREQ) && ram1_ready_i;
        cpu1_ready_o  = (state1 == S_STREAM) && p1_cert;
      end
      assign cpu1_dout_o = p1_dout_q;
      assign cpu_ready_o = (state == S_STREAM) && p0_cert;
      assign cpu_dout_o  = p0_dout_q;
      assign ram1_addr_o = unpart_addr(p1_fill_addr);

      assign sram_clk   = clk_2x;
      assign sram_addr  = clk_div_en ? p0_sram_addr : p1_sram_addr;
      assign sram_we    = clk_div_en ? cache_we : p1_we_q;
      assign sram_wdata = clk_div_en ? cache_wdata : p1_wdata_q;

      // (cpu_valid_i removed: implicit reads, flow control is the consumer's
      // bus behavior; no accept indication is consumed here.)
    end
  endgenerate

endmodule

`default_nettype wire
