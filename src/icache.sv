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
//   * cpu_ready_o=1 => cpu_dout_o is the word read from SRAM for cpu_addr_i
//     driven on the previous cycle, and it stays stable while that address is
//     held. After the driven address changes, ready is low for >=1 cycle.
//   * Every address driven on an active cpu_addr_i is an implicit read request.
//     A halted port cannot start new misses; already-started fills complete.
//     Flow control otherwise lives on the consumer's bus behavior (hold/rewind).
//   * The SRAM read port is never enabled explicitly: reads happen every
//     cycle, so certification is a property of the read pipeline, checked by
//     comparing the row tag coming out against the tag of the address whose
//     read is in flight (pend0_q).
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
    parameter integer ADDR_WIDTH = 32
) (
    input logic clk,
    input logic rst_n,
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

    input  logic                  flush,
    input  logic                  cpu_halted_i,
    input  logic [ADDR_WIDTH-1:0] cpu_addr_i,
    output logic [          31:0] cpu_dout_o,
    output logic                  cpu_ready_o,

    output logic [ADDR_WIDTH-1:0] ram_addr_o,
    input  logic [          31:0] ram_rdata_i,
    output logic                  ram_valid_o,
    input  logic                  ram_ready_i
);

  localparam integer WORDS_PER_LINE = LINE_BYTES / 4;
  localparam integer WORD_OFF_BITS = (WORDS_PER_LINE > 1) ? $clog2(WORDS_PER_LINE) : 1;
  localparam integer SRAM_ROWS = NUM_SETS * WORDS_PER_LINE;
  localparam integer OFFSET_BITS = $clog2(LINE_BYTES);
  localparam integer SET_BITS = $clog2(NUM_SETS);
  localparam integer IDX_BITS = $clog2(SRAM_ROWS);
  localparam integer TAG_BITS = ADDR_WIDTH - OFFSET_BITS - SET_BITS;
  localparam logic [ADDR_WIDTH-1:0] WORD_STEP = 'd4;
  localparam logic S_STREAM = 1'b0, S_MREQ = 1'b1;

  initial begin
    if ((SRAM_ROWS % 256) != 0)
      $fatal(1, "icache: SRAM_ROWS (%0d) should be a multiple of 256 for SRAM tiling.", SRAM_ROWS);
    if ((LINE_BYTES < 4) || ((LINE_BYTES & (LINE_BYTES - 1)) != 0))
      $fatal(1, "icache: LINE_BYTES (%0d) must be a power of 2 >= 4.", LINE_BYTES);
  end

  logic [ADDR_WIDTH-1:0] sram_addr;
  logic [  TAG_BITS-1:0] tag;
  logic [  IDX_BITS-1:0] idx;
  logic [          31:0] cache_rdata;
  logic [  TAG_BITS-1:0] cache_tag_out;
  logic                  cache_we;
  logic [          31:0] cache_wdata;

  assign idx = sram_addr[OFFSET_BITS+SET_BITS-1 : 2];
  assign tag = sram_addr[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS];

  cache_sram_I #(
      .NUM_LINES (SRAM_ROWS),
      .LINE_BYTES(4),
      .ADDR_WIDTH(ADDR_WIDTH),
      .DATA_WIDTH(32)
  ) cache_I (
      .clk  (clk),
      .rst_n(rst_n),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .idx  (idx),
      .tag  (tag),
      .we   (cache_we),
      .wdata(cache_wdata),
      .rdata(cache_rdata),
      .tag_o(cache_tag_out)
  );

  logic [     NUM_SETS-1:0] valid0;
  logic [   ADDR_WIDTH-1:0] addr_q;  // Refill target word (== fetch's want at miss trigger)
  logic [WORD_OFF_BITS-1:0] fill_cnt;
  logic                     p0_last_beat;
  logic [     SET_BITS-1:0] p0_saved_idx;
  logic [     SET_BITS-1:0] cpu_set_idx;

  assign p0_saved_idx = addr_q[OFFSET_BITS+SET_BITS-1 : OFFSET_BITS];
  assign cpu_set_idx  = cpu_addr_i[OFFSET_BITS+SET_BITS-1 : OFFSET_BITS];
  assign p0_last_beat = (fill_cnt == WORD_OFF_BITS'(WORDS_PER_LINE - 1));

  // Skew-1 certification pipeline:
  // pend0_q = the address whose SRAM word is on the bus this cycle (the read
  // issued last cycle). ready certifies dout against it; a certification
  // failure while fetch's address lineage continues ({pend, pend+4}) is a miss.
  logic [ADDR_WIDTH-1:0] pend0_q;
  logic [ADDR_WIDTH-1:0] pend0_p4_q;
  logic                  pend0_rd_q;     // That slot was a CPU read, not a fill write
  logic                  pend0_valid_q;  // Its line was valid at read time
  logic                  flush_q;
  logic                  state, next_state;
  logic                  fill_aborted_q;  // flush-during-refill abort

  logic                  p0_cert;
  logic                  p0_cont;
  logic                  p0_miss;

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

  assign p0_cert = pend0_rd_q && pend0_valid_q && !flush_q &&
                   (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);
  assign p0_cont = (cpu_addr_i == pend0_q) || (cpu_addr_i == pend0_p4_q);
  assign p0_miss = (state == S_STREAM) && !flush && !cpu_halted_i &&
                   p0_cont && pend0_rd_q && !p0_cert;

  always_ff @(posedge clk) begin
    if (!rst_n || flush) begin
      valid0 <= '0;
    end else if (cache_we && p0_last_beat && !fill_aborted_q) begin
      valid0[p0_saved_idx] <= 1'b1;
    end
  end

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
      pend0_q       <= cpu_addr_i;
      pend0_p4_q    <= cpu_addr_i + WORD_STEP;
      pend0_rd_q    <= (state != S_MREQ);
      // Account for a fill completing this very cycle (valid0 writes at the
      // same edge): without this, the first post-refill sample reads the old
      // valid0 and spuriously re-triggers the miss.
      pend0_valid_q <= valid0[cpu_set_idx] ||
                       (cache_we && p0_last_beat && !fill_aborted_q && !flush &&
                        (p0_saved_idx == cpu_set_idx));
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
  assign ram_addr_o   = p0_fill_addr;
  assign ram_valid_o  = (state == S_MREQ);
  assign cache_we     = (state == S_MREQ) && ram_ready_i;
  assign cache_wdata  = ram_rdata_i;
  assign sram_addr    = (state == S_MREQ) ? p0_fill_addr : cpu_addr_i;

  assign cpu_ready_o  = (state == S_STREAM) && p0_cert;
  assign cpu_dout_o   = cache_rdata;

  logic _unused_ok;
  assign _unused_ok = &{1'b0, sram_addr[1:0], cpu_addr_i[1:0], addr_q[OFFSET_BITS-1:0]};

endmodule

`default_nettype wire
