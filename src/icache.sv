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

`default_nettype none

module icache #(
    parameter integer NUM_SETS   = 256,
    parameter integer LINE_BYTES = 4,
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
    input logic flush,

    // Port 0 (Even core in TDM mode, or sole core when TDM_DUAL=0)
    input  logic [ADDR_WIDTH-1:0] cpu_addr_i,
    input  logic                  cpu_valid_i,
    output logic [          31:0] cpu_dout_o,
    output logic                  cpu_ready_o,

    output logic [ADDR_WIDTH-1:0] ram_addr_o,
    input  logic [          31:0] ram_rdata_i,
    output logic                  ram_valid_o,
    input  logic                  ram_ready_i,

    // Port 1 (Odd core in TDM mode; unused when TDM_DUAL=0)
    input  logic                  flush1_i,
    input  logic [ADDR_WIDTH-1:0] cpu1_addr_i,
    input  logic                  cpu1_valid_i,
    output logic [          31:0] cpu1_dout_o,
    output logic                  cpu1_ready_o,

    output logic [ADDR_WIDTH-1:0] ram1_addr_o,
    input  logic [          31:0] ram1_rdata_i,
    output logic                  ram1_valid_o,
    input  logic                  ram1_ready_i
);

  localparam integer OFFSET_BITS = $clog2(LINE_BYTES);
  localparam integer IDX_BITS = $clog2(NUM_SETS);
  localparam integer TAG_BITS = ADDR_WIDTH - OFFSET_BITS - IDX_BITS;

  logic [ADDR_WIDTH-1:0] sram_addr;
  logic                  sram_clk;
  logic                  sram_re;
  logic                  sram_we;
  logic [          31:0] sram_wdata;

  logic [  TAG_BITS-1:0] tag;

  localparam integer HASH_WIDTH = (HASH_XOR_HI >= HASH_XOR_LO) ? (HASH_XOR_HI - HASH_XOR_LO + 1) : 0;

  logic _unused_sram_addr;
  assign _unused_sram_addr = &{1'b0, sram_addr[OFFSET_BITS-1:0], cpu_addr_i[OFFSET_BITS-1:0], cpu1_addr_i[OFFSET_BITS-1:0]};

  function automatic [IDX_BITS-1:0] fold_tag_to_idx(input logic [TAG_BITS-1:0] t);
    logic [IDX_BITS-1:0] f;
    begin
      f = '0;
      for (int i = 0; i < TAG_BITS; i = i + 1) f[i%IDX_BITS] = f[i%IDX_BITS] ^ t[i];
      fold_tag_to_idx = f;
    end
  endfunction

  function automatic [IDX_BITS-1:0] rot1(input logic [IDX_BITS-1:0] x);
    begin
      rot1 = {x[0], x[IDX_BITS-1:1]};
    end
  endfunction

  function automatic [IDX_BITS-1:0] calc_idx(input logic [ADDR_WIDTH-1:OFFSET_BITS] a);
    logic [IDX_BITS-1:0] r_idx;
    logic [TAG_BITS-1:0] r_tag;
    logic [IDX_BITS-1:0] r_mask;
    logic [IDX_BITS-1:0] r_fold;
    begin
      r_idx = a[OFFSET_BITS+IDX_BITS-1 : OFFSET_BITS];
      r_tag = a[ADDR_WIDTH-1 : OFFSET_BITS+IDX_BITS];
      r_mask = ((HASH_ON != 0) && (HASH_MODE == 1) && (HASH_WIDTH > 0)) ?
               IDX_BITS'(r_tag[HASH_XOR_HI:HASH_XOR_LO]) : '0;
      r_fold = fold_tag_to_idx(r_tag);
      calc_idx = (HASH_ON == 0) ? r_idx : (HASH_MODE == 2) ?
          (r_idx ^ r_fold ^ rot1(r_fold)) : (HASH_MODE == 1) ? (r_idx ^ r_mask) : r_idx;
    end
  endfunction

  logic [IDX_BITS-1:0] idx;
  assign idx = calc_idx(sram_addr[ADDR_WIDTH-1:OFFSET_BITS]);
  assign tag = sram_addr[ADDR_WIDTH-1 : OFFSET_BITS+IDX_BITS];

  initial begin
    if ((NUM_SETS % 256) != 0)
      $fatal(1, "icache: NUM_SETS (%0d) should be a multiple of 256 for SRAM tiling.", NUM_SETS);
    if ((LINE_BYTES * 8) != 32)
      $fatal(1, "icache: LINE_BYTES*8 (%0d) must equal DATA_WIDTH=32.", LINE_BYTES * 8);
    if ((HASH_ON != 0) && HASH_MODE == 1) begin
      if (HASH_XOR_HI < HASH_XOR_LO) $fatal(1, "icache: HASH_XOR_HI < HASH_XOR_LO.");
      if (HASH_WIDTH > TAG_BITS) $fatal(1, "icache: XOR slice wider than TAG bits.");
      if (HASH_WIDTH > IDX_BITS) $fatal(1, "icache: XOR slice wider than index width.");
    end
  end

  logic [        31:0] cache_rdata;
  logic [TAG_BITS-1:0] cache_tag_out;
  logic                cache_hit_unused;
  logic                cache_re;
  logic                cache_we;
  logic [        31:0] cache_wdata;
  logic [        31:0] p0_rdata;
  logic                p0_hit;

  cache_sram_I #(
      .NUM_LINES (NUM_SETS),
      .LINE_BYTES(LINE_BYTES),
      .ADDR_WIDTH(ADDR_WIDTH),
      .DATA_WIDTH(32)
  ) cache_I (
      .clk  (sram_clk),
      .rst_n(TDM_DUAL == 0 ? rst_n : rst_n_2x),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .flush(1'b0),
      .idx  (idx),
      .tag  (tag),
      .we   (sram_we),
      .re   (sram_re),
      .wdata(sram_wdata),
      .rdata(cache_rdata),
      .tag_o(cache_tag_out),
      .hit  (cache_hit_unused)
  );

  logic [  NUM_SETS-1:0] valid0;
  logic [ADDR_WIDTH-1:0] addr_q;
  logic [          31:0] refill_data_q;
  logic                  p0_valid_q;

  logic [  IDX_BITS-1:0] p0_req_idx;
  logic [  IDX_BITS-1:0] p0_saved_idx;
  logic [  TAG_BITS-1:0] p0_saved_tag;
  assign p0_req_idx   = calc_idx(cpu_addr_i[ADDR_WIDTH-1:OFFSET_BITS]);
  assign p0_saved_idx = calc_idx(addr_q[ADDR_WIDTH-1:OFFSET_BITS]);
  assign p0_saved_tag = addr_q[ADDR_WIDTH-1 : OFFSET_BITS+IDX_BITS];

  localparam logic [1:0] S_IDLE = 2'd0, S_STREAM = 2'd1, S_MREQ = 2'd2, S_REFILL = 2'd3;

  logic [1:0] state, next_state;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state         <= S_IDLE;
      addr_q        <= '0;
      refill_data_q <= 32'b0;
      p0_valid_q    <= 1'b0;
    end else begin
      state <= next_state;
      if (cache_re) addr_q <= cpu_addr_i;
      if (state == S_MREQ && ram_ready_i) refill_data_q <= ram_rdata_i;
      if (flush || (TDM_DUAL != 0 && flush1_i)) begin
        p0_valid_q <= 1'b0;
      end else if (cache_re) begin
        p0_valid_q <= valid0[p0_req_idx] || (cache_we && (p0_saved_idx == p0_req_idx));
      end
    end
  end

  always_comb begin
    next_state = state;
    case (state)
      S_IDLE: if (cpu_valid_i && !flush) next_state = S_STREAM;
      S_STREAM:
      if (flush) next_state = S_IDLE;
      else if (p0_hit) next_state = cpu_valid_i ? S_STREAM : S_IDLE;
      else next_state = S_MREQ;
      S_MREQ: next_state = ram_ready_i ? S_REFILL : S_MREQ;
      S_REFILL: next_state = (cpu_valid_i && !flush) ? S_STREAM : S_IDLE;
      default: next_state = S_IDLE;
    endcase
  end

  (* keep *)logic p0_stream_qual;
  (* keep *)logic p0_base_ready;
  (* keep *)logic p0_base_re;
  (* keep *)logic p0_stream_re_qual;
  (* keep *)logic p0_tag_match;

  assign p0_stream_qual    = (state == S_STREAM) && !flush && (TDM_DUAL == 0 || !flush1_i) && p0_valid_q;
  assign p0_base_ready = ((state == S_IDLE) && cpu_valid_i && !flush) || (state == S_REFILL);
  assign p0_base_re = (((state == S_IDLE) || (state == S_REFILL)) && cpu_valid_i && !flush);
  assign p0_stream_re_qual = p0_stream_qual && cpu_valid_i;

  always_comb begin
    cpu_ready_o = p0_base_ready || (p0_stream_qual && p0_tag_match);
    cpu_dout_o  = (state == S_REFILL) ? refill_data_q : p0_rdata;

    ram_valid_o = (state == S_MREQ);
    ram_addr_o  = addr_q;

    cache_re    = p0_base_re || (p0_stream_re_qual && p0_tag_match);
    cache_we    = (state == S_MREQ) && ram_ready_i;
    cache_wdata = ram_rdata_i;
  end

  logic [ADDR_WIDTH-1:0] p0_sram_addr;
  assign p0_sram_addr = (state == S_MREQ) ? addr_q : (cpu_valid_i ? cpu_addr_i : addr_q);

  generate
    if (TDM_DUAL == 0) begin : g_single_port
      always_ff @(posedge clk) begin
        if (!rst_n || flush) begin
          valid0 <= '0;
        end else if (cache_we) begin
          valid0[p0_saved_idx] <= 1'b1;
        end
      end

      assign sram_clk     = clk;
      assign sram_addr    = p0_sram_addr;
      assign sram_re      = cache_re;
      assign sram_we      = cache_we;
      assign sram_wdata   = cache_wdata;
      assign p0_tag_match = (cache_tag_out == p0_saved_tag);
      assign p0_hit       = p0_valid_q && p0_tag_match && !flush;
      assign p0_rdata     = cache_rdata;

      assign cpu1_dout_o  = 32'b0;
      assign cpu1_ready_o = 1'b0;
      assign ram1_addr_o  = '0;
      assign ram1_valid_o = 1'b0;

      logic _unused_tdm;
      assign _unused_tdm = &{
        1'b0,
        clk_2x,
        clk_div_en,
        hold_clk_div_en,
        rst_n_2x,
        flush1_i,
        cpu1_addr_i,
        cpu1_valid_i,
        ram1_rdata_i,
        ram1_ready_i,
        cache_hit_unused,
        addr_q[OFFSET_BITS-1:0]
      };
    end else begin : g_tdm_dual
      logic        p0_hit_hold;
      logic [31:0] p0_rdata_hold;

      always_ff @(posedge clk_2x) begin
        if (!rst_n_2x) begin
          p0_hit_hold   <= 1'b0;
          p0_rdata_hold <= 32'b0;
        end else if (!hold_clk_div_en) begin
          p0_hit_hold   <= (cache_tag_out == p0_saved_tag);
          p0_rdata_hold <= cache_rdata;
        end
      end

      assign p0_tag_match = p0_hit_hold;
      assign p0_hit       = p0_valid_q && p0_hit_hold && !flush && !flush1_i;
      assign p0_rdata     = p0_rdata_hold;

      logic [ADDR_WIDTH-1:0] addr1_q;
      logic [          31:0] refill1_data_q;
      logic [1:0] state1, next_state1;
      logic                cache1_re;
      logic                cache1_we;
      logic                p1_re_q;
      logic                p1_we_q;
      logic                p1_valid_q;
      logic                p1_hit;
      logic [        31:0] p1_rdata;

      logic [IDX_BITS-1:0] p1_req_idx;
      logic [IDX_BITS-1:0] p1_saved_idx;
      logic [TAG_BITS-1:0] p1_saved_tag;
      assign p1_req_idx   = calc_idx(cpu1_addr_i[ADDR_WIDTH-1:OFFSET_BITS]);
      assign p1_saved_idx = calc_idx(addr1_q[ADDR_WIDTH-1:OFFSET_BITS]);
      assign p1_saved_tag = addr1_q[ADDR_WIDTH-1 : OFFSET_BITS+IDX_BITS];

      logic _unused_addr_low;
      assign _unused_addr_low = &{1'b0, addr_q[OFFSET_BITS-1:0], addr1_q[OFFSET_BITS-1:0]};

      always_ff @(posedge clk) begin
        if (!rst_n || flush || flush1_i) begin
          valid0 <= '0;
        end else begin
          if (cache_we) valid0[p0_saved_idx] <= 1'b1;
          if (cache1_we) valid0[p1_saved_idx] <= 1'b1;
        end
      end

      (* keep *)logic p1_stream_qual;
      (* keep *)logic p1_base_ready;
      (* keep *)logic p1_base_re;
      (* keep *)logic p1_stream_re_qual;
      (* keep *)logic p1_tag_match;

      assign p1_stream_qual = (state1 == S_STREAM) && !flush && !flush1_i && p1_valid_q;
      assign p1_base_ready     = ((state1 == S_IDLE) && cpu1_valid_i && !flush1_i) || (state1 == S_REFILL);
      assign p1_base_re        = (((state1 == S_IDLE) || (state1 == S_REFILL)) && cpu1_valid_i && !flush1_i);
      assign p1_stream_re_qual = p1_stream_qual && cpu1_valid_i;
      assign p1_tag_match = (cache_tag_out == p1_saved_tag);
      assign p1_hit = p1_valid_q && p1_tag_match;
      assign p1_rdata = cache_rdata;

      always_ff @(posedge clk) begin
        if (!rst_n) begin
          state1         <= S_IDLE;
          addr1_q        <= '0;
          refill1_data_q <= 32'b0;
          p1_re_q        <= 1'b0;
          p1_we_q        <= 1'b0;
          p1_valid_q     <= 1'b0;
        end else begin
          state1  <= next_state1;
          p1_re_q <= cache1_re;
          p1_we_q <= cache1_we;
          if (cache1_re) addr1_q <= cpu1_addr_i;
          if (state1 == S_MREQ && ram1_ready_i) refill1_data_q <= ram1_rdata_i;
          if (flush || flush1_i) begin
            p1_valid_q <= 1'b0;
          end else if (cache1_re) begin
            p1_valid_q <= valid0[p1_req_idx] || (cache1_we && (p1_saved_idx == p1_req_idx));
          end
        end
      end

      always_comb begin
        next_state1 = state1;
        case (state1)
          S_IDLE: if (cpu1_valid_i && !flush1_i) next_state1 = S_STREAM;
          S_STREAM:
          if (flush1_i) next_state1 = S_IDLE;
          else if (p1_hit) next_state1 = cpu1_valid_i ? S_STREAM : S_IDLE;
          else next_state1 = S_MREQ;
          S_MREQ: next_state1 = ram1_ready_i ? S_REFILL : S_MREQ;
          S_REFILL: next_state1 = (cpu1_valid_i && !flush1_i) ? S_STREAM : S_IDLE;
          default: next_state1 = S_IDLE;
        endcase
      end

      always_comb begin
        cpu1_ready_o = p1_base_ready || (p1_stream_qual && p1_tag_match);
        cpu1_dout_o  = (state1 == S_REFILL) ? refill1_data_q : p1_rdata;

        ram1_valid_o = (state1 == S_MREQ);
        ram1_addr_o  = addr1_q;

        cache1_re    = p1_base_re || (p1_stream_re_qual && p1_tag_match);
        cache1_we    = (state1 == S_MREQ) && ram1_ready_i;
      end

      assign sram_clk   = clk_2x;
      assign sram_addr  = clk_div_en ? p0_sram_addr : addr1_q;
      assign sram_re    = 1'b1;
      assign sram_we    = clk_div_en ? cache_we : p1_we_q;
      assign sram_wdata = clk_div_en ? cache_wdata : refill1_data_q;

      logic _unused_tdm_dual;
      assign _unused_tdm_dual = &{1'b0, p1_re_q, cache_hit_unused};
    end
  endgenerate

endmodule
`default_nettype wire

