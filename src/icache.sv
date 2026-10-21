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
    input logic rst_n,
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

  logic [  IDX_BITS-1:0] idx_raw;
  logic [  TAG_BITS-1:0] tag;
  assign idx_raw = sram_addr[OFFSET_BITS+IDX_BITS-1 : OFFSET_BITS];
  assign tag     = sram_addr[ADDR_WIDTH-1 : OFFSET_BITS+IDX_BITS];

  logic _unused_sram_addr;
  assign _unused_sram_addr = &{1'b0, sram_addr[OFFSET_BITS-1:0]};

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

  localparam integer HASH_WIDTH = (HASH_XOR_HI >= HASH_XOR_LO) ? (HASH_XOR_HI - HASH_XOR_LO + 1) : 0;
  logic [IDX_BITS-1:0] hash_mask;
  assign hash_mask =
      ((HASH_ON != 0) && (HASH_MODE == 1) && (HASH_WIDTH > 0)) ?
          IDX_BITS'(tag[HASH_XOR_HI:HASH_XOR_LO]) :
          '0;

  logic [IDX_BITS-1:0] tag_fold;
  logic [IDX_BITS-1:0] idx_hash_strong;
  logic [IDX_BITS-1:0] idx_hash_xor;
  logic [IDX_BITS-1:0] idx;

  assign tag_fold = fold_tag_to_idx(tag);
  assign idx_hash_strong = idx_raw ^ tag_fold ^ rot1(tag_fold);
  assign idx_hash_xor = idx_raw ^ hash_mask;

  assign idx =
      (HASH_ON == 0)   ? idx_raw         :
      (HASH_MODE == 2) ? idx_hash_strong :
      (HASH_MODE == 1) ? idx_hash_xor    :
                         idx_raw;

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

  logic [31:0] cache_rdata;
  logic        cache_hit;
  logic        cache_re;
  logic        cache_we;
  logic [31:0] cache_wdata;
  logic [31:0] p0_rdata;
  logic        p0_hit;
  logic        sram_flush;
  logic        flush0_q;

  always_ff @(posedge clk_2x) begin
    if (!rst_n) flush0_q <= 1'b0;
    else flush0_q <= flush;
  end

  cache_sram_I #(
      .NUM_LINES (NUM_SETS),
      .LINE_BYTES(LINE_BYTES),
      .ADDR_WIDTH(ADDR_WIDTH),
      .DATA_WIDTH(32)
  ) cache_I (
      .clk  (sram_clk),
      .rst_n(rst_n),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .flush(sram_flush),
      .idx  (idx),
      .tag  (tag),
      .we   (sram_we),
      .re   (sram_re),
      .wdata(sram_wdata),
      .rdata(cache_rdata),
      .hit  (cache_hit)
  );

  logic [ADDR_WIDTH-1:0] addr_q;
  logic [          31:0] refill_data_q;

  localparam logic [1:0] S_IDLE = 2'd0, S_STREAM = 2'd1, S_MREQ = 2'd2, S_REFILL = 2'd3;

  logic [1:0] state, next_state;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state         <= S_IDLE;
      addr_q        <= '0;
      refill_data_q <= 32'b0;
    end else begin
      state <= next_state;
      if (cache_re) addr_q <= cpu_addr_i;
      if (state == S_MREQ && ram_ready_i) refill_data_q <= ram_rdata_i;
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

  always_comb begin
    cpu_ready_o = 1'b0;
    cpu_dout_o  = (state == S_REFILL) ? refill_data_q : p0_rdata;

    ram_valid_o = 1'b0;
    ram_addr_o  = addr_q;

    cache_re    = 1'b0;
    cache_we    = 1'b0;
    cache_wdata = ram_rdata_i;

    case (state)
      S_IDLE: begin
        if (cpu_valid_i && !flush) begin
          cpu_ready_o = 1'b1;
          cache_re    = 1'b1;
        end
      end
      S_STREAM: begin
        if (!flush && p0_hit) begin
          cpu_ready_o = 1'b1;
          cache_re    = cpu_valid_i;
        end
      end
      S_MREQ: begin
        ram_valid_o = 1'b1;
        if (ram_ready_i) begin
          cache_we = 1'b1;
        end
      end
      S_REFILL: begin
        cpu_ready_o = 1'b1;
        cache_re    = cpu_valid_i && !flush;
      end
      default: ;
    endcase
  end

  logic [ADDR_WIDTH-1:0] p0_sram_addr;
  assign p0_sram_addr = cache_we ? addr_q : cpu_addr_i;

  generate
    if (TDM_DUAL == 0) begin : g_single_port
      assign sram_clk     = clk;
      assign sram_flush   = flush0_q;
      assign sram_addr    = p0_sram_addr;
      assign sram_re      = cache_re;
      assign sram_we      = cache_we;
      assign sram_wdata   = cache_wdata;
      assign p0_hit       = cache_hit && !flush0_q;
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
        flush1_i,
        cpu1_addr_i,
        cpu1_valid_i,
        ram1_rdata_i,
        ram1_ready_i
      };
    end else begin : g_tdm_dual
      logic        p0_hit_hold;
      logic [31:0] p0_rdata_hold;
      logic        flush1_q;

      always_ff @(posedge clk_2x) begin
        if (!rst_n) flush1_q <= 1'b0;
        else flush1_q <= flush1_i;
      end

      assign sram_flush = flush0_q | flush1_q;

      always_ff @(posedge clk_2x) begin
        if (!rst_n || sram_flush) begin
          p0_hit_hold   <= 1'b0;
          p0_rdata_hold <= 32'b0;
        end else if (!clk_div_en) begin
          p0_hit_hold   <= cache_hit;
          p0_rdata_hold <= cache_rdata;
        end
      end

      assign p0_hit   = p0_hit_hold && !sram_flush;
      assign p0_rdata = p0_rdata_hold;

      logic [ADDR_WIDTH-1:0] addr1_q;
      logic [          31:0] refill1_data_q;
      logic [1:0] state1, next_state1;
      logic        cache1_re;
      logic        cache1_we;
      logic        p1_re_q;
      logic        p1_we_q;
      logic        p1_hit;
      logic [31:0] p1_rdata;

      assign p1_hit   = cache_hit && !sram_flush;
      assign p1_rdata = cache_rdata;

      always_ff @(posedge clk) begin
        if (!rst_n) begin
          state1         <= S_IDLE;
          addr1_q        <= '0;
          refill1_data_q <= 32'b0;
          p1_re_q        <= 1'b0;
          p1_we_q        <= 1'b0;
        end else begin
          state1  <= next_state1;
          p1_re_q <= cache1_re;
          p1_we_q <= cache1_we;
          if (cache1_re) addr1_q <= cpu1_addr_i;
          if (state1 == S_MREQ && ram1_ready_i) refill1_data_q <= ram1_rdata_i;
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
        cpu1_ready_o = 1'b0;
        cpu1_dout_o  = (state1 == S_REFILL) ? refill1_data_q : p1_rdata;

        ram1_valid_o = 1'b0;
        ram1_addr_o  = addr1_q;

        cache1_re    = 1'b0;
        cache1_we    = 1'b0;

        case (state1)
          S_IDLE: begin
            if (cpu1_valid_i && !flush1_i) begin
              cpu1_ready_o = 1'b1;
              cache1_re    = 1'b1;
            end
          end
          S_STREAM: begin
            if (!flush1_i && p1_hit) begin
              cpu1_ready_o = 1'b1;
              cache1_re    = cpu1_valid_i;
            end
          end
          S_MREQ: begin
            ram1_valid_o = 1'b1;
            if (ram1_ready_i) begin
              cache1_we = 1'b1;
            end
          end
          S_REFILL: begin
            cpu1_ready_o = 1'b1;
            cache1_re    = cpu1_valid_i && !flush1_i;
          end
          default: ;
        endcase
      end

      assign sram_clk   = clk_2x;
      assign sram_addr  = clk_div_en ? p0_sram_addr : addr1_q;
      assign sram_re    = clk_div_en ? cache_re : p1_re_q;
      assign sram_we    = clk_div_en ? cache_we : p1_we_q;
      assign sram_wdata = clk_div_en ? cache_wdata : refill1_data_q;
    end
  endgenerate

endmodule
`default_nettype wire

