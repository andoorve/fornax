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

module cache_sram_I #(
    parameter integer NUM_LINES  = 256,
    parameter integer LINE_BYTES = 4,
    parameter integer ADDR_WIDTH = 32,
    parameter integer DATA_WIDTH = 32
) (
    input logic clk,
    input logic rst_n,
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

    input logic [                              $clog2(NUM_LINES)-1:0] idx,
    input logic [ADDR_WIDTH-$clog2(NUM_LINES)-$clog2(LINE_BYTES)-1:0] tag,

    input logic                  we,
    input logic [DATA_WIDTH-1:0] wdata,

    output logic [                                     DATA_WIDTH-1:0] rdata,
    output logic [ADDR_WIDTH-$clog2(NUM_LINES)-$clog2(LINE_BYTES)-1:0] tag_o
);

  localparam integer OFFSET_BITS = $clog2(LINE_BYTES);
  localparam integer IDX_BITS = $clog2(NUM_LINES);
  localparam integer TAG_BITS = ADDR_WIDTH - OFFSET_BITS - IDX_BITS;

  localparam integer SUM_BITS = TAG_BITS + DATA_WIDTH;
  localparam integer PACK_BYTES = (SUM_BITS + 7) / 8;
  localparam integer PACK_BITS = 8 * PACK_BYTES;
  localparam integer PAD_BITS = PACK_BITS - SUM_BITS;

  initial begin
    if ((NUM_LINES % 256) != 0)
      $fatal(1, "cache_sram_I: NUM_LINES (%0d) must be a multiple of 256.", NUM_LINES);
    if ((LINE_BYTES * 8) != DATA_WIDTH)
      $fatal(
          1,
          "cache_sram_I: LINE_BYTES*8 (%0d) must equal DATA_WIDTH (%0d).",
          LINE_BYTES * 8,
          DATA_WIDTH
      );
  end

  logic [IDX_BITS-1:0] sram_idx;
  logic [TAG_BITS-1:0] sram_tag;
  assign sram_idx = idx;
  assign sram_tag = tag;

  logic [PACK_BITS-1:0] packed_out0;

  logic [PACK_BITS-1:0] sram_din;
  generate
    if (PAD_BITS > 0) begin : g_pad
      assign sram_din = {{PAD_BITS{1'b0}}, sram_tag, wdata};
    end else begin : g_nopad
      assign sram_din = {sram_tag, wdata};
    end
  endgenerate

  sram256_sp #(
      .DEPTH(NUM_LINES),
      .WIDTH(PACK_BITS)
  ) u_mem_way0 (
      .clk  (clk),
      .rst_n(rst_n),
      .we   (we),
      .wmask({PACK_BYTES{1'b1}}),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .addr (sram_idx),
      .din  (sram_din),
      .dout (packed_out0)
  );

  localparam integer DATA_LO = 0;
  localparam integer DATA_HI = DATA_LO + DATA_WIDTH - 1;
  localparam integer TAG_LO = DATA_HI + 1;
  localparam integer TAG_HI = TAG_LO + TAG_BITS - 1;

  logic [DATA_WIDTH-1:0] data0;
  logic [  TAG_BITS-1:0] tag0;

  assign data0 = packed_out0[DATA_HI:DATA_LO];
  assign tag0  = packed_out0[TAG_HI:TAG_LO];

  generate
    if (PAD_BITS > 0) begin : g_unused_pad
      logic _unused_ok;
      assign _unused_ok = &{1'b0, packed_out0[PACK_BITS-1:SUM_BITS]};
    end
  endgenerate

  assign rdata = data0;
  assign tag_o = tag0;

endmodule
`default_nettype wire

