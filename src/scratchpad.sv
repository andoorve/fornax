// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

module scratchpad #(
    parameter integer ROWS       = 512,
    parameter integer ADDR_WIDTH = $clog2(ROWS),
    parameter integer DATA_WIDTH = 32,
    parameter integer TDM_DUAL   = 0
) (
    input  logic                      clk,
    input  logic                      clk_2x,
    input  logic                      clk_div_en,
    input  logic                      hold_clk_div_en,
    input  logic                      rst_n,
`ifdef USE_POWER_PINS
    inout  wire                       VDD,
    inout  wire                       VSS,
`endif
    // Port 0 (Even core in TDM mode, or sole core when TDM_DUAL=0)
    input  logic [    ADDR_WIDTH-1:0] addr,
    input  logic                      we,
    input  logic [(DATA_WIDTH/8)-1:0] wmask,
    input  logic [    DATA_WIDTH-1:0] wdata,
    output logic [    DATA_WIDTH-1:0] rdata,

    // Port 1 (Odd core in TDM mode; unused when TDM_DUAL=0)
    input  logic [    ADDR_WIDTH-1:0] addr1_i,
    input  logic                      we1_i,
    input  logic [(DATA_WIDTH/8)-1:0] wmask1_i,
    input  logic [    DATA_WIDTH-1:0] wdata1_i,
    output logic [    DATA_WIDTH-1:0] rdata1_o
);

  logic                      sram_clk;
  logic [    ADDR_WIDTH-1:0] sram_addr;
  logic                      sram_we;
  logic [(DATA_WIDTH/8)-1:0] sram_wmask;
  logic [    DATA_WIDTH-1:0] sram_wdata;
  logic [    DATA_WIDTH-1:0] sram_rdata;

  generate
    if (TDM_DUAL == 0) begin : g_single_port
      assign sram_clk   = clk;
      assign sram_addr  = addr;
      assign sram_we    = we;
      assign sram_wmask = wmask;
      assign sram_wdata = wdata;
      assign rdata      = sram_rdata;
      assign rdata1_o   = {DATA_WIDTH{1'b0}};

      logic _unused_tdm;
      assign _unused_tdm = &{1'b0, clk_2x, clk_div_en, hold_clk_div_en, addr1_i, we1_i, wmask1_i, wdata1_i};
    end else begin : g_tdm_dual
      logic [DATA_WIDTH-1:0] rdata0_hold;
      logic [DATA_WIDTH-1:0] rdata1_hold;

      always_ff @(posedge clk_2x) begin
        if (!rst_n) begin
          rdata0_hold <= {DATA_WIDTH{1'b0}};
          rdata1_hold <= {DATA_WIDTH{1'b0}};
        end else if (!hold_clk_div_en) begin
          rdata0_hold <= sram_rdata;
        end else begin
          rdata1_hold <= sram_rdata;
        end
      end

      assign sram_clk   = clk_2x;
      assign sram_addr  = clk_div_en ? addr : addr1_i;
      assign sram_we    = clk_div_en ? we : we1_i;
      assign sram_wmask = clk_div_en ? wmask : wmask1_i;
      assign sram_wdata = clk_div_en ? wdata : wdata1_i;

      assign rdata      = rdata0_hold;
      assign rdata1_o   = rdata1_hold;

      logic _unused_clk;
      assign _unused_clk = &{1'b0, clk};
    end

    if (ROWS == 512) begin : g_sp512
      sram512_sp #(
          .DEPTH(ROWS),
          .WIDTH(DATA_WIDTH)
      ) u_mem (
          .clk  (sram_clk),
          .rst_n(rst_n),
          .we   (sram_we),
          .wmask(sram_wmask),
`ifdef USE_POWER_PINS
          .VDD  (VDD),
          .VSS  (VSS),
`endif
          .addr (sram_addr),
          .din  (sram_wdata),
          .dout (sram_rdata)
      );
    end else if (ROWS == 256) begin : g_sp256
      sram256_sp #(
          .DEPTH(ROWS),
          .WIDTH(DATA_WIDTH)
      ) u_mem (
          .clk  (sram_clk),
          .rst_n(rst_n),
          .we   (sram_we),
          .wmask(sram_wmask),
`ifdef USE_POWER_PINS
          .VDD  (VDD),
          .VSS  (VSS),
`endif
          .addr (sram_addr),
          .din  (sram_wdata),
          .dout (sram_rdata)
      );
    end
  endgenerate

endmodule

`default_nettype wire
