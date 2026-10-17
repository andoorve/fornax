// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

module scratchpad #(
    parameter integer ROWS       = 512,
    parameter integer ADDR_WIDTH = $clog2(ROWS),
    parameter integer DATA_WIDTH = 32
) (
    input logic                      clk,
    input logic                      resetn,
`ifdef USE_POWER_PINS
    inout wire                       VDD,
    inout wire                       VSS,
`endif
    input logic [    ADDR_WIDTH-1:0] addr,
    input logic                      we,
    input logic [(DATA_WIDTH/8)-1:0] wmask,
    input logic [    DATA_WIDTH-1:0] wdata,

    output logic [DATA_WIDTH-1:0] rdata
);

  sram512_sp #(
      .DEPTH(ROWS),
      .WIDTH(DATA_WIDTH)
  ) u_mem (
      .clk   (clk),
      .resetn(resetn),
      .we    (we),
      .wmask (wmask),
`ifdef USE_POWER_PINS
      .VDD   (VDD),
      .VSS   (VSS),
`endif
      .addr  (addr),
      .din   (wdata),
      .dout  (rdata)
  );

endmodule

`default_nettype wire
