// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

`include "core_defines.vh"

module lsu #(
    parameter integer ADDR_WIDTH = 32,
    parameter integer DATA_WIDTH = 32,
    parameter integer MEM_ADDR_W = 25,
    parameter integer SP_ADDR_W  = 9
) (
    input wire clk,
    input wire resetn,

    // Pipeline interface
    input  wire                  req_valid,
    output wire                  req_ready,
    input  wire                  req_store,
    input  wire                  req_scratchpad,
    input  wire [           2:0] req_ldtype,
    input  wire [ADDR_WIDTH-1:0] req_addr,
    input  wire [DATA_WIDTH-1:0] req_wdata,
    output wire                  resp_valid,
    output wire                  resp_load,
    output wire [DATA_WIDTH-1:0] resp_data,
    output wire                  busy,

    // SDRAM controller interface
    output wire [MEM_ADDR_W-1:0] sdram_addr,
    output wire                  sdram_valid,
    output wire [DATA_WIDTH-1:0] sdram_din,
    output wire [           3:0] sdram_wmask,
    input  wire [DATA_WIDTH-1:0] sdram_dout,
    input  wire                  sdram_ready,

    // Scratchpad SRAM interface
    output wire [ SP_ADDR_W-1:0] sp_addr,
    output wire                  sp_we,
    output wire [           3:0] sp_wmask,
    output wire [DATA_WIDTH-1:0] sp_wdata,
    input  wire [DATA_WIDTH-1:0] sp_rdata
);

  localparam [1:0] S_IDLE = 2'd0;
  localparam [1:0] S_MEM = 2'd1;
  localparam [1:0] S_RESP = 2'd2;

  reg [           1:0] state;
  reg                  op_store;
  reg                  op_scratchpad;
  reg [           2:0] op_ldtype;
  reg [ADDR_WIDTH-1:0] op_addr;
  reg [DATA_WIDTH-1:0] op_wdata;

  assign req_ready = (state == S_IDLE);
  assign busy      = (state != S_IDLE);

  // Store write-mask and byte-lane steering
  reg [           3:0] store_wmask;
  reg [DATA_WIDTH-1:0] store_wdata;

  always @* begin
    case (op_ldtype)
      `F3_STORE_B: begin
        store_wmask = 4'b0001 << op_addr[1:0];
        store_wdata = {4{op_wdata[7:0]}};
      end
      `F3_STORE_H: begin
        store_wmask = op_addr[1] ? 4'b1100 : 4'b0011;
        store_wdata = {2{op_wdata[15:0]}};
      end
      default: begin
        store_wmask = 4'b1111;
        store_wdata = op_wdata;
      end
    endcase
  end

  // SDRAM interface signals (active when !op_scratchpad)
  assign sdram_valid = (state == S_MEM) && !op_scratchpad;
  assign sdram_addr  = op_addr[MEM_ADDR_W-1:0];
  assign sdram_wmask = (op_store && !op_scratchpad) ? store_wmask : 4'b0000;
  assign sdram_din   = (op_store && !op_scratchpad) ? store_wdata : 32'd0;

  // Scratchpad interface signals (active when op_scratchpad)
  assign sp_addr     = op_addr[SP_ADDR_W+1:2];
  assign sp_we       = (state == S_MEM) && op_scratchpad && op_store;
  assign sp_wmask    = (op_store && op_scratchpad) ? store_wmask : 4'b0000;
  assign sp_wdata    = (op_store && op_scratchpad) ? store_wdata : 32'd0;

  // Select raw word from scratchpad or SDRAM
  wire [DATA_WIDTH-1:0] raw_rdata = op_scratchpad ? sp_rdata : sdram_dout;

  // Load byte/halfword extraction and sign/zero extension
  reg  [DATA_WIDTH-1:0] load_ext;

  always @* begin
    case (op_ldtype)
      `F3_LOAD_B: begin
        case (op_addr[1:0])
          2'd0:    load_ext = {{24{raw_rdata[7]}},  raw_rdata[7:0]};
          2'd1:    load_ext = {{24{raw_rdata[15]}}, raw_rdata[15:8]};
          2'd2:    load_ext = {{24{raw_rdata[23]}}, raw_rdata[23:16]};
          default: load_ext = {{24{raw_rdata[31]}}, raw_rdata[31:24]};
        endcase
      end
      `F3_LOAD_H: begin
        load_ext = op_addr[1] ? {{16{raw_rdata[31]}}, raw_rdata[31:16]}
                                      : {{16{raw_rdata[15]}}, raw_rdata[15:0]};
      end
      `F3_LOAD_W: begin
        load_ext = raw_rdata;
      end
      `F3_LOAD_BU: begin
        case (op_addr[1:0])
          2'd0:    load_ext = {24'd0, raw_rdata[7:0]};
          2'd1:    load_ext = {24'd0, raw_rdata[15:8]};
          2'd2:    load_ext = {24'd0, raw_rdata[23:16]};
          default: load_ext = {24'd0, raw_rdata[31:24]};
        endcase
      end
      `F3_LOAD_HU: begin
        load_ext = op_addr[1] ? {16'd0, raw_rdata[31:16]} : {16'd0, raw_rdata[15:0]};
      end
      default: begin
        load_ext = raw_rdata;
      end
    endcase
  end

  assign resp_valid = (state == S_RESP);
  assign resp_load  = !op_store;
  assign resp_data  = op_store ? 32'd0 : load_ext;

  always @(posedge clk) begin
    if (!resetn) begin
      state         <= S_IDLE;
      op_store      <= 1'b0;
      op_scratchpad <= 1'b0;
      op_ldtype     <= 3'd0;
      op_addr       <= {ADDR_WIDTH{1'b0}};
      op_wdata      <= {DATA_WIDTH{1'b0}};
    end else begin
      case (state)
        S_IDLE: begin
          if (req_valid) begin
            state         <= S_MEM;
            op_store      <= req_store;
            op_scratchpad <= req_scratchpad;
            op_ldtype     <= req_ldtype;
            op_addr       <= req_addr;
            op_wdata      <= req_wdata;
          end
        end
        S_MEM: begin
          if (op_scratchpad || sdram_ready) begin
            state <= S_RESP;
          end
        end
        S_RESP: begin
          state <= S_IDLE;
        end
        default: begin
          state <= S_IDLE;
        end
      endcase
    end
  end

endmodule

`default_nettype wire
