// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0

`default_nettype none

`include "core_defines.svh"

module lsu #(
    parameter integer ADDR_WIDTH = 32,
    parameter integer DATA_WIDTH = 32,
    parameter integer MEM_ADDR_W = 28,
    parameter integer SP_ADDR_W  = 9
) (
    input logic clk,
    input logic rst_n,

    // Pipeline interface
    input  logic                  req_valid,
    output logic                  req_ready,
    input  logic                  req_store,
    input  logic                  req_scratchpad,
    input  logic [           2:0] req_ldtype,
    input  logic [ADDR_WIDTH-1:0] req_addr,
    input  logic [DATA_WIDTH-1:0] req_wdata,
    output logic                  resp_valid,
    output logic                  resp_load,
    output logic [DATA_WIDTH-1:0] resp_data,
    output logic                  busy,

    // SDRAM controller interface
    output logic [MEM_ADDR_W-1:0] sdram_addr,
    output logic                  sdram_valid,
    output logic [DATA_WIDTH-1:0] sdram_din,
    output logic [           3:0] sdram_wmask,
    input  logic [DATA_WIDTH-1:0] sdram_dout,
    input  logic                  sdram_ready,

    // Scratchpad SRAM interface
    output logic [ SP_ADDR_W-1:0] sp_addr,
    output logic                  sp_we,
    output logic [           3:0] sp_wmask,
    output logic [DATA_WIDTH-1:0] sp_wdata,
    input  logic [DATA_WIDTH-1:0] sp_rdata
);

  localparam logic [1:0] S_IDLE = 2'd0;
  localparam logic [1:0] S_MEM = 2'd1;
  localparam logic [1:0] S_RESP = 2'd2;

  logic [           1:0] state;
  logic                  op_store;
  logic                  op_scratchpad;
  logic                  op_sp_we;
  logic                  op_sd_valid;
  logic                  sp_wait_q;
  logic [           2:0] op_ldtype;
  logic [ADDR_WIDTH-1:0] op_addr;
  logic [           3:0] op_wmask;
  logic [DATA_WIDTH-1:0] op_wdata;
  logic [DATA_WIDTH-1:0] rdata_q;

  assign req_ready = (state == S_IDLE);
  assign busy      = (state != S_IDLE);

  // Store write-mask and byte-lane steering (computed in S_IDLE before registering at t=0)
  logic [           3:0] req_store_wmask;
  logic [DATA_WIDTH-1:0] req_store_wdata;

  always_comb begin
    case (req_ldtype)
      `F3_STORE_B: begin
        req_store_wmask = 4'b0001 << req_addr[1:0];
        req_store_wdata = {4{req_wdata[7:0]}};
      end
      `F3_STORE_H: begin
        req_store_wmask = req_addr[1] ? 4'b1100 : 4'b0011;
        req_store_wdata = {2{req_wdata[15:0]}};
      end
      default: begin
        req_store_wmask = 4'b1111;
        req_store_wdata = req_wdata;
      end
    endcase
  end

  // SDRAM interface signals (registered flip-flop outputs)
  assign sdram_valid = op_sd_valid;
  assign sdram_addr  = op_addr[MEM_ADDR_W-1:0];
  assign sdram_wmask = op_wmask;
  assign sdram_din   = op_wdata;

  // Scratchpad interface signals (registered flip-flop outputs)
  assign sp_addr     = op_addr[SP_ADDR_W+1:2];
  assign sp_we       = op_sp_we;
  assign sp_wmask    = op_wmask;
  assign sp_wdata    = op_wdata;

  // Registered raw word from scratchpad or SDRAM
  logic [DATA_WIDTH-1:0] raw_rdata;
  assign raw_rdata = rdata_q;

  // Load byte/halfword extraction and sign/zero extension
  logic [DATA_WIDTH-1:0] load_ext;

  always_comb begin
    case (op_ldtype)
      `F3_LOAD_B: begin
        case (op_addr[1:0])
          2'd0:    load_ext = {{24{raw_rdata[7]}}, raw_rdata[7:0]};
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

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state         <= S_IDLE;
      op_store      <= 1'b0;
      op_scratchpad <= 1'b0;
      op_sp_we      <= 1'b0;
      op_sd_valid   <= 1'b0;
      sp_wait_q     <= 1'b0;
      op_ldtype     <= 3'd0;
      op_addr       <= {ADDR_WIDTH{1'b0}};
      op_wmask      <= 4'b0000;
      op_wdata      <= {DATA_WIDTH{1'b0}};
      rdata_q       <= {DATA_WIDTH{1'b0}};
    end else begin
      case (state)
        S_IDLE: begin
          if (req_valid) begin
            state         <= S_MEM;
            op_store      <= req_store;
            op_scratchpad <= req_scratchpad;
            op_sp_we      <= req_scratchpad && req_store;
            op_sd_valid   <= !req_scratchpad;
            sp_wait_q     <= 1'b0;
            op_ldtype     <= req_ldtype;
            op_addr       <= req_addr;
            op_wmask      <= req_store ? req_store_wmask : 4'b0000;
            op_wdata      <= req_store ? req_store_wdata : {DATA_WIDTH{1'b0}};
          end
        end
        S_MEM: begin
          if (op_scratchpad) begin
            op_sp_we <= 1'b0;
            if (op_store) begin
              state <= S_RESP;
            end else if (!sp_wait_q) begin
              sp_wait_q <= 1'b1;
            end else begin
              sp_wait_q <= 1'b0;
              rdata_q   <= sp_rdata;
              state     <= S_RESP;
            end
          end else if (sdram_ready) begin
            op_sd_valid <= 1'b0;
            rdata_q     <= sdram_dout;
            state       <= S_RESP;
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

  logic _unused_ok;
  assign _unused_ok = &{1'b0, op_addr[ADDR_WIDTH-1:MEM_ADDR_W]};

endmodule

`default_nettype wire
