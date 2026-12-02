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
    output logic                  sdram_is_net,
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

  localparam logic [1:0] S_IDLE   = 2'd0;
  localparam logic [1:0] S_MEM    = 2'd1;
  localparam logic [1:0] S_RESP   = 2'd2;
  localparam logic [1:0] S_SPWAIT = 2'd3;  // scratchpad loads: 3 clk_cpu cycles
                                           // Worst-case TDM path: input pipeline
                                           // reg + macro access + hold-reg capture
                                           // (skipping write-cycle Q garbage) land
                                           // inside the window for BOTH clk_div_en
                                           // parities and for zero-gap store->load
                                           // back-to-back sequences. A shorter wait
                                           // let the writeback sample a stale/undefined
                                           // hold reg on one parity (sim + silicon).

  logic [           1:0] state;
  logic                  op_store;
  logic [1:0]            spwait_2nd;
  logic                  op_scratchpad;
  logic                  op_sd_valid;
  logic                  op_is_net;
  logic [           2:0] op_ldtype;
  logic [ADDR_WIDTH-1:0] op_addr;
  logic [           3:0] op_wmask;
  logic [DATA_WIDTH-1:0] op_wdata;
  logic [DATA_WIDTH-1:0] rdata_q;

  logic                  sp_store_1cyc;
  // Qualified by req_valid so a cohort-waiting lane (req_valid dropped once
  // the store retired) never repeats the scratchpad write every wait cycle;
  // req_valid itself is unqualified by lsu_resp_valid in ctlpath.sv to avoid
  // the combinational loop (SHARED_FETCH_PLAN.md §2).
  assign sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store;

  assign req_ready     = (state == S_IDLE);
  assign busy          = (state != S_IDLE);

  // Store write-mask and byte-lane steering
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
  assign sdram_valid  = op_sd_valid;
  assign sdram_is_net = op_is_net;
  assign sdram_addr   = op_addr[MEM_ADDR_W-1:0];
  assign sdram_wmask  = op_wmask;
  assign sdram_din    = op_wdata;

  // Scratchpad interface signals:
  //   - 1-cycle store: driven in S_IDLE and committed via TDM input regs
  //   - 4-cycle load:  sp_addr driven in S_IDLE (cycle 1) and held in S_SPWAIT/S_RESP
  assign sp_addr     = (state == S_IDLE) ? req_addr[SP_ADDR_W+1:2] : op_addr[SP_ADDR_W+1:2];
  assign sp_we       = sp_store_1cyc;
  assign sp_wmask    = req_store_wmask;
  assign sp_wdata    = req_store_wdata;

  // Raw word from scratchpad (in S_RESP of 3-cycle load) or registered SDRAM read data
  logic [DATA_WIDTH-1:0] raw_rdata;
  assign raw_rdata = op_scratchpad ? sp_rdata : rdata_q;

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

  assign resp_valid = (state == S_RESP) || sp_store_1cyc;
  assign resp_load  = (state == S_IDLE) ? !req_store : !op_store;
  assign resp_data  = ((state == S_IDLE) || op_store) ? 32'd0 : load_ext;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state         <= S_IDLE;
      op_store      <= 1'b0;
      op_scratchpad <= 1'b0;
      op_sd_valid   <= 1'b0;
      op_is_net     <= 1'b0;
      op_ldtype     <= 3'd0;
      op_addr       <= {ADDR_WIDTH{1'b0}};
      op_wmask      <= 4'b0000;
      op_wdata      <= {DATA_WIDTH{1'b0}};
      rdata_q       <= {DATA_WIDTH{1'b0}};
      spwait_2nd    <= 2'd0;
    end else begin
      case (state)
        S_IDLE: begin
          spwait_2nd <= 2'd0;
          if (req_valid && !(req_scratchpad && req_store)) begin
            op_store      <= req_store;
            op_scratchpad <= req_scratchpad;
            op_sd_valid   <= !req_scratchpad;
            op_is_net     <= !req_scratchpad && (req_addr[31:28] == 4'hF);
            op_ldtype     <= req_ldtype;
            op_addr       <= req_addr;
            op_wmask      <= req_store ? req_store_wmask : 4'b0000;
            op_wdata      <= req_store ? req_store_wdata : {DATA_WIDTH{1'b0}};
            spwait_2nd    <= 2'd0;
            state         <= req_scratchpad ? S_SPWAIT : S_MEM;
          end
        end
        S_MEM: begin
          if (sdram_ready) begin
            op_sd_valid <= 1'b0;
            rdata_q     <= sdram_dout;
            state       <= S_RESP;
          end
        end
        S_SPWAIT: begin
          // 3-cycle wait: see the S_SPWAIT state-encoding note above.
          if (spwait_2nd != 2'd3) spwait_2nd <= spwait_2nd + 2'd1;
          else state <= S_RESP;
        end
        S_RESP: begin
          state <= S_IDLE;
        end
        default: begin
          op_sd_valid <= 1'b0;
          state       <= S_IDLE;
        end
      endcase
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, req_addr[ADDR_WIDTH-1:SP_ADDR_W+2], op_addr[ADDR_WIDTH-1:MEM_ADDR_W]};

endmodule

`default_nettype wire
