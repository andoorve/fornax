// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// Top-level processor datapath integrating:
//   - fetch + icache
//   - backend (decode + register_file + alu + writeback)
//   - ctlpath (pipeline stall, branch redirect, writeback control)
//   - lsu + scratchpad
//   - SDRAM arbiter (LSU + I$ -> sdram_ctrl)

`default_nettype none
`include "core_defines.svh"

module datapath #(
    parameter logic   [31:0] RESET_VECTOR = 32'h0000_0000,
    parameter integer        ADDR_WIDTH   = 32,
    parameter integer        DATA_WIDTH   = 32,
    parameter integer        MEM_ADDR_W   = 28,
    parameter integer        SP_ROWS      = 512,
    parameter integer        SP_ADDR_W    = $clog2(SP_ROWS)
) (
    input logic clk,
    input logic rst_n,
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

    // SDRAM controller interface
    output logic [MEM_ADDR_W-1:0] sdram_addr,
    output logic [DATA_WIDTH-1:0] sdram_din,
    output logic [           3:0] sdram_wmask,
    output logic                  sdram_valid,
    input  logic [DATA_WIDTH-1:0] sdram_dout,
    input  logic                  sdram_ready
);

  // -------------------------------------------------------------------------
  // Fetch <-> I$ signals
  // -------------------------------------------------------------------------
  logic [31:0] imem_addr;
  logic        imem_valid;
  logic [31:0] imem_rdata;
  logic        imem_ready;

  logic [31:0] ic_ram_addr;
  logic [31:0] ic_ram_rdata;
  logic        ic_ram_valid;
  logic        ic_ram_ready;

  // -------------------------------------------------------------------------
  // Fetch <-> Backend / Ctlpath signals
  // -------------------------------------------------------------------------
  logic        stall;
  logic        branch_taken;
  logic        icache_flush;
  logic [31:0] branch_target;
  logic        inst_vld;
  logic [31:0] inst;
  logic [31:0] pc;

  fetch #(
      .RESET_VECTOR(RESET_VECTOR)
  ) u_fetch (
      .clk          (clk),
      .rst_n        (rst_n),
      .stall        (stall),
      .branch_taken (branch_taken),
      .branch_target(branch_target),
      .imem_addr    (imem_addr),
      .imem_valid   (imem_valid),
      .imem_rdata   (imem_rdata),
      .imem_ready   (imem_ready),
      .inst_vld     (inst_vld),
      .inst         (inst),
      .pc           (pc)
  );

  icache #(
      .NUM_SETS  (256),
      .LINE_BYTES(4),
      .ADDR_WIDTH(ADDR_WIDTH)
  ) u_icache (
      .clk        (clk),
      .rst_n      (rst_n),
`ifdef USE_POWER_PINS
      .VDD        (VDD),
      .VSS        (VSS),
`endif
      .flush      (icache_flush),
      .cpu_addr_i (imem_addr),
      .cpu_valid_i(imem_valid),
      .cpu_dout_o (imem_rdata),
      .cpu_ready_o(imem_ready),
      .ram_addr_o (ic_ram_addr),
      .ram_rdata_i(ic_ram_rdata),
      .ram_valid_o(ic_ram_valid),
      .ram_ready_i(ic_ram_ready)
  );

  // -------------------------------------------------------------------------
  // Backend <-> Ctlpath <-> LSU signals
  // -------------------------------------------------------------------------
  logic [ 2:0] funct3;
  logic        reg_wen_dec;
  logic        reg_wen;
  logic [ 1:0] wb_sel;
  logic        is_branch;
  logic        is_jal;
  logic        is_jalr;
  logic        is_load;
  logic        is_store;
  logic        is_scratchpad;
  logic        is_fence_i;
  logic        alu_zero;

  logic        lsu_req_valid;
  logic        lsu_req_ready;
  logic [31:0] lsu_addr;
  logic [31:0] lsu_wdata;
  logic        lsu_resp_valid;
  logic        lsu_resp_load;
  logic [31:0] lsu_resp_data;
  logic        lsu_busy;

  backend u_backend (
      .clk          (clk),
      .rst_n        (rst_n),
      .inst         (inst),
      .pc           (pc),
      .reg_wen      (reg_wen),
      .wb_sel       (wb_sel),
      .lsu_resp_data(lsu_resp_data),
      .funct3       (funct3),
      .reg_wen_dec  (reg_wen_dec),
      .is_branch    (is_branch),
      .is_jal       (is_jal),
      .is_jalr      (is_jalr),
      .is_load      (is_load),
      .is_store     (is_store),
      .is_scratchpad(is_scratchpad),
      .is_fence_i   (is_fence_i),
      .alu_zero     (alu_zero),
      .branch_target(branch_target),
      .lsu_addr     (lsu_addr),
      .lsu_wdata    (lsu_wdata)
  );

  ctlpath u_ctlpath (
      .inst_vld      (inst_vld),
      .funct3        (funct3),
      .reg_wen_dec   (reg_wen_dec),
      .is_branch     (is_branch),
      .is_jal        (is_jal),
      .is_jalr       (is_jalr),
      .is_load       (is_load),
      .is_store      (is_store),
      .is_fence_i    (is_fence_i),
      .alu_zero      (alu_zero),
      .lsu_req_ready (lsu_req_ready),
      .lsu_resp_valid(lsu_resp_valid),
      .lsu_busy      (lsu_busy),
      .stall         (stall),
      .branch_taken  (branch_taken),
      .icache_flush  (icache_flush),
      .reg_wen       (reg_wen),
      .wb_sel        (wb_sel),
      .lsu_req_valid (lsu_req_valid)
  );

  // -------------------------------------------------------------------------
  // LSU + Scratchpad
  // -------------------------------------------------------------------------
  logic [MEM_ADDR_W-1:0] lsu_sdram_addr;
  logic                  lsu_sdram_valid;
  logic [DATA_WIDTH-1:0] lsu_sdram_din;
  logic [           3:0] lsu_sdram_wmask;
  logic [DATA_WIDTH-1:0] lsu_sdram_dout;
  logic                  lsu_sdram_ready;

  logic [ SP_ADDR_W-1:0] sp_addr;
  logic                  sp_we;
  logic [           3:0] sp_wmask;
  logic [DATA_WIDTH-1:0] sp_wdata;
  logic [DATA_WIDTH-1:0] sp_rdata;

  lsu #(
      .ADDR_WIDTH(ADDR_WIDTH),
      .DATA_WIDTH(DATA_WIDTH),
      .MEM_ADDR_W(MEM_ADDR_W),
      .SP_ADDR_W (SP_ADDR_W)
  ) u_lsu (
      .clk           (clk),
      .rst_n         (rst_n),
      .req_valid     (lsu_req_valid),
      .req_ready     (lsu_req_ready),
      .req_store     (is_store),
      .req_scratchpad(is_scratchpad),
      .req_ldtype    (funct3),
      .req_addr      (lsu_addr),
      .req_wdata     (lsu_wdata),
      .resp_valid    (lsu_resp_valid),
      .resp_load     (lsu_resp_load),
      .resp_data     (lsu_resp_data),
      .busy          (lsu_busy),
      .sdram_addr    (lsu_sdram_addr),
      .sdram_valid   (lsu_sdram_valid),
      .sdram_din     (lsu_sdram_din),
      .sdram_wmask   (lsu_sdram_wmask),
      .sdram_dout    (lsu_sdram_dout),
      .sdram_ready   (lsu_sdram_ready),
      .sp_addr       (sp_addr),
      .sp_we         (sp_we),
      .sp_wmask      (sp_wmask),
      .sp_wdata      (sp_wdata),
      .sp_rdata      (sp_rdata)
  );

  scratchpad #(
      .ROWS      (SP_ROWS),
      .ADDR_WIDTH(SP_ADDR_W),
      .DATA_WIDTH(DATA_WIDTH)
  ) u_scratchpad (
      .clk  (clk),
      .rst_n(rst_n),
`ifdef USE_POWER_PINS
      .VDD  (VDD),
      .VSS  (VSS),
`endif
      .addr (sp_addr),
      .we   (sp_we),
      .wmask(sp_wmask),
      .wdata(sp_wdata),
      .rdata(sp_rdata)
  );

  // -------------------------------------------------------------------------
  // SDRAM Arbiter (LSU priority over I$, non-preemptive while in-flight)
  // -------------------------------------------------------------------------
  localparam logic [1:0] ARB_IDLE = 2'd0;
  localparam logic [1:0] ARB_LSU = 2'd1;
  localparam logic [1:0] ARB_IC = 2'd2;

  logic [1:0] arb_state;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      arb_state <= ARB_IDLE;
    end else begin
      case (arb_state)
        ARB_IDLE: begin
          if (lsu_sdram_valid && !sdram_ready) arb_state <= ARB_LSU;
          else if (!lsu_sdram_valid && ic_ram_valid && !sdram_ready) arb_state <= ARB_IC;
        end
        ARB_LSU: begin
          if (sdram_ready || !lsu_sdram_valid) arb_state <= ARB_IDLE;
        end
        ARB_IC: begin
          if (sdram_ready || !ic_ram_valid) arb_state <= ARB_IDLE;
        end
        default: arb_state <= ARB_IDLE;
      endcase
    end
  end

  logic grant_lsu;
  logic grant_ic;
  assign grant_lsu = (arb_state == ARB_LSU) || ((arb_state == ARB_IDLE) && lsu_sdram_valid);
  assign grant_ic = (arb_state == ARB_IC) || ((arb_state == ARB_IDLE) && !lsu_sdram_valid && ic_ram_valid);

  assign sdram_valid = grant_lsu ? lsu_sdram_valid : (grant_ic ? ic_ram_valid : 1'b0);
  assign sdram_addr = grant_lsu ? lsu_sdram_addr : ic_ram_addr[MEM_ADDR_W-1:0];
  assign sdram_din = grant_lsu ? lsu_sdram_din : 32'd0;
  assign sdram_wmask = grant_lsu ? lsu_sdram_wmask : 4'b0000;

  assign lsu_sdram_dout = sdram_dout;
  assign lsu_sdram_ready = grant_lsu & sdram_ready;

  assign ic_ram_rdata = sdram_dout;
  assign ic_ram_ready = grant_ic & sdram_ready;

  logic _unused_ok;
  assign _unused_ok = &{1'b0, ic_ram_addr[ADDR_WIDTH-1:MEM_ADDR_W], lsu_resp_load};

endmodule

`default_nettype wire
