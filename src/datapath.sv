// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// Top-level 4-core processor datapath integrating:
//   - 4 RV32 cores (fetch + backend + ctlpath + lsu)
//   - 2 shared 2x-clocked TDM 2 KB scratchpads (SMEM0 for Cores 0-1, SMEM1 for Cores 2-3; 256 rows/core)
//   - 2 shared 2x-clocked TDM instruction caches (I$0 for Cores 0-1, I$1 for Cores 2-3)
//   - 1-cycle Fast Collective Interconnect (custom-2 opcode OP_COLL = 7'h5B)
//   - 8-port Round-Robin SDRAM arbiter with Bank-Per-Core mapping (sdram_ba = c[1:0])

`default_nettype none
`include "core_defines.svh"

// If __librelane__ or SYNTHESIS is defined, instantiate hard GF180MCU cells for
// dedicated high-fanout TDM phase flip-flops (prevents Yosys opt_merge from
// collapsing per-cluster TDM phase FFs back into chip_core.clk_div_en).
`ifdef __librelane__
`define USE_GF180_HARD_CELLS
`endif
`ifdef SYNTHESIS
`define USE_GF180_HARD_CELLS
`endif

module datapath #(
    parameter logic   [31:0] RESET_VECTOR = 32'h0000_0000,
    parameter integer        NUM_CORES    = 4,
    parameter integer        ADDR_WIDTH   = 32,
    parameter integer        DATA_WIDTH   = 32,
    parameter integer        MEM_ADDR_W   = 28,
    parameter integer        CORE_MEM_W   = 26,
    parameter integer        SP_ROWS      = 256,
    parameter integer        SP_ADDR_W    = $clog2(SP_ROWS)
) (
    input logic clk,
    input logic clk_2x,
    input logic clk_div_en,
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
  // Per-core signals
  // -------------------------------------------------------------------------
  logic [              31:0] imem_addr      [0:NUM_CORES-1];
  logic                      imem_valid     [0:NUM_CORES-1];
  logic [              31:0] imem_rdata     [0:NUM_CORES-1];
  logic                      imem_ready     [0:NUM_CORES-1];

  logic [    CORE_MEM_W-1:0] ic_ram_addr    [0:NUM_CORES-1];
  logic [              31:0] ic_ram_rdata   [0:NUM_CORES-1];
  logic                      ic_ram_valid   [0:NUM_CORES-1];
  logic                      ic_ram_ready   [0:NUM_CORES-1];

  logic                      stall          [0:NUM_CORES-1];
  logic                      branch_taken   [0:NUM_CORES-1];
  logic                      icache_flush   [0:NUM_CORES-1];
  logic [              31:0] branch_target  [0:NUM_CORES-1];
  logic                      inst_vld       [0:NUM_CORES-1];
  logic [              31:0] inst           [0:NUM_CORES-1];
  logic [               4:0] rs1_lo         [0:NUM_CORES-1];
  logic [               4:0] rs1_hi         [0:NUM_CORES-1];
  logic [               4:0] rs2_lo         [0:NUM_CORES-1];
  logic [               4:0] rs2_hi         [0:NUM_CORES-1];
  logic [              31:0] pc             [0:NUM_CORES-1];

  logic [               2:0] funct3         [0:NUM_CORES-1];
  logic                      reg_wen_dec    [0:NUM_CORES-1];
  logic                      reg_wen        [0:NUM_CORES-1];
  logic [               1:0] wb_sel         [0:NUM_CORES-1];
  logic                      is_branch      [0:NUM_CORES-1];
  logic                      is_jal         [0:NUM_CORES-1];
  logic                      is_jalr        [0:NUM_CORES-1];
  logic                      is_load        [0:NUM_CORES-1];
  logic                      is_store       [0:NUM_CORES-1];
  logic                      is_scratchpad  [0:NUM_CORES-1];
  logic                      is_fence_i     [0:NUM_CORES-1];
  logic                      is_coll        [0:NUM_CORES-1];
  logic [`COLL_OP_WIDTH-1:0] coll_op        [0:NUM_CORES-1];
  logic [              31:0] coll_data      [0:NUM_CORES-1];
  logic [               5:0] coll_meta      [0:NUM_CORES-1];
  logic [              31:0] coll_rdata     [0:NUM_CORES-1];
  logic                      coll_ready     [0:NUM_CORES-1];
  logic                      alu_zero       [0:NUM_CORES-1];

  logic                      lsu_req_valid  [0:NUM_CORES-1];
  logic                      lsu_req_ready  [0:NUM_CORES-1];
  logic [              31:0] lsu_addr       [0:NUM_CORES-1];
  logic [              31:0] lsu_wdata      [0:NUM_CORES-1];
  logic                      lsu_resp_valid [0:NUM_CORES-1];
  logic                      lsu_resp_load  [0:NUM_CORES-1];
  logic [              31:0] lsu_resp_data  [0:NUM_CORES-1];
  logic                      lsu_busy       [0:NUM_CORES-1];

  logic [    CORE_MEM_W-1:0] lsu_sdram_addr [0:NUM_CORES-1];
  logic                      lsu_sdram_valid[0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] lsu_sdram_din  [0:NUM_CORES-1];
  logic [               3:0] lsu_sdram_wmask[0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] lsu_sdram_dout [0:NUM_CORES-1];
  logic                      lsu_sdram_ready[0:NUM_CORES-1];

  logic [     SP_ADDR_W-1:0] sp_addr        [0:NUM_CORES-1];
  logic                      sp_we          [0:NUM_CORES-1];
  logic [               3:0] sp_wmask       [0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] sp_wdata       [0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] sp_rdata       [0:NUM_CORES-1];

  // Synchronize reset into 1x clk_cpu domain so 2x rst_n_datapath only drives 1 FF in clk_cpu
  (* keep *)logic                      rst_n_1x;
  always_ff @(posedge clk) begin
    rst_n_1x <= rst_n;
  end

  // -------------------------------------------------------------------------
  // 4 Compute Cores + Private 1 KB Scratchpads
  // -------------------------------------------------------------------------
  genvar c;
  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_core
      (* keep *) logic core_rst_n;
      always_ff @(posedge clk) begin
        core_rst_n <= rst_n;
      end

      fetch #(
          .RESET_VECTOR(RESET_VECTOR)
      ) u_fetch (
          .clk          (clk),
          .rst_n        (core_rst_n),
`ifdef USE_POWER_PINS
          .VDD          (VDD),
          .VSS          (VSS),
`endif
          .stall        (stall[c]),
          .branch_taken (branch_taken[c]),
          .branch_target(branch_target[c]),
          .imem_addr    (imem_addr[c]),
          .imem_valid   (imem_valid[c]),
          .imem_rdata   (imem_rdata[c]),
          .imem_ready   (imem_ready[c]),
          .inst_vld     (inst_vld[c]),
          .inst         (inst[c]),
          .rs1_lo       (rs1_lo[c]),
          .rs1_hi       (rs1_hi[c]),
          .rs2_lo       (rs2_lo[c]),
          .rs2_hi       (rs2_hi[c]),
          .pc           (pc[c])
      );

      backend u_backend (
          .clk          (clk),
          .rst_n        (core_rst_n),
          .inst         (inst[c]),
          .rs1_lo       (rs1_lo[c]),
          .rs1_hi       (rs1_hi[c]),
          .rs2_lo       (rs2_lo[c]),
          .rs2_hi       (rs2_hi[c]),
          .pc           (pc[c]),
          .reg_wen      (reg_wen[c]),
          .wb_sel       (wb_sel[c]),
          .lsu_resp_data(lsu_resp_data[c]),
          .coll_rdata   (coll_rdata[c]),
          .funct3       (funct3[c]),
          .reg_wen_dec  (reg_wen_dec[c]),
          .is_branch    (is_branch[c]),
          .is_jal       (is_jal[c]),
          .is_jalr      (is_jalr[c]),
          .is_load      (is_load[c]),
          .is_store     (is_store[c]),
          .is_scratchpad(is_scratchpad[c]),
          .is_fence_i   (is_fence_i[c]),
          .is_coll      (is_coll[c]),
          .coll_op      (coll_op[c]),
          .coll_data    (coll_data[c]),
          .coll_meta    (coll_meta[c]),
          .alu_zero     (alu_zero[c]),
          .branch_target(branch_target[c]),
          .lsu_addr     (lsu_addr[c]),
          .lsu_wdata    (lsu_wdata[c])
      );

      ctlpath u_ctlpath (
          .inst_vld      (inst_vld[c]),
          .funct3        (funct3[c]),
          .reg_wen_dec   (reg_wen_dec[c]),
          .is_branch     (is_branch[c]),
          .is_jal        (is_jal[c]),
          .is_jalr       (is_jalr[c]),
          .is_load       (is_load[c]),
          .is_store      (is_store[c]),
          .is_fence_i    (is_fence_i[c]),
          .is_coll       (is_coll[c]),
          .coll_ready    (coll_ready[c]),
          .alu_zero      (alu_zero[c]),
          .lsu_req_ready (lsu_req_ready[c]),
          .lsu_resp_valid(lsu_resp_valid[c]),
          .lsu_busy      (lsu_busy[c]),
          .stall         (stall[c]),
          .branch_taken  (branch_taken[c]),
          .icache_flush  (icache_flush[c]),
          .reg_wen       (reg_wen[c]),
          .wb_sel        (wb_sel[c]),
          .lsu_req_valid (lsu_req_valid[c])
      );

      lsu #(
          .ADDR_WIDTH(ADDR_WIDTH),
          .DATA_WIDTH(DATA_WIDTH),
          .MEM_ADDR_W(CORE_MEM_W),
          .SP_ADDR_W (SP_ADDR_W)
      ) u_lsu (
          .clk           (clk),
          .rst_n         (core_rst_n),
          .req_valid     (lsu_req_valid[c]),
          .req_ready     (lsu_req_ready[c]),
          .req_store     (is_store[c]),
          .req_scratchpad(is_scratchpad[c]),
          .req_ldtype    (funct3[c]),
          .req_addr      (lsu_addr[c]),
          .req_wdata     (lsu_wdata[c]),
          .resp_valid    (lsu_resp_valid[c]),
          .resp_load     (lsu_resp_load[c]),
          .resp_data     (lsu_resp_data[c]),
          .busy          (lsu_busy[c]),
          .sdram_addr    (lsu_sdram_addr[c]),
          .sdram_valid   (lsu_sdram_valid[c]),
          .sdram_din     (lsu_sdram_din[c]),
          .sdram_wmask   (lsu_sdram_wmask[c]),
          .sdram_dout    (lsu_sdram_dout[c]),
          .sdram_ready   (lsu_sdram_ready[c]),
          .sp_addr       (sp_addr[c]),
          .sp_we         (sp_we[c]),
          .sp_wmask      (sp_wmask[c]),
          .sp_wdata      (sp_wdata[c]),
          .sp_rdata      (sp_rdata[c])
      );
    end
  endgenerate

  // -------------------------------------------------------------------------
  // 2 Shared 2x-Clocked TDM Instruction Caches (I$0: Cores 0-1, I$1: Cores 2-3)
  // + 2 Shared 2x-Clocked TDM 2 KB Scratchpads (SMEM0: Cores 0-1, SMEM1: Cores 2-3)
  //   First 256 rows ({1'b0, sp_addr}) -> Even Core; Next 256 rows ({1'b1, sp_addr}) -> Odd Core
  // -------------------------------------------------------------------------
  genvar g;
  generate
    for (g = 0; g < 2; g++) begin : gen_ic
      localparam integer C0 = 2 * g;
      localparam integer C1 = 2 * g + 1;

      (* keep *) logic ic_rst_n_1x;
      always_ff @(posedge clk) begin
        ic_rst_n_1x <= rst_n;
      end

      (* keep *)logic sp_clk_div_en;
      (* keep *)logic sp_hold_clk_div_en;
      (* keep *)logic ic_clk_div_en;
      (* keep *)logic ic_hold_clk_div_en;
      logic tdm_div_en_d;
      assign tdm_div_en_d = (!rst_n) ? 1'b1 : ~clk_div_en;

`ifdef USE_GF180_HARD_CELLS
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_sp_clk_div_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk_2x),
          .D  (tdm_div_en_d),
          .Q  (sp_clk_div_en)
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_sp_hold_clk_div_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk_2x),
          .D  (tdm_div_en_d),
          .Q  (sp_hold_clk_div_en)
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_ic_clk_div_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk_2x),
          .D  (tdm_div_en_d),
          .Q  (ic_clk_div_en)
      );
      (* keep *)
      gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_ic_hold_clk_div_ff (
`ifdef USE_POWER_PINS
          .VDD(VDD),
          .VSS(VSS),
          .VNW(VDD),
          .VPW(VSS),
`endif
          .CLK(clk_2x),
          .D  (tdm_div_en_d),
          .Q  (ic_hold_clk_div_en)
      );
`else
      always_ff @(posedge clk_2x) begin
        sp_clk_div_en      <= tdm_div_en_d;
        sp_hold_clk_div_en <= tdm_div_en_d;
        ic_clk_div_en      <= tdm_div_en_d;
        ic_hold_clk_div_en <= tdm_div_en_d;
      end
`endif

      scratchpad #(
          .ROWS      (2 * SP_ROWS),
          .ADDR_WIDTH(SP_ADDR_W + 1),
          .DATA_WIDTH(DATA_WIDTH),
          .TDM_DUAL  (1)
      ) u_scratchpad (
          .clk            (clk),
          .clk_2x         (clk_2x),
          .clk_div_en     (sp_clk_div_en),
          .hold_clk_div_en(sp_hold_clk_div_en),
          .rst_n          (rst_n),
`ifdef USE_POWER_PINS
          .VDD            (VDD),
          .VSS            (VSS),
`endif
          .addr           ({1'b0, sp_addr[C0]}),
          .we             (sp_we[C0]),
          .wmask          (sp_wmask[C0]),
          .wdata          (sp_wdata[C0]),
          .rdata          (sp_rdata[C0]),
          .addr1_i        ({1'b1, sp_addr[C1]}),
          .we1_i          (sp_we[C1]),
          .wmask1_i       (sp_wmask[C1]),
          .wdata1_i       (sp_wdata[C1]),
          .rdata1_o       (sp_rdata[C1])
      );

      logic [CORE_MEM_W-1:0] ic_cpu0_addr;
      logic [CORE_MEM_W-1:0] ic_cpu1_addr;

      // Hard-partition cache rows: rows 0..127 -> Even Core (C0), rows 128..255 -> Odd Core (C1)
      // while preserving original imem_addr[9] in tag bit [9+1] so no core_id tag bit is needed
      assign ic_cpu0_addr = {imem_addr[C0][24:9], 1'b0, imem_addr[C0][8:0]};
      assign ic_cpu1_addr = {imem_addr[C1][24:9], 1'b1, imem_addr[C1][8:0]};

      icache #(
          .NUM_SETS  (256),
          .LINE_BYTES(4),
          .ADDR_WIDTH(CORE_MEM_W),
          .TDM_DUAL  (1)
      ) u_icache (
          .clk            (clk),
          .clk_2x         (clk_2x),
          .clk_div_en     (ic_clk_div_en),
          .hold_clk_div_en(ic_hold_clk_div_en),
          .rst_n          (ic_rst_n_1x),
          .rst_n_2x       (rst_n),
`ifdef USE_POWER_PINS
          .VDD            (VDD),
          .VSS            (VSS),
`endif
          .flush          (icache_flush[C0]),
          .cpu_addr_i     (ic_cpu0_addr),
          .cpu_valid_i    (imem_valid[C0]),
          .cpu_dout_o     (imem_rdata[C0]),
          .cpu_ready_o    (imem_ready[C0]),
          .ram_addr_o     (ic_ram_addr[C0]),
          .ram_rdata_i    (ic_ram_rdata[C0]),
          .ram_valid_o    (ic_ram_valid[C0]),
          .ram_ready_i    (ic_ram_ready[C0]),
          .flush1_i       (icache_flush[C1]),
          .cpu1_addr_i    (ic_cpu1_addr),
          .cpu1_valid_i   (imem_valid[C1]),
          .cpu1_dout_o    (imem_rdata[C1]),
          .cpu1_ready_o   (imem_ready[C1]),
          .ram1_addr_o    (ic_ram_addr[C1]),
          .ram1_rdata_i   (ic_ram_rdata[C1]),
          .ram1_valid_o   (ic_ram_valid[C1]),
          .ram1_ready_i   (ic_ram_ready[C1])
      );
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Fast Collective Interconnect (2-Cycle Registered-Input Shared ALU)
  // -------------------------------------------------------------------------
  logic [               3:0] coll_eff_mask    [0:NUM_CORES-1];
  logic [               1:0] coll_src_core    [0:NUM_CORES-1];
  logic [     NUM_CORES-1:0] coll_req;
  logic [     NUM_CORES-1:0] coll_group_rdy;
  logic [               1:0] coll_lead_core;
  logic [               3:0] coll_active_mask;
  logic [`COLL_OP_WIDTH-1:0] coll_active_op;
  logic [              31:0] coll_shared_res;

  (* keep *)logic [     NUM_CORES-1:0] coll_done_q;
  (* keep *)logic [               3:0] coll_mask_q;
  (* keep *)logic [`COLL_OP_WIDTH-1:0] coll_op_q;
  (* keep *)logic [              31:0] coll_data_q      [0:NUM_CORES-1];
  (* keep *)logic [               1:0] coll_src_q       [0:NUM_CORES-1];
  (* keep *)logic [              31:0] coll_cmp01_q;
  (* keep *)logic [              31:0] coll_cmp23_q;

  // Per-core pre-flipped comparator operands (depend only on local coll_op[c] and coll_data[c],
  // NOT on rd2/coll_meta/coll_group_rdy) so pairwise 32-bit comparisons ge_01 and ge_23 run
  // in parallel with rd2 regfile read and barrier matching in Stage 1.
  (* keep *)logic [              31:0] coll_cmp_in      [0:NUM_CORES-1];
  (* keep *)logic                      coll_ge_01;
  (* keep *)logic                      coll_ge_23;

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_coll_meta
      logic        c_signed_cmp;
      logic        c_min_cmp;
      logic [31:0] c_flip_mask;

      assign c_signed_cmp = (coll_op[c] == `COLL_MAX) || (coll_op[c] == `COLL_MIN);
      assign c_min_cmp = (coll_op[c] == `COLL_MIN) || (coll_op[c] == `COLL_MINU);
      assign c_flip_mask = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
      assign coll_cmp_in[c] = coll_data[c] ^ c_flip_mask;

      assign coll_eff_mask[c] = (coll_meta[c][3:0] == 4'b0000) ? 4'b1111 : coll_meta[c][3:0];
      assign coll_src_core[c] = coll_meta[c][5:4];
      assign coll_req[c]      = inst_vld[c] && is_coll[c] && (coll_op[c] != `COLL_CORE_ID) && !coll_done_q[c];
    end
  endgenerate

  assign coll_ge_01 = (coll_cmp_in[0] >= coll_cmp_in[1]);
  assign coll_ge_23 = (coll_cmp_in[2] >= coll_cmp_in[3]);

  always_comb begin
    for (int i = 0; i < NUM_CORES; i++) begin
      if (coll_req[i] && coll_eff_mask[i][i]) begin
        coll_group_rdy[i] = 1'b1;
        for (int k = 0; k < NUM_CORES; k++) begin
          if (coll_eff_mask[i][k] && (!coll_req[k] || (coll_eff_mask[k] != coll_eff_mask[i]))) begin
            coll_group_rdy[i] = 1'b0;
          end
        end
      end else begin
        coll_group_rdy[i] = 1'b0;
      end
    end

    if (coll_group_rdy[0]) begin
      coll_lead_core   = 2'd0;
      coll_active_mask = coll_eff_mask[0];
    end else if (coll_group_rdy[1]) begin
      coll_lead_core   = 2'd1;
      coll_active_mask = coll_eff_mask[1];
    end else if (coll_group_rdy[2]) begin
      coll_lead_core   = 2'd2;
      coll_active_mask = coll_eff_mask[2];
    end else if (coll_group_rdy[3]) begin
      coll_lead_core   = 2'd3;
      coll_active_mask = coll_eff_mask[3];
    end else begin
      coll_lead_core   = 2'd0;
      coll_active_mask = 4'b0000;
    end

    coll_active_op = coll_op[coll_lead_core];

    for (int i = 0; i < NUM_CORES; i++) begin
      if (coll_op[i] == `COLL_CORE_ID) begin
        coll_ready[i] = 1'b1;
      end else begin
        coll_ready[i] = coll_done_q[i];
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n_1x) begin
      coll_done_q  <= 4'b0000;
      coll_mask_q  <= 4'b0000;
      coll_op_q    <= {`COLL_OP_WIDTH{1'b0}};
      coll_cmp01_q <= 32'd0;
      coll_cmp23_q <= 32'd0;
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= 32'd0;
        coll_src_q[k]  <= 2'd0;
      end
    end else if (|coll_group_rdy) begin
      logic in_and_op;
      logic sel_c0;
      logic sel_c2;

      in_and_op = (coll_active_op == `COLL_AND);
      sel_c0    = coll_active_mask[0] && (!coll_active_mask[1] || coll_ge_01);
      sel_c2    = coll_active_mask[2] && (!coll_active_mask[3] || coll_ge_23);

      coll_done_q  <= coll_active_mask;
      coll_mask_q  <= coll_active_mask;
      coll_op_q    <= coll_active_op;
      coll_cmp01_q <= sel_c0 ? coll_cmp_in[0] : (coll_active_mask[1] ? coll_cmp_in[1] : 32'd0);
      coll_cmp23_q <= sel_c2 ? coll_cmp_in[2] : (coll_active_mask[3] ? coll_cmp_in[3] : 32'd0);
      for (int k = 0; k < NUM_CORES; k++) begin
        coll_data_q[k] <= coll_active_mask[k] ? coll_data[k] : {32{in_and_op}};
        coll_src_q[k]  <= coll_src_core[k];
      end
    end else begin
      coll_done_q <= 4'b0000;
    end
  end

  always_comb begin
    logic        is_signed_cmp;
    logic        is_min_cmp;
    logic [31:0] flip_mask;
    logic        ge_final;
    logic        sel_01;
    logic [31:0] k_best;

    is_signed_cmp = (coll_op_q == `COLL_MAX) || (coll_op_q == `COLL_MIN);
    is_min_cmp    = (coll_op_q == `COLL_MIN) || (coll_op_q == `COLL_MINU);
    flip_mask     = {is_signed_cmp ^ is_min_cmp, {31{is_min_cmp}}};

    ge_final      = (coll_cmp01_q >= coll_cmp23_q);
    sel_01        = (|coll_mask_q[1:0]) && (!(|coll_mask_q[3:2]) || ge_final);
    k_best        = sel_01 ? coll_cmp01_q : coll_cmp23_q;

    case (coll_op_q)
      `COLL_BARRIER: coll_shared_res = {28'd0, coll_mask_q};
      `COLL_ADD:
      coll_shared_res = (coll_data_q[0] + coll_data_q[1]) + (coll_data_q[2] + coll_data_q[3]);
      `COLL_MAX, `COLL_MIN, `COLL_MAXU, `COLL_MINU: coll_shared_res = k_best ^ flip_mask;
      `COLL_XOR:
      coll_shared_res = (coll_data_q[0] ^ coll_data_q[1]) ^ (coll_data_q[2] ^ coll_data_q[3]);
      `COLL_OR:
      coll_shared_res = (coll_data_q[0] | coll_data_q[1]) | (coll_data_q[2] | coll_data_q[3]);
      `COLL_AND:
      coll_shared_res = (coll_data_q[0] & coll_data_q[1]) & (coll_data_q[2] & coll_data_q[3]);
      `COLL_BALLOT:
      coll_shared_res = {
        28'd0,
        coll_data_q[3] != 32'd0,
        coll_data_q[2] != 32'd0,
        coll_data_q[1] != 32'd0,
        coll_data_q[0] != 32'd0
      };
      `COLL_ALLGATHER_B:
      coll_shared_res = {
        coll_data_q[3][7:0], coll_data_q[2][7:0], coll_data_q[1][7:0], coll_data_q[0][7:0]
      };
      default: coll_shared_res = 32'd0;
    endcase

    for (int i = 0; i < NUM_CORES; i++) begin
      logic [1:0] s;
      s = coll_src_q[i];
      case (coll_op[i])
        `COLL_CORE_ID: coll_rdata[i] = {30'd0, i[1:0]};
        `COLL_SHUFFLE: coll_rdata[i] = coll_data_q[s];
        `COLL_SCATTER_B: coll_rdata[i] = {24'd0, coll_data_q[s][i*8+:8]};
        default: coll_rdata[i] = coll_shared_res;
      endcase
    end
  end

  // -------------------------------------------------------------------------
  // 8-Port Round-Robin SDRAM Arbiter (Ports 0..3: LSU[0..3], Ports 4..7: IMiss[0..3])
  // Maps Core c's 26-bit local_addr[25:0] -> {local[25:21], c[1:0], local[20:0]}
  // -------------------------------------------------------------------------
  localparam integer NUM_ARB_PORTS = 8;

  logic                  port_valid      [0:NUM_ARB_PORTS-1];
  logic [MEM_ADDR_W-1:0] port_addr       [0:NUM_ARB_PORTS-1];
  logic [DATA_WIDTH-1:0] port_din        [0:NUM_ARB_PORTS-1];
  logic [           3:0] port_wmask      [0:NUM_ARB_PORTS-1];
  logic [CORE_MEM_W-1:0] imiss_local_addr[    0:NUM_CORES-1];

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_arb_ports
      localparam logic [1:0] CORE_BANK = c[1:0];

      // Recover original 26-bit fetch address from row-partitioned ic_ram_addr
      assign imiss_local_addr[c] = {1'b0, ic_ram_addr[c][25:10], ic_ram_addr[c][8:0]};

      // Port c: LSU[c]
      assign port_valid[c] = lsu_sdram_valid[c];
      assign port_addr[c] = {lsu_sdram_addr[c][25:21], CORE_BANK, lsu_sdram_addr[c][20:0]};
      assign port_din[c] = lsu_sdram_din[c];
      assign port_wmask[c] = lsu_sdram_wmask[c];

      // Port 4 + c: IMiss[c]
      assign port_valid[4+c] = ic_ram_valid[c];
      assign port_addr[4+c] = {imiss_local_addr[c][25:21], CORE_BANK, imiss_local_addr[c][20:0]};
      assign port_din[4+c] = 32'd0;
      assign port_wmask[4+c] = 4'b0000;
    end
  endgenerate

  logic                  arb_busy;
  (* keep *)logic [           2:0] arb_grant_q;
  logic [           2:0] rr_ptr;
  logic                  any_req;
  logic [           2:0] pick_idx;
  (* keep *)logic [MEM_ADDR_W-1:0] sdram_addr_q;
  logic [DATA_WIDTH-1:0] sdram_din_q;
  logic [           3:0] sdram_wmask_q;

  always_comb begin
    any_req  = 1'b0;
    pick_idx = rr_ptr;
    for (int p = 0; p < NUM_ARB_PORTS; p++) begin
      logic [2:0] idx;
      idx = rr_ptr + p[2:0];
      if (!any_req && port_valid[idx]) begin
        any_req  = 1'b1;
        pick_idx = idx;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n_1x) begin
      arb_busy      <= 1'b0;
      arb_grant_q   <= 3'd0;
      rr_ptr        <= 3'd0;
      sdram_addr_q  <= {MEM_ADDR_W{1'b0}};
      sdram_din_q   <= 32'd0;
      sdram_wmask_q <= 4'b0000;
    end else if (!arb_busy) begin
      if (any_req) begin
        arb_busy      <= 1'b1;
        arb_grant_q   <= pick_idx;
        sdram_addr_q  <= port_addr[pick_idx];
        sdram_din_q   <= port_din[pick_idx];
        sdram_wmask_q <= port_wmask[pick_idx];
      end
    end else begin
      if (sdram_ready || !port_valid[arb_grant_q]) begin
        arb_busy <= 1'b0;
        rr_ptr   <= arb_grant_q + 3'd1;
      end
    end
  end

  assign sdram_valid = arb_busy;
  assign sdram_addr  = sdram_addr_q;
  assign sdram_din   = sdram_din_q;
  assign sdram_wmask = sdram_wmask_q;

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_arb_resp
      localparam logic [2:0] LSU_PORT = c[2:0];
      localparam logic [2:0] IC_PORT = 3'd4 + c[2:0];

      assign lsu_sdram_dout[c]  = sdram_dout;
      assign lsu_sdram_ready[c] = arb_busy && (arb_grant_q == LSU_PORT) && sdram_ready;

      assign ic_ram_rdata[c]    = sdram_dout;
      assign ic_ram_ready[c]    = arb_busy && (arb_grant_q == IC_PORT) && sdram_ready;
    end
  endgenerate

  logic _unused_ok;
  assign _unused_ok = &{
    1'b0,
    imem_addr[0][31:25],
    imem_addr[1][31:25],
    imem_addr[2][31:25],
    imem_addr[3][31:25],
    ic_ram_addr[0][9],
    ic_ram_addr[1][9],
    ic_ram_addr[2][9],
    ic_ram_addr[3][9],
    lsu_resp_load[0],
    lsu_resp_load[1],
    lsu_resp_load[2],
    lsu_resp_load[3]
  };

endmodule

`default_nettype wire
