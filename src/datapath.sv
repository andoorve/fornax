// SPDX-FileCopyrightText: © 2025 XXX Authors
// SPDX-License-Identifier: Apache-2.0
//
// Top-level 4-core processor datapath integrating:
//   - 4 RV32 cores (fetch + backend + ctlpath + lsu)
//   - 2 shared 2x-clocked TDM 2 KB scratchpads (SMEM0 for Cores 0-1, SMEM1 for Cores 2-3; 256 rows/core)
//   - 2 shared 2x-clocked TDM instruction caches (I$0 for Cores 0-1, I$1 for Cores 2-3)
//   - Fast Collective Interconnect (collective.sv; custom-2 opcode OP_COLL = 7'h5B)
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
    input wire [31:0] entry_pc,  // reset PC for all cores, from mailbox RUN
`ifdef USE_POWER_PINS
    inout wire  VDD,
    inout wire  VSS,
`endif

    // SDRAM controller interface
    output logic [MEM_ADDR_W-1:0] sdram_addr,
    output logic [DATA_WIDTH-1:0] sdram_din,
    output logic [           3:0] sdram_wmask,
    output logic                  sdram_valid,
    output logic                  sdram_burst4,
    input  logic [DATA_WIDTH-1:0] sdram_dout,
    input  logic                  sdram_ready,

    // NET ring MMIO window (NET_RING.md §6): ordinary LW/SW at
    // 0xF000_0000 + offset 0x00..0x18, decoded here and routed to the
    // ring NI through a dedicated port (never through the SDRAM
    // controller). The decode ORs the issuing core's ID into the port,
    // which is what makes the per-core NET_TX_DATA/NET_RX_DATA aliases
    // work. One request in flight; round-robin between cores.
    output logic                  net_req_valid,
    output logic [           1:0] net_req_core,
    output logic                  net_req_we,
    output logic [           2:0] net_req_addr,   // word offset 0..6
    output logic [DATA_WIDTH-1:0] net_req_wdata,
    input  logic                  net_resp,       // 1-clk_cpu pulse
    input  logic [DATA_WIDTH-1:0] net_rdata,

    // Per-lane halted state and drained datapath status
    output logic [NUM_CORES-1:0] cores_halted,
    output logic                 quiescent
);

  // -------------------------------------------------------------------------
  // Per-core signals
  // -------------------------------------------------------------------------
  logic [              31:0] imem_addr      [0:NUM_CORES-1];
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
  logic [     NUM_CORES-1:0] inst_vld;
  logic [              31:0] inst           [0:NUM_CORES-1];
  logic [              31:0] pc             [0:NUM_CORES-1];

  logic [               2:0] funct3         [0:NUM_CORES-1];
  logic                      reg_wen_dec    [0:NUM_CORES-1];
  logic                      reg_wen        [0:NUM_CORES-1];
  logic [               2:0] wb_sel         [0:NUM_CORES-1];
  logic                      is_branch      [0:NUM_CORES-1];
  logic                      is_jal         [0:NUM_CORES-1];
  logic                      is_jalr        [0:NUM_CORES-1];
  logic                      is_load        [0:NUM_CORES-1];
  logic                      is_store       [0:NUM_CORES-1];
  logic                      is_scratchpad  [0:NUM_CORES-1];
  logic                      is_fence_i     [0:NUM_CORES-1];
  logic                      is_halt        [0:NUM_CORES-1];
  logic [     NUM_CORES-1:0] is_coll;
  logic [NUM_CORES-1:0][`COLL_OP_WIDTH-1:0] coll_op;
  logic [NUM_CORES-1:0][              31:0] coll_data;
  logic [NUM_CORES-1:0][               5:0] coll_meta;
  logic [NUM_CORES-1:0][              31:0] coll_rdata;
  logic [     NUM_CORES-1:0] coll_ready;
  logic [     NUM_CORES-1:0] is_fpu;
  logic [     NUM_CORES-1:0] fpu_busy;
  logic [     NUM_CORES-1:0] fpu_done;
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

  // NET-window decode: non-scratchpad LSU traffic with addr[31:28]==0xF
  // goes to the ring NI instead of the SDRAM arbiter (fixed latency).
  logic                      is_net         [0:NUM_CORES-1];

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

      // Halted-lane state: latched on the first halt presentation, then the
      // lane is frozen: the halt redirect empties the fetch slot and the
      // gated imem_ready keeps the parked bus from creeping (no re-latch).
      // The cache suppresses new misses but completes outstanding refills.
      // Cleared by core reset (new RUN / external reset / host HALT).
      logic halted_q;
      always_ff @(posedge clk) begin
        if (!core_rst_n) halted_q <= 1'b0;
        else if (inst_vld[c] && is_halt[c]) halted_q <= 1'b1;
      end
      assign cores_halted[c] = halted_q;

      fetch u_fetch (
          .clk          (clk),
          .rst_n        (core_rst_n),
          .stall        (stall[c]),
          .branch_taken (branch_taken[c]),
          .branch_target(branch_target[c]),
          .imem_addr    (imem_addr[c]),
          .imem_rdata   (imem_rdata[c]),
          .imem_ready   (imem_ready[c] && !halted_q),
          .inst_vld     (inst_vld[c]),
          .inst         (inst[c]),
          .pc           (pc[c]),
          .entry_pc     (entry_pc)
      );

      backend u_backend (
          .clk          (clk),
          .rst_n        (core_rst_n),
          .inst         (inst[c]),
          .pc           (pc[c]),
          .inst_vld     (inst_vld[c]),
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
          .is_halt      (is_halt[c]),
          .is_coll      (is_coll[c]),
          .coll_op      (coll_op[c]),
          .coll_data    (coll_data[c]),
          .coll_meta    (coll_meta[c]),
          .is_fpu       (is_fpu[c]),
          .fpu_busy     (fpu_busy[c]),
          .fpu_done     (fpu_done[c]),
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
          .is_halt       (is_halt[c]),
          .is_coll       (is_coll[c]),
          .coll_ready    (coll_ready[c]),
          .is_fpu        (is_fpu[c]),
          .fpu_busy      (fpu_busy[c]),
          .fpu_done      (fpu_done[c]),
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

      icache #(
          .NUM_SETS  (64),
          .LINE_BYTES(16),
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
          .cpu_halted_i   (cores_halted[C0]),
          .cpu_addr_i     (imem_addr[C0][CORE_MEM_W-1:0]),
          .cpu_dout_o     (imem_rdata[C0]),
          .cpu_ready_o    (imem_ready[C0]),
          .ram_addr_o     (ic_ram_addr[C0]),
          .ram_rdata_i    (ic_ram_rdata[C0]),
          .ram_valid_o    (ic_ram_valid[C0]),
          .ram_ready_i    (ic_ram_ready[C0]),
          .flush1_i       (icache_flush[C1]),
          .cpu1_halted_i  (cores_halted[C1]),
          .cpu1_addr_i    (imem_addr[C1][CORE_MEM_W-1:0]),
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
  // Fast Collective Interconnect (collective.sv)
  // -------------------------------------------------------------------------
  collective #(
      .NUM_CORES(NUM_CORES)
  ) u_collective (
      .clk       (clk),
      .rst_n     (rst_n_1x),
      .inst_vld  (inst_vld),
      .is_coll   (is_coll),
      .coll_op   (coll_op),
      .coll_data (coll_data),
      .coll_meta (coll_meta),
      .coll_rdata(coll_rdata),
      .coll_ready(coll_ready)
  );

  // -------------------------------------------------------------------------
  // 8-Port Round-Robin SDRAM Arbiter (Ports 0..3: LSU[0..3], Ports 4..7: IMiss[0..3])
  // Maps Core c's 26-bit local_addr[25:0] -> {local[25:21], c[1:0], local[20:0]}
  // -------------------------------------------------------------------------
  localparam integer NUM_ARB_PORTS = 8;

  // wire (not logic) so testbenches can force-drive the arbiter ports directly
  wire                   port_valid      [0:NUM_ARB_PORTS-1];
  wire [MEM_ADDR_W-1:0]  port_addr       [0:NUM_ARB_PORTS-1];
  wire [DATA_WIDTH-1:0]  port_din        [0:NUM_ARB_PORTS-1];
  wire [           3:0]  port_wmask      [0:NUM_ARB_PORTS-1];

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_arb_ports
      localparam logic [1:0] CORE_BANK = c[1:0];

      // Port c: LSU[c] (NET-window requests never reach the arbiter)
      assign port_valid[c] = lsu_sdram_valid[c] && !is_net[c];
      assign port_addr[c] = {lsu_sdram_addr[c][25:21], CORE_BANK, lsu_sdram_addr[c][20:0]};
      assign port_din[c] = lsu_sdram_din[c];
      assign port_wmask[c] = lsu_sdram_wmask[c];

      // Port 4 + c: IMiss[c]
      assign port_valid[4+c] = ic_ram_valid[c];
      assign port_addr[4+c] = {ic_ram_addr[c][25:21], CORE_BANK, ic_ram_addr[c][20:0]};
      assign port_din[4+c] = 32'd0;
      assign port_wmask[4+c] = 4'b0000;
    end
  endgenerate

  // Packed observability alias (unpacked arrays don't reach the VCD)
  logic [NUM_ARB_PORTS-1:0] port_valid_bus;
  always_comb begin
    for (int p = 0; p < NUM_ARB_PORTS; p++) port_valid_bus[p] = port_valid[p];
  end


  logic                  arb_busy;
  (* keep *)logic [           2:0] arb_grant_q;
  logic [           1:0] arb_burst_cnt;
  logic                  sdram_burst4_q;
  logic [           2:0] rr_ptr;
  logic                  any_req;
  logic [           2:0] pick_idx;
  // RR with demand-over-prefetch priority plus a starvation escape: LSU ports
  // (stores/loads) outrank IMiss ports (speculative fills); RR pointer breaks
  // ties within a rank. A port waiting >= ESC_THRESH cycles escapes its rank
  // and beats everything but higher-ranked escapees, so IMiss can never be
  // starved by continuous LSU traffic.
  localparam integer ESC_W = 8;
  localparam logic [ESC_W-1:0] ESC_THRESH = 8'd64;
  (* keep *)logic [ESC_W-1:0] esc_wait      [0:NUM_ARB_PORTS-1];
  logic [1:0] pick_rank;
  logic [1:0] esc_rank;

  // Packed observability alias (unpacked arrays don't reach the VCD)
  logic [NUM_ARB_PORTS*ESC_W-1:0] esc_wait_bus;
  always_comb begin
    for (int p = 0; p < NUM_ARB_PORTS; p++)
      esc_wait_bus[p*ESC_W +: ESC_W] = esc_wait[p];
  end
  (* keep *)logic [MEM_ADDR_W-1:0] sdram_addr_q;
  logic [DATA_WIDTH-1:0] sdram_din_q;
  logic [           3:0] sdram_wmask_q;

  // Rank = {escaped, !is_ic}; strictly-greater compare only, so equal ranks
  // keep RR scan order (first valid port from rr_ptr wins).
  always_comb begin
    any_req   = 1'b0;
    pick_idx  = rr_ptr;
    pick_rank = '0;
    for (int p = 0; p < NUM_ARB_PORTS; p++) begin
      logic [2:0] idx;
      idx = rr_ptr + p[2:0];
      if (port_valid[idx]) begin
        esc_rank = {esc_wait[idx] >= ESC_THRESH, ~idx[2]};
        if (!any_req || esc_rank > pick_rank) begin
          any_req   = 1'b1;
          pick_idx  = idx;
          pick_rank = esc_rank;
        end
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n_1x) begin
      arb_busy       <= 1'b0;
      arb_grant_q    <= 3'd0;
      arb_burst_cnt  <= 2'd0;
      sdram_burst4_q <= 1'b0;
      rr_ptr         <= 3'd0;
      sdram_addr_q   <= {MEM_ADDR_W{1'b0}};
      sdram_din_q    <= 32'd0;
      sdram_wmask_q  <= 4'b0000;
      for (int p = 0; p < NUM_ARB_PORTS; p++) esc_wait[p] <= '0;
    end else begin
      for (int p = 0; p < NUM_ARB_PORTS; p++) begin
        if ((arb_busy && (arb_grant_q == 3'(p))) || !port_valid[p]) begin
          esc_wait[p] <= '0;
        end else if (!(&esc_wait[p])) begin
          esc_wait[p] <= esc_wait[p] + 1'b1;
        end
      end
      if (!arb_busy) begin
        if (any_req) begin
          arb_busy       <= 1'b1;
          arb_grant_q    <= pick_idx;
          arb_burst_cnt  <= 2'd0;
          sdram_burst4_q <= pick_idx[2];
          sdram_addr_q   <= port_addr[pick_idx];
          sdram_din_q    <= port_din[pick_idx];
          sdram_wmask_q  <= port_wmask[pick_idx];
          esc_wait[pick_idx] <= '0;
        end
      end else begin
        if (!port_valid[arb_grant_q]) begin
          arb_busy       <= 1'b0;
          sdram_burst4_q <= 1'b0;
          rr_ptr         <= arb_grant_q + 3'd1;
        end else if (sdram_ready) begin
          if (sdram_burst4_q && (arb_burst_cnt != 2'd3)) begin
            arb_burst_cnt     <= arb_burst_cnt + 2'd1;
            sdram_addr_q[3:2] <= arb_burst_cnt + 2'd1;
          end else begin
            arb_busy       <= 1'b0;
            sdram_burst4_q <= 1'b0;
            rr_ptr         <= arb_grant_q + 3'd1;
          end
        end
      end
    end
  end

  assign sdram_valid  = arb_busy;
  assign sdram_burst4 = sdram_burst4_q;
  assign sdram_addr   = sdram_addr_q;
  assign sdram_din    = sdram_din_q;
  assign sdram_wmask  = sdram_wmask_q;

  // NET window arbiter: grant one core at a time; the request is held
  // until the fixed-latency NI response pulse.
  logic       net_busy;
  logic [1:0] net_g;

  always_ff @(posedge clk) begin
    if (!rst_n_1x) begin
      net_busy <= 1'b0;
      net_g    <= 2'd0;
    end else if (!net_busy) begin
      for (int ci = 0; ci < NUM_CORES; ci++) begin
        if (!net_busy && is_net[ci]) begin
          net_busy <= 1'b1;
          net_g    <= ci[1:0];
        end
      end
    end else if (net_resp) begin
      net_busy <= 1'b0;
    end
  end

  always_comb begin
    for (int ci = 0; ci < NUM_CORES; ci++) begin
      is_net[ci] = lsu_sdram_valid[ci] && (lsu_addr[ci][31:28] == 4'hF);
    end
  end

  assign net_req_valid = net_busy;
  assign net_req_core  = net_g;
  assign net_req_we    = |lsu_sdram_wmask[net_g];
  assign net_req_addr  = lsu_sdram_addr[net_g][4:2];
  assign net_req_wdata = lsu_sdram_din[net_g];

  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_arb_resp
      localparam logic [2:0] LSU_PORT = c[2:0];
      localparam logic [2:0] IC_PORT = 3'd4 + c[2:0];

      // A NET-window request is answered by the NI port, never by the
      // SDRAM arbiter (which excludes it above).
      assign lsu_sdram_dout[c]  = (net_busy && (net_g == c[1:0]) && net_resp) ? net_rdata : sdram_dout;
      assign lsu_sdram_ready[c] = (net_busy && (net_g == c[1:0]) && net_resp) ||
                                  (arb_busy && (arb_grant_q == LSU_PORT) && sdram_ready);

      assign ic_ram_rdata[c]    = sdram_dout;
      assign ic_ram_ready[c]    = arb_busy && (arb_grant_q == IC_PORT) && sdram_ready;
    end
  endgenerate

  // Halted lanes cannot start new cache misses. Wait for every accepted refill,
  // LSU request and arbiter transaction, including the final response beat.
  // Register before crossing to the SDRAM/NET clock domain.
  logic quiescent_next;
  always_comb begin
    quiescent_next = (&cores_halted) && !arb_busy && !net_busy;
    for (int i = 0; i < NUM_CORES; i++) begin
      if (ic_ram_valid[i] || lsu_sdram_valid[i]) quiescent_next = 1'b0;
    end
  end
  always_ff @(posedge clk) begin
    if (!rst_n_1x) quiescent <= 1'b0;
    else quiescent <= quiescent_next;
  end

  logic _unused_ok;
  assign _unused_ok = &{
    1'b0,
    port_valid_bus,
    imem_addr[0][31:26],
    imem_addr[1][31:26],
    imem_addr[2][31:26],
    imem_addr[3][31:26],
    lsu_resp_load[0],
    lsu_resp_load[1],
    lsu_resp_load[2],
    lsu_resp_load[3]
  };

endmodule

`default_nettype wire
