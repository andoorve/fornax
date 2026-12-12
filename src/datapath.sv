// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Top-level 4-core processor datapath integrating:
//   - 4 RV32 cores (fetch + backend + ctlpath + lsu) with peer-mask cohorts
//   - 2 shared 2x-clocked TDM 2 KB scratchpads (SMEM0 for Cores 0-1, SMEM1 for Cores 2-3; 256 rows/core)
//   - ONE shared 1x-clocked instruction cache fed by a broadcast fetch arbiter
//     (SHARED_FETCH_PLAN.md §2): the arbiter drives one leader core's imem_addr
//     to the I$; on a certified word every core whose previous-cycle address
//     matched receives imem_ready. Cohort masks keep lanes executing the same
//     PC in cycle-lockstep across asymmetric LSU/SDRAM stalls.
//   - Fast Collective Interconnect (collective.sv; custom-2 opcode OP_COLL = 7'h5B)
//   - 5-port Round-Robin SDRAM arbiter: ports 0..3 = LSU[0..3] (bank = core id),
//     port 4 = the single IMiss refill port (fixed code bank 0)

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

  logic [    CORE_MEM_W-1:0] ic_ram_addr;
  logic                      ic_ram_valid;
  logic                      ic_ram_ready;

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
  logic                      lsu_sdram_is_net[0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] lsu_sdram_din  [0:NUM_CORES-1];
  logic [               3:0] lsu_sdram_wmask[0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] lsu_sdram_dout [0:NUM_CORES-1];
  logic                      lsu_sdram_ready[0:NUM_CORES-1];

  // NET-window decode: non-scratchpad LSU traffic with addr[31:28]==0xF
  // goes to the ring NI instead of the SDRAM arbiter (fixed latency).
  logic                      is_net         [0:NUM_CORES-1];

  // ---------------------------------------------------------------------
  // Peer-mask cohort layer (SHARED_FETCH_PLAN.md §2): 20 FFs. Every lane c
  // tracks the peers locked with it (cohort_mask_q[c], reset 4'b1111) and a
  // waiting flag (lane_done_q). Cohort members share identical fetch state
  // and issue each instruction on the same cycle; a lane that completes an
  // ordinary (hardware-bounded-latency) instruction before its mates retires
  // once (inst_vld_exec=0) and holds fetch_stall until the whole mask is
  // done. Collectives bypass the wait (their latency is software-bounded).
  // ---------------------------------------------------------------------
  logic [NUM_CORES-1:0] inst_vld_exec;      // once-only execution valid
  logic [NUM_CORES-1:0] lane_done_q;        // retired current inst, waiting on peers
  logic [NUM_CORES*NUM_CORES-1:0] cohort_mask_q;  // lane c mask = [c*4 +: 4]
  logic [NUM_CORES-1:0] lane_complete_now;
  logic [NUM_CORES-1:0] lane_done_any;
  logic [NUM_CORES-1:0] halted_next;
  logic [NUM_CORES-1:0] core_br_taken;
  logic [NUM_CORES-1:0] eff_br_taken;
  logic [31:0]          fall_pc          [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] fall_park;
  logic [31:0]          eff_next_pc      [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] cohort_release;
  logic [NUM_CORES-1:0] releasing_live;
  logic [NUM_CORES-1:0] releasing_any;
  logic [NUM_CORES*NUM_CORES-1:0] next_mask;
  /* verilator lint_off UNUSEDSIGNAL */
  logic [NUM_CORES-1:0] cross_join;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [NUM_CORES*NUM_CORES-1:0] pair_match;
  logic [NUM_CORES*NUM_CORES-1:0] fall_pair_ok;
  logic [NUM_CORES*NUM_CORES-1:0] fall_join_pair;
  logic [NUM_CORES-1:0] fall_join;
  logic [NUM_CORES*NUM_CORES-1:0] pair_new;
  logic [NUM_CORES-1:0] fetch_stall;
  logic [NUM_CORES-1:0] fetch_br_taken;
  logic [31:0]          fetch_br_target  [0:NUM_CORES-1];
  logic [NUM_CORES-1:0] icache_flush_bus;
  logic                 icache_flush_any;


  logic [     SP_ADDR_W-1:0] sp_addr        [0:NUM_CORES-1];
  logic                      sp_we          [0:NUM_CORES-1];
  logic [               3:0] sp_wmask       [0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] sp_wdata       [0:NUM_CORES-1];
  logic [    DATA_WIDTH-1:0] sp_rdata       [0:NUM_CORES-1];

  // Synchronize reset into 1x clk_cpu domain: single clk_PAD -> clk_cpu entry FF
  // (rst_n_1x), fanned to rst_n_sync and per-core core_rst_n strictly inside clk_cpu
  // so all 4 cores, icache, collective, and arbiters release on the exact same edge
  // regardless of clk_PAD -> clk_cpu insertion skew.
  (* keep *)logic                      rst_n_1x;
  (* keep *)logic                      rst_n_sync;
  always_ff @(posedge clk) begin
    rst_n_1x   <= rst_n;
    rst_n_sync <= rst_n_1x;
  end

  logic sva_en;
  always_ff @(posedge clk) sva_en <= (rst_n_sync === 1'b1);

  // -------------------------------------------------------------------------
  // 4 Compute Cores + Private 1 KB Scratchpads
  // -------------------------------------------------------------------------
  genvar c;
  generate
    for (c = 0; c < NUM_CORES; c++) begin : gen_core
      (* keep *) logic core_rst_n;
      always_ff @(posedge clk) begin
        core_rst_n <= rst_n_1x;
      end

      // Halted-lane state: latched when the halt instruction retires (once
      // only, via lane_complete_now), then the lane is frozen: the gated
      // imem_ready keeps the parked bus from creeping (no re-latch) and
      // lane_done_any / the halted_next strip remove it from all cohort
      // masks, so live peers are never blocked. Cleared by core reset.
      logic halted_q;
      always_ff @(posedge clk) begin
        if (!core_rst_n) halted_q <= 1'b0;
        else if (lane_complete_now[c] && is_halt[c]) halted_q <= 1'b1;
      end
      assign cores_halted[c] = halted_q;

      // Once-only execution gating: while the lane waits for cohort peers
      // (or is halted) decode/execute side effects are suppressed.
      assign inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c];

      logic [19:0] rf_rs1_rep_c, rf_rs2_rep_c;

      fetch u_fetch (
          .clk          (clk),
          .rst_n        (core_rst_n),
          .stall        (fetch_stall[c]),
          .branch_taken (fetch_br_taken[c]),
          .branch_target(fetch_br_target[c]),
          .imem_addr    (imem_addr[c]),
          .imem_rdata   (imem_rdata[c]),
          .imem_ready   (imem_ready[c] && !halted_q),
          .inst_vld     (inst_vld[c]),
          .inst         (inst[c]),
          .rf_rs1_rep   (rf_rs1_rep_c),
          .rf_rs2_rep   (rf_rs2_rep_c),
          .pc           (pc[c]),
          .entry_pc     (entry_pc)
      );

      backend u_backend (
          .clk          (clk),
          .rst_n        (core_rst_n),
          .inst         (inst[c]),
          .rf_rs1_rep   (rf_rs1_rep_c),
          .rf_rs2_rep   (rf_rs2_rep_c),
          .pc           (pc[c]),
          .inst_vld     (inst_vld_exec[c]),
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
          .inst_vld      (inst_vld_exec[c]),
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
          .sdram_is_net  (lsu_sdram_is_net[c]),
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
  // 2 Shared 2x-Clocked TDM 2 KB Scratchpads (SMEM0: Cores 0-1, SMEM1: Cores 2-3)
  //   First 256 rows ({1'b0, sp_addr}) -> Even Core; Next 256 rows ({1'b1, sp_addr}) -> Odd Core
  // -------------------------------------------------------------------------
  genvar g;
  generate
    for (g = 0; g < 2; g++) begin : gen_smem
      localparam integer C0 = 2 * g;
      localparam integer C1 = 2 * g + 1;

      (* keep *)logic sp_clk_div_en;
      (* keep *)logic sp_hold_clk_div_en;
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
`else
      always_ff @(posedge clk_2x) begin
        sp_clk_div_en      <= tdm_div_en_d;
        sp_hold_clk_div_en <= tdm_div_en_d;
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
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Single 1x-clocked shared I$ + broadcast fetch arbiter (SHARED_FETCH_PLAN.md §2)
  //
  // The arbiter drives one leader core's imem_addr to the icache. The icache's
  // skew-1 certified-ready contract is preserved: cpu_ready_o certifies
  // cpu_dout_o for the cpu_addr_i driven on the previous clk edge.
  // addr_match_q[c] latches (imem_addr[c] == ic_addr) before the edge, so on
  // the certification cycle imem_ready[c] broadcasts the word to every live
  // core that drove the served address — independent of which core is leader
  // now. Converged streams rotate the leader with an unchanged cpu_addr,
  // preserving the icache's p0_cont lineage at 1 inst/core/cycle; divergent
  // streams amortize the skew-1 switch penalty over a 4-delivery quantum.
  // -------------------------------------------------------------------------
  logic [31:0]          ic_dout;
  logic                 ic_ready;
  logic [CORE_MEM_W-1:0] ic_addr;

  (* keep *)logic [1:0] leader_q;   // currently selected core
  (* keep *)logic [1:0] rr_ptr_q;   // round-robin scan start cursor
  (* keep *)logic [1:0] quantum_q;  // certified deliveries in current quantum (0..3)
  (* keep *)logic [NUM_CORES-1:0] addr_match_q;  // per-core match latched before the edge
  logic [NUM_CORES-1:0] fetch_req;
  logic [1:0]           next_leader;
  logic                 leader_found;
  logic                 leader_holding;
  logic                 leader_served;

  // A lane is eligible if alive and able to accept a fetched word. Cohort
  // waiting lanes (fetch_stall=1) stay ineligible: their bus is parked at
  // `want` and the certified word stays at the icache for 0-cycle wakeup.
  genvar ga;
  generate
    for (ga = 0; ga < NUM_CORES; ga++) begin : gen_freq
      assign fetch_req[ga] = !cores_halted[ga] && (!inst_vld[ga] || !fetch_stall[ga]);
    end
  endgenerate

  // First eligible core scanning circularly from rr_ptr_q: rotate the request
  // vector so rr_ptr_q maps to bit 0, then take the lowest set bit.
  logic [NUM_CORES-1:0] req_rot;
  logic [1:0]           sel;
  always_comb begin
    case (rr_ptr_q)
      2'd0:    req_rot = fetch_req;
      2'd1:    req_rot = {fetch_req[0], fetch_req[3:1]};
      2'd2:    req_rot = {fetch_req[1:0], fetch_req[3:2]};
      default: req_rot = {fetch_req[2:0], fetch_req[3]};
    endcase
  end
  assign leader_found = |req_rot;
  always_comb begin
    if (req_rot[0])      sel = 2'd0;
    else if (req_rot[1]) sel = 2'd1;
    else if (req_rot[2]) sel = 2'd2;
    else                 sel = 2'd3;
  end
  assign next_leader = rr_ptr_q + sel;

  // icache is mid-refill (S_MREQ) iff its DRAM request port is valid.
  assign leader_holding = fetch_req[leader_q] && (!ic_ready || ic_ram_valid);
  // Certified delivery to the current leader (word on the bus is the leader's
  // previous-cycle address).
  assign leader_served  = ic_ready && addr_match_q[leader_q];

  assign ic_addr = imem_addr[leader_q][CORE_MEM_W-1:0];

  always_ff @(posedge clk) begin
    if (!rst_n_sync) begin
      leader_q     <= 2'd0;
      rr_ptr_q     <= 2'd0;
      quantum_q    <= 2'd0;
      addr_match_q <= '0;
    end else begin
      for (int ci = 0; ci < NUM_CORES; ci++) begin
        addr_match_q[ci] <= (imem_addr[ci][CORE_MEM_W-1:0] == ic_addr);
      end
      if (leader_holding) begin
        // Skew-1 hold rule: never switch address lineage mid-delivery/refill.
      end else if (leader_found &&
                   (!fetch_req[leader_q] ||
                    (leader_served && (quantum_q == 2'd3)))) begin
        leader_q  <= next_leader;
        rr_ptr_q  <= next_leader + 2'd1;
        quantum_q <= 2'd0;
      end else if (leader_served) begin
        quantum_q <= quantum_q + 2'd1;
      end
    end
  end

  icache #(
      .NUM_SETS  (64),
      .LINE_BYTES(16),
      .ADDR_WIDTH(CORE_MEM_W)
  ) u_icache (
      .clk         (clk),
      .rst_n       (rst_n_sync),
`ifdef USE_POWER_PINS
      .VDD         (VDD),
      .VSS         (VSS),
`endif
      .flush       (icache_flush_any),
      .cpu_halted_i(&cores_halted),
      .cpu_addr_i  (ic_addr),
      .cpu_dout_o  (ic_dout),
      .cpu_ready_o (ic_ready),
      .ram_addr_o  (ic_ram_addr),
      .ram_rdata_i (sdram_dout),
      .ram_valid_o (ic_ram_valid),
      .ram_ready_i (ic_ram_ready)
  );

  // Broadcast response: every live core whose previous-cycle address matched
  // the served one accepts the certified word.
  genvar gi;
  generate
    for (gi = 0; gi < NUM_CORES; gi++) begin : gen_imem_resp
      assign imem_rdata[gi] = ic_dout;
      assign imem_ready[gi] = ic_ready && !cores_halted[gi] && addr_match_q[gi];
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Peer-mask cohort control (SHARED_FETCH_PLAN.md §2, ~60 lines).
  // Written as genvar-based continuous assigns (constant indexing only):
  // iverilog's always_comb sensitivity inference is unreliable for loops with
  // variable-indexed array reads, which showed up as stale release/mask
  // values in simulation.
  // Per-lane release/wait computation, as genvar continuous assigns with
  // constant indexing (iverilog @(*)/always_comb do not infer sensitivity to
  // logic-array element reads, which silently produced stale values).
  genvar gc, gk;
  generate
    for (gc = 0; gc < NUM_CORES; gc++) begin : gen_cohort_comb
      assign lane_complete_now[gc] = inst_vld_exec[gc] && !stall[gc];
      assign lane_done_any[gc]     = lane_done_q[gc] || lane_complete_now[gc] || cores_halted[gc];
      assign halted_next[gc]       = cores_halted[gc] || (lane_complete_now[gc] && is_halt[gc]);
      assign core_br_taken[gc]     = branch_taken[gc];
      // A waiting lane already retired its (is_mem, br_taken=0) instruction;
      // its join PC is the fall-through.
      assign eff_br_taken[gc]      = !lane_done_q[gc] && core_br_taken[gc];
      assign fall_pc[gc]           = pc[gc] + 32'd4;
      assign fall_park[gc]         = (imem_addr[gc] == fall_pc[gc]);
      assign eff_next_pc[gc]       = eff_br_taken[gc] ? branch_target[gc] : fall_pc[gc];
      // Collective bypass: coll_ready is software-bounded (the group
      // completes only when every lane in its effective mask arrives, and
      // masked lanes may sit in other cohorts), so waiting on it from inside
      // a cohort could form a circular wait. Retire on own coll_ready and
      // rejoin via the next-PC partition.
      assign cohort_release[gc]    = (inst_vld_exec[gc] && is_coll[gc])
                                     ? lane_complete_now[gc]
                                     : ((cohort_mask_q[gc*NUM_CORES +: NUM_CORES] & lane_done_any)
                                        == cohort_mask_q[gc*NUM_CORES +: NUM_CORES]);
      assign releasing_live[gc]    = cohort_release[gc] &&
                                     (lane_done_q[gc] || lane_complete_now[gc]) && !halted_next[gc];
      assign fetch_stall[gc]       = !cohort_release[gc];
      assign fetch_br_target[gc]   = eff_next_pc[gc];
      // Redirect depends only on own branch or fall-through cross-join (a taken
      // branch already redirects, so taken-branch joins cannot alter redirect).
      assign fetch_br_taken[gc]    = cohort_release[gc] && (eff_br_taken[gc] || fall_join[gc]);
      assign icache_flush_bus[gc]  = icache_flush[gc];
    end
    // Next-cohort partition over the releasing lanes. Same-cohort mates merge
    // on equal eff_next_pc + equal branch decision (identical fetch state
    // already holds). Cross-cohort joins additionally require a compatible
    // fetch phase (both parked at the join PC, or both redirected to it),
    // which matches same-PC barrier exits and synchronized branches while
    // declining premature merges between a prefetched fall-through and a
    // branch redirect.
    for (gc = 0; gc < NUM_CORES; gc++) begin : gen_pair_a
      for (gk = 0; gk < NUM_CORES; gk++) begin : gen_pair_b
        // Precomputed fall-through pair geometry (depends only on registered
        // pc/imem_addr/cohort_mask_q, off the branch-resolution critical path).
        assign fall_pair_ok[gc*NUM_CORES + gk] = (gc != gk) && !cohort_mask_q[gc*NUM_CORES + gk] &&
                                    (fall_pc[gk] == fall_pc[gc]) &&
                                    (fall_park[gc] == fall_park[gk]);
        assign fall_join_pair[gc*NUM_CORES + gk] = fall_pair_ok[gc*NUM_CORES + gk] &&
                                    releasing_live[gc] && releasing_live[gk] &&
                                    !eff_br_taken[gc] && !eff_br_taken[gk];
        assign pair_match[gc*NUM_CORES + gk] = (gc != gk) && releasing_live[gc] && releasing_live[gk] &&
                                    (eff_next_pc[gk] == eff_next_pc[gc]) &&
                                    (eff_br_taken[gk] == eff_br_taken[gc]) &&
                                    (cohort_mask_q[gc*NUM_CORES + gk] ||
                                     ((imem_addr[gc] == eff_next_pc[gc]) ==
                                      (imem_addr[gk] == eff_next_pc[gk])));
        assign pair_new[gc*NUM_CORES + gk] = pair_match[gc*NUM_CORES + gk] && !cohort_mask_q[gc*NUM_CORES + gk];
      end
      assign next_mask[gc*NUM_CORES +: NUM_CORES] =
                   releasing_live[gc] ? (({{(NUM_CORES-1){1'b0}},1'b1} << gc)
                                        | pair_match[gc*NUM_CORES +: NUM_CORES]) : '0;
      assign cross_join[gc] = |pair_new[gc*NUM_CORES +: NUM_CORES];
      assign fall_join[gc]  = |fall_join_pair[gc*NUM_CORES +: NUM_CORES];
    end
  endgenerate

  assign icache_flush_any = |icache_flush_bus;
  assign releasing_any    = releasing_live;  // per-lane bus, not a scalar reduction

  genvar gs;
  generate
    for (gs = 0; gs < NUM_CORES; gs++) begin : gen_cohort_seq
      always_ff @(posedge clk) begin
        if (!rst_n_sync) begin
          cohort_mask_q[gs*NUM_CORES +: NUM_CORES] <= {NUM_CORES{1'b1}};
          lane_done_q[gs] <= 1'b0;
        end else if (releasing_live[gs]) begin
          cohort_mask_q[gs*NUM_CORES +: NUM_CORES] <= next_mask[gs*NUM_CORES +: NUM_CORES];
          lane_done_q[gs] <= 1'b0;
        end else begin
          // Strip bypass-released (collective) and halted mates so the masks
          // keep forming a disjoint partition over live lanes.
          cohort_mask_q[gs*NUM_CORES +: NUM_CORES] <=
              cohort_mask_q[gs*NUM_CORES +: NUM_CORES] & ~releasing_any & ~halted_next;
          if (lane_complete_now[gs] && !cohort_release[gs] && !halted_next[gs]) begin
            lane_done_q[gs] <= 1'b1;
          end else if (cohort_release[gs]) begin
            lane_done_q[gs] <= 1'b0;
          end
        end
      end
    end
  endgenerate

`ifndef USE_GF180_HARD_CELLS
  // Simulation-only cohort invariants (SHARED_FETCH_PLAN.md §4).
  always @(posedge clk) begin
    if (sva_en === 1'b1) begin
      for (int ci = 0; ci < NUM_CORES; ci++) begin
        if (lane_complete_now[ci] && !cohort_release[ci] && !halted_next[ci] &&
            core_br_taken[ci]) begin
          $fatal(1, "ASSERT-FAIL t=%0t: lane_done set on lane %0d with branch_taken", $time, ci);
        end
        for (int k = 0; k < NUM_CORES; k++) begin
          if (cohort_mask_q[ci*NUM_CORES + k]) begin
            if (!cohort_mask_q[k*NUM_CORES + ci]) begin
              $fatal(1, "ASSERT-FAIL t=%0t: mask not symmetric (%0d,%0d) ldq=%b rel=%b collrdy=%b halt=%b pc=%h", $time, ci, k, lane_done_q, releasing_live, {coll_ready[0],coll_ready[1],coll_ready[2],coll_ready[3]}, halted_next, pc[ci]);
            end
            if (cores_halted[k])
              $fatal(1, "ASSERT-FAIL t=%0t: halted lane %0d in mask of lane %0d", $time, k, ci);
            if ((inst_vld[ci] != inst_vld[k]) || (pc[ci] != pc[k]) ||
                (imem_addr[ci] != imem_addr[k]))
              $fatal(1, "ASSERT-FAIL c=%0d: lanes %0d/%0d diverged vld=%b pc=%h/%h addr=%h/%h stall=%b rel=%b cj=%b mask=%b/%b coll=%b br=%b",
                $time, ci, k, {inst_vld[ci],inst_vld[k]}, pc[ci], pc[k], imem_addr[ci], imem_addr[k],
                {stall[ci],stall[k]}, {releasing_live[ci],releasing_live[k]},
                {cross_join[ci],cross_join[k]},
                cohort_mask_q[ci*NUM_CORES +: NUM_CORES], cohort_mask_q[k*NUM_CORES +: NUM_CORES],
                {is_coll[ci],is_coll[k]}, {core_br_taken[ci],core_br_taken[k]});
          end
        end
      end
    end
  end
`endif

  // -------------------------------------------------------------------------
  // Fast Collective Interconnect (collective.sv)
  // -------------------------------------------------------------------------
  collective #(
      .NUM_CORES(NUM_CORES)
  ) u_collective (
      .clk       (clk),
      .rst_n     (rst_n_sync),
      .inst_vld  (inst_vld_exec),
      .is_coll   (is_coll),
      .coll_op   (coll_op),
      .coll_data (coll_data),
      .coll_meta (coll_meta),
      .coll_rdata(coll_rdata),
      .coll_ready(coll_ready)
  );

  // -------------------------------------------------------------------------
  // 5-Port Round-Robin SDRAM Arbiter (Ports 0..3: LSU[0..3], Port 4: IMiss)
  // LSU maps Core c's 26-bit local_addr[25:0] -> {local[25:21], c[1:0], local[20:0]}
  // (bank = core id, per-core private data). The single IMiss refill port
  // cannot carry a core id, so it owns a fixed code bank: bank 0 of every
  // chip, all four refill words in one row at consecutive columns.
  // -------------------------------------------------------------------------
  localparam integer NUM_ARB_PORTS = 5;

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
    end
  endgenerate

  // Port 4: the single IMiss refill port, fixed code bank 0.
  assign port_valid[4] = ic_ram_valid;
  assign port_addr[4]  = {ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]};
  assign port_din[4]   = 32'd0;
  assign port_wmask[4] = 4'b0000;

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

  // Packed observability alias (unpacked arrays don't reach the VCD)
  /* verilator lint_off UNUSEDSIGNAL */
  logic [NUM_ARB_PORTS*ESC_W-1:0] esc_wait_bus;
  /* verilator lint_on UNUSEDSIGNAL */
  always_comb begin
    for (int p = 0; p < NUM_ARB_PORTS; p++)
      esc_wait_bus[p*ESC_W +: ESC_W] = esc_wait[p];
  end
  (* keep *)logic [MEM_ADDR_W-1:0] sdram_addr_q;
  logic [DATA_WIDTH-1:0] sdram_din_q;
  logic [           3:0] sdram_wmask_q;

  // Rank = {escaped, !is_ic}; strictly-greater compare only, so equal ranks
  // keep RR scan order (first valid port from rr_ptr wins). Use 4-bit sum so
  // rr_ptr(4) + p(4) = 8 does not wrap in 3 bits and skip port 3! Read packed
  // port_valid_bus so always_comb sensitivity is exact in all simulators.
  always_comb begin
    any_req   = 1'b0;
    pick_idx  = rr_ptr;
    pick_rank = '0;
    for (int p = 0; p < NUM_ARB_PORTS; p++) begin
      logic [3:0] sum4;
      logic [2:0] idx;
      logic [1:0] esc_rank;
      sum4 = {1'b0, rr_ptr} + 4'(p);
      if (sum4 >= 4'(NUM_ARB_PORTS)) sum4 = sum4 - 4'(NUM_ARB_PORTS);
      idx = sum4[2:0];
      esc_rank = {esc_wait_bus[idx*ESC_W +: ESC_W] >= ESC_THRESH, (idx != 3'd4)};
      if (port_valid_bus[idx]) begin
        if (!any_req || esc_rank > pick_rank) begin
          any_req   = 1'b1;
          pick_idx  = idx;
          pick_rank = esc_rank;
        end
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n_sync) begin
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
          sdram_burst4_q <= (pick_idx == 3'd4);
          sdram_addr_q   <= port_addr[pick_idx];
          sdram_din_q    <= port_din[pick_idx];
          sdram_wmask_q  <= port_wmask[pick_idx];
          esc_wait[pick_idx] <= '0;
        end
      end else begin
        if (!port_valid[arb_grant_q]) begin
          arb_busy       <= 1'b0;
          sdram_burst4_q <= 1'b0;
          rr_ptr         <= (arb_grant_q == 3'd4) ? 3'd0 : (arb_grant_q + 3'd1);
        end else if (sdram_ready) begin
          if (sdram_burst4_q && (arb_burst_cnt != 2'd3)) begin
            arb_burst_cnt     <= arb_burst_cnt + 2'd1;
            sdram_addr_q[3:2] <= arb_burst_cnt + 2'd1;
          end else begin
            arb_busy       <= 1'b0;
            sdram_burst4_q <= 1'b0;
            rr_ptr         <= (arb_grant_q == 3'd4) ? 3'd0 : (arb_grant_q + 3'd1);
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

  // NET window arbiter: round-robin between cores; the request is held
  // until the fixed-latency NI response pulse.
  logic       net_busy;
  logic [1:0] net_g;
  logic [1:0] net_rr_q;

  always_ff @(posedge clk) begin
    if (!rst_n_sync) begin
      net_busy <= 1'b0;
      net_g    <= 2'd0;
      net_rr_q <= 2'd0;
    end else if (!net_busy) begin
      // Round-robin scan starting at net_rr_q (2-bit adds wrap naturally).
      if (is_net[net_rr_q]) begin
        net_busy <= 1'b1;
        net_g    <= net_rr_q;
        net_rr_q <= net_rr_q + 2'd1;
      end else if (is_net[net_rr_q + 2'd1]) begin
        net_busy <= 1'b1;
        net_g    <= net_rr_q + 2'd1;
        net_rr_q <= net_rr_q + 2'd2;
      end else if (is_net[net_rr_q + 2'd2]) begin
        net_busy <= 1'b1;
        net_g    <= net_rr_q + 2'd2;
        net_rr_q <= net_rr_q + 2'd3;
      end else if (is_net[net_rr_q + 2'd3]) begin
        net_busy <= 1'b1;
        net_g    <= net_rr_q + 2'd3;
        net_rr_q <= net_rr_q + 2'd0;  // +4 wraps
      end
    end else if (net_resp) begin
      net_busy <= 1'b0;
    end
  end

  always_comb begin
    for (int ci = 0; ci < NUM_CORES; ci++) begin
      is_net[ci] = lsu_sdram_valid[ci] && lsu_sdram_is_net[ci];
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

      // A NET-window request is answered by the NI port, never by the
      // SDRAM arbiter (which excludes it above).
      assign lsu_sdram_dout[c]  = (net_busy && (net_g == c[1:0]) && net_resp) ? net_rdata : sdram_dout;
      assign lsu_sdram_ready[c] = (net_busy && (net_g == c[1:0]) && net_resp) ||
                                  (arb_busy && (arb_grant_q == LSU_PORT) && sdram_ready);
    end
  endgenerate

  assign ic_ram_ready = arb_busy && (arb_grant_q == 3'd4) && sdram_ready;

  // Halted lanes cannot start new cache misses. Wait for every accepted refill,
  // LSU request and arbiter transaction, including the final response beat.
  // Register before crossing to the SDRAM/NET clock domain.
  logic quiescent_next;
  logic [NUM_CORES-1:0] lsu_sdram_valid_bus;
  always_comb begin
    lsu_sdram_valid_bus = '0;
    for (int i = 0; i < NUM_CORES; i++) lsu_sdram_valid_bus[i] = lsu_sdram_valid[i];
    quiescent_next = (&cores_halted) && !arb_busy && !net_busy && !ic_ram_valid &&
                     !(|lsu_sdram_valid_bus);
  end
  always_ff @(posedge clk) begin
    if (!rst_n_sync) quiescent <= 1'b0;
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
