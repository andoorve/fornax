// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none
// LSU + TDM_DUAL=1 scratchpad protocol testbench.
//
// Two lsu instances (Port 0 = even TDM phase, Port 1 = odd) share one
// scratchpad #(.ROWS(512), .TDM_DUAL(1)) driven by the exact clk_2x +
// clk_div_en + sp_clk_div_en topology used in datapath.sv.
//
// Checks:
//   - Single SDRAM transaction per load/store (responder-side counter).
//   - All byte/halfword lanes on SDRAM and both TDM scratchpad ports.
//   - Exact 1-cycle SP store and 3-cycle SP load latencies (sampled at the
//     real writeback posedge clk, matching register_file.sv).
//   - 0-idle-cycle back-to-back SWS -> LWS on BOTH Port 0 and Port 1.
//   - Concurrent cross-port stress: Port 0 streaming SWS while Port 1 reads
//     LWS (and vice versa) — verifies 1-cycle we_d guard never blocks peer
//     reads or leaks write-cycle X into hold regs.
//   - sdram_is_net sampled while sdram_valid == 1 (0xF.. non-SP vs SP vs normal).
`timescale 1ns / 1ps

module lsu_tb;
  logic clk_2x = 1'b0, rst_n = 1'b0;
  always #5 clk_2x = ~clk_2x;  // 100 MHz 2x clock (10ns period -> 20ns clk_cpu)

  logic clk_div_en = 1'b1;
  logic clk_gate_en_lat = 1'b1;
  logic clk;
  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else        clk_div_en <= ~clk_div_en;
  end
  always @(*) begin
    if (!clk_2x) clk_gate_en_lat = clk_div_en;
  end
  assign clk = clk_2x & clk_gate_en_lat;

  // Exact datapath.sv TDM phase flop
  logic sp_clk_div_en, sp_hold_clk_div_en;
  wire  tdm_div_en_d = (!rst_n) ? 1'b1 : ~clk_div_en;
  always_ff @(posedge clk_2x) begin
    sp_clk_div_en      <= tdm_div_en_d;
    sp_hold_clk_div_en <= tdm_div_en_d;
  end

  localparam integer SP_ADDR_W = 8;  // 256 rows/port, 512 total

  logic        req_valid     [0:1];
  logic        req_ready     [0:1];
  logic        req_store     [0:1];
  logic        req_scratchpad[0:1];
  logic [ 2:0] req_ldtype    [0:1];
  logic [31:0] req_addr      [0:1];
  logic [31:0] req_wdata     [0:1];
  logic        resp_valid    [0:1];
  logic        resp_load     [0:1];
  logic [31:0] resp_data     [0:1];
  logic        busy          [0:1];

  logic [SP_ADDR_W-1:0] sp_addr  [0:1];
  logic                 sp_we    [0:1];
  logic [ 3:0]          sp_wmask [0:1];
  logic [31:0]          sp_wdata [0:1];
  logic [31:0]          sp_rdata [0:1];

  scratchpad #(
      .ROWS      (512),
      .ADDR_WIDTH(SP_ADDR_W + 1),
      .DATA_WIDTH(32),
      .TDM_DUAL  (1)
  ) u_sp (
      .clk            (clk),
      .clk_2x         (clk_2x),
      .clk_div_en     (sp_clk_div_en),
      .hold_clk_div_en(sp_hold_clk_div_en),
      .rst_n          (rst_n),
      .addr           ({1'b0, sp_addr[0]}),
      .we             (sp_we[0]),
      .wmask          (sp_wmask[0]),
      .wdata          (sp_wdata[0]),
      .rdata          (sp_rdata[0]),
      .addr1_i        ({1'b1, sp_addr[1]}),
      .we1_i          (sp_we[1]),
      .wmask1_i       (sp_wmask[1]),
      .wdata1_i       (sp_wdata[1]),
      .rdata1_o       (sp_rdata[1])
  );

  // Per-port fake 4-cycle SDRAM responder + transaction counter
  logic [25:0] sd_addr   [0:1];
  logic        sd_valid  [0:1];
  logic        sd_is_net [0:1];
  logic [31:0] sd_din    [0:1];
  logic [ 3:0] sd_wmask  [0:1];
  logic [31:0] sd_dout   [0:1];
  logic        sd_ready  [0:1];
  integer      sd_tx_cnt [0:1];
  logic [31:0] mem       [0:1023];
  logic        net_seen  [0:1];

  genvar p;
  generate
    for (p = 0; p < 2; p++) begin : g_lsu
      logic [1:0] wait_cnt;
      always_ff @(posedge clk) begin
        if (!rst_n) begin
          sd_ready[p]  <= 1'b0;
          sd_dout[p]   <= 32'h0;
          wait_cnt     <= 2'd0;
          sd_tx_cnt[p] <= 0;
          net_seen[p]  <= 1'b0;
        end else begin
          sd_ready[p] <= 1'b0;
          if (sd_valid[p] && !sd_ready[p]) begin
            net_seen[p] <= sd_is_net[p];
            if (wait_cnt == 2'd3) begin
              sd_ready[p]  <= 1'b1;
              sd_tx_cnt[p] <= sd_tx_cnt[p] + 1;
              wait_cnt     <= 2'd0;
              if (sd_wmask[p] == 4'b0000) begin
                sd_dout[p] <= mem[sd_addr[p][11:2]];
              end else begin
                if (sd_wmask[p][0]) mem[sd_addr[p][11:2]][7:0]   <= sd_din[p][7:0];
                if (sd_wmask[p][1]) mem[sd_addr[p][11:2]][15:8]  <= sd_din[p][15:8];
                if (sd_wmask[p][2]) mem[sd_addr[p][11:2]][23:16] <= sd_din[p][23:16];
                if (sd_wmask[p][3]) mem[sd_addr[p][11:2]][31:24] <= sd_din[p][31:24];
              end
            end else begin
              wait_cnt <= wait_cnt + 2'd1;
            end
          end else begin
            wait_cnt <= 2'd0;
          end
        end
      end

      lsu #(
          .MEM_ADDR_W(26),
          .SP_ADDR_W (SP_ADDR_W)
      ) u (
          .clk           (clk),
          .rst_n         (rst_n),
          .req_valid     (req_valid[p]),
          .req_ready     (req_ready[p]),
          .req_store     (req_store[p]),
          .req_scratchpad(req_scratchpad[p]),
          .req_ldtype    (req_ldtype[p]),
          .req_addr      (req_addr[p]),
          .req_wdata     (req_wdata[p]),
          .resp_valid    (resp_valid[p]),
          .resp_load     (resp_load[p]),
          .resp_data     (resp_data[p]),
          .busy          (busy[p]),
          .sdram_addr    (sd_addr[p]),
          .sdram_valid   (sd_valid[p]),
          .sdram_is_net  (sd_is_net[p]),
          .sdram_din     (sd_din[p]),
          .sdram_wmask   (sd_wmask[p]),
          .sdram_dout    (sd_dout[p]),
          .sdram_ready   (sd_ready[p]),
          .sp_addr       (sp_addr[p]),
          .sp_we         (sp_we[p]),
          .sp_wmask      (sp_wmask[p]),
          .sp_wdata      (sp_wdata[p]),
          .sp_rdata      (sp_rdata[p])
      );
    end
  endgenerate

  integer errors = 0;

  task automatic check(input logic [31:0] got, input logic [31:0] expc, input string name);
    if (got !== expc) begin
      $display("FAIL %0s @ %0t: got %h exp %h", name, $time, got, expc);
      errors = errors + 1;
    end
  endtask

  // Execute one LSU request cleanly matching real CPU pipeline timing:
  // drive inputs right after posedge clk (at #1), sample resp_valid/resp_data
  // at the retiring posedge clk (exact register_file writeback sample instant!).
  // Leaves simulation at posedge clk + #1 so the next do_op starts with 0 idle cycles!
  task automatic do_op(
      input integer      port,
      input logic        is_store,
      input logic        is_sp,
      input logic [2:0]  f3,
      input logic [31:0] addr,
      input logic [31:0] wdata,
      input integer      exp_cyc,
      input logic [31:0] exp_data,
      input string       name
  );
    integer cyc;
    integer tx_before;
    logic [31:0] cap_data;
    logic        cap_load;
    begin
      tx_before            = sd_tx_cnt[port];
      req_valid[port]      = 1'b1;
      req_store[port]      = is_store;
      req_scratchpad[port] = is_sp;
      req_ldtype[port]     = f3;
      req_addr[port]       = addr;
      req_wdata[port]      = wdata;
      cyc = 0;
      // Wait for the posedge clk where resp_valid is asserted
      while (cyc < 50) begin
        @(posedge clk);
        cyc = cyc + 1;
        if (resp_valid[port]) begin
          cap_data = resp_data[port];
          cap_load = resp_load[port];
          #1;
          req_valid[port] = 1'b0;
          // Check cycle count, data, resp_load, and exact SDRAM tx count
          if (cyc !== exp_cyc) begin
            $display("FAIL %0s latency: got %0d exp %0d", name, cyc, exp_cyc);
            errors = errors + 1;
          end
          if (!is_store) check(cap_data, exp_data, {name, " data"});
          if (cap_load !== !is_store) begin
            $display("FAIL %0s resp_load: got %b exp %b", name, cap_load, !is_store);
            errors = errors + 1;
          end
          if (!is_sp && (sd_tx_cnt[port] !== tx_before + 1)) begin
            $display("FAIL %0s sdram tx count: got %0d exp 1", name, sd_tx_cnt[port] - tx_before);
            errors = errors + 1;
          end
          if (is_sp && (sd_tx_cnt[port] !== tx_before)) begin
            $display("FAIL %0s scratchpad touched SDRAM!", name);
            errors = errors + 1;
          end
          return;
        end
      end
      $display("FAIL %0s timeout", name);
      errors = errors + 1;
      req_valid[port] = 1'b0;
    end
  endtask

  integer i;

  initial begin
    $dumpfile("tb/lsu_tb.vcd");
    $dumpvars(0, lsu_tb);
    for (i = 0; i < 1024; i++) mem[i] = 32'h0;
    for (i = 0; i < 2; i++) begin
      req_valid[i]      = 1'b0;
      req_store[i]      = 1'b0;
      req_scratchpad[i] = 1'b0;
      req_ldtype[i]     = 3'd0;
      req_addr[i]       = 32'd0;
      req_wdata[i]      = 32'd0;
    end
    rst_n = 1'b0;
    repeat (6) @(posedge clk_2x);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);
    #1;

    // 1. SDRAM loads/stores: all byte lanes and halfwords + single-tx check
    mem[8] = 32'hDEAD_BEEF;
    do_op(0, 0, 0, 3'h2, 32'd32, 0, 7, 32'hDEAD_BEEF, "p0 LW");
    do_op(0, 0, 0, 3'h4, 32'd32, 0, 7, 32'h0000_00EF, "p0 LBU b0");
    do_op(0, 0, 0, 3'h0, 32'd33, 0, 7, 32'hFFFF_FFBE, "p0 LB b1");
    do_op(0, 0, 0, 3'h4, 32'd34, 0, 7, 32'h0000_00AD, "p0 LBU b2");
    do_op(0, 0, 0, 3'h0, 32'd35, 0, 7, 32'hFFFF_FFDE, "p0 LB b3");
    do_op(0, 0, 0, 3'h5, 32'd32, 0, 7, 32'h0000_BEEF, "p0 LHU lo");
    do_op(0, 0, 0, 3'h1, 32'd32, 0, 7, 32'hFFFF_BEEF, "p0 LH lo");
    do_op(0, 0, 0, 3'h5, 32'd34, 0, 7, 32'h0000_DEAD, "p0 LHU hi");
    do_op(0, 0, 0, 3'h1, 32'd34, 0, 7, 32'hFFFF_DEAD, "p0 LH hi");

    do_op(0, 1, 0, 3'h2, 32'd256, 32'h1234_5678, 7, 32'h0, "p0 SW");
    do_op(0, 0, 0, 3'h2, 32'd256, 0, 7, 32'h1234_5678, "p0 LW back");
    do_op(0, 1, 0, 3'h0, 32'd8, 32'h11, 7, 32'h0, "p0 SB b0");
    do_op(0, 1, 0, 3'h0, 32'd9, 32'h22, 7, 32'h0, "p0 SB b1");
    do_op(0, 1, 0, 3'h0, 32'd10, 32'h33, 7, 32'h0, "p0 SB b2");
    do_op(0, 1, 0, 3'h0, 32'd11, 32'h44, 7, 32'h0, "p0 SB b3");
    do_op(0, 0, 0, 3'h2, 32'd8, 0, 7, 32'h4433_2211, "p0 SB all 4 bytes");
    do_op(0, 1, 0, 3'h1, 32'd8, 32'hCAFE_BABE, 7, 32'h0, "p0 SH lo");
    do_op(0, 0, 0, 3'h2, 32'd8, 0, 7, 32'h4433_BABE, "p0 SH lo readback");
    do_op(0, 1, 0, 3'h1, 32'd10, 32'hBEEF_F00D, 7, 32'h0, "p0 SH hi");
    do_op(0, 0, 0, 3'h2, 32'd8, 0, 7, 32'hF00D_BABE, "p0 SH hi readback");

    // 2. TDM_DUAL=1 scratchpad: 0-idle-cycle back-to-back SWS -> LWS on BOTH ports!
    //    (exact 1-cycle store, 3-cycle load)
    do_op(0, 1, 1, 3'h2, 32'd16, 32'h0BAD_C0DE, 1, 32'h0, "p0 SWS");
    do_op(0, 0, 1, 3'h2, 32'd16, 0, 3, 32'h0BAD_C0DE, "p0 LWS 0-gap b2b");
    do_op(1, 1, 1, 3'h2, 32'd16, 32'h1BAD_C0DE, 1, 32'h0, "p1 SWS");
    do_op(1, 0, 1, 3'h2, 32'd16, 0, 3, 32'h1BAD_C0DE, "p1 LWS 0-gap b2b");
    // Port isolation check
    do_op(0, 0, 1, 3'h2, 32'd16, 0, 3, 32'h0BAD_C0DE, "p0 LWS isolated");

    // Sub-word scratchpad ops on both ports
    do_op(0, 0, 1, 3'h4, 32'd16, 0, 3, 32'h0000_00DE, "p0 LBUS b0");
    do_op(0, 0, 1, 3'h0, 32'd17, 0, 3, 32'hFFFF_FFC0, "p0 LBS b1");
    do_op(0, 0, 1, 3'h5, 32'd16, 0, 3, 32'h0000_C0DE, "p0 LHUS lo");
    do_op(0, 0, 1, 3'h1, 32'd16, 0, 3, 32'hFFFF_C0DE, "p0 LHS lo");
    do_op(0, 0, 1, 3'h5, 32'd18, 0, 3, 32'h0000_0BAD, "p0 LHUS hi");
    do_op(1, 1, 1, 3'h2, 32'd20, 32'h0000_0000, 1, 32'h0, "p1 SWS zero");
    do_op(1, 1, 1, 3'h0, 32'd20, 32'h5A, 1, 32'h0, "p1 SBS b0");
    do_op(1, 0, 1, 3'h4, 32'd20, 0, 3, 32'h0000_005A, "p1 LBUS b0");
    do_op(1, 1, 1, 3'h1, 32'd22, 32'hCAFE_BABE, 1, 32'h0, "p1 SHS hi");
    do_op(1, 0, 1, 3'h2, 32'd20, 0, 3, 32'hBABE_005A, "p1 LWS after SHS");

    // 3. Concurrent cross-port TDM stress: Port 0 streams SWS every cycle while
    //    Port 1 reads two different addresses (catches we_d2 peer-read blocking!)
    do_op(1, 1, 1, 3'h2, 32'd40, 32'h1111_AAAA, 1, 32'h0, "p1 init row10");
    do_op(1, 1, 1, 3'h2, 32'd44, 32'h2222_BBBB, 1, 32'h0, "p1 init row11");
    do_op(0, 1, 1, 3'h2, 32'd40, 32'h3333_CCCC, 1, 32'h0, "p0 init row10");
    do_op(0, 1, 1, 3'h2, 32'd44, 32'h4444_DDDD, 1, 32'h0, "p0 init row11");
    fork
      begin
        for (int k = 0; k < 8; k++)
          do_op(0, 1, 1, 3'h2, 32'd64 + (k * 4), 32'hAA00_0000 + k, 1, 32'h0, "p0 stream SWS");
      end
      begin
        do_op(1, 0, 1, 3'h2, 32'd40, 0, 3, 32'h1111_AAAA, "p1 LWS row10 during p0 SWS");
        do_op(1, 0, 1, 3'h2, 32'd44, 0, 3, 32'h2222_BBBB, "p1 LWS row11 during p0 SWS");
      end
    join
    // Reverse: Port 1 streams SWS while Port 0 reads two different addresses
    fork
      begin
        for (int k = 0; k < 8; k++)
          do_op(1, 1, 1, 3'h2, 32'd64 + (k * 4), 32'hBB00_0000 + k, 1, 32'h0, "p1 stream SWS");
      end
      begin
        do_op(0, 0, 1, 3'h2, 32'd40, 0, 3, 32'h3333_CCCC, "p0 LWS row10 during p1 SWS");
        do_op(0, 0, 1, 3'h2, 32'd44, 0, 3, 32'h4444_DDDD, "p0 LWS row11 during p1 SWS");
      end
    join

    // 4. sdram_is_net sampled while sdram_valid == 1
    do_op(0, 0, 0, 3'h2, 32'hF000_0020, 0, 7, 32'hDEAD_BEEF, "p0 NET-window load");
    check({31'b0, net_seen[0]}, 32'd1, "p0 sdram_is_net=1 for 0xF..");
    do_op(0, 0, 0, 3'h2, 32'd32, 0, 7, 32'hDEAD_BEEF, "p0 normal load");
    check({31'b0, net_seen[0]}, 32'd0, "p0 sdram_is_net=0 for normal");
    do_op(0, 1, 1, 3'h2, 32'd32, 32'hA5A5_5A5A, 1, 32'h0, "p0 SP prep row8");
    do_op(0, 0, 1, 3'h2, 32'hF000_0020, 0, 3, 32'hA5A5_5A5A, "p0 SP 0xF.. load");
    check({31'b0, net_seen[0]}, 32'd0, "p0 sdram_is_net=0 for SP 0xF..");

    if (errors == 0) $display("lsu_tb: ALL PASS");
    else begin
      $display("lsu_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #2_000_000;
    $display("[FAIL] lsu_tb timeout");
    $fatal(1);
  end
endmodule
`default_nettype wire
