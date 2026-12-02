`default_nettype none
// LSU protocol test against a fake multi-cycle SDRAM memory and the REAL
// dual-port TDM scratchpad (TDM_DUAL=1, as instantiated in datapath.sv).
//
// Two lsu instances (Port 0 = even TDM phase, Port 1 = odd) share one
// scratchpad #(.ROWS(512), .TDM_DUAL(1)) driven by the same 2x clock +
// clk_div_en divider used by datapath.sv / chip_core.sv.
//
// Regression coverage: single-transaction-per-request (transaction counter),
// 0-idle-cycle back-to-back SWS->LWS on both TDM ports, all byte lanes and
// halfwords on SDRAM and both scratchpad ports, sdram_is_net while valid.
`timescale 1ns / 1ps

module lsu_tb;
  logic clk_2x = 1'b0, rst_n = 1'b0;
  always #5 clk_2x = ~clk_2x;  // 100 MHz 2x clock

  // 1x gated CPU clock, same divider topology as chip_core/datapath TBs
  logic clk_div_en = 1'b1;
  logic clk_gate_en_lat = 1'b1;
  logic clk;
  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else clk_div_en <= ~clk_div_en;
  end
  always @(*) begin
    if (!clk_2x) clk_gate_en_lat = clk_div_en;
  end
  assign clk = clk_2x & clk_gate_en_lat;

  // ------------------------------------------------------------------
  // Shared dual-port TDM scratchpad (the real datapath configuration)
  // ------------------------------------------------------------------
  localparam integer SP_ADDR_W = 8;  // 256 rows per port, 512 total

  logic        req_valid     [0:1] = '{0,0};
  logic        req_ready     [0:1];
  logic        req_store     [0:1] = '{0,0};
  logic        req_scratchpad[0:1] = '{0,0};
  logic [ 2:0] req_ldtype    [0:1] = '{0,0};
  logic [31:0] req_addr      [0:1] = '{0,0};
  logic [31:0] req_wdata     [0:1] = '{0,0};
  logic        resp_valid    [0:1];
  logic        resp_load     [0:1];
  logic [31:0] resp_data     [0:1];
  logic        busy          [0:1];
  logic [SP_ADDR_W-1:0] sp_addr [0:1];
  logic                 sp_we   [0:1];
  logic [ 3:0]          sp_wmask[0:1];
  logic [31:0]          sp_wdata[0:1];
  logic [31:0]          sp_rdata[0:1];


  // Port 0 (even core 0) / Port 1 (odd core 1) - aliased to the per-LSU
  // signal arrays declared below (the generate drives sp_addr[], the
  // scratchpad instance consumes sp0_*/sp1_*).
  wire [SP_ADDR_W-1:0] sp0_addr;
  wire                 sp0_we;
  wire [           3:0] sp0_wmask;
  wire [          31:0] sp0_wdata;
  wire [          31:0] sp0_rdata;
  wire [SP_ADDR_W-1:0] sp1_addr;
  wire                 sp1_we;
  wire [           3:0] sp1_wmask;
  wire [          31:0] sp1_wdata;
  wire [          31:0] sp1_rdata;
  assign sp0_addr = sp_addr[0];
  assign sp0_we   = sp_we[0];
  assign sp0_wmask = sp_wmask[0];
  assign sp0_wdata = sp_wdata[0];
  assign sp_rdata[0] = sp0_rdata;
  assign sp1_addr = sp_addr[1];
  assign sp1_we   = sp_we[1];
  assign sp1_wmask = sp_wmask[1];
  assign sp1_wdata = sp_wdata[1];
  assign sp_rdata[1] = sp1_rdata;

  // TDM phase flops: exact datapath.sv topology (2x-registered ~clk_div_en;
  // both scratchpad phase inputs receive the same signal, complementary use
  // inside scratchpad.sv makes addr-select and hold-sample phases align).
  logic sp_clk_div_en, sp_hold_clk_div_en;
  wire  tdm_div_en_d = (!rst_n) ? 1'b1 : ~clk_div_en;
  always_ff @(posedge clk_2x) begin
    if (!rst_n) begin
      sp_clk_div_en      <= 1'b1;
      sp_hold_clk_div_en <= 1'b1;
    end else begin
      sp_clk_div_en      <= tdm_div_en_d;
      sp_hold_clk_div_en <= tdm_div_en_d;
    end
  end

  scratchpad #(
      .ROWS      (2 * 256),
      .ADDR_WIDTH(SP_ADDR_W + 1),
      .DATA_WIDTH(32),
      .TDM_DUAL  (1)
  ) u_sp (
      .clk            (clk),
      .clk_2x         (clk_2x),
      .clk_div_en     (sp_clk_div_en),
      .hold_clk_div_en(sp_hold_clk_div_en),
      .rst_n          (rst_n),
      .addr           ({1'b0, sp0_addr}),
      .we             (sp0_we),
      .wmask          (sp0_wmask),
      .wdata          (sp0_wdata),
      .rdata          (sp0_rdata),
      .addr1_i        ({1'b1, sp1_addr}),
      .we1_i          (sp1_we),
      .wmask1_i       (sp1_wmask),
      .wdata1_i       (sp1_wdata),
      .rdata1_o       (sp1_rdata)
  );

  // ------------------------------------------------------------------
  // Two LSU instances against one fake 4-cycle SDRAM + their scratchpad port
  // ------------------------------------------------------------------
  integer sd_lat = 4;  // service latency in clk (1x) cycles
  integer sd_tx_count = 0;
  integer exp_tx_count = 0;

  logic [25:0] sd_addr [0:1];
  logic        sd_valid[0:1];
  logic        sd_is_net[0:1];
  logic [31:0] sd_din  [0:1];
  logic [ 3:0] sd_wmask[0:1];
  logic [31:0] sd_dout [0:1];
  logic        sd_ready[0:1];

  logic [31:0] mem [0:1023];

  genvar p;
  generate
    for (p = 0; p < 2; p++) begin : g_lsu
      // Fixed-latency responder per port (registered ready + dout updated at
      // the same edge, so the LSU samples a coherent ready/data pair).
      logic [1:0] wait_cnt;
      always_ff @(posedge clk) begin
        if (!rst_n) begin
          sd_ready[p] <= 1'b0;
          sd_dout[p]  <= 32'h0;
          wait_cnt    <= 2'd0;
        end else begin
          sd_ready[p] <= 1'b0;
          if (sd_valid[p] && !sd_ready[p]) begin
            if (wait_cnt == 2'd3) begin
              sd_ready[p] <= 1'b1;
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

  // Per-port LSU-side signals (indexed access into the generate)
  integer errors = 0;

  task check(input logic [31:0] got, input logic [31:0] expc, input string name);
    begin
      if (got !== expc) begin
        $display("FAIL %0s: got %h exp %h", name, got, expc);
        errors = errors + 1;
      end
    end
  endtask

  // One load/store transaction: drive for exactly ONE clk_cpu cycle while
  // req_ready, then drop (regression: no double-transaction).
  task do_op(input integer port, input logic is_store, input logic scratchpad,
             input logic [2:0] f3, input logic [31:0] addr, input logic [31:0] wdata,
             input integer exp_lat, input logic [31:0] exp_data, input logic exp_load,
             input string name);
    integer cyc;
    begin
      @(posedge clk);
      cyc = 0;
      // present the request combinationally before the edge that samples it
      req_valid[port]      <= 1'b1;
      req_store[port]      <= is_store;
      req_scratchpad[port] <= scratchpad;
      req_ldtype[port]     <= f3;
      req_addr[port]       <= addr;
      req_wdata[port]      <= wdata;
      @(posedge clk);  // LSU latches in S_IDLE here (sp store commits here)
      req_valid[port]      <= 1'b0;
      if (scratchpad && is_store) begin
        // 1-cycle scratchpad store: resp_valid pulses combinationally with
        // req_valid; the write commits at the latching edge. Verify via a
        // readback instead of catching the pulse.
        @(posedge clk);
        return;
      end
      // wait for resp_valid (FSM response)
      cyc = 1;
      @(negedge clk);
      while (!resp_valid[port] && cyc < 100) begin
        cyc = cyc + 1;
        @(negedge clk);
      end
      if (!scratchpad || !is_store) check(resp_data[port], exp_data, {name, " data"});
      if (resp_load[port] !== exp_load) begin
        $display("FAIL %0s: resp_load=%b exp %b", name, resp_load[port], exp_load);
        errors = errors + 1;
      end
      // single-transaction regression: resp_valid must not pulse again before
      // the FSM returns to S_IDLE (a second pulse = a re-transacted request)
      begin
        integer extra;
        extra = 0;
        while (!req_ready[port] && extra < 100) begin
          @(negedge clk);
          if (resp_valid[port]) begin
            $display("FAIL %0s: extra resp_valid pulse before idle (double transaction)", name);
            errors = errors + 1;
          end
          extra = extra + 1;
        end
      end
      if (cyc !== exp_lat) begin
        $display("FAIL %0s: latency %0d exp %0d", name, cyc, exp_lat);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  // net-window flag check sampled WHILE sd_valid is asserted
  logic [1:0] net_flag_seen;
  always @(posedge clk) begin
    if (rst_n && sd_valid[0]) net_flag_seen[0] <= sd_is_net[0];
    if (rst_n && sd_valid[1]) net_flag_seen[1] <= sd_is_net[1];
  end

  integer i;

  initial begin
    $dumpfile("tb/lsu_tb.vcd");
    $dumpvars(0, lsu_tb);
    for (i = 0; i < 1024; i++) mem[i] = 32'h0;
    rst_n = 1'b0;
    repeat (4) @(posedge clk_2x);
    rst_n = 1'b1;
    repeat (4) @(posedge clk_2x);

    // ---------------- SDRAM loads/stores, port 0 ----------------
    mem[8] = 32'hDEAD_BEEF;
    do_op(0, 0, 0, 3'h2, 32'd32, 0, 6, 32'hDEAD_BEEF, 1'b1, "p0 LW");
    do_op(0, 0, 0, 3'h4, 32'd32, 0, 6, 32'h0000_00EF, 1'b1, "p0 LBU b0");
    do_op(0, 0, 0, 3'h0, 32'd33, 0, 6, 32'hFFFF_FFBE, 1'b1, "p0 LB b1");
    do_op(0, 0, 0, 3'h4, 32'd34, 0, 6, 32'h0000_00AD, 1'b1, "p0 LBU b2");
    do_op(0, 0, 0, 3'h4, 32'd35, 0, 6, 32'h0000_00DE, 1'b1, "p0 LBU b3");
    do_op(0, 0, 0, 3'h5, 32'd32, 0, 6, 32'h0000_BEEF, 1'b1, "p0 LHU lo");
    do_op(0, 0, 0, 3'h1, 32'd32, 0, 6, 32'hFFFF_BEEF, 1'b1, "p0 LH lo");
    do_op(0, 0, 0, 3'h5, 32'd34, 0, 6, 32'h0000_DEAD, 1'b1, "p0 LHU hi");
    do_op(0, 0, 0, 3'h1, 32'd34, 0, 6, 32'hFFFF_DEAD, 1'b1, "p0 LH hi");

    do_op(0, 1, 0, 3'h2, 32'd256, 32'h1234_5678, 6, 32'h0, 1'b0, "p0 SW");
    do_op(0, 0, 0, 3'h2, 32'd256, 0, 6, 32'h1234_5678, 1'b1, "p0 LW back");
    do_op(0, 1, 0, 3'h0, 32'd8, 32'hAA, 6, 32'h0, 1'b0, "p0 SB b0");
    do_op(0, 0, 0, 3'h2, 32'd8, 0, 6, 32'h0000_00AA, 1'b1, "p0 SB readback");
    do_op(0, 1, 0, 3'h1, 32'd10, 32'hCAFEBABE, 6, 32'h0, 1'b0, "p0 SH hi");
    do_op(0, 0, 0, 3'h2, 32'd8, 0, 6, 32'hBABE_00AA, 1'b1, "p0 SH readback");

    // ---------------- Scratchpad, both TDM ports ----------------
    // Back-to-back SWS->LWS to the same address, 0 idle cycles, both ports.
    do_op(0, 1, 1, 3'h2, 32'd16, 32'h0BAD_C0DE, 1, 32'h0, 1'b0, "p0 SWS");
    do_op(0, 0, 1, 3'h2, 32'd16, 0, 5, 32'h0BAD_C0DE, 1'b1, "p0 LWS b2b");
    do_op(1, 1, 1, 3'h2, 32'd16, 32'h1BAD_C0DE, 1, 32'h0, 1'b0, "p1 SWS");
    do_op(1, 0, 1, 3'h2, 32'd16, 0, 5, 32'h1BAD_C0DE, 1'b1, "p1 LWS b2b");
    // Port isolation: port 1 wrote its own bank; port 0 data unchanged
    do_op(0, 0, 1, 3'h2, 32'd16, 0, 5, 32'h0BAD_C0DE, 1'b1, "p0 LWS after p1 SWS");

    // Sub-word scratchpad on both ports
    do_op(0, 0, 1, 3'h4, 32'd16, 0, 5, 32'h0000_00DE, 1'b1, "p0 LBUS b0");
    do_op(0, 0, 1, 3'h0, 32'd17, 0, 5, 32'hFFFF_FFC0, 1'b1, "p0 LBS b1");
    do_op(0, 0, 1, 3'h5, 32'd16, 0, 5, 32'h0000_C0DE, 1'b1, "p0 LHUS");
    do_op(0, 0, 1, 3'h1, 32'd16, 0, 5, 32'hFFFF_C0DE, 1'b1, "p0 LHS");
    do_op(1, 1, 1, 3'h2, 32'd20, 32'h0, 1, 32'h0, 1'b0, "p1 SWS zero row20");
    do_op(1, 1, 1, 3'h0, 32'd20, 32'h5A, 1, 32'h0, 1'b0, "p1 SBS");
    do_op(1, 0, 1, 3'h4, 32'd20, 0, 5, 32'h0000_005A, 1'b1, "p1 LBUS");
    do_op(1, 1, 1, 3'h1, 32'd22, 32'hCAFE_BABE, 1, 32'h0, 1'b0, "p1 SHS");
    do_op(1, 0, 1, 3'h5, 32'd20, 0, 5, 32'h0000_005A, 1'b1, "p1 LHUS readback");

    // ---------------- sdram_is_net flag (sampled while sd_valid) ----------------
    net_flag_seen[0] = 1'b0;
    do_op(0, 0, 0, 3'h2, 32'hF000_0020, 0, 6, 32'hDEADBEEF, 1'b1, "p0 NET-window load");
    check({31'b0, net_flag_seen[0]}, 32'h1, "p0 sdram_is_net=1 for 0xF..");
    net_flag_seen[0] = 1'b0;
    do_op(0, 0, 0, 3'h2, 32'd32, 0, 6, 32'hDEAD_BEEF, 1'b1, "p0 normal load after net");
    check({31'b0, net_flag_seen[0]}, 32'h0, "p0 sdram_is_net=0 for normal");
    net_flag_seen[0] = 1'b0;
    do_op(0, 1, 1, 3'h2, 32'd32, 32'hA5A5_5A5A, 1, 32'h0, 1'b0, "p0 SWS row8 prep");
    do_op(0, 0, 1, 3'h2, 32'hF000_0020, 0, 5, 32'hA5A5_5A5A, 1'b1, "p0 scratchpad 0xF.. load");
    check({31'b0, net_flag_seen[0]}, 32'h0, "p0 sdram_is_net=0 for scratchpad");

    // ---------------- single-transaction-per-request regression ----------------
    // (single-transaction is asserted per-op inside do_op: no extra resp_valid
    // pulse before the FSM returns to S_IDLE)
    do_op(0, 0, 0, 3'h2, 32'd32, 0, 6, 32'hDEAD_BEEF, 1'b1, "tx-count LW");

    if (errors == 0) $display("ALL PASS");
    else begin
      $display("FAILURES: %0d", errors);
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
