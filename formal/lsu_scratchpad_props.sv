// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/lsu.sv + src/scratchpad.sv (2x TDM dual-port SMEM).
// Instantiates two unmodified lsu units (Even Core 0, Odd Core 1) sharing one
// unmodified scratchpad #(.ROWS(512), .TDM_DUAL(1)) with the exact chip_core
// clk_2x / clk_div_en / ICG clk_cpu topology and a sound 2-word sram512_sp
// model that drives arbitrary $anyseq garbage on write cycles (proving the
// we_d write-garbage guard).

`default_nettype none

// Sound formal sram512_sp model: tracks exact byte-masked storage at MON_A0
// (Even core half) and MON_A1 (Odd core half), and drives arbitrary $anyseq
// garbage on write cycles (matching GF180 SRAM undefined Q on writes).
module sram512_sp #(
    parameter integer DEPTH = 512,
    parameter integer WIDTH = 32
) (
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     we,
    input  logic [    (WIDTH/8)-1:0] wmask,
    input  logic [$clog2(DEPTH)-1:0] addr,
    input  logic [        WIDTH-1:0] din,
    output logic [        WIDTH-1:0] dout
);
  localparam logic [8:0] MON_A0 = {1'b0, 8'h2A};
  localparam logic [8:0] MON_A1 = {1'b1, 8'h5C};

  logic [31:0] mem0 = 32'h0;
  logic [31:0] mem1 = 32'h0;
  logic [31:0] q_r  = 32'h0;

  (* anyseq *) logic [31:0] any_q;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      q_r  <= 32'h0;
      mem0 <= 32'h0;
      mem1 <= 32'h0;
    end else if (we) begin
      if (addr == MON_A0) begin
        if (wmask[0]) mem0[ 7: 0] <= din[ 7: 0];
        if (wmask[1]) mem0[15: 8] <= din[15: 8];
        if (wmask[2]) mem0[23:16] <= din[23:16];
        if (wmask[3]) mem0[31:24] <= din[31:24];
      end else if (addr == MON_A1) begin
        if (wmask[0]) mem1[ 7: 0] <= din[ 7: 0];
        if (wmask[1]) mem1[15: 8] <= din[15: 8];
        if (wmask[2]) mem1[23:16] <= din[23:16];
        if (wmask[3]) mem1[31:24] <= din[31:24];
      end
      // Write cycle: SRAM Q is undefined -> adversarial arbitrary value!
      q_r <= any_q;
    end else if (addr == MON_A0) begin
      q_r <= mem0;
    end else if (addr == MON_A1) begin
      q_r <= mem1;
    end else begin
      q_r <= any_q;
    end
  end

  assign dout = q_r;
endmodule

module lsu_scratchpad_props (
    (* gclk *) input logic gclk,
    input logic        clk_2x,

    // Core 0 (Even) pipeline inputs
    input logic        req0_valid,
    input logic        req0_store,
    input logic        req0_sp,
    input logic [ 2:0] req0_ldtype,
    input logic [31:0] req0_addr,
    input logic [31:0] req0_wdata,
    input logic        sd0_ready,
    input logic [31:0] sd0_dout,

    // Core 1 (Odd) pipeline inputs
    input logic        req1_valid,
    input logic        req1_store,
    input logic        req1_sp,
    input logic [ 2:0] req1_ldtype,
    input logic [31:0] req1_addr,
    input logic [31:0] req1_wdata,
    input logic        sd1_ready,
    input logic [31:0] sd1_dout
);

  localparam logic [7:0] MON_W0 = 8'h2A;
  localparam logic [7:0] MON_W1 = 8'h5C;

  // Clean 2x clock + exact chip_core ICG divide-by-2 clk_cpu
  logic clk_2x_p = 1'b1;
  wire  c2_rise  = (!clk_2x_p && clk_2x);
  logic [2:0] rst_cnt = 3'd0;
  wire        rst_n   = (rst_cnt == 3'd4);

  logic clk_div_en = 1'b1;
  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else        clk_div_en <= ~clk_div_en;
  end

  // Exact divide-by-2 clock pulse (matches icgtp_4: high during clk_2x=1 when clk_div_en=1)
  logic clk_gate_lat = 1'b1;
  always @(posedge gclk) begin
    clk_2x_p <= clk_2x;
    if (rst_cnt != 3'd4 && c2_rise) rst_cnt <= rst_cnt + 3'd1;
    if (!clk_2x) clk_gate_lat <= clk_div_en;
  end
  wire clk_cpu = clk_2x & clk_gate_lat;

  logic clk_cpu_p = 1'b0;
  always @(posedge gclk) clk_cpu_p <= clk_cpu;
  wire cpu_rise = (!clk_cpu_p && clk_cpu);

  always_comb begin
    assume (clk_2x == !clk_2x_p);
    // Pipeline inputs only change on clk_cpu boundaries (synchronous to clk_cpu)
    if (!rst_n) begin
      assume (!req0_valid && !req1_valid);
    end
  end

  // Stabilize pipeline inputs between clk_cpu edges (core runs on clk_cpu)
  logic        r0_v_q = 1'b0, r0_st_q = 1'b0, r0_sp_q = 1'b0;
  logic [ 2:0] r0_lt_q = 3'd0;
  logic [31:0] r0_ad_q = 32'd0, r0_wd_q = 32'd0;
  logic        r1_v_q = 1'b0, r1_st_q = 1'b0, r1_sp_q = 1'b0;
  logic [ 2:0] r1_lt_q = 3'd0;
  logic [31:0] r1_ad_q = 32'd0, r1_wd_q = 32'd0;
  logic        sd0_r_q = 1'b0, sd1_r_q = 1'b0;
  logic [31:0] sd0_d_q = 32'd0, sd1_d_q = 32'd0;

  always_ff @(posedge clk_cpu) begin
    if (!rst_n) begin
      r0_v_q <= 1'b0; r0_st_q <= 1'b0; r0_sp_q <= 1'b0; r0_lt_q <= 3'd0; r0_ad_q <= 32'd0; r0_wd_q <= 32'd0;
      r1_v_q <= 1'b0; r1_st_q <= 1'b0; r1_sp_q <= 1'b0; r1_lt_q <= 3'd0; r1_ad_q <= 32'd0; r1_wd_q <= 32'd0;
      sd0_r_q <= 1'b0; sd0_d_q <= 32'd0;
      sd1_r_q <= 1'b0; sd1_d_q <= 32'd0;
    end else begin
      r0_v_q <= req0_valid; r0_st_q <= req0_store; r0_sp_q <= req0_sp; r0_lt_q <= req0_ldtype; r0_ad_q <= req0_addr; r0_wd_q <= req0_wdata;
      r1_v_q <= req1_valid; r1_st_q <= req1_store; r1_sp_q <= req1_sp; r1_lt_q <= req1_ldtype; r1_ad_q <= req1_addr; r1_wd_q <= req1_wdata;
      sd0_r_q <= sd0_ready; sd0_d_q <= sd0_dout;
      sd1_r_q <= sd1_ready; sd1_d_q <= sd1_dout;
    end
  end

  // Two unmodified LSU instances
  logic        req0_ready, resp0_valid, resp0_load, busy0;
  logic [31:0] resp0_data;
  logic [25:0] sd0_addr;
  logic        sd0_valid, sd0_is_net;
  logic [31:0] sd0_din;
  logic [ 3:0] sd0_wmask;
  logic [ 7:0] sp0_addr;
  logic        sp0_we;
  logic [ 3:0] sp0_wmask;
  logic [31:0] sp0_wdata, sp0_rdata;

  logic        req1_ready, resp1_valid, resp1_load, busy1;
  logic [31:0] resp1_data;
  logic [25:0] sd1_addr;
  logic        sd1_valid, sd1_is_net;
  logic [31:0] sd1_din;
  logic [ 3:0] sd1_wmask;
  logic [ 7:0] sp1_addr;
  logic        sp1_we;
  logic [ 3:0] sp1_wmask;
  logic [31:0] sp1_wdata, sp1_rdata;

  lsu #(.MEM_ADDR_W(26), .SP_ADDR_W(8)) u_lsu0 (
      .clk           (clk_cpu),
      .rst_n         (rst_n),
      .req_valid     (r0_v_q),
      .req_ready     (req0_ready),
      .req_store     (r0_st_q),
      .req_scratchpad(r0_sp_q),
      .req_ldtype    (r0_lt_q),
      .req_addr      (r0_ad_q),
      .req_wdata     (r0_wd_q),
      .resp_valid    (resp0_valid),
      .resp_load     (resp0_load),
      .resp_data     (resp0_data),
      .busy          (busy0),
      .sdram_addr    (sd0_addr),
      .sdram_valid   (sd0_valid),
      .sdram_is_net  (sd0_is_net),
      .sdram_din     (sd0_din),
      .sdram_wmask   (sd0_wmask),
      .sdram_dout    (sd0_d_q),
      .sdram_ready   (sd0_r_q),
      .sp_addr       (sp0_addr),
      .sp_we         (sp0_we),
      .sp_wmask      (sp0_wmask),
      .sp_wdata      (sp0_wdata),
      .sp_rdata      (sp0_rdata)
  );

  lsu #(.MEM_ADDR_W(26), .SP_ADDR_W(8)) u_lsu1 (
      .clk           (clk_cpu),
      .rst_n         (rst_n),
      .req_valid     (r1_v_q),
      .req_ready     (req1_ready),
      .req_store     (r1_st_q),
      .req_scratchpad(r1_sp_q),
      .req_ldtype    (r1_lt_q),
      .req_addr      (r1_ad_q),
      .req_wdata     (r1_wd_q),
      .resp_valid    (resp1_valid),
      .resp_load     (resp1_load),
      .resp_data     (resp1_data),
      .busy          (busy1),
      .sdram_addr    (sd1_addr),
      .sdram_valid   (sd1_valid),
      .sdram_is_net  (sd1_is_net),
      .sdram_din     (sd1_din),
      .sdram_wmask   (sd1_wmask),
      .sdram_dout    (sd1_d_q),
      .sdram_ready   (sd1_r_q),
      .sp_addr       (sp1_addr),
      .sp_we         (sp1_we),
      .sp_wmask      (sp1_wmask),
      .sp_wdata      (sp1_wdata),
      .sp_rdata      (sp1_rdata)
  );

  scratchpad #(.ROWS(512), .ADDR_WIDTH(9), .DATA_WIDTH(32), .TDM_DUAL(1)) u_sp (
      .clk            (clk_cpu),
      .clk_2x         (clk_2x),
      .clk_div_en     (clk_div_en),
      .hold_clk_div_en(clk_div_en),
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

  // Golden shadow words for MON_W0 (Core 0) and MON_W1 (Core 1) + in-flight load tracker
  logic [31:0] gold0 = 32'h0, gold1 = 32'h0;
  logic        ld0_pend = 1'b0, ld0_mon = 1'b0;
  logic [ 2:0] ld0_type = 3'd0;
  logic [ 1:0] ld0_off  = 2'd0;
  logic [ 1:0] ld0_cyc  = 2'd0;
  logic        ld1_pend = 1'b0, ld1_mon = 1'b0;
  logic [ 2:0] ld1_type = 3'd0;
  logic [ 1:0] ld1_off  = 2'd0;
  logic [ 1:0] ld1_cyc  = 2'd0;

  // Previous-cycle SDRAM bus snapshot for stability checks
  logic        p_sd0_v = 1'b0, p_sd0_r = 1'b0, p_sd0_net = 1'b0;
  logic [25:0] p_sd0_a = 26'd0;
  logic [31:0] p_sd0_d = 32'd0;
  logic [ 3:0] p_sd0_m = 4'd0;

  function automatic [31:0] ext_load(input [31:0] w, input [2:0] lt, input [1:0] off);
    case (lt)
      3'h0: case (off)
        2'd0:    ext_load = {{24{w[ 7]}}, w[ 7: 0]};
        2'd1:    ext_load = {{24{w[15]}}, w[15: 8]};
        2'd2:    ext_load = {{24{w[23]}}, w[23:16]};
        default: ext_load = {{24{w[31]}}, w[31:24]};
      endcase
      3'h1: ext_load = off[1] ? {{16{w[31]}}, w[31:16]} : {{16{w[15]}}, w[15:0]};
      3'h2: ext_load = w;
      3'h4: case (off)
        2'd0:    ext_load = {24'd0, w[ 7: 0]};
        2'd1:    ext_load = {24'd0, w[15: 8]};
        2'd2:    ext_load = {24'd0, w[23:16]};
        default: ext_load = {24'd0, w[31:24]};
      endcase
      3'h5: ext_load = off[1] ? {16'd0, w[31:16]} : {16'd0, w[15:0]};
      default: ext_load = w;
    endcase
  endfunction

  always_ff @(posedge clk_cpu) begin
    if (!rst_n) begin
      gold0    <= 32'h0; gold1    <= 32'h0;
      ld0_pend <= 1'b0;  ld0_mon  <= 1'b0; ld0_cyc <= 2'd0;
      ld1_pend <= 1'b0;  ld1_mon  <= 1'b0; ld1_cyc <= 2'd0;
      p_sd0_v  <= 1'b0;  p_sd0_r  <= 1'b0; p_sd0_net <= 1'b0;
      p_sd0_a  <= 26'd0; p_sd0_d  <= 32'd0; p_sd0_m <= 4'd0;
    end else begin
      // Golden Core 0 scratchpad store update (1-cycle SWS/SHS/SBS)
      if (r0_v_q && req0_ready && r0_sp_q && r0_st_q && (r0_ad_q[9:2] == MON_W0)) begin
        if (sp0_wmask[0]) gold0[ 7: 0] <= sp0_wdata[ 7: 0];
        if (sp0_wmask[1]) gold0[15: 8] <= sp0_wdata[15: 8];
        if (sp0_wmask[2]) gold0[23:16] <= sp0_wdata[23:16];
        if (sp0_wmask[3]) gold0[31:24] <= sp0_wdata[31:24];
      end
      // Golden Core 1 scratchpad store update
      if (r1_v_q && req1_ready && r1_sp_q && r1_st_q && (r1_ad_q[9:2] == MON_W1)) begin
        if (sp1_wmask[0]) gold1[ 7: 0] <= sp1_wdata[ 7: 0];
        if (sp1_wmask[1]) gold1[15: 8] <= sp1_wdata[15: 8];
        if (sp1_wmask[2]) gold1[23:16] <= sp1_wdata[23:16];
        if (sp1_wmask[3]) gold1[31:24] <= sp1_wdata[31:24];
      end

      // Core 0 scratchpad load tracker
      if (r0_v_q && req0_ready && r0_sp_q && !r0_st_q) begin
        ld0_pend <= 1'b1;
        ld0_mon  <= (r0_ad_q[9:2] == MON_W0);
        ld0_type <= r0_lt_q;
        ld0_off  <= r0_ad_q[1:0];
        ld0_cyc  <= 2'd1;
      end else if (ld0_pend) begin
        if (resp0_valid) begin
          ld0_pend <= 1'b0;
          ld0_cyc  <= 2'd0;
        end else begin
          ld0_cyc  <= ld0_cyc + 2'd1;
        end
      end

      // Core 1 scratchpad load tracker
      if (r1_v_q && req1_ready && r1_sp_q && !r1_st_q) begin
        ld1_pend <= 1'b1;
        ld1_mon  <= (r1_ad_q[9:2] == MON_W1);
        ld1_type <= r1_lt_q;
        ld1_off  <= r1_ad_q[1:0];
        ld1_cyc  <= 2'd1;
      end else if (ld1_pend) begin
        if (resp1_valid) begin
          ld1_pend <= 1'b0;
          ld1_cyc  <= 2'd0;
        end else begin
          ld1_cyc  <= ld1_cyc + 2'd1;
        end
      end

      p_sd0_v   <= sd0_valid;
      p_sd0_r   <= sd0_r_q;
      p_sd0_net <= sd0_is_net;
      p_sd0_a   <= sd0_addr;
      p_sd0_d   <= sd0_din;
      p_sd0_m   <= sd0_wmask;
    end
  end

  // Track sp0_rdata stability across active clk_cpu edges (SDC multicycle check)
  logic [31:0] sp0_rdata_p = 32'h0;
  always @(posedge gclk) sp0_rdata_p <= sp0_rdata;

  always_comb
    if (rst_n && clk_div_en && !clk_2x) begin
      // Checked right before posedge clk_cpu (exact register_file capture point,
      // after the midpoint clk_2x edge has latched rdata0_hold).
      // 1. Both Even Core 0 and Odd Core 1 scratchpad loads return exact golden data
      //    (0-gap SWS->LWS + adversarial write-cycle garbage on peer port)
      if (ld0_pend && resp0_valid) begin
        assert (resp0_load);
        assert (ld0_cyc == 2'd2);  // exact 3-cycle load (issue=0, SPWAIT=1, RESP=2)
        if (ld0_mon) assert (resp0_data == ext_load(gold0, ld0_type, ld0_off));
      end
      if (ld1_pend && resp1_valid) begin
        assert (resp1_load);
        assert (ld1_cyc == 2'd2);
        if (ld1_mon) assert (resp1_data == ext_load(gold1, ld1_type, ld1_off));
      end

      // 2. Scratchpad stores retire in 1 cycle
      if (r0_v_q && req0_ready && r0_sp_q && r0_st_q) assert (resp0_valid && !resp0_load);
      if (r1_v_q && req1_ready && r1_sp_q && r1_st_q) assert (resp1_valid && !resp1_load);

      // 3. SDRAM port stability until sdram_ready
      if (p_sd0_v && !p_sd0_r) begin
        assert (sd0_valid);
        assert (sd0_addr   == p_sd0_a);
        assert (sd0_din    == p_sd0_d);
        assert (sd0_wmask  == p_sd0_m);
        assert (sd0_is_net == p_sd0_net);
      end
    end

  // 4. SDC multicycle invariant: rdata0_hold never transitions on active clk_cpu edge
  always_comb
    if (rst_n && cpu_rise) begin
      assert (sp0_rdata == sp0_rdata_p);
    end

endmodule

`default_nettype wire
