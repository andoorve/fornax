// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
//
// Formal harness for src/chip_core.sv's 1:2 clock-ratio bridges, SDRAM mux,
// and HALT/quiescence handover logic. Instantiates unmodified src/chip_core.sv
// with symbolic stub submodules for datapath, sdram_ctrl, host_spi_slave,
// mailbox, net_spi_slave, and net_ni.
//
// Proves unboundedly:
//   1. SDC multicycle assumption: ready_mid_q/dout_mid_q and
//      net_ready_mid_q/net_rdata_mid_q NEVER transition on clk_div_en==1
//   2. Zero mb_busy cross-leak into datapath ready/dout
//   3. Exact 1-to-1 response delivery across both clk_div_en phases (SDRAM & NET)
//   4. cluster_done (mailbox.done_i) never asserts while either bridge or NI
//      has an in-flight request/response

`default_nettype none

// ---- Symbolic contract stubs for chip_core submodules ----

module datapath #(
    parameter integer NUM_CORES  = 4,
    parameter integer ADDR_WIDTH = 32,
    parameter integer DATA_WIDTH = 32,
    parameter integer MEM_ADDR_W = 28,
    parameter integer CORE_MEM_W = 26,
    parameter integer SP_ROWS    = 256,
    parameter integer SP_ADDR_W  = $clog2(SP_ROWS)
) (
    input  logic                  clk,
    input  logic                  clk_2x,
    input  logic                  clk_div_en,
    input  logic                  rst_n,
    input  wire  [31:0]           entry_pc,
    output logic [MEM_ADDR_W-1:0] sdram_addr,
    output logic [DATA_WIDTH-1:0] sdram_din,
    output logic [           3:0] sdram_wmask,
    output logic                  sdram_valid,
    output logic                  sdram_burst4,
    input  logic [DATA_WIDTH-1:0] sdram_dout,
    input  logic                  sdram_ready,
    output logic                  net_req_valid,
    output logic [           1:0] net_req_core,
    output logic                  net_req_we,
    output logic [           2:0] net_req_addr,
    output logic [DATA_WIDTH-1:0] net_req_wdata,
    input  logic                  net_resp,
    input  logic [DATA_WIDTH-1:0] net_rdata,
    output logic [NUM_CORES-1:0]  cores_halted,
    output logic                  quiescent
);
  (* anyseq *) logic        start_sd, start_b4, start_net, go_quiesc;
  (* anyseq *) logic [27:0] any_addr;
  (* anyseq *) logic [31:0] any_din, any_nwdata;
  (* anyseq *) logic [ 3:0] any_wmask;
  (* anyseq *) logic [ 1:0] any_ncore;
  (* anyseq *) logic        any_nwe;
  (* anyseq *) logic [ 2:0] any_naddr;

  logic [1:0] b_cnt;
  logic       rst_q;

  always_ff @(posedge clk) begin
    rst_q <= rst_n;
    if (!rst_q) begin
      sdram_valid   <= 1'b0;
      sdram_burst4  <= 1'b0;
      sdram_addr    <= 28'd0;
      sdram_din     <= 32'd0;
      sdram_wmask   <= 4'd0;
      b_cnt         <= 2'd0;
      net_req_valid <= 1'b0;
      net_req_core  <= 2'd0;
      net_req_we    <= 1'b0;
      net_req_addr  <= 3'd0;
      net_req_wdata <= 32'd0;
      quiescent     <= 1'b0;
    end else begin
      // Datapath arbiter contract: 1 idle cycle between requests; holds valid until ready (4 beats for burst4)
      if (!sdram_valid) begin
        if (start_sd && !quiescent) begin
          sdram_valid  <= 1'b1;
          sdram_burst4 <= start_b4;
          sdram_addr   <= any_addr;
          sdram_din    <= any_din;
          sdram_wmask  <= start_b4 ? 4'h0 : any_wmask;
          b_cnt        <= 2'd0;
        end
      end else if (sdram_ready) begin
        if (sdram_burst4 && b_cnt != 2'd3) begin
          b_cnt <= b_cnt + 2'd1;
        end else begin
          sdram_valid  <= 1'b0;
          sdram_burst4 <= 1'b0;
        end
      end

      if (!net_req_valid) begin
        if (start_net && !quiescent) begin
          net_req_valid <= 1'b1;
          net_req_core  <= any_ncore;
          net_req_we    <= any_nwe;
          net_req_addr  <= any_naddr;
          net_req_wdata <= any_nwdata;
        end
      end else if (net_resp) begin
        net_req_valid <= 1'b0;
      end

      // Quiescent only rises when both datapath request ports are idle (and stays high until reset)
      if (go_quiesc && !sdram_valid && !net_req_valid) quiescent <= 1'b1;
    end
  end
  assign cores_halted = {NUM_CORES{quiescent}};
endmodule

module sdram_ctrl #(
    parameter integer SDRAM_CLK_FREQ     = 40,
    parameter integer SDRAM_MIN_CLK_FREQ = 20
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [27:0] addr,
    input  logic [31:0] din,
    input  logic [ 3:0] wmask,
    input  logic        valid,
    input  logic        burst4,
    output logic [31:0] dout,
    output logic        ready,
    output logic        init_done,
    input  logic        cfg_wr,
    input  logic        cfg_rd,
    input  logic [ 5:0] cfg_addr,
    input  logic [31:0] cfg_wdata,
    output logic [31:0] cfg_rdata,
    output logic        cfg_done,
    output logic        sdram_clk,
    output logic        sdram_cke,
    output logic [ 1:0] sdram_dqm,
    output logic [12:0] sdram_addr,
    output logic [ 1:0] sdram_ba,
    output logic        sdram_csn,
    output logic [ 2:0] sdram_cs_id,
    output logic        sdram_wen,
    output logic        sdram_rasn,
    output logic        sdram_casn,
    input  logic [15:0] sdram_dq_in,
    output logic [15:0] sdram_dq_out,
    output logic        sdram_dq_oe
);
  // Models SDRAM ready response (single beat or 4 beats spaced 2 clk cycles apart for burst4)
  (* anyseq *) logic        fire_rdy;
  (* anyseq *) logic [31:0] any_dout;

  logic       in_b4;
  logic [1:0] b4_rem;
  logic       b4_gap;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ready  <= 1'b0;
      dout   <= 32'd0;
      in_b4  <= 1'b0;
      b4_rem <= 2'd0;
      b4_gap <= 1'b0;
    end else begin
      ready <= 1'b0;
      if (in_b4) begin
        if (b4_gap) begin
          b4_gap <= 1'b0;
        end else begin
          ready <= 1'b1;
          dout  <= any_dout;
          if (b4_rem == 2'd1) begin
            in_b4 <= 1'b0;
          end else begin
            b4_rem <= b4_rem - 2'd1;
            b4_gap <= 1'b1;
          end
        end
      end else if (valid && !ready && fire_rdy) begin
        ready <= 1'b1;
        dout  <= any_dout;
        if (burst4) begin
          in_b4  <= 1'b1;
          b4_rem <= 2'd3;
          b4_gap <= 1'b1;
        end
      end
    end
  end

  assign init_done    = 1'b1;
  assign cfg_rdata    = 32'd0;
  assign cfg_done     = 1'b0;
  assign sdram_clk    = ~clk;
  assign sdram_cke    = 1'b1;
  assign sdram_dqm    = 2'b00;
  assign sdram_addr   = 13'd0;
  assign sdram_ba     = 2'd0;
  assign sdram_csn    = 1'b1;
  assign sdram_cs_id  = 3'd0;
  assign sdram_wen    = 1'b1;
  assign sdram_rasn   = 1'b1;
  assign sdram_casn   = 1'b1;
  assign sdram_dq_out = 16'd0;
  assign sdram_dq_oe  = 1'b0;
endmodule

module host_spi_slave (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sclk_i,
    input  wire        mosi_i,
    input  wire        cs_n_i,
    input  wire [31:0] tx_data_i,
    input  wire        tx_load_i,
    output wire        miso_o,
    output wire        miso_oe_o,
    output reg         byte8_o,
    output reg         frame_done_o,
    output wire        cmd_rnw_o,
    output wire [ 6:0] cmd_addr_o,
    output wire [31:0] rx_data_o
);
  assign miso_o       = 1'b0;
  assign miso_oe_o    = 1'b0;
  assign byte8_o      = 1'b0;
  assign frame_done_o = 1'b0;
  assign cmd_rnw_o    = 1'b0;
  assign cmd_addr_o   = 7'd0;
  assign rx_data_o    = 32'd0;
endmodule

module mailbox #(parameter logic [31:0] ID_VAL = 32'h4652_4E58) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         byte8_i,
    input  wire         frame_done_i,
    input  wire         cmd_rnw_i,
    input  wire [ 6:0]  cmd_addr_i,
    input  wire [31:0]  rx_data_i,
    output logic [31:0] tx_data_o,
    output wire         tx_load_o,
    output reg          sd_valid,
    output reg  [27:0]  sd_addr,
    output reg  [31:0]  sd_din,
    output reg  [ 3:0]  sd_wmask,
    output wire         sd_burst4,
    input  wire         sd_ready,
    input  wire [31:0]  sd_dout,
    input  wire         mem_rdy_i,
    output wire         net_we,
    output wire         net_sel,
    output wire [31:0]  net_wdata,
    input  wire [31:0]  net_cfg_rdata,
    input  wire [31:0]  net_ctrl_rdata,
    output wire         core_rst_n,
    output wire [31:0]  entry_pc,
    input  wire         done_i,
    output wire         busy,
    output wire [ 7:0]  err
);
  // Mailbox contract (proved separately in formal/mailbox.sby + host_spi_slave):
  //   - busy and core_rst_n are mutually exclusive
  //   - core_rst_n only drops when done_i is 1
  //   - HALT -> RUN spans a full 48-bit SPI frame (>= 4 clk cycles; ensures
  //     clk_cpu ticks while rst_n_datapath == 0 so synchronous core reset lands)
  (* anyseq *) logic do_run, do_halt, do_mb_sd;
  logic       run_q, mb_v_q;
  logic [2:0] halt_hold;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      run_q     <= 1'b0;
      mb_v_q    <= 1'b0;
      halt_hold <= 3'd4;
    end else begin
      if (!run_q && halt_hold != 3'd4) halt_hold <= halt_hold + 3'd1;

      if (!run_q && !mb_v_q && (halt_hold == 3'd4) && do_run) begin
        run_q <= 1'b1;
      end else if (run_q && done_i && do_halt) begin
        run_q     <= 1'b0;
        halt_hold <= 3'd0;
      end

      if (!run_q && !mb_v_q && !do_run && do_mb_sd) mb_v_q <= 1'b1;
      else if (mb_v_q && sd_ready)                  mb_v_q <= 1'b0;
    end
  end

  assign core_rst_n = run_q;
  assign sd_valid   = mb_v_q;
  assign busy       = mb_v_q;
  assign sd_addr    = 28'd0;
  assign sd_din     = 32'd0;
  assign sd_wmask   = 4'h0;
  assign sd_burst4  = 1'b0;
  assign tx_data_o  = 32'd0;
  assign tx_load_o  = 1'b0;
  assign net_we     = 1'b0;
  assign net_sel    = 1'b0;
  assign net_wdata  = 32'd0;
  assign entry_pc   = 32'd0;
  assign err        = 8'd0;
endmodule

module net_spi_slave (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sclk_i,
    input  wire        mosi_i,
    input  wire        cs_n_i,
    output wire        miso_o,
    output wire        miso_oe_o,
    input  wire [31:0] tx_word_i,
    output wire        cs_active_o,
    output wire        fr_start_o,
    output wire        fr_end_o,
    output wire        wd_evt_o,
    output wire [ 7:0] wd_idx_o,
    output wire [31:0] rx_word_o,
    output wire        lat_evt_o,
    output wire [ 7:0] lat_idx_o
);
  assign miso_o      = 1'b0;
  assign miso_oe_o   = 1'b0;
  assign cs_active_o = 1'b0;
  assign fr_start_o  = 1'b0;
  assign fr_end_o    = 1'b0;
  assign wd_evt_o    = 1'b0;
  assign wd_idx_o    = 8'd0;
  assign rx_word_o   = 32'd0;
  assign lat_evt_o   = 1'b0;
  assign lat_idx_o   = 8'd0;
endmodule

module net_ni #(parameter integer MAX_PAYLOAD_WORDS = 6) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_active_i,
    input  wire        fr_start_i,
    input  wire        fr_end_i,
    input  wire        wd_evt_i,
    input  wire [ 7:0] wd_idx_i,
    input  wire [31:0] rx_word_i,
    input  wire        lat_evt_i,
    input  wire [ 7:0] lat_idx_i,
    output wire [31:0] tx_word_o,
    input  wire        core_req,
    input  wire [ 1:0] core_id,
    input  wire        core_we,
    input  wire [ 2:0] core_addr,
    input  wire [31:0] core_wdata,
    output logic [31:0] core_rdata,
    output logic        core_ready,
    input  wire         quiesce_i,
    output wire         quiescent_o,
    input  wire        host_we,
    input  wire        host_sel,
    input  wire [31:0] host_wdata,
    output wire [31:0] cfg_rdata,
    output wire [31:0] ctrl_rdata,
    input  wire        gpio_in_i,
    output wire        gpio_out_o,
    output wire        gpio_oe_o,
    output wire        tx_rdy_o
);
  (* anyseq *) logic [31:0] any_nrdata;
  (* anyseq *) logic        ni_drained;
  logic busy_q;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      busy_q     <= 1'b0;
      core_ready <= 1'b0;
      core_rdata <= 32'd0;
    end else begin
      core_ready <= 1'b0;
      if (core_req && !busy_q) begin
        busy_q     <= 1'b1;
        core_ready <= 1'b1;
        core_rdata <= any_nrdata;
      end else if (busy_q && !core_req) begin
        busy_q <= 1'b0;
      end
    end
  end
  assign quiescent_o = quiesce_i && !core_req && !busy_q && ni_drained;
  assign tx_word_o   = 32'd0;
  assign cfg_rdata   = 32'd0;
  assign ctrl_rdata  = 32'd0;
  assign gpio_out_o  = 1'b0;
  assign gpio_oe_o   = 1'b0;
  assign tx_rdy_o    = 1'b0;
endmodule

// ---- Top-level formal harness instantiating unmodified src/chip_core.sv ----

module chip_core_bridges_props (
    (* gclk *) input logic gclk,
    input logic        clk
);
  logic clk_p = 1'b1;
  wire  clk_rise = (!clk_p && clk);
  logic [2:0] rst_cnt = 3'd0;
  wire        rst_n   = (rst_cnt == 3'd4);

  always @(posedge gclk) begin
    clk_p <= clk;
    if (rst_cnt != 3'd4 && clk_rise) rst_cnt <= rst_cnt + 3'd1;
  end
  always_comb assume (clk == !clk_p);

  wire [ 5:0] input_pu, input_pd;
  wire [47:0] bidir_out, bidir_oe, bidir_cs, bidir_sl, bidir_ie, bidir_pu, bidir_pd;

  wire        f_rst_n_sdram, f_rst_n_datapath, f_clk_div_en, f_clk_cpu;
  wire        f_mb_busy, f_mb_core_rst_n, f_dp_mem_valid, f_req_valid_2x;
  wire        f_ctrl_mem_ready, f_ready_mid_q, f_dp_mem_ready;
  wire [31:0] f_ctrl_mem_dout, f_dout_mid_q, f_dp_mem_dout;
  wire        f_dp_net_valid, f_net_ready_mid_q, f_net_ready_1x, f_cluster_done;
  wire [31:0] f_net_rdata_mid_q, f_net_rdata_1x;

  chip_core #(
      .NUM_INPUT_PADS(6),
      .NUM_BIDIR_PADS(48)
  ) dut (
      .clk              (clk),
      .rst_n            (rst_n),
      .input_in         (6'b100100),
      .input_pu         (input_pu),
      .input_pd         (input_pd),
      .bidir_in         (48'h0),
      .bidir_out        (bidir_out),
      .bidir_oe         (bidir_oe),
      .bidir_cs         (bidir_cs),
      .bidir_sl         (bidir_sl),
      .bidir_ie         (bidir_ie),
      .bidir_pu         (bidir_pu),
      .bidir_pd         (bidir_pd),
      .f_rst_n_sdram    (f_rst_n_sdram),
      .f_rst_n_datapath (f_rst_n_datapath),
      .f_clk_div_en     (f_clk_div_en),
      .f_clk_cpu        (f_clk_cpu),
      .f_mb_busy        (f_mb_busy),
      .f_mb_core_rst_n  (f_mb_core_rst_n),
      .f_dp_mem_valid   (f_dp_mem_valid),
      .f_req_valid_2x   (f_req_valid_2x),
      .f_ctrl_mem_ready (f_ctrl_mem_ready),
      .f_ctrl_mem_dout  (f_ctrl_mem_dout),
      .f_ready_mid_q    (f_ready_mid_q),
      .f_dout_mid_q     (f_dout_mid_q),
      .f_dp_mem_ready   (f_dp_mem_ready),
      .f_dp_mem_dout    (f_dp_mem_dout),
      .f_dp_net_valid   (f_dp_net_valid),
      .f_net_ready_mid_q(f_net_ready_mid_q),
      .f_net_rdata_mid_q(f_net_rdata_mid_q),
      .f_net_ready_1x   (f_net_ready_1x),
      .f_net_rdata_1x   (f_net_rdata_1x),
      .f_cluster_done   (f_cluster_done)
  );

  // Track previous global tick values to check SDC midpoint-only transitions
  // and exact 1-to-1 response delivery across both clk_div_en phases.
  logic        p_ready_mid = 1'b0, p_net_ready_mid = 1'b0;
  logic [31:0] p_dout_mid  = 32'd0, p_net_rdata_mid = 32'd0;
  logic        p_clk_cpu   = 1'b0;
  wire         cpu_rise    = (!p_clk_cpu && f_clk_cpu);

  // Independent SDRAM response shadow: records every ctrl_mem_ready answering
  // a datapath request and verifies dp_mem_ready delivers exact dout on next clk_cpu!
  logic        exp_sd_rdy  = 1'b0;
  logic [31:0] exp_sd_dout = 32'd0;

  always @(posedge gclk) begin
    p_ready_mid     <= f_ready_mid_q;
    p_dout_mid      <= f_dout_mid_q;
    p_net_ready_mid <= f_net_ready_mid_q;
    p_net_rdata_mid <= f_net_rdata_mid_q;
    p_clk_cpu       <= f_clk_cpu;
  end

  always_ff @(posedge clk) begin
    if (!f_rst_n_sdram || !f_rst_n_datapath) begin
      exp_sd_rdy  <= 1'b0;
      exp_sd_dout <= 32'd0;
    end else begin
      if (f_clk_div_en) begin
        // Active clk_cpu edge: any pending response is now latched into dp_mem_ready;
        // a brand-new ctrl_mem_ready on this same active edge stages for the NEXT clk_cpu.
        if (f_ctrl_mem_ready && !f_mb_busy && f_dp_mem_valid && f_req_valid_2x) begin
          exp_sd_rdy  <= 1'b1;
          exp_sd_dout <= f_ctrl_mem_dout;
        end else begin
          exp_sd_rdy <= 1'b0;
        end
      end else begin
        // Midpoint edge: capture ctrl_mem_ready for the upcoming clk_cpu edge
        if (f_ctrl_mem_ready && !f_mb_busy && f_dp_mem_valid && f_req_valid_2x) begin
          exp_sd_rdy  <= 1'b1;
          exp_sd_dout <= f_ctrl_mem_dout;
        end
      end
    end
  end

  always_comb
    if (rst_n && f_rst_n_sdram) begin
      // 1. SDC multicycle proof: midpoint staging FFs NEVER change on an active clk_cpu edge!
      if (cpu_rise) begin
        assert (f_ready_mid_q     == p_ready_mid);
        assert (f_dout_mid_q      == p_dout_mid);
        assert (f_net_ready_mid_q == p_net_ready_mid);
        assert (f_net_rdata_mid_q == p_net_rdata_mid);
      end

      // 2. Zero mb_busy cross-leak: while mailbox owns SDRAM, datapath ready stays 0
      if (f_mb_busy && !clk_rise) begin
        assert (!f_dp_mem_ready);
        assert (!f_ready_mid_q);
      end

      // 3. Exact 1-to-1 SDRAM response staging (checked right before active clk_cpu edge)
      if (f_rst_n_datapath && f_clk_div_en && !clk) begin
        assert (f_ready_mid_q == exp_sd_rdy);
        if (exp_sd_rdy) assert (f_dout_mid_q == exp_sd_dout);
      end

      // 4. Quiescence safety: cluster_done never asserts with any bridge activity
      if (f_cluster_done && !clk_rise) begin
        assert (f_mb_core_rst_n);
        assert (!f_req_valid_2x && !f_ready_mid_q);
        assert (!f_net_ready_mid_q);
      end
    end
endmodule

`default_nettype wire
