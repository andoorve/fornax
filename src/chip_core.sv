// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none
`include "core_defines.svh"

module chip_core #(
    parameter integer NUM_INPUT_PADS,
    parameter integer NUM_BIDIR_PADS,
    parameter integer SDRAM_CLK_FREQ     = 40,  // MHz max SDRAM clock (min-wait timings)
    parameter integer SDRAM_MIN_CLK_FREQ = 20   // MHz min SDRAM clock (refresh interval)
) (
`ifdef USE_POWER_PINS
    inout wire VDD,
    inout wire VSS,
`endif

    input logic clk,   // clock
    input logic rst_n, // reset (active low)

    /* verilator lint_off SYNCASYNCNET */
    input  logic [NUM_INPUT_PADS-1:0] input_in,  // bits 0,3 = SPI sclk clocks; 1,2,4,5 = data/cs_n
    /* verilator lint_on SYNCASYNCNET */
    output logic [NUM_INPUT_PADS-1:0] input_pu,  // Pull-up
    output logic [NUM_INPUT_PADS-1:0] input_pd,  // Pull-down

    input  logic [NUM_BIDIR_PADS-1:0] bidir_in,   // Input value
    output logic [NUM_BIDIR_PADS-1:0] bidir_out,  // Output value
    output logic [NUM_BIDIR_PADS-1:0] bidir_oe,   // Output enable
    output logic [NUM_BIDIR_PADS-1:0] bidir_cs,   // Input type (0=CMOS Buffer, 1=Schmitt Trigger)
    output logic [NUM_BIDIR_PADS-1:0] bidir_sl,   // Slew rate (0=fast, 1=slow)
    output logic [NUM_BIDIR_PADS-1:0] bidir_ie,   // Input enable
    output logic [NUM_BIDIR_PADS-1:0] bidir_pu,   // Pull-up
    output logic [NUM_BIDIR_PADS-1:0] bidir_pd    // Pull-down
`ifdef FORMAL
    ,
    output logic        f_rst_n_sdram,
    output logic        f_rst_n_datapath,
    output logic        f_clk_div_en,
    output logic        f_clk_cpu,
    output logic        f_mb_busy,
    output logic        f_mb_core_rst_n,
    output logic        f_dp_mem_valid,
    output logic        f_req_valid_2x,
    output logic        f_ctrl_mem_ready,
    output logic [31:0] f_ctrl_mem_dout,
    output logic        f_ready_mid_q,
    output logic [31:0] f_dout_mid_q,
    output logic        f_dp_mem_ready,
    output logic [31:0] f_dp_mem_dout,
    output logic        f_dp_net_valid,
    output logic        f_net_ready_mid_q,
    output logic [31:0] f_net_rdata_mid_q,
    output logic        f_net_ready_1x,
    output logic [31:0] f_net_rdata_1x,
    output logic        f_cluster_done
`endif
);

  // SDRAM interface signals between datapath (1x clk_cpu) and sdram_ctrl (2x clk)
  logic [27:0] mem_addr;
  logic [31:0] mem_din;
  logic [ 3:0] mem_wmask;
  logic        dp_mem_valid;
  logic [31:0] dp_mem_dout;
  logic        dp_mem_ready;
  logic [31:0] ctrl_mem_dout;
  logic        ctrl_mem_ready;
  logic        ready_hold;
  logic [31:0] dout_hold;
  (* keep *)logic        ready_mid_q;
  (* keep *)logic [31:0] dout_mid_q;
  logic        sdram_init_done;
  logic [31:0] cfg_rdata;
  logic        cfg_done;

  // NET ring core-port request (datapath -> NI), 1x clk_cpu domain
  logic        dp_net_req_valid;
  logic        dp_quiescent;
  logic [1:0]  dp_net_req_core;
  logic        dp_net_req_we;
  logic [2:0]  dp_net_req_addr;
  logic [31:0] dp_net_req_wdata;

  // External SDRAM pin signals
  logic        sdram_clk;
  logic        sdram_cke;
  logic [ 1:0] sdram_dqm;
  logic [12:0] sdram_addr;
  logic [ 1:0] sdram_ba;
  logic        sdram_csn;
  logic [ 2:0] sdram_cs_id;
  logic        sdram_wen;
  logic        sdram_rasn;
  logic        sdram_casn;
  logic [15:0] sdram_dq_in;
  logic [15:0] sdram_dq_out;
  logic        sdram_dq_oe;

  // ------------------------------------------------------------------
  // Host mailbox interface (HOST_IF.md V1): SPI pads + SDRAM port mux.
  // Present only in slots with >= 6 input pads and >= 48 bidir pads
  // (SLOT_1X0P5); other slots run legacy (cores free-run from reset).
  // ------------------------------------------------------------------
  localparam bit SPI_EN = (NUM_BIDIR_PADS >= 48) && (NUM_INPUT_PADS >= 6);

  // Mailbox SDRAM request (2x clk domain, muxed with the datapath bridge)
  wire        mb_sd_valid;
  wire [27:0] mb_sd_addr;
  wire [31:0] mb_sd_din;
  wire [ 3:0] mb_sd_wmask;
  wire        mb_sd_burst4;
  wire        mb_busy;
  wire        mb_core_rst_n;
  wire [31:0] mb_entry_pc;
  wire        mb_miso;
  wire        mb_miso_oe;

  // SDRAM request mux: the mailbox owns the port while a transfer is in
  // flight (V1: cores are halted during host transfers, so datapath
  // requests are idle then — no arbitration needed)
  wire        mux_valid;
  wire [27:0] mux_addr;
  wire [31:0] mux_din;
  wire [ 3:0] mux_wmask;
  wire        mux_burst4;

  // NET (v3, off-chip switch; NET_SWITCH_PLAN.md §2.1): inputs[3..5]
  // (sclk, mosi, cs_n) + bidir[47] (miso) on North; bidir[45:43] on West:
  // [43] = bidir GPIO (0xF000_0010), [44] = net_tx_rdy, [45] = clk_cpu_div2.
  // Present only in the SLOT_1X0P5 slot (same condition as SPI_EN).
  wire        spi_s_miso;
  wire        spi_s_miso_oe;
  wire        gpio_out;
  wire        gpio_oe;
  wire        net_tx_rdy;
  logic       clk_cpu_div2_q;
  logic       net_ready_1x;
  logic [31:0] net_rdata_1x;

  // Synchronize and buffer external reset to isolate rst_n_pad/Y from core fanout
  (* keep *)logic        rst_n_q1;
  (* keep *)logic        rst_n_datapath;
  /* verilator lint_off SYNCASYNCNET */
  (* keep *)logic        rst_n_sdram;   // sync reset in clk domain, async reset in SPI sclk domains
  /* verilator lint_on SYNCASYNCNET */
  (* keep *)logic        clk_div_en;
  logic        clk_cpu;

  always_ff @(posedge clk) begin
    rst_n_q1       <= rst_n;
    // Core-domain reset: RUN (mailbox) releases, HALT asserts. The mailbox
    // itself is reset only by the external rst_n (rst_n_sdram), so HALT
    // never kills the host's way back in.
    rst_n_datapath <= rst_n_q1 & mb_core_rst_n;
    rst_n_sdram    <= rst_n_q1;
    if (!rst_n_datapath) begin
      clk_div_en <= 1'b1;
    end else begin
      clk_div_en <= ~clk_div_en;
    end
  end

`ifdef __librelane__
  `define USE_GF180_ICG
`endif
`ifdef SYNTHESIS
  `define USE_GF180_ICG
`endif

`ifdef USE_GF180_ICG
  (* keep *)
  gf180mcu_fd_sc_mcu7t5v0__icgtp_4 u_cpu_clk_gate (
`ifdef USE_POWER_PINS
      .VDD(VDD),
      .VSS(VSS),
      .VNW(VDD),
      .VPW(VSS),
`endif
      .CLK(clk),
      .E  (clk_div_en),
      .TE (1'b0),
      .Q  (clk_cpu)
  );
`else
  /* verilator lint_off LATCH */
  logic clk_gate_en_lat;
  always_latch begin
    if (!clk) clk_gate_en_lat = clk_div_en;
  end
  /* verilator lint_on LATCH */
  assign clk_cpu = clk & clk_gate_en_lat;
`endif

  // 1:2 clock-ratio handshake bridge (datapath @ 1x clk_cpu <-> sdram_ctrl @ 2x clk)
  logic        dp_mem_burst4;
  logic        req_valid_2x;
  logic        req_burst4_2x;
  logic        req_done_2x;
  logic [27:0] req_addr_2x;
  logic [31:0] req_din_2x;
  logic [ 3:0] req_wmask_2x;
  logic        rst_n_cpu;
  logic        dp_ready_1x;
  logic [31:0] dp_dout_1x;

  always_ff @(posedge clk) begin
    if (!rst_n_sdram) begin
      req_valid_2x  <= 1'b0;
      req_burst4_2x <= 1'b0;
      req_done_2x   <= 1'b0;
      req_addr_2x   <= 28'd0;
      req_din_2x    <= 32'd0;
      req_wmask_2x  <= 4'd0;
      ready_hold    <= 1'b0;
      dout_hold     <= 32'd0;
      ready_mid_q   <= 1'b0;
      dout_mid_q    <= 32'd0;
    end else begin
      req_valid_2x  <= dp_mem_valid;
      req_burst4_2x <= dp_mem_burst4;
      req_addr_2x   <= mem_addr;
      req_din_2x    <= mem_din;
      req_wmask_2x  <= mem_wmask;
      if (!dp_mem_valid || !req_valid_2x) begin
        req_done_2x <= 1'b0;
        ready_hold  <= 1'b0;
        if (!clk_div_en) ready_mid_q <= 1'b0;
      end else begin
        // Midpoint-only (clk_div_en==0) output staging into clk_cpu:
        // ready_mid_q/dout_mid_q NEVER transition on the active clk_cpu edge
        // (clk_div_en==1), eliminating clk_PAD->clk_cpu hold skew hazards.
        if (!clk_div_en) begin
          if (ctrl_mem_ready && !mb_busy) begin
            req_done_2x <= 1'b1;
            ready_mid_q <= 1'b1;
            dout_mid_q  <= ctrl_mem_dout;
            ready_hold  <= 1'b0;
          end else begin
            ready_mid_q <= ready_hold;
            dout_mid_q  <= dout_hold;
            ready_hold  <= 1'b0;
          end
        end else if (ctrl_mem_ready && !mb_busy) begin
          // !mb_busy: only accept a ready that certifies OUR request.
          req_done_2x <= 1'b1;
          ready_hold  <= 1'b1;
          dout_hold   <= ctrl_mem_dout;
        end
      end
    end
  end

  always_ff @(posedge clk_cpu) begin
    rst_n_cpu <= rst_n_datapath;
    if (!rst_n_cpu) begin
      dp_ready_1x    <= 1'b0;
      dp_dout_1x     <= 32'd0;
      clk_cpu_div2_q <= 1'b0;
    end else begin
      dp_ready_1x    <= ready_mid_q;
      dp_dout_1x     <= dout_mid_q;
      clk_cpu_div2_q <= ~clk_cpu_div2_q;
    end
  end

  assign dp_mem_ready   = dp_ready_1x;
  assign dp_mem_dout    = dp_dout_1x;

  datapath u_datapath (
      .clk         (clk_cpu),
      .clk_2x      (clk),
      .clk_div_en  (clk_div_en),
      .rst_n       (rst_n_datapath),
`ifdef USE_POWER_PINS
      .VDD         (VDD),
      .VSS         (VSS),
`endif
      .sdram_addr  (mem_addr),
      .sdram_din   (mem_din),
      .sdram_wmask (mem_wmask),
      .sdram_valid (dp_mem_valid),
      .sdram_burst4(dp_mem_burst4),
      .sdram_dout  (dp_mem_dout),
      .sdram_ready (dp_mem_ready),
      .entry_pc    (mb_entry_pc),
      .net_req_valid (dp_net_req_valid),
      .net_req_core  (dp_net_req_core),
      .net_req_we    (dp_net_req_we),
      .net_req_addr  (dp_net_req_addr),
      .net_req_wdata (dp_net_req_wdata),
      .net_resp      (net_ready_1x),
      .net_rdata     (net_rdata_1x),
      .cores_halted  (),
      .quiescent     (dp_quiescent)
  );

  sdram_ctrl #(
      .SDRAM_CLK_FREQ     (SDRAM_CLK_FREQ),
      .SDRAM_MIN_CLK_FREQ (SDRAM_MIN_CLK_FREQ)
  ) u_sdram_ctrl (
      .clk         (clk),
      .rst_n       (rst_n_sdram),
      .addr        (mux_addr),
      .din         (mux_din),
      .wmask       (mux_wmask),
      .valid       (mux_valid),
      .burst4      (mux_burst4),
      .dout        (ctrl_mem_dout),
      .ready       (ctrl_mem_ready),
      .init_done   (sdram_init_done),
      .cfg_wr      (1'b0),
      .cfg_rd      (1'b0),
      .cfg_addr    (6'd0),
      .cfg_wdata   (32'd0),
      .cfg_rdata   (cfg_rdata),
      .cfg_done    (cfg_done),
      .sdram_clk   (sdram_clk),
      .sdram_cke   (sdram_cke),
      .sdram_dqm   (sdram_dqm),
      .sdram_addr  (sdram_addr),
      .sdram_ba    (sdram_ba),
      .sdram_csn   (sdram_csn),
      .sdram_cs_id (sdram_cs_id),
      .sdram_wen   (sdram_wen),
      .sdram_rasn  (sdram_rasn),
      .sdram_casn  (sdram_casn),
      .sdram_dq_in (sdram_dq_in),
      .sdram_dq_out(sdram_dq_out),
      .sdram_dq_oe (sdram_dq_oe)
  );

  // ------------------------------------------------------------------
  // Mailbox + SPI slave (present only when the pads exist)
  // ------------------------------------------------------------------
  generate
    if (SPI_EN) begin : g_hostif
      wire [31:0] mb_tx_data;
      wire        mb_tx_load;
      wire        mb_byte8;
      wire        mb_frame_done;
      wire        mb_rnw;
      wire [ 6:0] mb_cmd_addr;
      wire [31:0] mb_rx_data;

      host_spi_slave u_host_spi_slave (
          .clk         (clk),
          .rst_n       (rst_n_sdram),
          .sclk_i      (input_in[0]),
          .mosi_i      (input_in[1]),
          .cs_n_i      (input_in[2]),
          .tx_data_i   (mb_tx_data),
          .tx_load_i   (mb_tx_load),
          .miso_o      (mb_miso),
          .miso_oe_o   (mb_miso_oe),
          .byte8_o     (mb_byte8),
          .frame_done_o(mb_frame_done),
          .cmd_rnw_o   (mb_rnw),
          .cmd_addr_o  (mb_cmd_addr),
          .rx_data_o   (mb_rx_data)
      );

      logic       mb_net_we;
      logic       mb_net_sel;
      logic [31:0] mb_net_wdata;
      logic [31:0] net_cfg_rdata;
      logic [31:0] net_ctrl_rdata;

      // dp_quiescent is produced on the ICG-divided clk_cpu, synchronous to
      // clk (same single-flop bridge pattern as req_valid_2x); it stays high
      // after all lanes halt and their requests drain.
      logic        nr_core_ready;
      logic [31:0] nr_core_rdata;
      logic dp_done_2x;
      logic net_req_valid_2x, net_req_done_2x, net_ready_hold;
      (* keep *)logic        net_ready_mid_q;
      (* keep *)logic [31:0] net_rdata_mid_q;
      wire net_quiescent;
      wire bridges_idle = !req_valid_2x && !req_done_2x && !ready_hold && !ready_mid_q &&
                          !net_req_valid_2x && !net_req_done_2x && !net_ready_hold && !net_ready_mid_q;
      wire start_cleanup = mb_core_rst_n && dp_done_2x && bridges_idle;
      // Local deliveries drop only from the first completion until the next
      // RUN: pre-RUN bring-up traffic must still buffer for the first program
      // (netring_multichip_tb), post-HALT traffic must not leak into run N+1.
      logic net_cleanup_q;
      wire cluster_done = start_cleanup && net_quiescent;

      always_ff @(posedge clk) begin
        if (!rst_n_sdram || !mb_core_rst_n) dp_done_2x <= 1'b0;
        else dp_done_2x <= dp_quiescent;
      end

      always_ff @(posedge clk) begin
        if (!rst_n_sdram) net_cleanup_q <= 1'b0;
        else if (start_cleanup) net_cleanup_q <= 1'b1;
        else if (mb_core_rst_n && !dp_done_2x) net_cleanup_q <= 1'b0;
      end

      mailbox #(
          .ID_VAL(32'h4652_4E58)
      ) u_mailbox (
          .clk         (clk),
          .rst_n       (rst_n_sdram),
          .byte8_i     (mb_byte8),
          .frame_done_i(mb_frame_done),
          .cmd_rnw_i   (mb_rnw),
          .cmd_addr_i  (mb_cmd_addr),
          .rx_data_i   (mb_rx_data),
          .tx_data_o   (mb_tx_data),
          .tx_load_o   (mb_tx_load),
          .sd_valid    (mb_sd_valid),
          .sd_addr     (mb_sd_addr),
          .sd_din      (mb_sd_din),
          .sd_wmask    (mb_sd_wmask),
          .sd_burst4   (mb_sd_burst4),
          .sd_ready    (ctrl_mem_ready),
          .sd_dout     (ctrl_mem_dout),
          .mem_rdy_i   (sdram_init_done),
          .net_we      (mb_net_we),
          .net_sel     (mb_net_sel),
          .net_wdata   (mb_net_wdata),
          .net_cfg_rdata(net_cfg_rdata),
          .net_ctrl_rdata(net_ctrl_rdata),
          .core_rst_n  (mb_core_rst_n),
          .entry_pc    (mb_entry_pc),
          .done_i      (cluster_done),
          .busy        (mb_busy),
          .err         ()
      );

      // ----------------------------------------------------------------
      // NET core-port bridge (1x clk_cpu <-> 2x clk), same pattern as
      // the SDRAM request bridge above.
      // ----------------------------------------------------------------
      logic [1:0]  net_req_core_2x;
      logic        net_req_we_2x;
      logic [2:0]  net_req_addr_2x;
      logic [31:0] net_req_wdata_2x;
      logic [31:0] net_rdata_hold;

      always_ff @(posedge clk) begin
        if (!rst_n_sdram) begin
          net_req_valid_2x <= 1'b0;
          net_req_done_2x  <= 1'b0;
          net_req_core_2x  <= 2'd0;
          net_req_we_2x    <= 1'b0;
          net_req_addr_2x  <= 3'd0;
          net_req_wdata_2x <= 32'd0;
          net_ready_hold   <= 1'b0;
          net_rdata_hold   <= 32'd0;
          net_ready_mid_q  <= 1'b0;
          net_rdata_mid_q  <= 32'd0;
        end else begin
          net_req_valid_2x <= dp_net_req_valid;
          net_req_core_2x  <= dp_net_req_core;
          net_req_we_2x    <= dp_net_req_we;
          net_req_addr_2x  <= dp_net_req_addr;
          net_req_wdata_2x <= dp_net_req_wdata;
          if (!dp_net_req_valid || !net_req_valid_2x) begin
            net_req_done_2x <= 1'b0;
            net_ready_hold  <= 1'b0;
            if (!clk_div_en) net_ready_mid_q <= 1'b0;
          end else begin
            // Midpoint-only (clk_div_en==0) output staging into clk_cpu.
            if (!clk_div_en) begin
              if (nr_core_ready) begin
                net_req_done_2x <= 1'b1;
                net_ready_mid_q <= 1'b1;
                net_rdata_mid_q <= nr_core_rdata;
                net_ready_hold  <= 1'b0;
              end else begin
                net_ready_mid_q <= net_ready_hold;
                net_rdata_mid_q <= net_rdata_hold;
                net_ready_hold  <= 1'b0;
              end
            end else if (nr_core_ready) begin
              net_req_done_2x <= 1'b1;
              net_ready_hold  <= 1'b1;
              net_rdata_hold  <= nr_core_rdata;
            end
          end
        end
      end

      always_ff @(posedge clk_cpu) begin
        if (!rst_n_cpu) begin
          net_ready_1x <= 1'b0;
          net_rdata_1x <= 32'd0;
        end else begin
          net_ready_1x <= net_ready_mid_q;
          net_rdata_1x <= net_rdata_mid_q;
        end
      end

`ifdef NET_RING_EN
      // 2-FF CDC synchronizer for async bidir[43] GPIO input (keeps net_ni single-clock)
      logic [1:0] gpio_in_sync;
      always_ff @(posedge clk) begin
        if (!rst_n_sdram) gpio_in_sync <= 2'b00;
        else              gpio_in_sync <= {gpio_in_sync[0], bidir_in[43]};
      end

      wire        ni_cs_active;
      wire        ni_fr_start;
      wire        ni_fr_end;
      wire        ni_wd_evt;
      wire [ 7:0] ni_wd_idx;
      wire [31:0] ni_rx_word;
      wire        ni_lat_evt;
      wire [ 7:0] ni_lat_idx;
      wire [31:0] ni_tx_word;

      net_spi_slave u_net_spi_slave (
          .clk        (clk),
          .rst_n      (rst_n_sdram),
          .sclk_i     (input_in[3]),
          .mosi_i     (input_in[4]),
          .cs_n_i     (input_in[5]),
          .miso_o     (spi_s_miso),
          .miso_oe_o  (spi_s_miso_oe),
          .tx_word_i  (ni_tx_word),
          .cs_active_o(ni_cs_active),
          .fr_start_o (ni_fr_start),
          .fr_end_o   (ni_fr_end),
          .wd_evt_o   (ni_wd_evt),
          .wd_idx_o   (ni_wd_idx),
          .rx_word_o  (ni_rx_word),
          .lat_evt_o  (ni_lat_evt),
          .lat_idx_o  (ni_lat_idx)
      );

      net_ni #(
          .MAX_PAYLOAD_WORDS(6)
      ) u_net_ni (
          .clk        (clk),
          .rst_n      (rst_n_sdram),
          .cs_active_i(ni_cs_active),
          .fr_start_i (ni_fr_start),
          .fr_end_i   (ni_fr_end),
          .wd_evt_i   (ni_wd_evt),
          .wd_idx_i   (ni_wd_idx),
          .rx_word_i  (ni_rx_word),
          .lat_evt_i  (ni_lat_evt),
          .lat_idx_i  (ni_lat_idx),
          .tx_word_o  (ni_tx_word),
          .core_req   (net_req_valid_2x && !net_req_done_2x),
          .core_id    (net_req_core_2x),
          .core_we    (net_req_we_2x),
          .core_addr  (net_req_addr_2x),
          .core_wdata (net_req_wdata_2x),
          .core_rdata (nr_core_rdata),
          .core_ready (nr_core_ready),
          .quiesce_i  (net_cleanup_q),
          .quiescent_o(net_quiescent),
          .host_we    (mb_net_we),
          .host_sel   (mb_net_sel),
          .host_wdata (mb_net_wdata),
          .cfg_rdata  (net_cfg_rdata),
          .ctrl_rdata (net_ctrl_rdata),
          .gpio_in_i  (gpio_in_sync[1]),
          .gpio_out_o (gpio_out),
          .gpio_oe_o  (gpio_oe),
          .tx_rdy_o   (net_tx_rdy)
      );
`else
      // No NI: NET-window accesses complete immediately with 0 (same
      // contract as legacy no-hostif slots); HALT quiescence is instant;
      // link pads go dead.
      assign nr_core_ready  = 1'b1;
      assign nr_core_rdata  = 32'h0;
      assign spi_s_miso     = 1'b0;
      assign spi_s_miso_oe  = 1'b0;
      assign gpio_out       = 1'b0;
      assign gpio_oe        = 1'b0;
      assign net_tx_rdy     = 1'b0;
      assign net_quiescent  = 1'b1;
      assign net_cfg_rdata  = 32'h0;
      assign net_ctrl_rdata = 32'h0;
      wire _unused_net_ring = &{1'b0, mb_net_we, mb_net_sel, mb_net_wdata,
                                net_cleanup_q,
                                net_req_core_2x, net_req_we_2x, net_req_addr_2x,
                                net_req_wdata_2x};
`endif

      assign mux_valid   = mb_busy ? mb_sd_valid : (req_valid_2x && !req_done_2x);
      assign mux_addr    = mb_busy ? mb_sd_addr  : req_addr_2x;
      assign mux_din     = mb_busy ? mb_sd_din   : req_din_2x;
      assign mux_wmask   = mb_busy ? mb_sd_wmask : req_wmask_2x;
      assign mux_burst4  = mb_busy ? mb_sd_burst4 : req_burst4_2x;
    end else begin : g_no_hostif
      assign mux_valid     = req_valid_2x && !req_done_2x;
      assign mb_busy       = 1'b0;
      assign mux_addr      = req_addr_2x;
      assign mux_din       = req_din_2x;
      assign mux_wmask     = req_wmask_2x;
      assign mux_burst4    = req_burst4_2x;
      assign mb_core_rst_n = 1'b1;   // legacy: cores free-run from reset
      assign mb_entry_pc   = 32'h0;
      assign mb_miso       = 1'b0;
      assign mb_miso_oe    = 1'b0;
      assign mb_sd_valid   = 1'b0;
      assign mb_sd_addr    = 28'h0;
      assign mb_sd_din     = 32'h0;
      assign mb_sd_wmask   = 4'h0;
      assign mb_sd_burst4  = 1'b0;
      // No NI: NET-window accesses complete immediately with 0 (legacy
      // slots have no ring)
      assign net_ready_1x  = 1'b1;
      assign net_rdata_1x  = 32'h0;
      assign spi_s_miso    = 1'b0;
      assign spi_s_miso_oe = 1'b0;
      assign gpio_out      = 1'b0;
      assign gpio_oe       = 1'b0;
      assign net_tx_rdy    = 1'b0;
      wire _unused_legacy  = &{1'b0, dp_net_req_valid, dp_net_req_core, dp_net_req_we,
                               dp_net_req_addr, dp_net_req_wdata, mb_sd_valid, mb_sd_addr,
                               mb_sd_din, mb_sd_wmask, mb_sd_burst4, mb_miso, mb_miso_oe,
                               spi_s_miso, spi_s_miso_oe, gpio_out, gpio_oe, net_tx_rdy,
                               clk_cpu_div2_q};
    end
  endgenerate

  // Input pad mapping (all in_s Schmitt on North when SPI_EN):
  //   [0] : mailbox spi_sclk (PD, CPOL=0 idle-low)
  //   [1] : mailbox spi_mosi (PD)
  //   [2] : mailbox spi_cs_n (PU, active-low)
  //   [3] : NET spi_s_sclk   (PD, CPOL=0 idle-low)
  //   [4] : NET spi_s_mosi   (PD)
  //   [5] : NET spi_s_cs_n   (PU, active-low)
  //
  // Bidir pad mapping:
  //   [15:0]  : sdram_dq[15:0] (bidirectional)
  //   [28:16] : sdram_addr[12:0]
  //   [30:29] : sdram_ba[1:0]
  //   [32:31] : sdram_dqm[1:0]
  //   [33]    : sdram_csn
  //   [34]    : sdram_rasn
  //   [35]    : sdram_casn
  //   [36]    : sdram_wen
  //   [37]    : sdram_cke
  //   [38]    : sdram_clk
  //   [39]    : sdram_init_done
  //   [42:40] : sdram_cs_id[2:0]
  //   [43]    : bidir GPIO (0xF000_0010; West, Schmitt, slow slew, PU/IE=~oe)
  //   [44]    : net_tx_rdy (West, registered output, slow slew)
  //   [45]    : clk_cpu_div2 (West, diagnostic toggle output, slow slew)
  //   [46]    : mailbox spi_miso (North, tri-state, no pull, IE=0)
  //   [47]    : NET spi_s_miso   (North, tri-state, no pull, IE=0)
  assign sdram_dq_in = bidir_in[15:0];

  logic [26:0] sdram_ctrl_pins;
  assign sdram_ctrl_pins = {
    sdram_cs_id,
    sdram_init_done,
    sdram_clk,
    sdram_cke,
    sdram_wen,
    sdram_casn,
    sdram_rasn,
    sdram_csn,
    sdram_dqm,
    sdram_ba,
    sdram_addr
  };

  generate
    if (SPI_EN) begin : g_pad_spi
      always_comb begin
        input_pu  = '0;
        input_pd  = '1;
        bidir_oe  = {{(NUM_BIDIR_PADS - 16) {1'b1}}, {16{sdram_dq_oe}}};
        bidir_out = NUM_BIDIR_PADS'({sdram_ctrl_pins, sdram_dq_out});
        bidir_pu  = '0;
        bidir_cs  = '0;
        bidir_sl  = '0;
        bidir_ie  = {{(NUM_BIDIR_PADS - 16) {1'b0}}, {16{~sdram_dq_oe}}};

        // Dedicated SPI inputs on North (mode 0): PD on sclk/mosi (default),
        // PU on active-low cs_n (never drive PU and PD high together).
        input_pu[2] = 1'b1;         // mailbox spi_cs_n (active-low)
        input_pd[2] = 1'b0;
        input_pu[5] = 1'b1;         // NET spi_s_cs_n (active-low)
        input_pd[5] = 1'b0;

        // Auxiliary West pads: [43] bidir GPIO, [44] net_tx_rdy, [45] clk_cpu_div2.
        // Slow slew on [45:43] limits SSO noise onto adjacent sdram_cs_id[2:0].
        bidir_oe[43]  = gpio_oe;
        bidir_out[43] = gpio_out;
        bidir_ie[43]  = ~gpio_oe;
        bidir_pu[43]  = ~gpio_oe;
        bidir_cs[43]  = 1'b1;       // Schmitt trigger input
        bidir_sl[43]  = 1'b1;

        bidir_oe[44]  = 1'b1;
        bidir_out[44] = net_tx_rdy;
        bidir_sl[44]  = 1'b1;

        bidir_oe[45]  = 1'b1;
        bidir_out[45] = clk_cpu_div2_q;
        bidir_sl[45]  = 1'b1;

        // Mailbox SPI MISO on North (tri-state output, no pull)
        bidir_oe[46]  = mb_miso_oe;   // driven during read data phase
        bidir_out[46] = mb_miso;

        // NET switch SPI MISO on North (tri-state output, no pull)
        bidir_oe[47]  = spi_s_miso_oe;  // driven during frames only
        bidir_out[47] = spi_s_miso;
      end
    end else begin : g_pad_legacy
      always_comb begin
        input_pu  = '0;
        input_pd  = '1;
        bidir_oe  = {{(NUM_BIDIR_PADS - 16) {1'b1}}, {16{sdram_dq_oe}}};
        /* verilator lint_off WIDTHTRUNC */
        bidir_out = NUM_BIDIR_PADS'({sdram_ctrl_pins, sdram_dq_out});
        /* verilator lint_on WIDTHTRUNC */
        bidir_pu  = '0;
        bidir_cs  = '0;
        bidir_sl  = '0;
        bidir_ie  = {{(NUM_BIDIR_PADS - 16) {1'b0}}, {16{~sdram_dq_oe}}};
      end
    end
  endgenerate
  assign bidir_pd = '0;

  logic _unused_ok;
  assign _unused_ok = &{1'b0, input_in, bidir_in[NUM_BIDIR_PADS-1:16], cfg_rdata, cfg_done,
                        dp_quiescent};

`ifdef FORMAL
  assign f_rst_n_sdram     = rst_n_sdram;
  assign f_rst_n_datapath  = rst_n_datapath;
  assign f_clk_div_en      = clk_div_en;
  assign f_clk_cpu         = clk_cpu;
  assign f_mb_busy         = mb_busy;
  assign f_mb_core_rst_n   = mb_core_rst_n;
  assign f_dp_mem_valid    = dp_mem_valid;
  assign f_req_valid_2x    = req_valid_2x;
  assign f_ctrl_mem_ready  = ctrl_mem_ready;
  assign f_ctrl_mem_dout   = ctrl_mem_dout;
  assign f_ready_mid_q     = ready_mid_q;
  assign f_dout_mid_q      = dout_mid_q;
  assign f_dp_mem_ready    = dp_mem_ready;
  assign f_dp_mem_dout     = dp_mem_dout;
  assign f_dp_net_valid    = dp_net_req_valid;
  assign f_net_ready_mid_q = g_hostif.net_ready_mid_q;
  assign f_net_rdata_mid_q = g_hostif.net_rdata_mid_q;
  assign f_net_ready_1x    = net_ready_1x;
  assign f_net_rdata_1x    = net_rdata_1x;
  assign f_cluster_done    = g_hostif.cluster_done;
`endif

endmodule

`default_nettype wire
