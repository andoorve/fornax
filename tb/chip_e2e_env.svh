// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0
// Reusable pad-level full-chip E2E verification environment.
// Included by both tb/chip_e2e_tb.sv (RTL chip_core) and tb/chip_gls_tb.sv
// (post-PnR chip_top.nl.v). Drives and observes ONLY chip external pads:
//   - 2x Winbond W9825G6KH vendor SDRAM models (chips 0-1) behind a 3-to-8 CS decoder
//   - Async host SPI mailbox BFM on input_PAD[2:0] + bidir_PAD[46]
//   - Verified switch/spi_mport.sv loopback master on input_PAD[5:3] + bidir_PAD[47]
// Zero `force` statements, zero internal signal dependencies.

  localparam logic [31:0] ID_VAL = 32'h4652_4E58;
  localparam integer      MAX_PROG = 4096;  // 16 KB (matches mailbox PROG_END)

  // Chip clock (configurable via +CLK_HALF or default 12.5ns = 40 MHz / 25ns period,
  // matching librelane CLOCK_PERIOD=25; works identically at 20ns/50 MHz too)
  parameter real CHIP_CLK_HALF_NS = 12.5;
  parameter real NET_SCLK_HALF_NS = 13.1;  // detuned vs chip clock (~38.2 MHz)

  logic clk = 1'b0;
  always #(CHIP_CLK_HALF_NS) clk = ~clk;
  logic rst_n = 1'b0;

  logic net_sclk_src = 1'b0;
  always #(NET_SCLK_HALF_NS) net_sclk_src = ~net_sclk_src;

  // Host SPI mailbox BFM pins
  logic mb_sclk = 1'b0;
  logic mb_mosi = 1'b0;
  logic mb_cs_n = 1'b1;

  // Pad-level wires connecting DUT <-> external peripherals
  wire [5:0]  input_pad;
  wire [47:0] bidir_pad;

  assign input_pad[0] = mb_sclk;
  assign input_pad[1] = mb_mosi;
  assign input_pad[2] = mb_cs_n;
  wire   mb_miso      = bidir_pad[46];

  // Auxiliary West pads: [43] bidir GPIO (weak external pull-up so chip OE=1
  // overrides cleanly in RTL and GLS), [44] net_tx_rdy, [45] clk_cpu_div2.
  logic gpio_ext_drv = 1'b1;
  assign (weak0, weak1) bidir_pad[43] = gpio_ext_drv;
  wire   gpio_pad     = bidir_pad[43];
  wire   net_tx_rdy   = bidir_pad[44];
  wire   clk_cpu_div2 = bidir_pad[45];

  // SDRAM pins from chip pads
  wire [15:0] sdram_dq    = bidir_pad[15:0];
  wire [12:0] sdram_addr  = bidir_pad[28:16];
  wire [1:0]  sdram_ba    = bidir_pad[30:29];
  wire [1:0]  sdram_dqm   = bidir_pad[32:31];
  wire        sdram_csn   = bidir_pad[33];
  wire        sdram_rasn  = bidir_pad[34];
  wire        sdram_casn  = bidir_pad[35];
  wire        sdram_wen   = bidir_pad[36];
  wire        sdram_cke   = bidir_pad[37];
  wire        sdram_clk   = bidir_pad[38];
  wire        sdram_init  = bidir_pad[39];
  wire [2:0]  sdram_cs_id = bidir_pad[42:40];

  wire [7:0] sdram_chip_csn = sdram_csn ? 8'hFF : ~(8'b0000_0001 << sdram_cs_id);

  localparam integer      NUM_SDRAM_CHIPS = 2;

  genvar g_sd;
  generate
    for (g_sd = 0; g_sd < NUM_SDRAM_CHIPS; g_sd++) begin : gen_sdram
      W9825G6KH u_sdram (
          .Dq    (bidir_pad[15:0]),
          .Addr  (sdram_addr),
          .Bs    (sdram_ba),
          .Clk   (sdram_clk),
          .Cke   (sdram_cke),
          .Cs_n  (sdram_chip_csn[g_sd]),
          .Ras_n (sdram_rasn),
          .Cas_n (sdram_casn),
          .We_n  (sdram_wen),
          .Dqm   (sdram_dqm)
      );
    end
  endgenerate

  // ------------------------------------------------------------------
  // Verified switch-side SPI master (switch/spi_mport.sv) on input[5:3] + bidir[47]
  // Runs an autonomous loopback responder: sends OP_CFG on start, then
  // polls net_ni, drains any queued TX packet (verifying CRC-16), and
  // reflects it straight back to the chip via OP_WRITE.
  // ------------------------------------------------------------------
  wire        mp_sclk, mp_mosi, mp_cs_n, mp_busy;
  wire        mp_rx_v, mp_status_v, mp_tx_take;
  wire [10:0] mp_tx_widx;
  wire [31:0] mp_rx_word, mp_status;

  assign input_pad[3] = mp_sclk;
  assign input_pad[4] = mp_mosi;
  assign input_pad[5] = mp_cs_n;
  wire   mp_miso      = bidir_pad[47];

  logic        mp_cmd_poll = 1'b0, mp_cmd_read = 1'b0, mp_cmd_write = 1'b0, mp_cmd_cfg = 1'b0;
  logic [10:0] mp_wr_total = 11'd0;
  logic [31:0] mp_pkt_buf [0:15];
  wire  [31:0] mp_tx_word = (mp_tx_widx < 11'd16) ? mp_pkt_buf[mp_tx_widx[3:0]] : 32'h0;

  spi_mport #(.MAX_PAYLOAD_WORDS(6)) u_mport (
      .clk      (net_sclk_src),
      .rst_n    (rst_n),
      .sclk_out (mp_sclk),
      .mosi_out (mp_mosi),
      .cs_out   (mp_cs_n),
      .miso_in  (mp_miso),
      .id_word  ({1'b1, 1'b0, 14'd1, 16'd5}),  // link_ok=1, board=1, rank=5
      .id_errs  (8'd0),
      .wr_total (mp_wr_total),
      .tx_word  (mp_tx_word),
      .cmd_poll (mp_cmd_poll),
      .cmd_read (mp_cmd_read),
      .cmd_write(mp_cmd_write),
      .cmd_cfg  (mp_cmd_cfg),
      .tx_widx  (mp_tx_widx),
      .rx_word  (mp_rx_word),
      .rx_v     (mp_rx_v),
      .status   (mp_status),
      .status_v (mp_status_v),
      .tx_take  (mp_tx_take),
      .busy     (mp_busy)
  );

  function [15:0] e2e_crc_step2(input [15:0] c, input [1:0] d);
    reg [15:0] x; reg fb;
    begin
      x = c;
      fb = x[15] ^ d[1]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      fb = x[15] ^ d[0]; x = {x[14:0], 1'b0}; if (fb) x = x ^ 16'h1021;
      e2e_crc_step2 = x;
    end
  endfunction

  function [15:0] e2e_crc32(input [15:0] c, input [31:0] w);
    reg [15:0] x; integer p;
    begin
      x = c;
      for (p = 15; p >= 0; p = p - 1) x = e2e_crc_step2(x, w[2*p +: 2]);
      e2e_crc32 = x;
    end
  endfunction

  logic        net_loop_en = 1'b0;
  logic        net_cfg_done = 1'b0;
  integer      net_loopback_cnt = 0;
  integer      net_crc_errs = 0;
  integer      mp_rx_cnt = 0;
  logic [15:0] mp_rx_crc = 16'hFFFF;
  logic [9:0]  mp_rx_len = 10'd0;
  logic [3:0]  mp_rx_msk = 4'h0;
  logic        mp_pkt_ready = 1'b0;
  logic [2:0]  mp_st = 3'd0;
  logic [3:0]  mp_gap = 4'd0;

  // Autonomous switch loopback FSM (net_sclk_src domain)
  always_ff @(posedge net_sclk_src or negedge rst_n) begin
    if (!rst_n) begin
      mp_st            <= 3'd0;
      mp_cmd_cfg       <= 1'b0;
      mp_cmd_poll      <= 1'b0;
      mp_cmd_read      <= 1'b0;
      mp_cmd_write     <= 1'b0;
      mp_wr_total      <= 11'd0;
      mp_rx_cnt        <= 0;
      mp_rx_crc        <= 16'hFFFF;
      mp_rx_len        <= 10'd0;
      mp_rx_msk        <= 4'h0;
      mp_pkt_ready     <= 1'b0;
      mp_gap           <= 4'd0;
      net_cfg_done     <= 1'b0;
      net_loopback_cnt <= 0;
      net_crc_errs     <= 0;
    end else begin
      mp_cmd_cfg   <= 1'b0;
      mp_cmd_poll  <= 1'b0;
      mp_cmd_read  <= 1'b0;
      mp_cmd_write <= 1'b0;

      // Capture READ data words and check CRC-16
      if (mp_rx_v && (mp_st == 3'd4)) begin
        if (mp_rx_cnt < 16) mp_pkt_buf[mp_rx_cnt[3:0]] <= mp_rx_word;
        if (mp_rx_cnt == 0) begin
          mp_rx_len <= mp_rx_word[9:0];
          mp_rx_msk <= mp_rx_word[13:10];
          mp_rx_crc <= e2e_crc32(16'hFFFF, mp_rx_word);
        end else if (mp_rx_cnt <= ({22'b0, mp_rx_len} + 32'd1)) begin
          mp_rx_crc <= e2e_crc32(mp_rx_crc, mp_rx_word);
        end else begin
          if ({mp_rx_crc, 16'h0} !== mp_rx_word) begin
            net_crc_errs <= net_crc_errs + 1;
          end else begin
            mp_pkt_ready <= 1'b1;
            mp_wr_total  <= 11'd2 + 11'd3 + {1'b0, mp_rx_len};
          end
        end
        mp_rx_cnt <= mp_rx_cnt + 1;
      end

      if (mp_gap != 4'd0) begin
        mp_gap <= mp_gap - 4'd1;
      end else begin
        case (mp_st)
          3'd0: begin  // wait for net_loop_en, then send OP_CFG
            if (net_loop_en && !mp_busy) begin
              mp_cmd_cfg <= 1'b1;
              mp_st      <= 3'd1;
              mp_gap     <= 4'd4;
            end
          end
          3'd1: begin  // wait OP_CFG done
            if (!mp_busy) begin
              net_cfg_done <= 1'b1;
              mp_st        <= 3'd2;
              mp_gap       <= 4'd4;
            end
          end
          3'd2: begin  // send OP_POLL
            if (!mp_busy) begin
              mp_cmd_poll <= 1'b1;
              mp_st       <= 3'd3;
              mp_gap      <= 4'd4;
            end
          end
          3'd3: begin  // wait OP_POLL done, decide READ / WRITE / POLL
            if (!mp_busy) begin
              if (mp_pkt_ready && ((mp_status[16:13] & mp_rx_msk) == mp_rx_msk)) begin
                mp_cmd_write     <= 1'b1;
                mp_pkt_ready     <= 1'b0;
                net_loopback_cnt <= net_loopback_cnt + 1;
                mp_st            <= 3'd5;
                mp_gap           <= 4'd4;
              end else if (!mp_pkt_ready && (mp_status[10:0] != 11'd0)) begin
                mp_cmd_read <= 1'b1;
                mp_rx_cnt   <= 0;
                mp_st       <= 3'd4;
                mp_gap      <= 4'd4;
              end else begin
                mp_st  <= 3'd2;
                mp_gap <= 4'd8;
              end
            end
          end
          3'd4: begin  // wait OP_READ done
            if (!mp_busy) begin
              mp_st  <= 3'd2;
              mp_gap <= 4'd4;
            end
          end
          3'd5: begin  // wait OP_WRITE done
            if (!mp_busy) begin
              mp_st  <= 3'd2;
              mp_gap <= 4'd4;
            end
          end
          default: mp_st <= 3'd0;
        endcase
      end
    end
  end

  // ------------------------------------------------------------------
  // Host SPI mailbox BFM: symmetric 48-bit (6-byte) Mode-0 frames
  // ({RnW, addr[6:0], 8'h00, data[31:0]}), detuned sclk near chip clk.
  // ------------------------------------------------------------------
  localparam logic [6:0] REG_ID     = 7'h00;
  localparam logic [6:0] REG_STATUS = 7'h04;
  localparam logic [6:0] REG_CMD    = 7'h08;
  localparam logic [6:0] REG_ARG0   = 7'h0C;
  localparam logic [6:0] REG_ARG1   = 7'h10;
  localparam logic [6:0] REG_DATA   = 7'h14;
  localparam logic [6:0] REG_NETCFG = 7'h20;
  localparam logic [6:0] REG_NETCTL = 7'h24;

  integer errors = 0;

  task automatic spi_frame(
      input  logic        rnw,
      input  logic [ 6:0] addr,
      input  logic [31:0] wdata,
      output logic [31:0] rdata
  );
    logic [47:0] bits;
    int k;
    real t_clk, t_half;
    begin
      t_clk  = 2.0 * CHIP_CLK_HALF_NS;
      t_half = CHIP_CLK_HALF_NS * 1.05;  // detuned ~38.1 MHz @ 40 MHz clk (23.8 MHz @ 25 MHz GLS)
      bits   = {rnw, addr, 8'h00, wdata};
      rdata  = 32'h0;
      @(negedge clk);
      mb_cs_n = 1'b0;
      mb_mosi = bits[47];
      #(t_half);
      for (k = 47; k >= 0; k--) begin
        mb_sclk = 1'b1;   // rising edge: chip samples mosi / host samples miso
        if (k < 32) rdata = {rdata[30:0], mb_miso};
        #(t_half);
        mb_sclk = 1'b0;   // falling edge: chip launches next miso bit
        mb_mosi = (k > 0) ? bits[k-1] : 1'b0;
        #(t_half);
      end
      mb_cs_n = 1'b1;
      mb_mosi = 1'b0;
      #(6.0 * t_clk);     // >= 6 chip clocks between frames
    end
  endtask

  task automatic wr_reg(input logic [6:0] addr, input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input logic [6:0] addr, output logic [31:0] val);
    spi_frame(1'b1, addr, 32'h0, val);
  endtask

  // Issue CMD_READ and wait for initial SDRAM word-0 prefetch (covers row-miss
  // + refresh; subsequent words in a multi-word read overlap automatically).
  task automatic start_read(input logic [31:0] word_addr, input logic [31:0] nwords);
    begin
      wr_reg(REG_ARG0, word_addr);
      wr_reg(REG_ARG1, nwords);
      wr_reg(REG_CMD,  32'h03);
      repeat (32) @(posedge clk);
    end
  endtask

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] expc);
    if (got !== expc) begin
      $display("[FAIL] %0s @ %0t: got %08h exp %08h", what, $time, got, expc);
      errors = errors + 1;
    end else begin
      $display("[PASS] %0s (%08h)", what, got);
    end
  endtask

  // Output pad X-monitor & auxiliary West pad monitors (active after reset settles)
  logic   xmon_en = 1'b0;
  integer x_leaks = 0;
  logic   aux_mon_en = 1'b0;
  logic   tx_rdy_seen = 1'b0;
  logic   gpio_low_seen = 1'b0;
  integer clk_div2_edges = 0;
  logic   clk_div2_prev = 1'b0;
  always @(posedge clk) begin
    if (xmon_en) begin
      if (^bidir_pad[39:16] === 1'bx || ^bidir_pad[45:40] === 1'bx) begin
        if (x_leaks < 5)
          $display("[FAIL] X-leak on output pads @ %0t: [45:40]=%b [39:16]=%h",
                   $time, bidir_pad[45:40], bidir_pad[39:16]);
        x_leaks <= x_leaks + 1;
      end
    end
    clk_div2_prev <= clk_cpu_div2;
    if (aux_mon_en) begin
      if (net_tx_rdy === 1'b1) tx_rdy_seen <= 1'b1;
      if (gpio_pad === 1'b0)   gpio_low_seen <= 1'b1;
      if (clk_cpu_div2 === 1'b1 && clk_div2_prev === 1'b0)
        clk_div2_edges <= clk_div2_edges + 1;
    end
  end

  // Program storage loaded from tb/e2e_prog.hex (default regression) or +HEX[2..4]=<file>
  logic [31:0] prog [0:MAX_PROG-1];
  logic [31:0] mem_snap [0:NUM_SDRAM_CHIPS-1][0:3][0:MAX_PROG-1];
  integer prog_words, dump_words, max_polls, num_runs, run_idx;
  integer i, cc, b_idx, polls, found_diff;
  logic [31:0] rval, rword, first_diff_addr, first_diff_val;
  logic        have_diff;
  logic [31:0] exp_fpu [0:3];
  integer sdram_terr;
  string  vcd_file, mem_prefix, hex_tmp, data_file;
  string  hex_list [0:3];
  logic   vcd_en = 1'b0;
  logic   custom_prog = 1'b0;

  task automatic load_and_stream_prog(input string fname, input integer rnum);
    integer pw, k, p_polls;
    logic [31:0] sr, rw;
    begin
      for (k = 0; k < MAX_PROG; k++) prog[k] = 32'hx;
      $readmemh(fname, prog);
      pw = 0;
      begin : cnt_p
        for (k = 0; k < MAX_PROG; k++) begin
          if (^prog[k] === 1'bx) begin
            pw = k;
            disable cnt_p;
          end
        end
        pw = MAX_PROG;
      end
      if (pw == 0) $fatal(1, "e2e: %s empty", fname);
      // Pad trailing cache line (+ 1 prefetch line) with NOPs so I$ never fetches X
      while (((pw & 3) != 0) && (pw < MAX_PROG)) begin
        prog[pw] = 32'h0000_0013;
        pw = pw + 1;
      end
      for (k = 0; k < 4 && pw < MAX_PROG; k++) begin
        prog[pw] = 32'h0000_0013;
        pw = pw + 1;
      end
      prog_words = pw;
      $display("--- [RUN %0d] Streaming %s (%0d words) via SPI CMD_WRITE ---", rnum, fname, pw);

      // Stream into SDRAM word 0 via SPI CMD_WRITE
      wr_reg(REG_ARG0, 32'h0);
      wr_reg(REG_ARG1, pw[31:0]);
      wr_reg(REG_CMD,  32'h02);
      for (k = 0; k < pw; k++) wr_reg(REG_DATA, prog[k]);
      p_polls = 0;
      sr = 32'h1;
      while (sr[0] !== 1'b0 && p_polls < 100) begin
        rd_reg(REG_STATUS, sr);
        p_polls = p_polls + 1;
      end
      chk($sformatf("RUN %0d: SPI WRITE idle + ERR == 0", rnum), {23'b0, sr[15:8], sr[0]}, 32'd0);

      // Verify program header & last word readback via SPI CMD_READ
      start_read(32'h0, 32'd1);
      rd_reg(REG_DATA, rw);
      chk($sformatf("RUN %0d: prog[0] SPI readback", rnum), rw, prog[0]);
      start_read(pw[31:0] - 32'd1, 32'd1);
      rd_reg(REG_DATA, rw);
      chk($sformatf("RUN %0d: prog[last] SPI readback", rnum), rw, prog[pw - 1]);
    end
  endtask

  task automatic load_and_stream_data(input string fname);
    integer dw, per_bank, bk, k, p_polls;
    logic [31:0] sr;
    begin
      for (k = 0; k < MAX_PROG; k++) prog[k] = 32'hx;
      $readmemh(fname, prog);
      dw = 0;
      begin : cnt_d
        for (k = 0; k < MAX_PROG; k++) begin
          if (^prog[k] === 1'bx) begin
            dw = k;
            disable cnt_d;
          end
        end
        dw = MAX_PROG;
      end
      if (dw == 0 || (dw & 3) != 0)
        $fatal(1, "e2e: +DATA %s must have non-zero multiple of 4 words (got %0d)", fname, dw);
      per_bank = dw >> 2;
      $display("--- Prepopulating %s (%0d words, %0d/bank @ word 0x400) via SPI CMD_WRITE ---",
               fname, dw, per_bank);
      for (bk = 0; bk < 4; bk++) begin
        wr_reg(REG_ARG0, (bk << 19) | 32'h400);
        wr_reg(REG_ARG1, per_bank[31:0]);
        wr_reg(REG_CMD,  32'h02);
        for (k = 0; k < per_bank; k++) wr_reg(REG_DATA, prog[bk * per_bank + k]);
        p_polls = 0;
        sr = 32'h1;
        while (sr[0] !== 1'b0 && p_polls < 100) begin
          rd_reg(REG_STATUS, sr);
          p_polls = p_polls + 1;
        end
        chk($sformatf("DATA bank %0d: SPI WRITE idle + ERR == 0", bk),
            {23'b0, sr[15:8], sr[0]}, 32'd0);
      end
    end
  endtask

  task automatic rd_sdram_half(input integer ch, input integer bk, input integer idx,
                               output logic [15:0] val);
    case ({ch[0], bk[1:0]})
      3'b000: val = gen_sdram[0].u_sdram.Bank0[idx];
      3'b001: val = gen_sdram[0].u_sdram.Bank1[idx];
      3'b010: val = gen_sdram[0].u_sdram.Bank2[idx];
      3'b011: val = gen_sdram[0].u_sdram.Bank3[idx];
      3'b100: val = gen_sdram[1].u_sdram.Bank0[idx];
      3'b101: val = gen_sdram[1].u_sdram.Bank1[idx];
      3'b110: val = gen_sdram[1].u_sdram.Bank2[idx];
      3'b111: val = gen_sdram[1].u_sdram.Bank3[idx];
    endcase
  endtask

  task automatic rd_sdram_word(input integer ch, input integer bk, input integer w,
                               output logic [31:0] data);
    logic [15:0] lo, hi;
    begin
      rd_sdram_half(ch, bk, 2*w,     lo);
      rd_sdram_half(ch, bk, 2*w + 1, hi);
      data = {hi, lo};
    end
  endtask

  initial begin
    if ($value$plusargs("VCD=%s", vcd_file)) begin
      vcd_en = 1'b1;
      $dumpfile(vcd_file);
      $dumpvars(0);
      // Skip the 200us SDRAM power-up wait unless +VCD_FULL is passed
      if (!$test$plusargs("VCD_FULL")) $dumpoff;
    end
    exp_fpu[0] = 32'hBF00_0000;  // -0.5f
    exp_fpu[1] = 32'h3F80_0000;  //  1.0f
    exp_fpu[2] = 32'h4020_0000;  //  2.5f
    exp_fpu[3] = 32'h4080_0000;  //  4.0f

    if (!$value$plusargs("MAX_POLLS=%d", max_polls)) max_polls = 5000;
    if (!$value$plusargs("DUMP_WORDS=%d", dump_words)) dump_words = MAX_PROG;
    if (dump_words > MAX_PROG) dump_words = MAX_PROG;

    num_runs = 0;
    if ($value$plusargs("HEX=%s", hex_tmp)) begin
      custom_prog = 1'b1;
      hex_list[0] = hex_tmp;
      num_runs    = 1;
      if ($value$plusargs("HEX2=%s", hex_tmp)) begin hex_list[num_runs] = hex_tmp; num_runs = num_runs + 1; end
      if ($value$plusargs("HEX3=%s", hex_tmp)) begin hex_list[num_runs] = hex_tmp; num_runs = num_runs + 1; end
      if ($value$plusargs("HEX4=%s", hex_tmp)) begin hex_list[num_runs] = hex_tmp; num_runs = num_runs + 1; end
    end else begin
      hex_list[0] = "tb/e2e_prog.hex";
      custom_prog = 1'b0;
      num_runs    = 1;
    end

    $display("--- Running E2E (%0d program(s), T_clk=%0.1fns) ---",
             num_runs, 2.0 * CHIP_CLK_HALF_NS);

    rst_n = 1'b0;
    repeat (10) @(negedge clk);
    rst_n = 1'b1;
    repeat (10) @(negedge clk);
    xmon_en = 1'b1;

    // 1. Check mailbox ID over real SPI pads
    rd_reg(REG_ID, rval);
    chk("SPI boot: ID == FRNX", rval, ID_VAL);

    // 2. Poll STATUS.MEM_RDY (real 200us SDRAM power-up init!)
    polls = 0;
    rval = 32'h0;
    while (rval[2] !== 1'b1 && polls < 1000) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("SPI boot: STATUS.MEM_RDY == 1", {31'b0, rval[2]}, 32'd1);
    chk("SPI boot: STATUS.ERR == 0", {24'b0, rval[15:8]}, 32'd0);

    // 3. Bring up NET link once via verified spi_mport (OP_CFG) + host ENABLE=1
    if (vcd_en) $dumpon;
    net_loop_en = 1'b1;
    polls = 0;
    while (!net_cfg_done && polls < 5000) begin
      @(posedge clk);
      polls = polls + 1;
    end
    chk("NET bringup: spi_mport OP_CFG done", {31'b0, net_cfg_done}, 32'd1);
    wr_reg(REG_NETCTL, 32'h0000_0001);
    rd_reg(REG_NETCFG, rval);
    chk("NET bringup: NETCFG == {board=1,rank=5}", rval, 32'h0001_0005);
    rd_reg(REG_NETCTL, rval);
    chk("NET bringup: NETCTL == 1", rval, 32'h0000_0001);

    if (custom_prog) begin
      if ($value$plusargs("DATA=%s", data_file))
        load_and_stream_data(data_file);

      // Multi-program host session (NO chip reset between programs!):
      // For each program: SPI CMD_WRITE code -> SPI CMD_READ verify -> CMD_RUN ->
      // STATUS.DONE -> CMD_HALT -> host SPI CMD_READ back of SDRAM output + diff.
      for (run_idx = 0; run_idx < num_runs; run_idx++) begin
        load_and_stream_prog(hex_list[run_idx], run_idx + 1);

        // Snapshot SDRAM before CMD_RUN for per-run diff
        for (cc = 0; cc < NUM_SDRAM_CHIPS; cc++)
          for (b_idx = 0; b_idx < 4; b_idx++)
            for (i = 0; i < dump_words; i++)
              rd_sdram_word(cc, b_idx, i, mem_snap[cc][b_idx][i]);

        // CMD_RUN at entry word 0
        wr_reg(REG_ARG0, 32'h0);
        wr_reg(REG_CMD,  32'h04);
        polls = 0;
        rval = 32'h0;
        while (rval[3] !== 1'b1 && polls < max_polls) begin
          rd_reg(REG_STATUS, rval);
          polls = polls + 1;
        end
        chk($sformatf("RUN %0d: STATUS.DONE == 1", run_idx + 1), {31'b0, rval[3]}, 32'd1);
        chk($sformatf("RUN %0d: STATUS.ERR == 0", run_idx + 1), {24'b0, rval[15:8]}, 32'd0);

        // CMD_HALT + verify clean handover
        wr_reg(REG_CMD, 32'h05);
        rd_reg(REG_STATUS, rval);
        chk($sformatf("RUN %0d: CORES_RUN==0 & DONE==0 after HALT", run_idx + 1),
            {30'b0, rval[3], rval[1]}, 32'd0);

`ifdef E2E_RTL_REGS
        $display("------------------------------------------------------------");
        $display("[RUN %0d] %s — Regs (Core 0..3):", run_idx + 1, hex_list[run_idx]);
        $display("Reg  | Core 0     | Core 1     | Core 2     | Core 3");
        $display("-----+------------+------------+------------+------------");
        for (int r = 1; r < 32; r++) begin
          logic [31:0] r0, r1, r2, r3;
          r0 = dut.u_datapath.gen_core[0].u_backend.u_regfile.registers[r];
          r1 = dut.u_datapath.gen_core[1].u_backend.u_regfile.registers[r];
          r2 = dut.u_datapath.gen_core[2].u_backend.u_regfile.registers[r];
          r3 = dut.u_datapath.gen_core[3].u_backend.u_regfile.registers[r];
          if (r0 != 0 || r1 != 0 || r2 != 0 || r3 != 0)
            $display("x%-2d  | 0x%08x | 0x%08x | 0x%08x | 0x%08x", r, r0, r1, r2, r3);
        end
        $display("------------------------------------------------------------");
`endif
        // Print all SDRAM words modified during this run
        found_diff = 0;
        have_diff  = 1'b0;
        for (cc = 0; cc < NUM_SDRAM_CHIPS; cc++)
          for (b_idx = 0; b_idx < 4; b_idx++)
            for (i = 0; i < dump_words; i++) begin
              logic [31:0] cur;
              rd_sdram_word(cc, b_idx, i, cur);
              if (cur !== mem_snap[cc][b_idx][i]) begin
                if (!found_diff) begin
                  $display("[RUN %0d] SDRAM words changed:", run_idx + 1);
                  found_diff = 1;
                end
                $display("  chip %0d bank %0d word 0x%03x (addr 0x%08x): 0x%08x -> 0x%08x",
                         cc, b_idx, i, (cc << 25) | (b_idx << 21) | (i << 2),
                         mem_snap[cc][b_idx][i], cur);
                if (!have_diff) begin
                  have_diff       = 1'b1;
                  first_diff_addr = (cc << 23) | (b_idx << 19) | i[31:0];
                  first_diff_val  = cur;
                end
              end
            end
        if (!found_diff) $display("[RUN %0d] SDRAM: no words changed", run_idx + 1);

        // Host SPI CMD_READ verification of a word written by this run
        if (have_diff) begin
          start_read(first_diff_addr, 32'd1);
          rd_reg(REG_DATA, rword);
          chk($sformatf("RUN %0d: host SPI CMD_READ back word @ 0x%06x",
                        run_idx + 1, first_diff_addr), rword, first_diff_val);
        end

        // Optional per-run SDRAM dump
        if ($value$plusargs("MEMDUMP=%s", mem_prefix)) begin
          for (cc = 0; cc < NUM_SDRAM_CHIPS; cc++)
            for (b_idx = 0; b_idx < 4; b_idx++) begin
              integer fd;
              if (num_runs > 1)
                fd = $fopen($sformatf("%s.run%0d.chip%0d.bank%0d.hex",
                                      mem_prefix, run_idx + 1, cc, b_idx), "w");
              else
                fd = $fopen($sformatf("%s.chip%0d.bank%0d.hex", mem_prefix, cc, b_idx), "w");
              for (i = 0; i < dump_words; i++) begin
                logic [31:0] cur;
                rd_sdram_word(cc, b_idx, i, cur);
                $fdisplay(fd, "%08h %08h", (cc << 25) | (b_idx << 21) | (i << 2), cur);
              end
              $fclose(fd);
            end
        end

        $display("[RUN %0d] NET loopback packets=%0d CRC_errors=%0d",
                 run_idx + 1, net_loopback_cnt, net_crc_errs);
      end
      chk("spi_mport CRC errors == 0", net_crc_errs[31:0], 32'd0);
    end else begin
      // Built-in e2e_prog.s regression (RUN 1 + host clobber + RUN 2)
      load_and_stream_prog(hex_list[0], 1);

      chk("Pre-RUN: clk_cpu_div2 == 0", {31'b0, clk_cpu_div2}, 32'd0);
      chk("Pre-RUN: net_tx_rdy == 0",   {31'b0, net_tx_rdy},   32'd0);
      chk("Pre-RUN: gpio_pad == 1",     {31'b0, gpio_pad},     32'd1);
      tx_rdy_seen    = 1'b0;
      gpio_low_seen  = 1'b0;
      clk_div2_edges = 0;
      aux_mon_en     = 1'b1;

      wr_reg(REG_ARG0, 32'h0);
      wr_reg(REG_CMD,  32'h04);  // CMD_RUN
      polls = 0;
      rval = 32'h0;
      while (rval[3] !== 1'b1 && polls < max_polls) begin
        rd_reg(REG_STATUS, rval);
        polls = polls + 1;
      end
      aux_mon_en = 1'b0;
      chk("RUN 1: STATUS.DONE == 1", {31'b0, rval[3]}, 32'd1);
      chk("RUN 1: STATUS.ERR == 0", {24'b0, rval[15:8]}, 32'd0);
      chk("RUN 1: clk_cpu_div2 toggled", {31'b0, (clk_div2_edges > 10)}, 32'd1);
      chk("RUN 1: net_tx_rdy pulsed",    {31'b0, tx_rdy_seen},           32'd1);
      chk("RUN 1: gpio drove LOW",       {31'b0, gpio_low_seen},         32'd1);

      wr_reg(REG_CMD, 32'h05);
      rd_reg(REG_STATUS, rval);
      chk("RUN 1: CORES_RUN == 0 & DONE == 0 after HALT", {30'b0, rval[3], rval[1]}, 32'd0);
      chk("Post-HALT: clk_cpu_div2 == 0", {31'b0, clk_cpu_div2}, 32'd0);
      chk("Post-HALT: net_tx_rdy == 0",   {31'b0, net_tx_rdy},   32'd0);
      chk("Post-HALT: gpio_pad == 1",     {31'b0, gpio_pad},     32'd1);

      for (cc = 0; cc < 4; cc++) begin
        start_read((cc << 19) | 32'h100, 32'd7);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w0 SMEM b2b+SBS", cc), rword, 32'h00A0_1010 + cc * 32'h0001_0101);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w1 FPU fmul+fadd", cc), rword, exp_fpu[cc]);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w2 FPU neg+fcvt", cc), rword, 32'hC000_0002);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w3 coll.fadd", cc), rword, 32'h4000_0000);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w4 coll.add", cc), rword, 32'h0000_0006);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w5 NET_ID", cc), rword, 32'h0001_0005);
        rd_reg(REG_DATA, rword);
        chk($sformatf("c%0d w6 NET RX payload", cc), rword, (cc == 3) ? 32'hCAFE_3333 : 32'h0);
      end
      chk("RUN 1: spi_mport loopback count == 1", net_loopback_cnt[31:0], 32'd1);
      chk("RUN 1: spi_mport CRC errors == 0", net_crc_errs[31:0], 32'd0);

      // RUN 2 restart check: clobber bank0 word 0x100, re-RUN, verify recomputed + 2nd NET loopback
      wr_reg(REG_ARG0, 32'h100);
      wr_reg(REG_ARG1, 32'd1);
      wr_reg(REG_CMD,  32'h02);
      wr_reg(REG_DATA, 32'hDEAD_0000);
      wr_reg(REG_ARG0, 32'h0);
      wr_reg(REG_CMD,  32'h04);  // CMD_RUN #2
      polls = 0;
      rval = 32'h0;
      while (rval[3] !== 1'b1 && polls < max_polls) begin
        rd_reg(REG_STATUS, rval);
        polls = polls + 1;
      end
      chk("RUN 2: STATUS.DONE == 1", {31'b0, rval[3]}, 32'd1);
      wr_reg(REG_CMD, 32'h05);   // CMD_HALT
      start_read(32'h100, 32'd1);
      rd_reg(REG_DATA, rword);
      chk("RUN 2: c0 w0 recomputed", rword, 32'h00A0_1010);
      chk("RUN 2: spi_mport loopback count == 2", net_loopback_cnt[31:0], 32'd2);
      chk("RUN 2: spi_mport CRC errors == 0", net_crc_errs[31:0], 32'd0);

      if ($value$plusargs("MEMDUMP=%s", mem_prefix)) begin
        for (cc = 0; cc < NUM_SDRAM_CHIPS; cc++)
          for (b_idx = 0; b_idx < 4; b_idx++) begin
            integer fd;
            fd = $fopen($sformatf("%s.chip%0d.bank%0d.hex", mem_prefix, cc, b_idx), "w");
            for (i = 0; i < dump_words; i++) begin
              logic [31:0] cur;
              rd_sdram_word(cc, b_idx, i, cur);
              $fdisplay(fd, "%08h %08h", (cc << 25) | (b_idx << 21) | (i << 2), cur);
            end
            $fclose(fd);
          end
      end
    end

    // 10. Check W9825G6KH AC timing/protocol errors + output pad X-leaks
`ifdef SDRAM_HAS_TIMING_ERRORS
    sdram_terr = gen_sdram[0].u_sdram.timing_errors + gen_sdram[1].u_sdram.timing_errors;
    chk("W9825G6KH AC timing errors == 0", sdram_terr[31:0], 32'd0);
`endif
    chk("Output pad X-leaks == 0", x_leaks[31:0], 32'd0);

    if (errors == 0) $display("chip_e2e_tb: ALL PASS");
    else begin
      $display("chip_e2e_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #20_000_000;  // 20 ms watchdog
    $display("[FAIL] chip_e2e_tb timeout");
    $fatal(1);
  end
