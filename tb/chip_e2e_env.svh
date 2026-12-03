// Reusable pad-level full-chip E2E verification environment.
// Included by both tb/chip_e2e_tb.sv (RTL chip_core) and tb/chip_gls_tb.sv
// (post-PnR chip_top.nl.v). Drives and observes ONLY chip external pads:
//   - 4x Winbond W9825G6KH vendor SDRAM models behind a 3-to-8 CS decoder
//   - Async host SPI mailbox BFM on input_PAD[1:0] + bidir_PAD[51:50]
//   - Verified switch/spi_mport.sv loopback master on bidir_PAD[46:43]
// Zero `force` statements, zero internal signal dependencies.

  localparam logic [31:0] ID_VAL = 32'h434C_5354;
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
  wire [1:0]  input_pad;
  wire [51:0] bidir_pad;

  assign input_pad[0] = mb_sclk;
  assign input_pad[1] = mb_mosi;
  assign bidir_pad[50] = mb_cs_n;
  wire   mb_miso       = bidir_pad[51];

  // Spare inputs pulled high
  assign bidir_pad[49:47] = 3'b111;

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

  genvar g_sd;
  generate
    for (g_sd = 0; g_sd < 4; g_sd++) begin : gen_sdram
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
  // Verified switch-side SPI master (switch/spi_mport.sv) on bidir[46:43]
  // Runs an autonomous loopback responder: sends OP_CFG on start, then
  // polls net_ni, drains any queued TX packet (verifying CRC-16), and
  // reflects it straight back to the chip via OP_WRITE.
  // ------------------------------------------------------------------
  wire        mp_sclk, mp_mosi, mp_cs_n, mp_busy;
  wire        mp_rx_v, mp_status_v, mp_tx_take;
  wire [10:0] mp_tx_widx;
  wire [31:0] mp_rx_word, mp_status;

  assign bidir_pad[46] = mp_sclk;
  assign bidir_pad[45] = mp_mosi;
  assign bidir_pad[43] = mp_cs_n;
  wire   mp_miso       = bidir_pad[44];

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
  // Host SPI mailbox BFM (4-chip-clk low phase, safe for 3-FF sync)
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
    logic [39:0] bits;
    int k;
    real t_clk;
    begin
      t_clk = 2.0 * CHIP_CLK_HALF_NS;
      bits  = {rnw, addr, wdata};
      rdata = 32'h0;
      @(negedge clk);
      mb_cs_n = 1'b0;
      #(4.0 * t_clk);
      for (k = 39; k >= 0; k--) begin
        mb_mosi = bits[k];
        #(2.0 * t_clk);
        mb_sclk = 1'b1;
        #2;
        if (k < 32) rdata = {rdata[30:0], mb_miso};
        #(3.0 * t_clk);
        mb_sclk = 1'b0;
        #(4.0 * t_clk);  // >= 4 chip clocks low (3-FF sync safe)
      end
      mb_cs_n = 1'b1;
      mb_mosi = 1'b0;
      #(5.0 * t_clk);
    end
  endtask

  task automatic wr_reg(input logic [6:0] addr, input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input logic [6:0] addr, output logic [31:0] val);
    spi_frame(1'b1, addr, 32'h0, val);
  endtask

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] expc);
    if (got !== expc) begin
      $display("[FAIL] %0s @ %0t: got %08h exp %08h", what, $time, got, expc);
      errors = errors + 1;
    end else begin
      $display("[PASS] %0s (%08h)", what, got);
    end
  endtask

  // Output pad X-monitor (active after reset settles)
  logic xmon_en = 1'b0;
  integer x_leaks = 0;
  always @(posedge clk) begin
    if (xmon_en) begin
      if (^bidir_pad[39:16] === 1'bx || ^bidir_pad[42:40] === 1'bx) begin
        if (x_leaks < 5)
          $display("[FAIL] X-leak on SDRAM output pads @ %0t: [42:40]=%b [39:16]=%h",
                   $time, bidir_pad[42:40], bidir_pad[39:16]);
        x_leaks <= x_leaks + 1;
      end
    end
  end

  // Program storage loaded from tb/e2e_prog.hex (default regression) or +HEX=<file>
  logic [31:0] prog [0:MAX_PROG-1];
  logic [31:0] mem_snap [0:3][0:3][0:MAX_PROG-1];
  integer prog_words, dump_words, max_polls;
  integer i, cc, b_idx, polls, found_diff;
  logic [31:0] rval, rword;
  logic [31:0] exp_fpu [0:3];
  integer sdram_terr;
  string  vcd_file, hex_file, mem_prefix;
  logic   vcd_en = 1'b0;
  logic   custom_prog = 1'b0;

  task automatic rd_sdram_half(input integer ch, input integer bk, input integer idx,
                               output logic [15:0] val);
    case ({ch[1:0], bk[1:0]})
      4'b0000: val = gen_sdram[0].u_sdram.Bank0[idx];
      4'b0001: val = gen_sdram[0].u_sdram.Bank1[idx];
      4'b0010: val = gen_sdram[0].u_sdram.Bank2[idx];
      4'b0011: val = gen_sdram[0].u_sdram.Bank3[idx];
      4'b0100: val = gen_sdram[1].u_sdram.Bank0[idx];
      4'b0101: val = gen_sdram[1].u_sdram.Bank1[idx];
      4'b0110: val = gen_sdram[1].u_sdram.Bank2[idx];
      4'b0111: val = gen_sdram[1].u_sdram.Bank3[idx];
      4'b1000: val = gen_sdram[2].u_sdram.Bank0[idx];
      4'b1001: val = gen_sdram[2].u_sdram.Bank1[idx];
      4'b1010: val = gen_sdram[2].u_sdram.Bank2[idx];
      4'b1011: val = gen_sdram[2].u_sdram.Bank3[idx];
      4'b1100: val = gen_sdram[3].u_sdram.Bank0[idx];
      4'b1101: val = gen_sdram[3].u_sdram.Bank1[idx];
      4'b1110: val = gen_sdram[3].u_sdram.Bank2[idx];
      4'b1111: val = gen_sdram[3].u_sdram.Bank3[idx];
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

    if (!$value$plusargs("MAX_POLLS=%d", max_polls)) max_polls = 2000;
    if (!$value$plusargs("DUMP_WORDS=%d", dump_words)) dump_words = MAX_PROG;
    if (dump_words > MAX_PROG) dump_words = MAX_PROG;

    if ($value$plusargs("HEX=%s", hex_file)) begin
      custom_prog = 1'b1;
    end else begin
      hex_file    = "tb/e2e_prog.hex";
      custom_prog = 1'b0;
    end

    $readmemh(hex_file, prog);
    prog_words = 0;
    begin : cnt_prog
      for (i = 0; i < MAX_PROG; i++) begin
        if (^prog[i] === 1'bx) begin
          prog_words = i;
          disable cnt_prog;
        end
      end
      prog_words = MAX_PROG;
    end
    if (prog_words == 0) $fatal(1, "e2e: %s empty", hex_file);
    // Pad trailing cache line (+ 1 prefetch line) with NOPs so I$ never fetches X
    while (((prog_words & 3) != 0) && (prog_words < MAX_PROG)) begin
      prog[prog_words] = 32'h0000_0013;
      prog_words = prog_words + 1;
    end
    for (i = 0; i < 4 && prog_words < MAX_PROG; i++) begin
      prog[prog_words] = 32'h0000_0013;
      prog_words = prog_words + 1;
    end
    $display("--- Running E2E (%s, %0d words, T_clk=%0.1fns) ---",
             hex_file, prog_words, 2.0 * CHIP_CLK_HALF_NS);

    rst_n = 1'b0;
    repeat (10) @(negedge clk);
    rst_n = 1'b1;
    repeat (10) @(negedge clk);
    xmon_en = 1'b1;

    // 1. Check mailbox ID over real SPI pads
    rd_reg(REG_ID, rval);
    chk("SPI boot: ID == CLST", rval, ID_VAL);

    // 2. Poll STATUS.MEM_RDY (real 200us SDRAM power-up init!)
    polls = 0;
    rval = 32'h0;
    while (rval[2] !== 1'b1 && polls < 400) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("SPI boot: STATUS.MEM_RDY == 1", {31'b0, rval[2]}, 32'd1);
    chk("SPI boot: STATUS.ERR == 0", {24'b0, rval[15:8]}, 32'd0);

    // 3. Stream e2e_prog.hex into SDRAM word 0 via SPI CMD_WRITE
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_ARG1, prog_words[31:0]);
    wr_reg(REG_CMD,  32'h02);
    for (i = 0; i < prog_words; i++) wr_reg(REG_DATA, prog[i]);
    // Poll until mailbox FIFO drains cleanly
    polls = 0;
    rval = 32'h1;
    while (rval[0] !== 1'b0 && polls < 100) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("SPI boot: WRITE idle + ERR == 0", {23'b0, rval[15:8], rval[0]}, 32'd0);

    // 4. Verify program header & last word readback via SPI CMD_READ
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h03);
    rd_reg(REG_DATA, rword);
    chk("SPI boot: prog[0] readback", rword, prog[0]);
    wr_reg(REG_ARG0, prog_words[31:0] - 32'd1);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h03);
    rd_reg(REG_DATA, rword);
    chk("SPI boot: prog[last] readback", rword, prog[prog_words - 1]);

    // 5. Bring up NET link via verified spi_mport (OP_CFG) + host ENABLE=1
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

    // Snapshot post-boot, pre-RUN SDRAM contents for end-of-run diff
    if (custom_prog) begin
      for (cc = 0; cc < 4; cc++)
        for (b_idx = 0; b_idx < 4; b_idx++)
          for (i = 0; i < dump_words; i++)
            rd_sdram_word(cc, b_idx, i, mem_snap[cc][b_idx][i]);
    end

    // 6. RUN 1 at entry word 0
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_CMD,  32'h04);  // CMD_RUN
    polls = 0;
    rval = 32'h0;
    while (rval[3] !== 1'b1 && polls < max_polls) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("RUN 1: STATUS.DONE == 1", {31'b0, rval[3]}, 32'd1);
    chk("RUN 1: STATUS.ERR == 0", {24'b0, rval[15:8]}, 32'd0);

    // 7. CMD_HALT + verify clean handover
    wr_reg(REG_CMD, 32'h05);
    rd_reg(REG_STATUS, rval);
    chk("RUN 1: CORES_RUN == 0 & DONE == 0 after HALT", {30'b0, rval[3], rval[1]}, 32'd0);

    if (custom_prog) begin
`ifdef E2E_RTL_REGS
      // Print 4-core PC + non-zero register table (RTL sim only; GLS stays pure pad-level)
      $display("------------------------------------------------------------");
      $display("Reg  | Core 0     | Core 1     | Core 2     | Core 3");
      $display("-----+------------+------------+------------+------------");
      $display("PC   | 0x%08x | 0x%08x | 0x%08x | 0x%08x",
               dut.u_datapath.pc[0], dut.u_datapath.pc[1],
               dut.u_datapath.pc[2], dut.u_datapath.pc[3]);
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
      // Print all SDRAM words modified during the run (chips 0..3, banks 0..3)
      found_diff = 0;
      for (cc = 0; cc < 4; cc++)
        for (b_idx = 0; b_idx < 4; b_idx++)
          for (i = 0; i < dump_words; i++) begin
            logic [31:0] cur;
            rd_sdram_word(cc, b_idx, i, cur);
            if (cur !== mem_snap[cc][b_idx][i]) begin
              if (!found_diff) begin
                $display("SDRAM words changed during run:");
                found_diff = 1;
              end
              $display("  chip %0d bank %0d word 0x%03x (addr 0x%08x): 0x%08x -> 0x%08x",
                       cc, b_idx, i, (cc << 25) | (b_idx << 21) | (i << 2),
                       mem_snap[cc][b_idx][i], cur);
            end
          end
      if (!found_diff) $display("SDRAM: no words changed during run");
      $display("NET loopback packets=%0d CRC_errors=%0d", net_loopback_cnt, net_crc_errs);
      chk("spi_mport CRC errors == 0", net_crc_errs[31:0], 32'd0);
    end else begin
      // 8. Built-in e2e_prog.s golden checks: read back all 4 cores' 7-word records via SPI
      for (cc = 0; cc < 4; cc++) begin
        wr_reg(REG_ARG0, (cc << 19) | 32'h100);
        wr_reg(REG_ARG1, 32'd7);
        wr_reg(REG_CMD,  32'h03);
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

      // 9. RUN 2 restart check: clobber bank0 word 0x100, re-RUN, verify recomputed + 2nd NET loopback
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
      wr_reg(REG_ARG0, 32'h100);
      wr_reg(REG_ARG1, 32'd1);
      wr_reg(REG_CMD,  32'h03);
      rd_reg(REG_DATA, rword);
      chk("RUN 2: c0 w0 recomputed", rword, 32'h00A0_1010);
      chk("RUN 2: spi_mport loopback count == 2", net_loopback_cnt[31:0], 32'd2);
      chk("RUN 2: spi_mport CRC errors == 0", net_crc_errs[31:0], 32'd0);
    end

    // Optional full SDRAM dump: +MEMDUMP=<prefix> -> <prefix>.chip{0..3}.bank{0..3}.hex
    if ($value$plusargs("MEMDUMP=%s", mem_prefix)) begin
      for (cc = 0; cc < 4; cc++)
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
      $display("Wrote SDRAM banks (0..%0d words) to %s.chip{0..3}.bank{0..3}.hex",
               dump_words - 1, mem_prefix);
    end

    // 10. Check W9825G6KH AC timing/protocol errors + output pad X-leaks
    sdram_terr = gen_sdram[0].u_sdram.timing_errors + gen_sdram[1].u_sdram.timing_errors +
                 gen_sdram[2].u_sdram.timing_errors + gen_sdram[3].u_sdram.timing_errors;
    chk("W9825G6KH AC timing errors == 0", sdram_terr[31:0], 32'd0);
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
