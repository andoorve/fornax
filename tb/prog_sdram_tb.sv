`default_nettype none `timescale 1ns / 1ps
`include "core_defines.svh"

// Full-system program simulation: datapath -> chip_core-style 1:2 bridge ->
// sdram_ctrl -> 4x W9825G6KH vendor models (chips 0-3; chips 4-7 unpopulated).
// The program is booted through the SPI mailbox (HOST_IF.md §5): the host
// BFM polls MEM_RDY, streams the image into each core bank with WRITE, then
// issues RUN. Only the NOP tail beyond the streamed image is backdoor-filled.
module prog_sdram_tb;

  localparam integer MEM_WORDS = 4096;  // 16 KB per core bank

  // 2x clock (50 MHz, drives sdram_ctrl) and 1x gated CPU clock (25 MHz)
  logic clk_2x = 1'b0;
  logic rst_n = 1'b0;
  logic clk_div_en = 1'b1;
  logic clk_gate_en_lat = 1'b1;
  logic clk;

  always #10 clk_2x = ~clk_2x;

  always_ff @(posedge clk_2x) begin
    if (!rst_n) clk_div_en <= 1'b1;
    else clk_div_en <= ~clk_div_en;
  end

  always @(*) begin
    if (!clk_2x) clk_gate_en_lat = clk_div_en;
  end

  assign clk = clk_2x & clk_gate_en_lat;

  // Forward declarations (used by the datapath instance below)
  wire        dp_rst_n;     // core-domain reset, RUN/HALT controlled by mailbox
  wire        mb_core_rst_n;
  wire        mb_busy;
  wire [31:0] mb_entry_pc;  // reset PC for all cores, from mailbox RUN

  // Datapath-side SDRAM request
  logic [27:0] sdram_addr;
  logic [31:0] sdram_din;
  logic [ 3:0] sdram_wmask;
  logic        sdram_valid;
  logic        sdram_burst4;
  logic [31:0] sdram_dout;
  logic        sdram_ready;
  logic [3:0] u_dut_halted;
  logic        dp_quiescent;

  datapath u_dut (
      .clk         (clk),
      .clk_2x      (clk_2x),
      .clk_div_en  (clk_div_en),
      .rst_n       (dp_rst_n),
      .sdram_addr  (sdram_addr),
      .sdram_din   (sdram_din),
      .sdram_wmask (sdram_wmask),
      .sdram_valid (sdram_valid),
      .sdram_burst4(sdram_burst4),
      .sdram_dout  (sdram_dout),
      .sdram_ready (sdram_ready),
      .entry_pc    (mb_entry_pc),
      .cores_halted(u_dut_halted),
      .quiescent   (dp_quiescent)
  );

  // 1:2 clock-ratio handshake bridge (datapath @ 1x clk <-> sdram_ctrl @ 2x
  // clk), copied from chip_core.sv
  logic        req_valid_2x;
  logic        req_burst4_2x;
  logic        req_done_2x;
  logic [27:0] req_addr_2x;
  logic [31:0] req_din_2x;
  logic [ 3:0] req_wmask_2x;
  logic        ready_hold;
  logic [31:0] dout_hold;
  logic        dp_ready_1x;
  logic [31:0] dp_dout_1x;
  logic [31:0] ctrl_mem_dout;
  logic        ctrl_mem_ready;
  logic        sdram_init_done;
  logic        mb_done_sync;
  wire         mb_done = mb_core_rst_n && mb_done_sync && !req_valid_2x &&
                         !req_done_2x && !ready_hold;
  logic        saw_pending_after_halt;

  always_ff @(posedge clk_2x) begin
    if (!rst_n) saw_pending_after_halt <= 1'b0;
    else if ((&u_dut_halted) && (sdram_valid || req_valid_2x))
      saw_pending_after_halt <= 1'b1;
  end

  // Checks in a plain always block: $display/$fatal are not synthesizable.
  always @(posedge clk_2x) begin
    if (mb_done && (!(&u_dut_halted) || !dp_quiescent || sdram_valid || req_valid_2x ||
                    req_done_2x || ready_hold)) begin
      $display("FAIL: DONE asserted before SDRAM quiescence");
      $fatal(1);
    end
    for (int c = 0; c < 4; c++) begin
      if (u_dut_halted[c] && u_dut.inst_vld[c])
        $fatal(1, "halted lane %0d issued an instruction", c);
    end
  end

  // The NET interface is not instantiated here; mirror the SDRAM part of
  // chip_core's completion gate (single flop: clk_cpu is ICG-synchronous).
  always_ff @(posedge clk_2x) begin
    if (!rst_n || !mb_core_rst_n) mb_done_sync <= 1'b0;
    else mb_done_sync <= dp_quiescent;
  end

  always_ff @(posedge clk_2x) begin
    if (!rst_n) begin
      req_valid_2x  <= 1'b0;
      req_burst4_2x <= 1'b0;
      req_done_2x   <= 1'b0;
      req_addr_2x   <= 28'd0;
      req_din_2x    <= 32'd0;
      req_wmask_2x  <= 4'd0;
      ready_hold    <= 1'b0;
      dout_hold     <= 32'd0;
    end else begin
      req_valid_2x  <= sdram_valid;
      req_burst4_2x <= sdram_burst4;
      req_addr_2x   <= sdram_addr;
      req_din_2x    <= sdram_din;
      req_wmask_2x  <= sdram_wmask;
      if (!sdram_valid || !req_valid_2x) begin
        req_done_2x <= 1'b0;
        ready_hold  <= 1'b0;
      end else if (ctrl_mem_ready && !mb_busy) begin
        req_done_2x <= 1'b1;
        ready_hold  <= 1'b1;
        dout_hold   <= ctrl_mem_dout;
      end else if (clk_div_en) begin
        ready_hold <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      dp_ready_1x <= 1'b0;
      dp_dout_1x  <= 32'd0;
    end else begin
      dp_ready_1x <= ready_hold;
      dp_dout_1x  <= dout_hold;
    end
  end

  assign sdram_ready = dp_ready_1x;
  assign sdram_dout  = dp_dout_1x;

  // ------------------------------------------------------------------
  // Host mailbox interface (HOST_IF.md V1): SPI boot path, same wiring
  // as chip_core's g_hostif generate block
  // ------------------------------------------------------------------
  logic sclk = 1'b0;
  logic mosi = 1'b0;
  logic cs_n = 1'b1;
  wire  miso;

  wire        mb_sd_valid;
  wire [27:0] mb_sd_addr;
  wire [31:0] mb_sd_din;
  wire [ 3:0] mb_sd_wmask;
  wire        mb_sd_burst4;
  wire [31:0] mb_tx_data;
  wire        mb_tx_load;
  wire        mb_byte8;
  wire        mb_frame_done;
  wire        mb_rnw;
  wire [ 6:0] mb_cmd_addr;
  wire [31:0] mb_rx_data;

  spi_slave u_spi (
      .clk         (clk_2x),
      .rst_n       (rst_n),
      .sclk_i      (sclk),
      .mosi_i      (mosi),
      .cs_n_i      (cs_n),
      .tx_data_i   (mb_tx_data),
      .tx_load_i   (mb_tx_load),
      .miso_o      (miso),
      .miso_oe_o   (),
      .byte8_o     (mb_byte8),
      .frame_done_o(mb_frame_done),
      .cmd_rnw_o   (mb_rnw),
      .cmd_addr_o  (mb_cmd_addr),
      .rx_data_o   (mb_rx_data)
  );

  mailbox #(
      .ID_VAL(32'h434C_5354)
  ) u_mailbox (
      .clk         (clk_2x),
      .rst_n       (rst_n),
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
      .done_i      (mb_done),
      .core_rst_n  (mb_core_rst_n),
      .entry_pc    (mb_entry_pc),
      .busy        (mb_busy),
      .err         ()
  );

  // SDRAM request mux: the mailbox owns the port while busy (cores are
  // halted during host transfers, so the datapath is idle then)
  wire        mux_valid;
  wire [27:0] mux_addr;
  wire [31:0] mux_din;
  wire [ 3:0] mux_wmask;
  wire        mux_burst4;
  assign mux_valid  = mb_busy ? mb_sd_valid : (req_valid_2x && !req_done_2x);
  assign mux_addr   = mb_busy ? mb_sd_addr  : req_addr_2x;
  assign mux_din    = mb_busy ? mb_sd_din   : req_din_2x;
  assign mux_wmask  = mb_busy ? mb_sd_wmask : req_wmask_2x;
  assign mux_burst4 = mb_busy ? mb_sd_burst4 : req_burst4_2x;

  // Core-domain reset: RUN releases, HALT asserts (mailbox-controlled)
  assign dp_rst_n = rst_n & mb_core_rst_n;

  // SDRAM physical pins
  logic        sdram_clk;
  logic        sdram_cke;
  logic [ 1:0] sdram_dqm;
  logic [12:0] sdram_addr_p;
  logic [ 1:0] sdram_ba;
  logic        sdram_csn;
  logic [ 2:0] sdram_cs_id;
  logic        sdram_wen;
  logic        sdram_rasn;
  logic        sdram_casn;
  logic [15:0] sdram_dq_in;
  logic [15:0] sdram_dq_out;
  logic        sdram_dq_oe;

  sdram_ctrl #(
      .SDRAM_CLK_FREQ     (50),
      .TRP_NS             (15),
      .TRCD_NS            (15),
      .TCH_NS             (2),
      .CAS                (3'd2),
      .TRFC_NS            (66),
      .TREFI_NS           (7800),
      .KEEP_OPEN_DFLT     (1),
      .READ_NEGEDGE_DFLT  (1),
      .READ_EXTRA_CYC_DFLT(0),
      .REF_SOFT_THRESH_DFLT(1),
      .REF_FORCE_THRESH_DFLT(1)
  ) u_sdram_ctrl (
      .clk         (clk_2x),
      .rst_n       (rst_n),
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
      .cfg_rdata   (),
      .cfg_done    (),
      .sdram_clk   (sdram_clk),
      .sdram_cke   (sdram_cke),
      .sdram_dqm   (sdram_dqm),
      .sdram_addr  (sdram_addr_p),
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

  // 4x Winbond W9825G6KH-5 (4 x 32MB = 128MB), external '138-style CS decode.
  // Chips 4-7 are not populated; accesses there read X and trigger a warning.
  wire [15:0] sdram_dq = sdram_dq_oe ? sdram_dq_out : 16'hzzzz;
  assign sdram_dq_in = sdram_dq;

  wire [3:0] sdram_chip_csn = sdram_csn ? 4'hF : ~(4'b0001 << sdram_cs_id);

  generate
    for (genvar c = 0; c < 4; c = c + 1) begin : gen_sdram
      W9825G6KH u_sdram (
          .Dq   (sdram_dq),
          .Addr (sdram_addr_p),
          .Bs   (sdram_ba),
          .Clk  (sdram_clk),
          .Cke  (sdram_cke),
          .Cs_n (sdram_chip_csn[c]),
          .Ras_n(sdram_rasn),
          .Cas_n(sdram_casn),
          .We_n (sdram_wen),
          .Dqm  (sdram_dqm)
      );
    end
  endgenerate

  // Halt detection: dedicated halt (0x0000007B) only; legacy self-branch
  // encodings are ordinary branches and must not count
  logic [3:0] core_halted;
  integer halt_cycle[0:3];
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      core_halted <= 4'b0000;
    end else begin
      for (int c = 0; c < 4; c++) begin
        if (u_dut.inst_vld[c] && u_dut.inst[c] == 32'h0000_007B) begin
          core_halted[c] <= 1'b1;
        end
      end
    end
  end

  // Per-core regfile mirror for the end-of-sim table
  logic [31:0] core_regs[0:3][0:31];
  always_comb begin
    for (int r = 0; r < 32; r++) begin
      core_regs[0][r] = (r == 0) ? 32'd0 : u_dut.gen_core[0].u_backend.u_regfile.registers[r];
      core_regs[1][r] = (r == 0) ? 32'd0 : u_dut.gen_core[1].u_backend.u_regfile.registers[r];
      core_regs[2][r] = (r == 0) ? 32'd0 : u_dut.gen_core[2].u_backend.u_regfile.registers[r];
      core_regs[3][r] = (r == 0) ? 32'd0 : u_dut.gen_core[3].u_backend.u_regfile.registers[r];
    end
  end

  // Loader / dump state
  logic [31:0] prog[0:MEM_WORDS-1];
  string hex_file, vcd_file, core_hex, mem_file;
  string core_hex_names[0:3];
  logic [31:0] rval32;
  integer b, i, r, cycles, max_cycles, found, sdram_first, chip_warn;
  integer polls, prog_last;
  // Snapshot of the low 8192 halfwords (4096 words) of every bank of every
  // populated chip, for the end-of-sim "words changed" report
  logic [15:0] mem_init[0:3][0:3][0:2*MEM_WORDS-1];

  // Constant-path halfword access into the 4 model instances. Icarus needs
  // constant hierarchical selects, hence the case instead of gen_sdram[c].
  task wr_half(input integer chip, input integer bank, input integer idx,
               input logic [15:0] val);
    begin
      case ({chip, bank})
        4'b0000: gen_sdram[0].u_sdram.Bank0[idx] = val;
        4'b0001: gen_sdram[0].u_sdram.Bank1[idx] = val;
        4'b0010: gen_sdram[0].u_sdram.Bank2[idx] = val;
        4'b0011: gen_sdram[0].u_sdram.Bank3[idx] = val;
        4'b0100: gen_sdram[1].u_sdram.Bank0[idx] = val;
        4'b0101: gen_sdram[1].u_sdram.Bank1[idx] = val;
        4'b0110: gen_sdram[1].u_sdram.Bank2[idx] = val;
        4'b0111: gen_sdram[1].u_sdram.Bank3[idx] = val;
        4'b1000: gen_sdram[2].u_sdram.Bank0[idx] = val;
        4'b1001: gen_sdram[2].u_sdram.Bank1[idx] = val;
        4'b1010: gen_sdram[2].u_sdram.Bank2[idx] = val;
        4'b1011: gen_sdram[2].u_sdram.Bank3[idx] = val;
        4'b1100: gen_sdram[3].u_sdram.Bank0[idx] = val;
        4'b1101: gen_sdram[3].u_sdram.Bank1[idx] = val;
        4'b1110: gen_sdram[3].u_sdram.Bank2[idx] = val;
        4'b1111: gen_sdram[3].u_sdram.Bank3[idx] = val;
      endcase
    end
  endtask

  task rd_half(input integer chip, input integer bank, input integer idx,
               output logic [15:0] val);
    begin
      case ({chip, bank})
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
    end
  endtask

  // NOP-fill a bank's low region (same initial state as the old flat-array
  // prog_tb: unwritten memory executes addi x0, x0, 0)
  task fill_bank_nop(input integer chip, input integer bank);
    begin
      for (i = 0; i < MEM_WORDS; i = i + 1) begin
        wr_half(chip, bank, 2*i,   16'h0013);
        wr_half(chip, bank, 2*i+1, 16'h0013);
      end
    end
  endtask

  // Backdoor-load a bank: word i of the flat image lives at model address
  // {row = i>>8, col = (i%256)*2} = index 2*i in the Bank array (low halfword
  // first, matching the little-endian controller DQ packing).
  // Stage a hex image into prog[], NOP-filling the tail; returns the index
  // of the last non-NOP word (only that prefix gets streamed over SPI)
  task stage_prog(input string filename, output integer last);
    begin
      for (i = 0; i < MEM_WORDS; i = i + 1) prog[i] = 32'h0000_0013;
      $readmemh(filename, prog);
      last = MEM_WORDS - 1;
      while (last > 0 && prog[last] == 32'h0000_0013) last = last - 1;
    end
  endtask

  // ---- SPI host BFM (mailbox boot). Timing per HOST_IF.md §2: the sclk
  // low phase spans >= 3 chip clocks of the 50 MHz clk_2x domain (60 ns),
  // so the chip's 2-FF sync + edge detect + tx load all land in time. ----
  localparam logic [6:0] REG_ID     = 7'h00;
  localparam logic [6:0] REG_STATUS = 7'h04;
  localparam logic [6:0] REG_CMD    = 7'h08;
  localparam logic [6:0] REG_ARG0   = 7'h0C;
  localparam logic [6:0] REG_ARG1   = 7'h10;
  localparam logic [6:0] REG_DATA   = 7'h14;

  task automatic spi_frame(input logic rnw, input logic [6:0] addr,
                           input logic [31:0] wdata, output logic [31:0] rdata);
    logic [39:0] bits;
    int k;
    begin
      bits  = {rnw, addr, wdata};
      rdata = 32'h0;
      @(negedge clk_2x);
      cs_n = 1'b0;
      #80;           // cs setup: chip detects cs fall within <= 3 clk
      for (k = 39; k >= 0; k--) begin
        mosi = bits[k];
        #40;
        sclk = 1'b1;   // rising edge: chip samples mosi / host samples miso
        #2;
        if (k < 32) rdata = {rdata[30:0], miso};
        #60;
        sclk = 1'b0;   // falling edge: chip shifts miso
        #80;
      end
      cs_n = 1'b1;
      mosi = 1'b0;
      #100;          // >= 4 chip clocks between frames
    end
  endtask

  task automatic wr_reg(input logic [6:0] addr, input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input logic [6:0] addr, output logic [31:0] val);
    spi_frame(1'b1, addr, 32'h0, val);
  endtask

  // Stream prog[0..n-1] to SDRAM word address base via a WRITE transfer (§4)
  task automatic spi_write_words(input logic [27:0] base, input integer n);
    begin
      wr_reg(REG_ARG0, {4'h0, base});
      wr_reg(REG_ARG1, n);
      wr_reg(REG_CMD,  32'h02);   // WRITE
      for (int w = 0; w < n; w = w + 1) wr_reg(REG_DATA, prog[w]);
    end
  endtask

  task read_bank_word(input integer chip, input integer bank, input integer word,
                      output logic [31:0] data);
    logic [15:0] lo, hi;
    begin
      rd_half(chip, bank, 2*word,   lo);
      rd_half(chip, bank, 2*word+1, hi);
      data = {hi, lo};
    end
  endtask

  initial begin
    if ($value$plusargs("VCD=%s", vcd_file)) begin
      $dumpfile(vcd_file);
      $dumpvars(0, prog_sdram_tb);
    end

    if (!$value$plusargs("MAX_CYCLES=%d", max_cycles)) begin
      max_cycles = 50000;  // 200us SDRAM init alone is 5000 CPU cycles
    end

    // Per-core image names: +HEX for all cores, +HEX0..3 MPMD overrides.
    // Core banks live in chip 0, bank c (byte addr c<<21, SDRAM word c<<19).
    if (!$value$plusargs("HEX=%s", hex_file)) begin
      $display("ERROR: No program specified. Pass +HEX=<path.hex>");
      $fatal(1);
    end
    for (int c = 0; c < 4; c = c + 1) core_hex_names[c] = hex_file;
    if ($value$plusargs("HEX0=%s", core_hex)) core_hex_names[0] = core_hex;
    if ($value$plusargs("HEX1=%s", core_hex)) core_hex_names[1] = core_hex;
    if ($value$plusargs("HEX2=%s", core_hex)) core_hex_names[2] = core_hex;
    if ($value$plusargs("HEX3=%s", core_hex)) core_hex_names[3] = core_hex;

    // NOP-fill every populated bank backdoor (zero sim time): the SPI boot
    // below only streams the non-NOP prefix of each image
    for (b = 0; b < 4; b = b + 1) fill_bank_nop(0, b);
    for (int c = 1; c < 4; c = c + 1)
      for (b = 0; b < 4; b = b + 1) fill_bank_nop(c, b);

    $display("SPI boot (HOST_IF.md §5); images: %0s %0s %0s %0s",
             core_hex_names[0], core_hex_names[1], core_hex_names[2], core_hex_names[3]);

    chip_warn = 0;
    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n  = 1'b1;
    repeat (4) @(posedge clk);

    // ---- SPI boot per HOST_IF.md §5 ----
    rd_reg(REG_ID, rval32);
    if (rval32 !== 32'h434C_5354) begin
      $display("ERROR: ID read %08h, expected 434c5354", rval32);
      $fatal(1);
    end

    // Poll MEM_RDY before the first WRITE: SDRAM init stalls the controller
    // ~200 us and pre-init writes overflow the 8-word FIFO (ERR=0x05)
    polls = 0;
    do begin
      rd_reg(REG_STATUS, rval32);
      polls = polls + 1;
    end while (!rval32[2] && polls < 100000);
    if (!rval32[2]) begin
      $display("ERROR: MEM_RDY never set (STATUS=%08h)", rval32);
      $fatal(1);
    end
    $display("MEM_RDY after %0d status polls; streaming program via SPI WRITE", polls);

    for (int c = 0; c < 4; c = c + 1) begin
      stage_prog(core_hex_names[c], prog_last);
      spi_write_words(c << 19, prog_last + 1);   // core c bank = word c<<19
    end
    rd_reg(REG_STATUS, rval32);
    if (rval32[15:8] != 8'h0 || rval32[0] != 1'b0) begin
      $display("ERROR: mailbox not idle/clean after WRITE stream: STATUS=%08h", rval32);
      $fatal(1);
    end

    // Snapshot post-boot, pre-run memory state for the end-of-sim diff
    for (int c = 0; c < 4; c = c + 1)
      for (b = 0; b < 4; b = b + 1)
        for (i = 0; i < 2 * MEM_WORDS; i = i + 1) begin
          logic [15:0] hw;
          rd_half(c, b, i, hw);
          mem_init[c][b][i] = hw;
        end

    // RUN entry word 0 (byte PC 0): each core fetches its own bank (the
    // datapath injects the bank bits from the core id)
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_CMD,  32'h04);   // RUN

    cycles = 0;
    sdram_first = 0;
    while (!sdram_init_done) @(posedge clk);  // don't count init stall in cycles
    $display("SDRAM init_done, starting cycle count");
    for (int c = 0; c < 4; c++) halt_cycle[c] = 0;
    while (core_halted != 4'b1111 && cycles < max_cycles) begin
      @(posedge clk);
      cycles = cycles + 1;
      // First completed SDRAM handshake = memory subsystem ready
      if (sdram_first == 0 && sdram_valid && sdram_ready) sdram_first = cycles;
      for (int c = 0; c < 4; c++)
        if (core_halted[c] && halt_cycle[c] == 0) halt_cycle[c] = cycles;
      // Flag any access outside the populated chips 0-3
      if (!chip_warn && sdram_valid && sdram_addr[27:25] > 3'd3) begin
        $display("WARNING: access to unpopulated chip id %0d (addr 0x%08x) -- only chips 0-3 populated",
                 sdram_addr[27:25], sdram_addr);
        chip_warn = 1;
      end
    end
    repeat (4) @(posedge clk);

    if (core_halted != 4'b1111) begin
      $display("TIMEOUT after %0d cycles (halted mask = %b)", cycles, core_halted);
    end else begin
      $display("First SDRAM handshake at CPU cycle %0d", sdram_first);
      for (int c = 0; c < 4; c++)
        $display("Core %0d halted at cycle %0d (%0d after first SDRAM handshake)", c, halt_cycle[c],
                 halt_cycle[c] - sdram_first);
      $display("HALTED all 4 cores in %0d cycles", cycles);
      // Refills may still be active after the last lane halts.
      for (int wait_done = 0; wait_done < max_cycles && !mb_done; wait_done++)
        @(posedge clk_2x);
      if (!mb_done) begin
        $display("ERROR: DONE did not assert after draining");
        $fatal(1);
      end
      repeat (32) begin
        @(posedge clk_2x);
        if (!mb_done) $fatal(1, "DONE did not remain asserted");
      end
      if ($test$plusargs("EXPECT_HALT_PENDING") && !saw_pending_after_halt)
        $fatal(1, "test did not exercise a refill after all lanes halted");
      // End-to-end: mailbox STATUS.DONE must report quiescence.
      rd_reg(REG_STATUS, rval32);
      if (!rval32[3]) begin
        $display("ERROR: STATUS.DONE not set after all lanes halted (STATUS=%08h)", rval32);
        $fatal(1);
      end
      $display("STATUS.DONE set after all lanes halted");
    end

    $display("------------------------------------------------------------");
    $display("Reg  | Core 0     | Core 1     | Core 2     | Core 3");
    $display("-----+------------+------------+------------+------------");
    $display("PC   | 0x%08x | 0x%08x | 0x%08x | 0x%08x", u_dut.pc[0], u_dut.pc[1], u_dut.pc[2],
             u_dut.pc[3]);
    for (r = 0; r < 32; r = r + 1) begin
      if (core_regs[0][r] != 0 || core_regs[1][r] != 0 ||
          core_regs[2][r] != 0 || core_regs[3][r] != 0) begin
        $display("x%-2d  | 0x%08x | 0x%08x | 0x%08x | 0x%08x", r, core_regs[0][r], core_regs[1][r],
                 core_regs[2][r], core_regs[3][r]);
      end
    end
    $display("------------------------------------------------------------");

    // Memory state: SDRAM words that changed during the run (chips 0-3)
    found = 0;
    for (int c = 0; c < 4; c = c + 1)
      for (b = 0; b < 4; b = b + 1)
        for (i = 0; i < MEM_WORDS; i = i + 1) begin
          logic [31:0] cur;
          read_bank_word(c, b, i, cur);
          if (cur !== {mem_init[c][b][2*i+1], mem_init[c][b][2*i]}) begin
            if (!found) begin
              $display("SDRAM words changed during run:");
              found = 1;
            end
            $display("chip %0d bank %0d word 0x%03x (addr 0x%08x): 0x%08x -> 0x%08x", c, b, i,
                     (c << 25) | (b << 21) | (i << 2), {mem_init[c][b][2*i+1], mem_init[c][b][2*i]},
                     cur);
          end
        end
    if (!found) $display("SDRAM: no words changed during run");

    // Optional full memory image: +MEMDUMP=<prefix> writes <prefix>.bank{0..3}.hex
    // shortcut: annotated "addr data" lines, not $readmemh-compatible, re-read needs parse
    if ($value$plusargs("MEMDUMP=%s", mem_file)) begin
      for (int c = 0; c < 4; c = c + 1)
        for (b = 0; b < 4; b = b + 1) begin
          integer fd;
          fd = $fopen($sformatf("%s.chip%0d.bank%0d.hex", mem_file, c, b), "w");
          for (i = 0; i < MEM_WORDS; i = i + 1) begin
            logic [31:0] cur;
            read_bank_word(c, b, i, cur);
            $fdisplay(fd, "%08h %08h", (c << 25) | (b << 21) | (i << 2), cur);
          end
          $fclose(fd);
        end
      $display("Wrote full SDRAM banks to %s.chip{0..3}.bank{0..3}.hex", mem_file);
    end

    if (gen_sdram[0].u_sdram.timing_errors + gen_sdram[1].u_sdram.timing_errors +
        gen_sdram[2].u_sdram.timing_errors + gen_sdram[3].u_sdram.timing_errors != 0)
      $display("WARNING: W9825G6KH models reported timing/protocol errors");

    if (core_halted != 4'b1111) $fatal(1);
    if (u_dut_halted != 4'b1111) begin
      $display("ERROR: datapath cores_halted=%b after all lanes reached halt", u_dut_halted);
      $fatal(1);
    end
    if ($test$plusargs("EXPECT_HALT_PENDING")) begin
      wr_reg(REG_CMD, 32'h05);  // HALT after DONE
      wr_reg(REG_ARG0, 32'h0);
      wr_reg(REG_ARG1, 32'h1);
      wr_reg(REG_CMD, 32'h03);  // Read back the program after port handover
      repeat (100) @(posedge clk_2x);
      rd_reg(REG_DATA, rval32);
      if (rval32 !== prog[0]) $fatal(1, "bad host read after HALT: %h", rval32);
      $display("PASS: host SDRAM read after drained HALT");
    end
    $finish;
  end
endmodule
`default_nettype wire
