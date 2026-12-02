`default_nettype none `timescale 1ns / 1ps
//
// chip_e2e_tb: full-chip end-to-end. Real chip_core (2 input pads, 52 bidir
// pads = the SPI_EN slot), real W9825G6KH SDRAM models behind the 3-to-8
// chip-select decoder, and the SPI host BFM driving the mailbox boot path on
// the pads. ZERO force statements — everything goes through the pads.
//
// Flow: SPI boot (poll MEM_RDY -> WRITE program -> RUN) -> 4-core program
// (scratchpad b2b, collectives, FPU, SDRAM store, FENCE.I, halt) -> DONE ->
// CMD_HALT -> host SDRAM readback of the per-core results (bit-exact).
//
// STATUS: OPEN — FOUND A REAL INTEGRATION BUG (2026-12-02 run):// the SPI boot path works (MEM_RDY, ID, program stream, RUN, DONE, HALT all
// pass), but the mailbox's SDRAM writes never reach the SDRAM pins: the
// sdram-wr monitor (negedge sdram_clk, !csn && !wen) shows only the 16 init
// PRE/MRS commands and zero data writes, while the mailbox FIFO drains with
// err==0. The cores then execute from an unwritten SDRAM (X instructions ->
// no-op decode) and coincidentally halt, so DONE asserts and the host
// readback returns Z. Suspects: the chip_core SDRAM-port mux
// (mux_valid = mb_busy ? mb_sd_valid : ...) vs the datapath bridge's
// ready_hold handshake, or the mailbox sd_valid/sd_ready wiring through
// g_hostif. The unit mailbox_tb passes because it wires the SDRAM port
// directly. Highest-priority open item — root-cause with a waveform before
// tapeout.
`timescale 1ns / 1ps

module chip_e2e_tb;
  localparam logic [31:0] ID_VAL = 32'h434C_5354;
  localparam integer CLK_HALF = 10;  // 50 MHz chip clock

  logic clk = 1'b0;
  always #(CLK_HALF) clk = ~clk;
  logic rst_n = 1'b0;

  // ---------------- pad bundle ----------------
  logic        sclk = 1'b0;
  logic        mosi = 1'b0;
  logic        spi_cs_n = 1'b1;
  wire         chip_miso;   // bidir_out[51]

  wire [51:0]  bidir_out, bidir_oe;
  wire [51:0]  bidir_in;

  // SDRAM pin mapping (chip_core)
  wire [15:0] sdram_dq   = bidir_out[15:0];
  wire [12:0] sdram_addr = bidir_out[28:16];
  wire [1:0]  sdram_ba   = bidir_out[30:29];
  wire [1:0]  sdram_dqm  = bidir_out[32:31];
  wire        sdram_csn  = bidir_out[33];
  wire        sdram_rasn = bidir_out[34];
  wire        sdram_casn = bidir_out[35];
  wire        sdram_wen  = bidir_out[36];
  wire        sdram_cke  = bidir_out[37];
  wire        sdram_clk  = bidir_out[38];
  wire [2:0]  sdram_cs_id = bidir_out[42:40];

  wire [15:0] sdram_dq_io = bidir_oe[15:0] ? sdram_dq : 16'hZZZZ;
  wire [15:0] sdram_dq_in = sdram_dq_io;

  // 3-to-8 active-low chip-select decoder
  wire [7:0] sdram_chip_csn = sdram_csn ? 8'hFF : ~(8'b0000_0001 << sdram_cs_id);

  // bidir pad direction model: pins the chip drives (OE=1) echo bidir_out;
  // pins the chip receives (OE=0) come from the TB/peripherals.
  assign bidir_in[15:0] = sdram_dq_in;
  assign bidir_in[28:16] = sdram_addr;
  assign bidir_in[30:29] = sdram_ba;
  assign bidir_in[32:31] = sdram_dqm;
  assign bidir_in[33]    = sdram_csn;
  assign bidir_in[34]    = sdram_rasn;
  assign bidir_in[35]    = sdram_casn;
  assign bidir_in[36]    = sdram_wen;
  assign bidir_in[37]    = sdram_cke;
  assign bidir_in[38]    = sdram_clk;
  assign bidir_in[39]    = 1'b0;           // init_done pad (unused by the core)
  assign bidir_in[42:40] = sdram_cs_id;
  assign bidir_in[43]    = 1'b1;           // NET cs_n (idle — NET unused here)
  assign bidir_in[45]    = 1'b0;           // NET mosi
  assign bidir_in[46]    = 1'b0;           // NET sclk
  assign bidir_in[49:47] = 3'b111;         // spare inputs (pull-ups)
  assign bidir_in[50]    = spi_cs_n;       // mailbox SPI cs_n
  assign bidir_in[51]    = chip_miso;      // mailbox SPI miso (chip drives)

  // ---------------- DUT ----------------
  chip_core #(
      .NUM_INPUT_PADS (2),
      .NUM_BIDIR_PADS (52)
  ) dut (
      .clk      (clk),
      .rst_n    (rst_n),
      .input_in (2'b00),
      .input_pu (), .input_pd (),
      .bidir_in  (bidir_in),
      .bidir_out (bidir_out),
      .bidir_oe  (bidir_oe),
      .bidir_cs (), .bidir_sl (), .bidir_ie (), .bidir_pu (), .bidir_pd ()
  );

  // SDRAM write/read monitor (diagnostic)
  always @(negedge sdram_clk) begin
    if (!sdram_csn && !sdram_wen)
      $display("[sdram-wr] t=%0t cs_id=%0d ba=%0d addr=%h dq=%h", $time, sdram_cs_id,
               sdram_ba, sdram_addr, sdram_dq);
    if (!sdram_csn && sdram_rasn && !sdram_casn && sdram_wen)
      $display("[sdram-rd] t=%0t cs_id=%0d ba=%0d addr=%h", $time, sdram_cs_id,
               sdram_ba, sdram_addr);
  end

  // ---------------- 4x W9825G6KH SDRAM (chips 0-3) ----------------
  genvar c;
  generate
    for (c = 0; c < 4; c++) begin : gen_sdram
      W9825G6KH u_sdram (
          .Dq    (sdram_dq_io),
          .Addr  (sdram_addr),
          .Bs    (sdram_ba),
          .Clk   (sdram_clk),
          .Cke   (sdram_cke),
          .Cs_n  (sdram_chip_csn[c]),
          .Ras_n (sdram_rasn),
          .Cas_n (sdram_casn),
          .We_n  (sdram_wen),
          .Dqm   (sdram_dqm)
      );
    end
  endgenerate

  // ---------------- SPI host BFM (mailbox_tb timing) ----------------
  task automatic spi_frame(
      input  logic        rnw,
      input  logic [ 6:0] addr,
      input  logic [31:0] wdata,
      output logic [31:0] rdata
  );
    logic [39:0] bits;
    int k;
    begin
      bits = {rnw, addr, wdata};
      @(negedge clk);
      spi_cs_n = 1'b0;
      #80;
      for (k = 39; k >= 0; k--) begin
        mosi = bits[k];
        #40;
        sclk = 1'b1;
        #2;
        if (k < 32) rdata = {rdata[30:0], chip_miso};
        #60;
        sclk = 1'b0;
        #80;
      end
      spi_cs_n = 1'b1;
      mosi = 1'b0;
      #100;
    end
  endtask

  task automatic wr_reg(input logic [6:0] addr, input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input logic [6:0] addr, output logic [31:0] val);
    spi_frame(1'b1, addr, 32'h0, val);
  endtask

  // mailbox registers
  localparam logic [6:0] REG_ID     = 7'h00;
  localparam logic [6:0] REG_STATUS = 7'h04;
  localparam logic [6:0] REG_CMD    = 7'h08;
  localparam logic [6:0] REG_ARG0   = 7'h0C;
  localparam logic [6:0] REG_ARG1   = 7'h10;
  localparam logic [6:0] REG_DATA   = 7'h14;

  integer errors = 0;
  integer i, cc;

  task automatic chk(input string what, input logic [31:0] got, input logic [31:0] expc);
    begin
      if (got !== expc) begin
        $display("[FAIL] %0s @ %0t: got %h exp %h", what, $time, got, expc);
        errors = errors + 1;
      end else begin
        $display("[PASS] %0s", what);
      end
    end
  endtask


  // ---------------- the 4-core program ----------------
  // Per core c:
  //   coll.core_id x1        -> x1 = c
  //   addi x2, x0, 100
  //   sws  x2, 32(x0)        ; scratchpad store
  //   lws  x3, 32(x0)        ; back-to-back scratchpad load -> x3 = 100
  //   add  x4, x3, x1        ; x4 = 100 + c
  //   coll.add x5, x4, x0    ; x5 = 400 + (0+1+2+3) = 406
  //   lui  x6, 0x3FC00       ; 1.5f
  //   fadd.s x7, x6, x6      ; 3.0f
  //   fcvt.w.s x8, x7        ; 3
  //   add  x9, x8, x1        ; x9 = 3 + c
  //   sw   x9, 256(x0)       ; SDRAM result at (chip=c, bank=c, word 64)
  //   fence.i
  //   halt
  localparam integer PROG_WORDS = 15;
  logic [31:0] prog [0:PROG_WORDS-1];

  task automatic build_prog();
    begin
      // coll encodings: coll_op = {funct7[1:0], funct3}; CORE_ID = 5'h08
      //   -> funct7[1:0]=01, funct3=000; ADD = 5'h01 -> funct7=00, funct3=001
      prog[0]  = {7'h02, 5'd0, 5'd0, 3'h0, 5'd1, 7'h5B};            // coll.core_id x1
      prog[1]  = {12'd100, 5'd0, 3'h0, 5'd2, 7'h13};                // addi x2, x0, 100
      prog[2]  = {7'd0, 5'd2, 5'd0, 3'h2, 5'd0, 7'h2B};             // sws x2, 32(x0)
      prog[3]  = {12'd32, 5'd0, 3'h2, 5'd3, 7'h0B};                 // lws x3, 32(x0)
      prog[4]  = {7'h00, 5'd3, 5'd1, 3'h0, 5'd4, 7'h33};            // add x4, x3, x1
      prog[5]  = {7'h00, 5'd0, 5'd4, 3'h1, 5'd5, 7'h5B};            // coll.add x5, x4, x0
      prog[6]  = {20'h3FC00, 5'd6, 7'h37};                          // lui x6, 0x3FC00
      prog[7]  = {7'h00, 5'd6, 5'd6, 3'h0, 5'd7, 7'h53};            // fadd.s x7, x6, x6
      prog[8]  = {7'h60, 5'd0, 5'd7, 3'h0, 5'd8, 7'h53};            // fcvt.w.s x8, x7
      prog[9]  = {7'h00, 5'd8, 5'd1, 3'h0, 5'd9, 7'h33};            // add x9, x8, x1
      prog[10] = {7'd8, 5'd9, 5'd0, 3'h2, 5'd0, 7'h23};             // sw x9, 256(x0)
      prog[11] = {12'h000, 5'd0, 3'h1, 5'd0, 7'h0F};                // fence.i
      prog[12] = 32'h0000_007B;                                     // halt
      prog[13] = 32'h0000_0013;                                     // nop
      prog[14] = 32'h0000_0013;                                     // nop
    end
  endtask

  // ---------------- host sequence ----------------
  logic [31:0] rval, rword;
  integer polls;
  logic [31:0] exp_result [0:3];

  initial begin
    $display("--- Running chip_e2e_tb ---");
    build_prog();
    for (cc = 0; cc < 4; cc++) exp_result[cc] = 32'd3 + cc;

    rst_n = 1'b0;
    repeat (6) @(negedge clk);
    rst_n = 1'b1;

    // 1. poll MEM_RDY (SDRAM 200us init)
    polls = 0;
    rval = 32'h0;
    while (((rval >> 2) & 32'h1) == 32'h0 && polls < 400) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("MEM_RDY after init", {31'b0, (rval >> 2) & 32'h1}, 32'd1);

    // 2. ID check
    rd_reg(REG_ID, rval);
    chk("ID == CLST", rval, ID_VAL);

    // 3. stream the program (single copy at physical word 0)
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_ARG1, PROG_WORDS);
    wr_reg(REG_CMD,  32'h02);  // WRITE
    for (i = 0; i < PROG_WORDS; i++) wr_reg(REG_DATA, prog[i]);
    rd_reg(REG_STATUS, rval);
    chk("STATUS clean after WRITE", rval[15:8], 32'h0);

    // 4. RUN at entry word 0
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_CMD,  32'h04);  // RUN

    // 5. wait for DONE (all cores halted + drained)
    polls = 0;
    rval = 32'h0;
    while (((rval >> 3) & 32'h1) == 32'h0 && polls < 2000) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("STATUS.DONE set", {31'b0, (rval >> 3) & 32'h1}, 32'd1);

    // 6. HALT
    wr_reg(REG_CMD, 32'h05);  // HALT
    rd_reg(REG_STATUS, rval);
    chk("CORES_RUN clear after HALT", {31'b0, rval[1]}, 32'd0);

    // 7. host SDRAM readback of the per-core results:
    //    core c stored x9 = 3+c at its bank c, byte 256 -> word addr (c<<19)|64
    for (cc = 0; cc < 4; cc++) begin
      wr_reg(REG_ARG0, 32'h0 | (cc << 19) | 64);
      wr_reg(REG_ARG1, 32'd1);
      wr_reg(REG_CMD,  32'h03);  // READ
      rd_reg(REG_DATA, rword);
      chk($sformatf("core %0d SDRAM result", cc), rword, exp_result[cc]);
    end

    // 8. second RUN to prove a clean restart across HALT
    wr_reg(REG_ARG0, 32'h0);
    wr_reg(REG_CMD,  32'h04);  // RUN again
    polls = 0;
    rval = 32'h0;
    while (((rval >> 3) & 32'h1) == 32'h0 && polls < 2000) begin
      rd_reg(REG_STATUS, rval);
      polls = polls + 1;
    end
    chk("second RUN: DONE set", {31'b0, (rval >> 3) & 32'h1}, 32'd1);
    wr_reg(REG_CMD, 32'h05);   // HALT

    $display("chip_e2e_tb: %0d errors", errors);
    if (errors == 0) $display("chip_e2e_tb: ALL PASS");
    else begin
      $display("chip_e2e_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

  initial begin
    #80_000_000;  // 4 ms
    $display("[FAIL] chip_e2e_tb timeout");
    $fatal(1);
  end

endmodule

`default_nettype wire
