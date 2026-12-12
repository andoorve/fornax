// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

// Mailbox V1 unit testbench (HOST_IF.md): SPI host BFM drives the full boot
// sequence against mailbox + host_spi_slave, with a behavioral SDRAM responder.
// Covers: ID/STATUS reads, HALT/RUN core control, WRITE/READ transfers with
// ARG0 auto-increment and readback, the §6 error codes, and mid-frame abort.
`timescale 1ns/1ps

module mailbox_tb;

  localparam logic [31:0] ID_VAL = 32'h4652_4E58;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #10 clk = ~clk;  // 50 MHz chip clock

  // ---- SPI host BFM signals ----
  logic sclk = 1'b0;
  logic mosi = 1'b0;
  logic cs_n = 1'b1;
  wire  miso;

  // ---- SDRAM port (behavioral responder, programmable latency + stall) ----
  wire        sd_valid;
  wire [27:0] sd_addr;
  wire [31:0] sd_din;
  wire [ 3:0] sd_wmask;
  wire        sd_burst4;
  reg  [31:0] mem [0:16*1024];

  // The mailbox emits byte addresses (word addr << 2, HOST_IF.md §5).
  // Registered-accept responder: ready fires exactly once, sd_lat cycles
  // after the request is registered; sd_stall holds it off indefinitely.
  integer sd_lat = 0;        // programmed service latency in clk cycles
  logic   sd_stall = 1'b0;   // manual hold (stimulus-controlled)
  logic   sd_accept_q = 1'b0;
  integer sd_cnt = 0;
  integer sd_tx_count = 0;   // accepted requests (transaction counter)

  wire [31:0] sd_dout = mem[sd_addr[27:2]];
  wire        sd_ready = sd_accept_q && (sd_cnt == sd_lat) && !sd_stall;

  always @(posedge clk) begin
    if (!rst_n) begin
      sd_accept_q <= 1'b0;
      sd_cnt      <= 0;
      sd_tx_count <= 0;
    end else begin
      if (!sd_accept_q) begin
        if (sd_valid) sd_tx_count <= sd_tx_count + 1;
        sd_accept_q <= sd_valid;   // register the request (never same-cycle)
        sd_cnt      <= 0;
      end else if (sd_stall) begin
        // hold: no countdown while stalled
      end else if (sd_cnt < sd_lat) begin
        sd_cnt <= sd_cnt + 1;
      end else begin
        sd_accept_q <= 1'b0;       // ready fired this cycle; 1-clk pulse
      end
    end
  end

  always @(posedge clk) begin
    if (rst_n && sd_valid && sd_ready && sd_wmask != 4'h0) begin
      mem[sd_addr[27:2]] <= sd_din;
    end
  end

  // ---- DUTs ----
  wire        mb_byte8, mb_frame_done, mb_rnw, mb_tx_load;
  wire [ 6:0] mb_cmd_addr;
  wire [31:0] mb_rx_data, mb_tx_data;
  wire        core_rst_n, mb_busy;
  wire [ 7:0] mb_err;
  wire [31:0] entry_pc;
  wire        mb_net_we, mb_net_sel, mb_miso_oe;
  wire [31:0] mb_net_wdata;
  reg         dp_done_wr = 1'b0;

  wire [31:0] mb_net_cfg_rdata  = 32'hA5A5_0001;
  wire [31:0] mb_net_ctrl_rdata = 32'hA5A5_0002;

  host_spi_slave u_spi (
      .clk         (clk),
      .rst_n       (rst_n),
      .sclk_i      (sclk),
      .mosi_i      (mosi),
      .cs_n_i      (cs_n),
      .tx_data_i   (mb_tx_data),
      .tx_load_i   (mb_tx_load),
      .miso_o      (miso),
      .miso_oe_o   (mb_miso_oe),
      .byte8_o     (mb_byte8),
      .frame_done_o(mb_frame_done),
      .cmd_rnw_o   (mb_rnw),
      .cmd_addr_o  (mb_cmd_addr),
      .rx_data_o   (mb_rx_data)
  );

  mailbox #(
      .ID_VAL(ID_VAL)
  ) u_mailbox (
      .clk         (clk),
      .rst_n       (rst_n),
      .byte8_i     (mb_byte8),
      .frame_done_i(mb_frame_done),
      .cmd_rnw_i   (mb_rnw),
      .cmd_addr_i  (mb_cmd_addr),
      .rx_data_i   (mb_rx_data),
      .tx_data_o   (mb_tx_data),
      .tx_load_o   (mb_tx_load),
      .sd_valid    (sd_valid),
      .sd_addr     (sd_addr),
      .sd_din      (sd_din),
      .sd_wmask    (sd_wmask),
      .sd_burst4   (sd_burst4),
      .sd_ready    (sd_ready),
      .sd_dout     (sd_dout),
      .mem_rdy_i   (1'b1),
      .net_we      (mb_net_we),
      .net_sel     (mb_net_sel),
      .net_wdata   (mb_net_wdata),
      .net_cfg_rdata(mb_net_cfg_rdata),
      .net_ctrl_rdata(mb_net_ctrl_rdata),
      .done_i      (dp_done_wr),
      .core_rst_n  (core_rst_n),
      .entry_pc    (entry_pc),
      .busy        (mb_busy),
      .err         (mb_err)
  );

  // ------------------------------------------------------------------
  // SPI host BFM
  // ------------------------------------------------------------------
  localparam logic [6:0] REG_ID     = 7'h00;
  localparam logic [6:0] REG_STATUS = 7'h04;
  localparam logic [6:0] REG_CMD    = 7'h08;
  localparam logic [6:0] REG_ARG0   = 7'h0C;
  localparam logic [6:0] REG_ARG1   = 7'h10;
  localparam logic [6:0] REG_DATA   = 7'h14;

  integer errors = 0;
  integer i;
  integer fdone_cnt = 0;
  integer net_we_cnt = 0;
  logic        last_net_sel = 1'b0;
  logic [31:0] last_net_wdata = 32'h0;
  logic        saw_push_pop = 1'b0;
  logic        miso_oe_bad = 1'b0;

  always @(posedge clk) begin
    if (rst_n) begin
      if (mb_frame_done) fdone_cnt <= fdone_cnt + 1;
      if (mb_net_we) begin
        net_we_cnt     <= net_we_cnt + 1;
        last_net_sel   <= mb_net_sel;
        last_net_wdata <= mb_net_wdata;
      end
      if (u_mailbox.fifo_push && u_mailbox.fifo_pop) saw_push_pop <= 1'b1;
      if (cs_n && mb_miso_oe) miso_oe_bad <= 1'b1;
    end
  end

  // One symmetric 48-bit (6-byte) Mode-0 frame: {RnW, addr[6:0], 8'h00, data[31:0]}.
  // Runs sclk directly near clk (~48.5 MHz detuned vs 50 MHz clk); cs_n stays
  // high >= 6 clk cycles between frames.
  task automatic spi_frame(
      input  logic        rnw,
      input  logic [ 6:0] addr,
      input  logic [31:0] wdata,
      output logic [31:0] rdata
  );
    logic [47:0] bits;
    int k;
    begin
      bits  = {rnw, addr, 8'h00, wdata};
      rdata = 32'h0;
      @(negedge clk);
      cs_n = 1'b0;
      mosi = bits[47];
      #10.3;         // cs/mosi setup before first rising edge
      for (k = 47; k >= 0; k--) begin
        sclk = 1'b1; // rising edge: chip samples mosi / host samples miso
        if (k < 32) begin
          rdata = {rdata[30:0], miso};
          if (rnw && !mb_miso_oe) miso_oe_bad = 1'b1;
          if (!rnw && mb_miso_oe) miso_oe_bad = 1'b1;
        end else if (mb_miso_oe) begin
          miso_oe_bad = 1'b1;
        end
        #10.3;
        sclk = 1'b0; // falling edge: chip launches next miso bit
        mosi = (k > 0) ? bits[k-1] : 1'b0;
        #10.3;
      end
      cs_n = 1'b1;
      mosi = 1'b0;
      #120;          // >= 6 chip clocks between frames (50 MHz -> 120ns min)
    end
  endtask

  task automatic wr_reg(input logic [6:0] addr, input logic [31:0] val);
    logic [31:0] dummy;
    spi_frame(1'b0, addr, val, dummy);
  endtask

  task automatic rd_reg(input logic [6:0] addr, output logic [31:0] val);
    spi_frame(1'b1, addr, 32'h0, val);
  endtask

  task automatic check(input logic cond, input string what);
    if (!cond) begin
      $display("FAIL: %s (t=%0t)", what, $time);
      errors = errors + 1;
    end else begin
      $display("PASS: %s", what);
    end
  endtask

  // ------------------------------------------------------------------
  // Test sequence
  // ------------------------------------------------------------------
  logic [31:0] rval;
  logic [31:0] w0, w1, w2;

  initial begin
    $dumpfile("tb/mailbox_tb.vcd");
    $dumpvars(0, mailbox_tb);
    $display("--- Running mailbox_tb ---");

    rst_n = 1'b1;
    #1;
    rst_n = 1'b0;
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    repeat (4) @(negedge clk);

    // 1. Reset state: cores halted
    check(core_rst_n == 1'b0, "cores halted after reset");
    check(mb_busy == 1'b0, "idle after reset");

    // 2. READ ID
    rd_reg(REG_ID, rval);
    check(rval == ID_VAL, $sformatf("ID == FRNX (got %h)", rval));

    // 3. READ STATUS: no errors, not busy; MEM_RDY tied high here
    rd_reg(REG_STATUS, rval);
    check(rval == 32'h0000_0004, $sformatf("STATUS idle (got %h)", rval));

    // 4. HALT (already halted; command accepted, no error)
    wr_reg(REG_CMD, 32'h05);
    rd_reg(REG_STATUS, rval);
    check(rval == 32'h0000_0004, "HALT ok, no error");

    // 5. WRITE 3 words at 0x40
    w0 = 32'hDEAD_0001; w1 = 32'hDEAD_0002; w2 = 32'hDEAD_0003;
    wr_reg(REG_ARG0, 32'h40);
    wr_reg(REG_ARG1, 32'd3);
    wr_reg(REG_CMD,  32'h02);          // WRITE
    rd_reg(REG_STATUS, rval);
    check(rval[0] == 1'b1, "BUSY set during WRITE");
    wr_reg(REG_DATA, w0);
    wr_reg(REG_DATA, w1);
    wr_reg(REG_DATA, w2);
    repeat (4) @(negedge clk);
    check(mb_busy == 1'b0, "WRITE completed (busy clear)");
    check(mem[32'h40] == w0 && mem[32'h41] == w1 && mem[32'h42] == w2,
          "SDRAM holds written words");
    rd_reg(REG_ARG0, rval);
    check(rval == 32'h43, $sformatf("ARG0 auto-incremented (got %h)", rval));
    rd_reg(REG_STATUS, rval);
    check(rval == 32'h0000_0004, "STATUS clean after WRITE");

    // 6. READ the 3 words back
    wr_reg(REG_ARG0, 32'h40);
    wr_reg(REG_ARG1, 32'd3);
    wr_reg(REG_CMD,  32'h03);          // READ
    rd_reg(REG_DATA, rval); check(rval == w0, "READ word 0");
    rd_reg(REG_DATA, rval); check(rval == w1, "READ word 1");
    rd_reg(REG_DATA, rval); check(rval == w2, "READ word 2");
    check(mb_busy == 1'b0, "READ completed");
    rd_reg(REG_ARG0, rval);
    check(rval == 32'h43, "ARG0 incremented after READ");

    // 7. ERR_NO_XFER: DATA read with no transfer in flight
    rd_reg(REG_DATA, rval);
    check(rval == 32'h0, "DATA read outside transfer returns 0");
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h10, $sformatf("ERR=0x10 for stray DATA read (got %h)", rval));
    wr_reg(REG_CMD, 32'h01);           // NOP clears ERR
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h00, "NOP clears ERR");

    // 8. ERR_ILLEGAL: bad opcode
    wr_reg(REG_CMD, 32'h99);
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h01, "ERR=0x01 illegal opcode");
    wr_reg(REG_CMD, 32'h06);           // ACK
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h00, "ACK clears ERR");

    // 9. ERR_ARG: WRITE with count 0
    wr_reg(REG_ARG1, 32'd0);
    wr_reg(REG_CMD,  32'h02);
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h04, "ERR=0x04 WRITE count 0");
    wr_reg(REG_CMD, 32'h01);

    // 10. ERR_ARG: RUN entry at/above program region end
    wr_reg(REG_ARG0, 32'h1000);
    wr_reg(REG_CMD,  32'h04);
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h04, "ERR=0x04 RUN entry >= region end");
    wr_reg(REG_CMD, 32'h01);

    // 11. ERR_CMD_BUSY: CMD write mid-transfer
    wr_reg(REG_ARG0, 32'h50);
    wr_reg(REG_ARG1, 32'd2);
    wr_reg(REG_CMD,  32'h02);
    wr_reg(REG_DATA, 32'hAAAA_0001);   // 1 of 2 words
    wr_reg(REG_CMD,  32'h02);          // second WRITE while busy -> ERR_CMD_BUSY
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h02, "ERR=0x02 CMD while BUSY");
    wr_reg(REG_DATA, 32'hAAAA_0002);   // finish the transfer
    check(mem[32'h50] == 32'hAAAA_0001 && mem[32'h51] == 32'hAAAA_0002,
          "words stored despite mid-transfer CMD error");
    wr_reg(REG_CMD, 32'h01);

    // 12. Mid-frame abort: partial word frame stores nothing
    wr_reg(REG_ARG0, 32'h60);
    wr_reg(REG_ARG1, 32'd2);
    wr_reg(REG_CMD,  32'h02);
    begin
      // send half a 48-bit DATA frame then raise cs_n
      @(negedge clk); cs_n = 1'b0;
      #10.3;
      for (int i = 47; i >= 24; i--) begin
        mosi = i[0];  // dummy bits
        #10.3; sclk = 1'b1; #10.3; sclk = 1'b0;
      end
      #10.3;
      cs_n = 1'b1; mosi = 1'b0;
      #120;
    end
    check(mb_busy == 1'b1, "abort leaves BUSY set");
    check(mem[32'h60] === 32'hx || mem[32'h60] == 32'h0,
          "aborted word frame stored nothing");
    // §4 abort recovery: NOP while BUSY discards the transfer so a fresh
    // WRITE can be issued
    wr_reg(REG_CMD, 32'h01);
    wr_reg(REG_ARG0, 32'h60);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h02);
    wr_reg(REG_DATA, 32'hBBBB_0001);
    repeat (4) @(negedge clk);
    check(mb_busy == 1'b0, "re-issued WRITE completes");
    check(mem[32'h60] == 32'hBBBB_0001, "re-issued WRITE stores word");

    // 13. ERR_DIR: DATA write during a READ transfer
    mem[32'h70] = 32'hFEED_BEEF;
    wr_reg(REG_ARG0, 32'h70);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h03);
    wr_reg(REG_DATA, 32'h0);           // write to DATA during READ
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h03, "ERR=0x03 DATA write during READ");
    rd_reg(REG_DATA, rval);
    check(rval === 32'hFEED_BEEF, "READ still serves prefetched word");
    wr_reg(REG_CMD, 32'h01);

    // 14. RUN / HALT core control
    wr_reg(REG_ARG0, 32'h40);          // entry word addr
    wr_reg(REG_CMD,  32'h04);          // RUN
    check(core_rst_n == 1'b1, "RUN releases core reset");
    check(entry_pc == 32'h0000_0100, $sformatf("entry_pc = ARG0<<2 (got %h)", entry_pc));
    rd_reg(REG_STATUS, rval);
    check(rval[1] == 1'b1 && rval[0] == 1'b0, "STATUS: CORES_RUN, not BUSY");
    // 14a. SDRAM commands rejected while CORES_RUN (HOST_IF.md §6)
    wr_reg(REG_ARG0, 32'h60);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h02);          // WRITE while running
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 WRITE while CORES_RUN");
    wr_reg(REG_CMD,  32'h01);          // ACK clears sticky ERR
    wr_reg(REG_CMD,  32'h03);          // READ while running
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 READ while CORES_RUN");
    wr_reg(REG_CMD,  32'h04);          // RUN while running
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 RUN while CORES_RUN");
    wr_reg(REG_CMD,  32'h05);          // HALT while running without DONE
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 HALT while CORES_RUN without DONE");
    check(core_rst_n == 1'b1, "rejected HALT leaves cores running");
    // 14b. STATUS.DONE mirrors the (synchronized) all-lanes-halted level
    @(negedge clk); dp_done_wr = 1'b1;
    @(negedge clk);
    rd_reg(REG_STATUS, rval);
    check(rval[3] == 1'b1, "STATUS.DONE set when all lanes halted");
    // 14b-2. SDRAM commands still rejected while CORES_RUN, DONE or not
    wr_reg(REG_ARG0, 32'h60);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h01);          // ACK clears sticky ERR
    wr_reg(REG_CMD,  32'h03);          // READ while DONE, CORES_RUN
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 READ while DONE but CORES_RUN");
    wr_reg(REG_ARG0, 32'h70);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h01);          // ACK clears sticky ERR
    wr_reg(REG_CMD,  32'h02);          // WRITE while DONE, CORES_RUN
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h06, "ERR=0x06 WRITE while DONE but CORES_RUN");
    wr_reg(REG_CMD,  32'h05);          // HALT
    check(core_rst_n == 1'b0, "HALT re-asserts core reset");
    rd_reg(REG_STATUS, rval);
    check(rval[1] == 1'b0, "STATUS: CORES_RUN clear after HALT");
    check(rval[3] == 1'b0, "STATUS.DONE clear right after HALT");
    // 14c. cores reset by HALT -> halted state deasserts -> DONE stays clear
    @(negedge clk); dp_done_wr = 1'b0;
    @(negedge clk);
    rd_reg(REG_STATUS, rval);
    check(rval[3] == 1'b0, "STATUS.DONE clear once lanes are un-halted");

    // ----------------------------------------------------------------
    // 15. Stalled-SDRAM FIFO tests (programmable-latency responder)
    // ----------------------------------------------------------------
    wr_reg(REG_CMD, 32'h06);  // ACK: clear sticky err from test 14
    // 15a. FIFO fill & drain: latency 20 clks, stream 8 words -> all land
    sd_lat = 20;
    wr_reg(REG_ARG0, 32'h80);
    wr_reg(REG_ARG1, 32'd8);
    wr_reg(REG_CMD,  32'h02);
    for (i = 0; i < 8; i++) wr_reg(REG_DATA, 32'hF00D_0000 + i);
    // drain: 8 words x (20-cycle latency + handshake) at 10ns/clk
    repeat (300) @(negedge clk);
    check(mb_busy == 1'b0, "15a: WRITE with latency 20 completed (FIFO drained)");
    check(mem[32'h80] == 32'hF00D_0000 && mem[32'h87] == 32'hF00D_0007,
          "15a: all 8 FIFO words written to exact addresses");

    // 15b. Simultaneous push + pop on the EXACT same clk cycle:
    // Queue 2 words behind a stalled in-flight SDRAM write, then release
    // sd_stall on the exact cycle bit 39's sclk_rise fires (so sd_valid clears
    // on the same edge frame_done_o goes high -> fifo_push && fifo_pop == 1!).
    sd_lat = 0;
    saw_push_pop = 1'b0;
    wr_reg(REG_ARG0, 32'h90);
    wr_reg(REG_ARG1, 32'd4);
    wr_reg(REG_CMD,  32'h02);
    sd_stall = 1'b1;
    wr_reg(REG_DATA, 32'hCAFE_0000);  // pops into sd_valid (stalled)
    wr_reg(REG_DATA, 32'hCAFE_0001);  // sits in FIFO (fifo_cnt=1)
    check(mb_busy == 1'b1, "15b: BUSY while SDRAM stalled with FIFO queued");
    begin : push_pop_race
      integer tx_before;
      tx_before = sd_tx_count;
      fork
        begin
          wr_reg(REG_DATA, 32'hCAFE_0002);
        end
        begin
          // Release stall right before the posedge where done_evt fires:
          // at that posedge sd_ready clears sd_valid<=0 AND frame_done_o<=1
          // simultaneously -> next posedge has fifo_push && fifo_pop!
          @(negedge clk);
          while (!u_spi.done_evt) @(negedge clk);
          sd_stall = 1'b0;
        end
      join
      wr_reg(REG_DATA, 32'hCAFE_0003);
      repeat (10) @(negedge clk);
      check(saw_push_pop == 1'b1, "15b: actually hit simultaneous fifo_push && fifo_pop");
      check(mb_busy == 1'b0, "15b: WRITE completed after push+pop race");
      check(sd_tx_count == tx_before + 3, "15b: no phantom extra SDRAM write");
      check(mem[32'h90] == 32'hCAFE_0000 && mem[32'h91] == 32'hCAFE_0001 &&
            mem[32'h92] == 32'hCAFE_0002 && mem[32'h93] == 32'hCAFE_0003,
            "15b: exact words at exact addresses after push+pop race");
    end

    // 15c. ERR_FIFO overflow: stall, stream 10 words (1 pops in-flight, 8
    // fill the FIFO, the 10th overflows)
    sd_stall = 1'b1;
    wr_reg(REG_ARG0, 32'hA0);
    wr_reg(REG_ARG1, 32'd10);
    wr_reg(REG_CMD,  32'h02);
    for (i = 0; i < 9; i++) wr_reg(REG_DATA, 32'hBEEF_0000 + i);
    wr_reg(REG_DATA, 32'hBEEF_0009);  // 10th word: FIFO full
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h05, $sformatf("15c: ERR=0x05 FIFO overflow (got %h)", rval[15:8]));
    wr_reg(REG_CMD,  32'h01);  // NOP abort discards the transfer + queue
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h02, "15c: NOP abort while busy -> ERR_CMD_BUSY");
    sd_stall = 1'b0;
    repeat (20) @(negedge clk);
    check(mb_busy == 1'b0, "15c: idle after abort");

    // 15d. NOP abort with non-empty FIFO, then a fresh WRITE (rp/wp desync
    // regression: stale FIFO entries must never be re-written)
    sd_stall = 1'b1;
    wr_reg(REG_ARG0, 32'hB0);
    wr_reg(REG_ARG1, 32'd3);
    wr_reg(REG_CMD,  32'h02);
    wr_reg(REG_DATA, 32'hDEAD_1001);
    wr_reg(REG_DATA, 32'hDEAD_1002);
    wr_reg(REG_DATA, 32'hDEAD_1003);
    check(mb_busy == 1'b1, "15d: BUSY with 3 words queued against stalled SDRAM");
    wr_reg(REG_CMD,  32'h01);  // NOP abort -> queue discarded, pointers reset
    sd_stall = 1'b0;
    repeat (20) @(negedge clk);
    check(mb_busy == 1'b0, "15d: idle after abort with queued words");
    wr_reg(REG_ARG0, 32'hC0);
    wr_reg(REG_ARG1, 32'd2);
    wr_reg(REG_CMD,  32'h02);
    wr_reg(REG_DATA, 32'hC0DE_0001);
    wr_reg(REG_DATA, 32'hC0DE_0002);
    repeat (4) @(negedge clk);
    check(mb_busy == 1'b0, "15d: fresh WRITE after abort completes");
    check(mem[32'hC0] == 32'hC0DE_0001 && mem[32'hC1] == 32'hC0DE_0002,
          "15d: fresh words at NEW addresses (no stale FIFO replay)");
    // The in-flight word 1 of the aborted transfer legitimately completes at
    // the old address (sd_valid stays up until the SDRAM handshake returns,
    // HOST_IF.md §4); queued words 2..3 must NOT be written.
    check(mem[32'hB1] === 32'hx || mem[32'hB1] == 32'h0,
          "15d: aborted queued word 2 not stored at old address");
    check(mem[32'hB2] === 32'hx || mem[32'hB2] == 32'h0,
          "15d: aborted queued word 3 not stored at old address");

    // 15e. S_R_PRIME premature DATA read -> ERR_DIR (latency > one SPI frame
    // so the prefetch is still in flight when the DATA frame's byte8 lands)
    sd_lat = 300;
    mem[32'hD0] = 32'h1234_5678;
    wr_reg(REG_ARG0, 32'hD0);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h03);
    rd_reg(REG_DATA, rval);  // read before prefetch lands
    check(rval === 32'h0, "15e: premature DATA read returns 0");
    rd_reg(REG_STATUS, rval);
    check(rval[15:8] == 8'h03, "15e: ERR=0x03 premature DATA read");
    sd_lat = 0;
    wr_reg(REG_CMD, 32'h01);

    // 15f. REG_NETCFG / REG_NETCTL sideband (verify 1-clk pulse, sel, wdata, rdata)
    net_we_cnt = 0;
    wr_reg(7'h20, 32'h1234_5678);
    check(net_we_cnt == 1 && last_net_sel == 1'b0 && last_net_wdata == 32'h1234_5678,
          "15f: NETCFG write pulse + sel=0 + wdata");
    wr_reg(7'h24, 32'h0000_0001);
    check(net_we_cnt == 2 && last_net_sel == 1'b1 && last_net_wdata == 32'h0000_0001,
          "15f: NETCTL write pulse + sel=1 + wdata");
    rd_reg(7'h20, rval);
    check(rval == 32'hA5A5_0001, "15f: NETCFG readback driven");
    rd_reg(7'h24, rval);
    check(rval == 32'hA5A5_0002, "15f: NETCTL readback driven");

    // 15g. miso_oe checked throughout all read/write/idle phases
    rd_reg(REG_ID, rval);
    check(mb_miso_oe == 1'b0 && !miso_oe_bad, "15g: miso_oe high only on read data phase");
    wr_reg(REG_ARG0, 32'hD0);
    wr_reg(REG_ARG1, 32'd1);
    wr_reg(REG_CMD,  32'h03);
    rd_reg(REG_DATA, rval);
    check(rval == 32'h1234_5678, "15g: prefetched word served after drain");
    wr_reg(REG_CMD, 32'h01);

    // 15h. overlong (56-clock > 48-bit) frame: frame_done_o MUST pulse ONCE
    fdone_cnt = 0;
    @(negedge clk); cs_n = 1'b0;
    mosi = 1'b0;
    #10.3;
    for (i = 55; i >= 0; i--) begin
      sclk = 1'b1; #10.3; sclk = 1'b0; #10.3;
    end
    cs_n = 1'b1; mosi = 1'b0;
    #120;
    check(fdone_cnt == 1, $sformatf("15h: 56-clk frame fires frame_done once (got %0d)", fdone_cnt));
    check(mb_busy == 1'b0, "15h: overlong 56-clock frame leaves mailbox idle");

    // 15i. Fast async SCLK phase sweep (0..18ns, ~48.5 MHz detuned) +
    //      back-to-back multi-word CMD_READ overlap with SDRAM latency +
    //      empty cs_n pulse / aborted read recovery
    for (int ph = 0; ph <= 18; ph = ph + 3) begin
      logic [47:0] pbits;
      logic [31:0] prd;
      pbits = {1'b1, REG_ID, 8'h00, 32'h0};
      prd   = 32'h0;
      @(negedge clk);
      #(ph);
      cs_n = 1'b0;
      mosi = pbits[47];
      #10.3;
      for (int b = 47; b >= 0; b--) begin
        sclk = 1'b1;
        if (b < 32) prd = {prd[30:0], miso};
        #10.3;
        sclk = 1'b0;
        mosi = (b > 0) ? pbits[b-1] : 1'b0;
        #10.3;
      end
      cs_n = 1'b1; mosi = 1'b0;
      #120;
      check(prd == ID_VAL, $sformatf("15i: phase=%0dns ID readback (got %h)", ph, prd));
    end

    // 15j. Back-to-back fast CMD_READ with sd_lat=25 (verifies byte8 prefetch overlap)
    sd_lat = 25;
    mem[32'hE0] = 32'h1111_AAAA;
    mem[32'hE1] = 32'h2222_BBBB;
    mem[32'hE2] = 32'h3333_CCCC;
    wr_reg(REG_ARG0, 32'hE0);
    wr_reg(REG_ARG1, 32'd3);
    wr_reg(REG_CMD,  32'h03);
    repeat (35) @(negedge clk);  // initial word-0 prefetch
    rd_reg(REG_DATA, w0);
    rd_reg(REG_DATA, w1);
    rd_reg(REG_DATA, w2);
    sd_lat = 0;
    rd_reg(REG_STATUS, rval);
    check(w0 == 32'h1111_AAAA && w1 == 32'h2222_BBBB && w2 == 32'h3333_CCCC &&
          rval[15:8] == 8'h00 && !mb_busy,
          $sformatf("15j: fast b2b CMD_READ overlap (%h %h %h err=%h)", w0, w1, w2, rval[15:8]));

    // 15k. Empty cs_n pulse + 1-bit abort (fr_end_d edge case) + aborted mid-read recovery
    @(negedge clk); cs_n = 1'b0; #120; cs_n = 1'b1; #120;
    // 1-bit aborted frame: single sclk pulse then immediate cs_n rise
    @(negedge clk); cs_n = 1'b0; mosi = 1'b1; #10.3;
    sclk = 1'b1; #10.3; sclk = 1'b0; #10.3;
    cs_n = 1'b1; mosi = 1'b0; #120;
    begin
      logic [47:0] abits;
      abits = {1'b1, REG_ID, 8'h00, 32'h0};
      @(negedge clk); cs_n = 1'b0; mosi = abits[47]; #10.3;
      for (int b = 47; b >= 28; b--) begin
        sclk = 1'b1; #10.3; sclk = 1'b0;
        mosi = abits[b-1]; #10.3;
      end
      cs_n = 1'b1; mosi = 1'b0; #120;
    end
    wr_reg(REG_ARG0, 32'h0000_0123);
    rd_reg(REG_ARG0, rval);
    check(rval == 32'h0000_0123 && !miso_oe_bad,
          "15k: clean write/read & no miso_oe leak after empty cs_n + 1-bit + mid-read abort");

    // 15l. Free-running sclk (sclk keeps toggling while cs_n is high between frames)
    begin
      logic [47:0] fbits;
      logic [31:0] frd;
      // Idle clocks with cs_n high
      for (int c = 0; c < 6; c++) begin
        sclk = 1'b1; #10.3; sclk = 1'b0; #10.3;
      end
      // Write REG_ARG0 = 32'h0000_4567 with free-running sclk
      fbits = {1'b0, REG_ARG0, 8'h00, 32'h0000_4567};
      cs_n = 1'b0; mosi = fbits[47]; #10.3;
      for (int b = 47; b >= 0; b--) begin
        sclk = 1'b1;
        if (mb_miso_oe) miso_oe_bad = 1'b1;
        #10.3;
        sclk = 1'b0;
        mosi = (b > 0) ? fbits[b-1] : 1'b0;
        #10.3;
      end
      cs_n = 1'b1; mosi = 1'b0;
      // 7 free-running sclk idle cycles with cs_n high (> 6 clk cycles)
      for (int c = 0; c < 7; c++) begin
        sclk = 1'b1; #10.3; sclk = 1'b0; #10.3;
      end
      // Read back REG_ARG0 with free-running sclk
      fbits = {1'b1, REG_ARG0, 8'h00, 32'h0};
      frd   = 32'h0;
      cs_n = 1'b0; mosi = fbits[47]; #10.3;
      for (int b = 47; b >= 0; b--) begin
        sclk = 1'b1;
        if (b < 32) begin
          frd = {frd[30:0], miso};
          if (!mb_miso_oe) miso_oe_bad = 1'b1;
        end else if (mb_miso_oe) begin
          miso_oe_bad = 1'b1;
        end
        #10.3;
        sclk = 1'b0;
        mosi = (b > 0) ? fbits[b-1] : 1'b0;
        #10.3;
      end
      cs_n = 1'b1; mosi = 1'b0;
      for (int c = 0; c < 7; c++) begin
        sclk = 1'b1; #10.3; sclk = 1'b0; #10.3;
      end
      check(frd == 32'h0000_4567 && !miso_oe_bad,
            $sformatf("15l: free-running sclk write/readback (got %h)", frd));
    end

    if (errors == 0) $display("mailbox_tb: ALL PASS");
    else begin
      $display("mailbox_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end

endmodule
