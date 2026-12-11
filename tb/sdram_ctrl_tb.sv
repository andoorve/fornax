// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

`default_nettype none `timescale 1ns / 1ps

module sdram_ctrl_tb;

  // 50 MHz controller clock -> 20.0 ns period (half period = 10.0 ns)
  localparam integer CLK_FREQ_MHZ = 50;
  localparam realtime HALF_CLK_NS = 1000.0 / (2.0 * CLK_FREQ_MHZ);

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #(HALF_CLK_NS) clk = ~clk;

  // Controller host bus
  logic [27:0] addr = 28'd0;
  logic [31:0] din = 32'd0;
  logic [ 3:0] wmask = 4'd0;
  logic        valid = 1'b0;
  logic        burst4 = 1'b0;
  logic [31:0] dout;
  logic        ready;
  logic        init_done;

  // Runtime config bus
  logic        cfg_wr = 1'b0;
  logic        cfg_rd = 1'b0;
  logic [ 5:0] cfg_addr = 6'd0;
  logic [31:0] cfg_wdata = 32'd0;
  logic [31:0] cfg_rdata;
  logic        cfg_done;

  // SDRAM physical pins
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

  // External 3-to-8 active-low chip-select decoder (e.g. 74HC138)
  wire  [ 7:0] sdram_chip_csn = sdram_csn ? 8'hFF : ~(8'b0000_0001 << sdram_cs_id);

  // Bidirectional DQ bus between controller IO pad signals and W9825G6KH
  wire  [15:0] sdram_dq = sdram_dq_oe ? sdram_dq_out : 16'hzzzz;
  assign sdram_dq_in = sdram_dq;

  // DUT: SDRAM Controller
  sdram_ctrl #(
      .SDRAM_CLK_FREQ     (CLK_FREQ_MHZ),
      .SDRAM_MIN_CLK_FREQ (20),
      .TRP_NS             (15),
      .TRCD_NS            (15),
      .TCH_NS             (2),
      .CAS                (3'd2),
      .TRFC_NS            (66),
      .TREFI_NS           (7800),
      .KEEP_OPEN_DFLT     (1),
      .READ_NEGEDGE_DFLT  (1),
      .READ_EXTRA_CYC_DFLT(0)
  ) u_dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .addr        (addr),
      .din         (din),
      .wmask       (wmask),
      .valid       (valid),
      .burst4      (burst4),
      .dout        (dout),
      .ready       (ready),
      .init_done   (init_done),
      .cfg_wr      (cfg_wr),
      .cfg_rd      (cfg_rd),
      .cfg_addr    (cfg_addr),
      .cfg_wdata   (cfg_wdata),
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

  // 8x Winbond W9825G6KH-5 (8 x 32MB = 256MB) Vendor Models
  generate
    for (genvar c = 0; c < 8; c = c + 1) begin : gen_sdram
      W9825G6KH u_sdram (
          .Dq   (sdram_dq),
          .Addr (sdram_addr),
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

  integer errors = 0;

  task check(input logic [31:0] got, input logic [31:0] exp, input logic [8*48:1] name);
    begin
      if (got !== exp) begin
        $display("FAIL [%0s] @ %0t: got 0x%08h, exp 0x%08h", name, $time, got, exp);
        errors = errors + 1;
      end else begin
        $display("PASS [%0s] @ %0t: 0x%08h", name, $time, got);
      end
    end
  endtask

  task sdram_write(input logic [27:0] a, input logic [31:0] d, input logic [3:0] wm);
    begin
      @(posedge clk);
      addr  <= a;
      din   <= d;
      wmask <= wm;
      valid <= 1'b1;
      @(posedge clk);
      while (!ready) @(posedge clk);
      valid <= 1'b0;
      wmask <= 4'b0000;
    end
  endtask

  task sdram_read_check(input logic [27:0] a, input logic [31:0] exp, input logic [8*48:1] name);
    logic [31:0] captured;
    begin
      @(posedge clk);
      addr   <= a;
      wmask  <= 4'b0000;
      burst4 <= 1'b0;
      valid  <= 1'b1;
      @(posedge clk);
      while (!ready) @(posedge clk);
      captured = dout;
      valid <= 1'b0;
      check(captured, exp, name);
    end
  endtask

  task sdram_burst4_read_check(input logic [27:0] a, input logic [31:0] exp0,
                               input logic [31:0] exp1, input logic [31:0] exp2,
                               input logic [31:0] exp3, input logic [8*48:1] name);
    logic [31:0] cap[0:3];
    integer gap1, gap2, gap3;
    begin
      @(posedge clk);
      addr   <= a;
      wmask  <= 4'b0000;
      burst4 <= 1'b1;
      valid  <= 1'b1;
      @(posedge clk);
      while (!ready) @(posedge clk);
      cap[0] = dout;
      valid <= 1'b0;  // deassert valid after beat 0 just like chip_core req_done_2x

      gap1 = 0;
      do begin
        @(posedge clk);
        gap1 = gap1 + 1;
      end while (!ready);
      cap[1] = dout;

      gap2   = 0;
      do begin
        @(posedge clk);
        gap2 = gap2 + 1;
      end while (!ready);
      cap[2] = dout;

      gap3   = 0;
      do begin
        @(posedge clk);
        gap3 = gap3 + 1;
      end while (!ready);
      cap[3] = dout;
      burst4 <= 1'b0;

      check(cap[0], exp0, {name, " [w0]"});
      check(cap[1], exp1, {name, " [w1]"});
      check(cap[2], exp2, {name, " [w2]"});
      check(cap[3], exp3, {name, " [w3]"});
      if (gap1 !== 2 || gap2 !== 2 || gap3 !== 2) begin
        $display("FAIL [%0s] burst4 inter-beat spacing: gaps=%0d,%0d,%0d (exp 2,2,2)", name, gap1,
                 gap2, gap3);
        errors = errors + 1;
      end
    end
  endtask

  task cfg_write(input logic [5:0] a, input logic [31:0] d);
    begin
      @(posedge clk);
      cfg_addr  <= a;
      cfg_wdata <= d;
      cfg_wr    <= 1'b1;
      @(posedge clk);
      cfg_wr <= 1'b0;
      while (!cfg_done) @(posedge clk);
    end
  endtask

  task cfg_read_check(input logic [5:0] a, input logic [31:0] exp, input logic [8*48:1] name);
    begin
      @(posedge clk);
      cfg_addr <= a;
      cfg_rd   <= 1'b1;
      @(posedge clk);
      cfg_rd <= 1'b0;
      while (!cfg_done) @(posedge clk);
      check(cfg_rdata, exp, name);
    end
  endtask

  // Address helper matching sdram_ctrl mapping:
  // chip = addr[27:25], bank = addr[22:21], row = {addr[24:23], addr[20:10]}, col_word = addr[9:2]
  function automatic [27:0] make_addr(input logic [1:0] bank, input logic [12:0] row,
                                      input logic [7:0] col_word);
    begin
      make_addr = {3'd0, row[12:11], bank, row[10:0], col_word, 2'b00};
    end
  endfunction

  function automatic [27:0] make_chip_addr(input logic [2:0] chip, input logic [1:0] bank,
                                           input logic [12:0] row, input logic [7:0] col_word);
    begin
      make_chip_addr = {chip, row[12:11], bank, row[10:0], col_word, 2'b00};
    end
  endfunction

  initial begin
    $dumpfile("tb/sdram_ctrl_tb.vcd");
    $dumpvars(0, sdram_ctrl_tb);

    rst_n = 1'b0;
    repeat (5) @(posedge clk);
    rst_n = 1'b1;

    $display("--- Waiting for SDRAM 200us power-up & init sequence ---");
    while (!init_done) @(posedge clk);
    $display("--- init_done asserted @ %0t ---", $time);

    // 1. Verify all config register default readbacks
    $display("--- 1. Config register readback ---");
    cfg_read_check(6'h00, 32'd2, "cfg tRP == 2");
    cfg_read_check(6'h01, 32'd2, "cfg tRCD == 2");
    cfg_read_check(6'h02, 32'd2, "cfg tMRD == 2");
    cfg_read_check(6'h03, 32'd4, "cfg tRFC == 4");
    cfg_read_check(6'h04, 32'd2, "cfg tWR == 2");
    cfg_read_check(6'h05, 32'd4, "cfg tDAL == 4");
    cfg_read_check(6'h06, 32'd156, "cfg tREFI == 156"); // 7800ns @ 20MHz min clock
    cfg_read_check(6'h07, 32'd2, "cfg CAS latency == 2");
    cfg_read_check(6'h08, 32'd1, "cfg keep_open == 1");
    cfg_read_check(6'h09, 32'd1, "cfg read_negedge == 1");
    cfg_read_check(6'h0A, 32'd0, "cfg read_extra_cyc == 0");
    cfg_read_check(6'h0B, 32'd8, "cfg ref_credits_max == 8");
    cfg_read_check(6'h0C, 32'd4, "cfg ref_force_thresh == 4");
    cfg_read_check(6'h0D, 32'd1, "cfg ref_soft_thresh == 1");
    cfg_read_check(6'h11, 32'd1, "cfg init_done == 1");

    // 2. Basic 32-bit Write & Read (Bank 0, Row 0, Col 0)
    $display("--- 2. Single word write/read ---");
    sdram_write(make_addr(2'd0, 13'h000, 8'h00), 32'hDEAD_BEEF, 4'b1111);
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h00), 32'hDEAD_BEEF, "B0 R0 C0 word");

    // 3. Open-page same-row hits (different columns in Bank 0, Row 0)
    $display("--- 3. Same-row page hits ---");
    sdram_write(make_addr(2'd0, 13'h000, 8'h01), 32'hCAFE_BABE, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h000, 8'h7F), 32'h1234_5678, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h000, 8'hFF), 32'hA5A5_5A5A, 4'b1111);
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h01), 32'hCAFE_BABE, "B0 R0 C1 hit");
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h7F), 32'h1234_5678, "B0 R0 C7F hit");
    sdram_read_check(make_addr(2'd0, 13'h000, 8'hFF), 32'hA5A5_5A5A, "B0 R0 CFF hit");

    // 4. Byte and Halfword write masks (DQM verification)
    $display("--- 4. Byte and halfword write masks ---");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'h0000_0000, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'h0000_0011, 4'b0001);  // byte 0
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'h0000_0011, "wmask 0001");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'h0000_2200, 4'b0010);  // byte 1
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'h0000_2211, "wmask 0010");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'h0033_0000, 4'b0100);  // byte 2
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'h0033_2211, "wmask 0100");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'h4400_0000, 4'b1000);  // byte 3
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'h4433_2211, "wmask 1000");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'hAAAA_BBBB, 4'b0011);  // lower half
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'h4433_BBBB, "wmask 0011");
    sdram_write(make_addr(2'd0, 13'h000, 8'h02), 32'hCCCC_DDDD, 4'b1100);  // upper half
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h02), 32'hCCCC_BBBB, "wmask 1100");

    // 5. Multi-bank concurrent open rows (Banks 0, 1, 2, 3)
    $display("--- 5. Multi-bank interleaving ---");
    sdram_write(make_addr(2'd0, 13'h010, 8'h04), 32'hB000_0010, 4'b1111);
    sdram_write(make_addr(2'd1, 13'h020, 8'h04), 32'hB100_0020, 4'b1111);
    sdram_write(make_addr(2'd2, 13'h030, 8'h04), 32'hB200_0030, 4'b1111);
    sdram_write(make_addr(2'd3, 13'h040, 8'h04), 32'hB300_0040, 4'b1111);

    sdram_read_check(make_addr(2'd0, 13'h010, 8'h04), 32'hB000_0010, "Bank 0 open row");
    sdram_read_check(make_addr(2'd1, 13'h020, 8'h04), 32'hB100_0020, "Bank 1 open row");
    sdram_read_check(make_addr(2'd2, 13'h030, 8'h04), 32'hB200_0030, "Bank 2 open row");
    sdram_read_check(make_addr(2'd3, 13'h040, 8'h04), 32'hB300_0040, "Bank 3 open row");

    // 6. Row conflict in same bank (Bank 0: Row 0x010 -> Row 0x1ABC -> Row 0x000)
    $display("--- 6. Row conflicts (PRE_BANK + ACTIVATE) ---");
    sdram_write(make_addr(2'd0, 13'h1ABC, 8'h10), 32'hF00D_C0DE, 4'b1111);
    sdram_read_check(make_addr(2'd0, 13'h010, 8'h04), 32'hB000_0010, "Bank 0 switch to R010");
    sdram_read_check(make_addr(2'd0, 13'h1ABC, 8'h10), 32'hF00D_C0DE, "Bank 0 switch to R1ABC");
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h00), 32'hDEAD_BEEF, "Bank 0 switch to R000");

    // 7. Runtime MRS pulse while banks are open + Closed-page policy (KEEP_OPEN = 0)
    $display("--- 7. Runtime MRS pulse & Closed-page policy (KEEP_OPEN = 0) ---");
    cfg_write(6'h10, 32'h1);  // ctl_mrs_pulse -> PRE_ALL + INIT_MRS
    repeat (12) @(posedge clk);
    cfg_write(6'h08, 32'd0);
    cfg_read_check(6'h08, 32'd0, "cfg keep_open == 0");
    sdram_write(make_addr(2'd1, 13'h055, 8'h08), 32'h5555_AAAA, 4'b1111);
    sdram_read_check(make_addr(2'd1, 13'h055, 8'h08), 32'h5555_AAAA, "Closed-page write/read");

    // 8. Restore open-page policy and test forced refresh under continuous traffic
    $display("--- 8. Forced refresh under continuous traffic ---");
    cfg_write(6'h08, 32'd1);
    cfg_write(6'h06, 32'd10);  // accelerate tREFI to 10 cycles so ref_credit hits force_thresh
    sdram_write(make_addr(2'd2, 13'h077, 8'h01), 32'h1111_2222, 4'b1111);
    sdram_write(make_addr(2'd2, 13'h077, 8'h02), 32'h3333_4444, 4'b1111);
    sdram_write(make_addr(2'd2, 13'h077, 8'h03), 32'h5555_6666, 4'b1111);
    sdram_write(make_addr(2'd2, 13'h077, 8'h04), 32'h7777_8888, 4'b1111);
    sdram_read_check(make_addr(2'd2, 13'h077, 8'h01), 32'h1111_2222, "Post force-refresh R1");
    sdram_read_check(make_addr(2'd2, 13'h077, 8'h04), 32'h7777_8888, "Post force-refresh R4");
    cfg_write(6'h06, 32'd500);

    // 9. Multi-chip (Chips 0..7) concurrent open-row interleaving & isolation
    $display("--- 9. Multi-chip (8 chips) write/read & open-row interleaving ---");
    for (int ch = 0; ch < 8; ch = ch + 1) begin
      sdram_write(make_chip_addr(ch[2:0], 2'd1, 13'h0A0 + ch[12:0], 8'h10),
                  32'hC000_0000 | (ch << 16) | 32'h0ACE, 4'b1111);
      // Also write same bank/row/col on each chip with different data to verify CS isolation
      sdram_write(make_chip_addr(ch[2:0], 2'd3, 13'h123, 8'h20),
                  32'hD000_0000 | (ch << 24) | (ch << 8) | ch, 4'b1111);
    end
    for (int ch = 0; ch < 8; ch = ch + 1) begin
      sdram_read_check(make_chip_addr(ch[2:0], 2'd1, 13'h0A0 + ch[12:0], 8'h10),
                       32'hC000_0000 | (ch << 16) | 32'h0ACE, "Multi-chip open row hit");
      sdram_read_check(make_chip_addr(ch[2:0], 2'd3, 13'h123, 8'h20),
                       32'hD000_0000 | (ch << 24) | (ch << 8) | ch, "Multi-chip CS isolation");
    end

    // 9b. 4-word (8-halfword) pipelined burst4 instruction read (both KEEP_OPEN=1 and KEEP_OPEN=0)
    $display("--- 9b. 4-word burst4 read (1 word per 2 sdram_clk cycles) ---");
    sdram_write(make_addr(2'd0, 13'h033, 8'h10), 32'h1010_0000, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h033, 8'h11), 32'h1010_0004, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h033, 8'h12), 32'h1010_0008, 4'b1111);
    sdram_write(make_addr(2'd0, 13'h033, 8'h13), 32'h1010_000C, 4'b1111);
    // Open-page burst4 hit
    sdram_burst4_read_check(make_addr(2'd0, 13'h033, 8'h10), 32'h1010_0000, 32'h1010_0004,
                            32'h1010_0008, 32'h1010_000C, "burst4 open-page hit");
    // Row-conflict burst4 read (switch from Row 0x000 to Row 0x033)
    sdram_read_check(make_addr(2'd0, 13'h000, 8'h00), 32'hDEAD_BEEF, "switch Bank 0 to R000");
    sdram_burst4_read_check(make_addr(2'd0, 13'h033, 8'h12), 32'h1010_0000, 32'h1010_0004,
                            32'h1010_0008, 32'h1010_000C, "burst4 row-conflict");
    // Closed-page (KEEP_OPEN = 0) burst4 read
    cfg_write(6'h10, 32'h1);
    repeat (12) @(posedge clk);
    cfg_write(6'h08, 32'd0);
    sdram_burst4_read_check(make_addr(2'd0, 13'h033, 8'h10), 32'h1010_0000, 32'h1010_0004,
                            32'h1010_0008, 32'h1010_000C, "burst4 closed-page");
    cfg_write(6'h08, 32'd1);

`ifdef SDRAM_HAS_TIMING_ERRORS
    // 10. Check W9825G6KH internal AC timing / protocol violation counter across all 8 chips
    $display("--- 10. W9825G6KH AC Timing & Protocol Violation Check (8 chips) ---");
    check(
        gen_sdram[0].u_sdram.timing_errors + gen_sdram[1].u_sdram.timing_errors +
          gen_sdram[2].u_sdram.timing_errors + gen_sdram[3].u_sdram.timing_errors +
          gen_sdram[4].u_sdram.timing_errors + gen_sdram[5].u_sdram.timing_errors +
          gen_sdram[6].u_sdram.timing_errors + gen_sdram[7].u_sdram.timing_errors,
        32'd0, "All 8 W9825G6KH timing/protocol errors == 0");
`endif

    if (errors == 0) begin
      $display("====================================================");
      $display("sdram_ctrl_tb: ALL PASS");
      $display("ALL SDRAM_CTRL + 8x W9825G6KH-5 TESTS PASSED!");
      $display("====================================================");
    end else begin
      $display("====================================================");
      $display("sdram_ctrl_tb: FAILURES = %0d", errors);
      $display("TESTS FAILED: %0d error(s)", errors);
      $display("====================================================");
      $fatal(1);
    end
    $finish;
  end

endmodule
`default_nettype wire
