`default_nettype none
// LSU protocol test against fake multi-cycle SDRAM memory
`timescale 1ns / 1ps

module lsu_tb;
  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  // pipeline side
  logic        req_valid = 1'b0;
  logic        req_ready;
  logic        req_store = 1'b0;
  logic        req_scratchpad = 1'b0;
  logic [ 2:0] req_ldtype = 3'd0;
  logic [31:0] req_addr = 32'd0;
  logic [31:0] req_wdata = 32'd0;
  logic        resp_valid;
  logic        resp_load;
  logic [31:0] resp_data;
  logic        busy;

  // 1 KB scratchpad backend (ROWS = 256, SP_ADDR_W = 8)
  logic [ 7:0] sp_addr;
  logic        sp_we;
  logic [ 3:0] sp_wmask;
  logic [31:0] sp_wdata;
  logic [31:0] sp_rdata;

  scratchpad #(
      .ROWS      (256),
      .ADDR_WIDTH(8)
  ) u_sp (
      .clk            (clk),
      .clk_2x         (1'b0),
      .clk_div_en     (1'b1),
      .hold_clk_div_en(1'b1),
      .rst_n          (rst_n),
      .addr           (sp_addr),
      .we             (sp_we),
      .wmask          (sp_wmask),
      .wdata          (sp_wdata),
      .rdata          (sp_rdata),
      .addr1_i        (8'd0),
      .we1_i          (1'b0),
      .wmask1_i       (4'd0),
      .wdata1_i       (32'd0),
      .rdata1_o       ()
  );

  // fake sdram backend
  logic   [25:0] sd_addr;
  logic          sd_valid;
  logic          sd_is_net;
  logic   [31:0] sd_din;
  logic   [ 3:0] sd_wmask;
  logic   [31:0] sd_dout = 32'd0;
  logic          sd_ready = 1'b0;

  logic   [31:0] mem             [0:63];

  // emulate: request accepted, N cycles later ready+dout
  integer        i;
  always @(posedge clk) begin
    sd_ready <= 0;
    if (sd_valid && !sd_ready) begin
      // service on 4 edges later
      #(0);
      for (i = 0; i < 4; i = i + 1) @(posedge clk);
      if (sd_wmask == 4'b0) begin
        sd_dout  <= mem[sd_addr>>2];
        sd_ready <= 1;
      end else begin
        // apply byte writes
        if (sd_wmask[0]) mem[sd_addr>>2][7:0] = sd_din[7:0];
        if (sd_wmask[1]) mem[sd_addr>>2][15:8] = sd_din[15:8];
        if (sd_wmask[2]) mem[sd_addr>>2][23:16] = sd_din[23:16];
        if (sd_wmask[3]) mem[sd_addr>>2][31:24] = sd_din[31:24];
        sd_ready <= 1;
      end
    end
  end

  lsu #(
      .MEM_ADDR_W(26),
      .SP_ADDR_W (8)
  ) u (
      .clk           (clk),
      .rst_n         (rst_n),
      .req_valid     (req_valid),
      .req_ready     (req_ready),
      .req_store     (req_store),
      .req_scratchpad(req_scratchpad),
      .req_ldtype    (req_ldtype),
      .req_addr      (req_addr),
      .req_wdata     (req_wdata),
      .resp_valid    (resp_valid),
      .resp_load     (resp_load),
      .resp_data     (resp_data),
      .busy          (busy),
      .sdram_addr    (sd_addr),
      .sdram_valid   (sd_valid),
      .sdram_is_net  (sd_is_net),
      .sdram_din     (sd_din),
      .sdram_wmask   (sd_wmask),
      .sdram_dout    (sd_dout),
      .sdram_ready   (sd_ready),
      .sp_addr       (sp_addr),
      .sp_we         (sp_we),
      .sp_wmask      (sp_wmask),
      .sp_wdata      (sp_wdata),
      .sp_rdata      (sp_rdata)
  );

  integer errors = 0;
  task check(input logic [31:0] got, input logic [31:0] exp, input logic [8*40:1] name);
    begin
      if (got !== exp) begin
        $display("FAIL %0s: got %h exp %h", name, got, exp);
        errors = errors + 1;
      end else $display("PASS %0s: %h", name, got);
    end
  endtask

  task do_load(input logic [2:0] f3, input logic [31:0] addr, input logic [31:0] exp);
    begin
      @(posedge clk);
      req_valid  <= 1;
      req_store  <= 0;
      req_ldtype <= f3;
      req_addr   <= addr;
      req_wdata  <= 0;
      @(posedge clk);
      while (!req_ready) @(posedge clk);
      req_valid <= 1;
      @(negedge clk);
      while (!resp_valid) @(negedge clk);
      check(resp_data, exp, "load");
      req_valid <= 0;
      @(posedge clk);
    end
  endtask

  task do_store(input logic [2:0] f3, input logic [31:0] addr, input logic [31:0] data);
    begin
      @(posedge clk);
      req_valid  <= 1;
      req_store  <= 1;
      req_ldtype <= f3;
      req_addr   <= addr;
      req_wdata  <= data;
      @(posedge clk);
      while (!req_ready) @(posedge clk);
      req_valid <= 1;
      @(negedge clk);
      while (!resp_valid) @(negedge clk);
      if (resp_load !== 1'b0) begin
        $display("FAIL store resp_load");
        errors = errors + 1;
      end
      req_valid <= 0;
      @(posedge clk);
    end
  endtask

  task do_load_sp(input logic [2:0] f3, input logic [31:0] addr, input logic [31:0] exp);
    integer cyc;
    begin
      @(posedge clk);
      while (!req_ready) @(posedge clk);
      req_valid <= 1;
      req_store <= 0;
      req_scratchpad <= 1;
      req_ldtype <= f3;
      req_addr <= addr;
      req_wdata <= 0;
      cyc = 1;
      @(negedge clk);
      while (!resp_valid) begin
        cyc = cyc + 1;
        @(negedge clk);
      end
      if (cyc !== 3) begin
        $display("FAIL load_s latency: got %0d exp 3 (TDM input pipeline adds 1 cycle)", cyc);
        errors = errors + 1;
      end
      check(resp_data, exp, "load_s");
      @(posedge clk);
      req_valid <= 0;
      req_scratchpad <= 0;
    end
  endtask

  task do_store_sp(input logic [2:0] f3, input logic [31:0] addr, input logic [31:0] data);
    integer cyc;
    begin
      @(posedge clk);
      while (!req_ready) @(posedge clk);
      req_valid <= 1;
      req_store <= 1;
      req_scratchpad <= 1;
      req_ldtype <= f3;
      req_addr <= addr;
      req_wdata <= data;
      cyc = 1;
      @(negedge clk);
      while (!resp_valid) begin
        cyc = cyc + 1;
        @(negedge clk);
      end
      if (cyc !== 1) begin
        $display("FAIL store_s latency: got %0d exp 1", cyc);
        errors = errors + 1;
      end
      if (resp_load !== 1'b0) begin
        $display("FAIL store_s resp_load");
        errors = errors + 1;
      end
      @(posedge clk);
      req_valid <= 0;
      req_scratchpad <= 0;
    end
  endtask

  initial begin
    $dumpfile("tb/lsu_tb.vcd");
    $dumpvars(0, lsu_tb);
    rst_n = 1'b0;
    for (i = 0; i < 64; i = i + 1) mem[i] = 32'h0;
    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    $display("--- LW known word ---");
    mem[8] = 32'hDEAD_BEEF;
    do_load(3'h2, 32'd32, 32'hDEAD_BEEF);

    $display("--- LBU byte0 of that word (zero-extend) ---");
    do_load(3'h4, 32'd32, 32'h0000_00EF);

    $display("--- LB byte1 (sign-extend: 0xBE negative) ---");
    do_load(3'h0, 32'd33, 32'hFFFF_FFBE);

    $display("--- LHU half (zero) ---");
    do_load(3'h5, 32'd32, 32'h0000_BEEF);

    $display("--- LH half (sign: 0xBEEF negative) ---");
    do_load(3'h1, 32'd32, 32'hFFFF_BEEF);

    $display("--- SW word ---");
    do_store(3'h2, 32'd64, 32'h1234_5678);
    do_load(3'h2, 32'd64, 32'h1234_5678);

    $display("--- SB byte2 of word0 ---");
    do_store(3'h0, 32'd2, 32'hAA);
    do_load(3'h4, 32'd0, 32'h0000_0000);
    do_load(3'h4, 32'd2, 32'h0000_00AA);
    do_load(3'h2, 32'd0, 32'h00AA_0000);

    $display("--- SH upper half of word2 ---");
    do_store(3'h1, 32'd10, 32'hCAFEBABE);
    do_load(3'h2, 32'd8, 32'hBABE_0000);

    $display("--- Scratchpad SWS / LWS / LBS / LBUS / LHS / LHUS ---");
    do_store_sp(3'h2, 32'd16, 32'hDEAD_BEEF);
    do_load_sp(3'h2, 32'd16, 32'hDEAD_BEEF);
    do_load_sp(3'h4, 32'd16, 32'h0000_00EF);
    do_load_sp(3'h0, 32'd17, 32'hFFFF_FFBE);
    do_load_sp(3'h5, 32'd16, 32'h0000_BEEF);
    do_load_sp(3'h1, 32'd16, 32'hFFFF_BEEF);

    $display("--- Scratchpad SBS / SHS sub-word writes ---");
    do_store_sp(3'h2, 32'd20, 32'h0000_0000);
    do_store_sp(3'h0, 32'd22, 32'hAA);
    do_load_sp(3'h4, 32'd20, 32'h0000_0000);
    do_load_sp(3'h4, 32'd22, 32'h0000_00AA);
    do_load_sp(3'h2, 32'd20, 32'h00AA_0000);
    do_store_sp(3'h1, 32'd22, 32'hCAFE_BABE);
    do_load_sp(3'h2, 32'd20, 32'hBABE_0000);

    $display("--- NET MMIO window flag (sdram_is_net) ---");
    mem[8] = 32'hCAFE_1234;
    do_load(3'h2, 32'hF000_0020, 32'hCAFE_1234);
    if (sd_is_net !== 1'b1) begin
      $display("FAIL sdram_is_net expected 1 for 0xF000_0020");
      errors = errors + 1;
    end
    do_load(3'h2, 32'd32, 32'hCAFE_1234);
    if (sd_is_net !== 1'b0) begin
      $display("FAIL sdram_is_net expected 0 for 0x0000_0020");
      errors = errors + 1;
    end

    if (errors == 0) $display("ALL PASS");
    else $display("FAILURES: %0d", errors);
    $finish;
  end

endmodule
`default_nettype wire
