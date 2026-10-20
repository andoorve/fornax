`default_nettype none `timescale 1ns / 1ps

module icache_tb;
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic        flush = 1'b0;
  logic [31:0] cpu_addr_i = 32'd0;
  logic        cpu_valid_i = 1'b0;
  logic [31:0] cpu_dout_o;
  logic        cpu_ready_o;

  logic [31:0] ram_addr_o;
  logic [31:0] ram_rdata_i = 32'd0;
  logic        ram_valid_o;
  logic        ram_ready_i = 1'b0;

  icache #(
      .NUM_SETS  (256),
      .LINE_BYTES(4),
      .ADDR_WIDTH(32)
  ) u_dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .flush      (flush),
      .cpu_addr_i (cpu_addr_i),
      .cpu_valid_i(cpu_valid_i),
      .cpu_dout_o (cpu_dout_o),
      .cpu_ready_o(cpu_ready_o),
      .ram_addr_o (ram_addr_o),
      .ram_rdata_i(ram_rdata_i),
      .ram_valid_o(ram_valid_o),
      .ram_ready_i(ram_ready_i)
  );

  // Backing RAM model: 2-cycle latency on ram_valid_o, returns 0xC0DE_0000 ^ ram_addr_o
  integer ram_req_cnt = 0;
  logic [1:0] ram_wait = 2'd0;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ram_ready_i <= 1'b0;
      ram_rdata_i <= 32'd0;
      ram_wait    <= 2'd0;
    end else begin
      ram_ready_i <= 1'b0;
      if (ram_valid_o && !ram_ready_i) begin
        if (ram_wait == 2'd2) begin
          ram_ready_i <= 1'b1;
          ram_rdata_i <= 32'hC0DE_0000 ^ ram_addr_o;
          ram_req_cnt <= ram_req_cnt + 1;
          ram_wait    <= 2'd0;
        end else begin
          ram_wait <= ram_wait + 2'd1;
        end
      end else begin
        ram_wait <= 2'd0;
      end
    end
  end

  integer errors = 0;

  // Perform a single-word fetch from I$ (from IDLE -> STREAM/REFILL -> IDLE)
  task icache_fetch(input logic [31:0] addr, input logic [31:0] exp_data,
                    input logic [8*24:1] name);
    begin
      @(negedge clk);
      cpu_addr_i  = addr;
      cpu_valid_i = 1'b1;
      // Wait for address launch handshake (cpu_ready_o in IDLE/STREAM)
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      @(posedge clk);  // latch cache_re
      @(negedge clk);
      cpu_valid_i = 1'b0;  // return to IDLE after word arrives
      // Wait for data ready in S_STREAM (hit) or S_REFILL (miss)
      while (!cpu_ready_o) begin
        @(posedge clk);
        @(negedge clk);
      end
      if (cpu_dout_o !== exp_data) begin
        $display("FAIL %0s: addr=%h got=%h exp=%h", name, addr, cpu_dout_o, exp_data);
        errors = errors + 1;
      end
      @(posedge clk);
    end
  endtask

  integer prev_cnt;

  initial begin
    $dumpfile("tb/icache_tb.vcd");
    $dumpvars(0, icache_tb);
    $display("--- Running icache_tb ---");
    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // 1. Cold miss on 0x0000_0010
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "cold_miss_0x10");
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL cold miss did not request RAM");
      errors = errors + 1;
    end

    // 2. Warm hit on 0x0000_0010 (must not access RAM)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0010, 32'hC0DE_0010, "warm_hit_0x10");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm hit accessed RAM");
      errors = errors + 1;
    end

    // 3. Conflict miss (same set index, different tag: +1024 bytes = +0x400)
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "conflict_miss_0x410");
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL conflict miss did not request RAM");
      errors = errors + 1;
    end
    // Warm hit on new tag
    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "warm_hit_0x410");
    if (ram_req_cnt !== prev_cnt) begin
      $display("FAIL warm hit 0x410 accessed RAM");
      errors = errors + 1;
    end

    // 4. Flush invalidates cache -> next access to 0x410 must miss
    @(negedge clk);
    flush = 1'b1;
    @(posedge clk);
    @(negedge clk);
    flush = 1'b0;

    prev_cnt = ram_req_cnt;
    icache_fetch(32'h0000_0410, 32'hC0DE_0410, "post_flush_miss_0x410");
    if (ram_req_cnt !== prev_cnt + 1) begin
      $display("FAIL post-flush access did not miss");
      errors = errors + 1;
    end

    if (errors == 0) $display("icache_tb: ALL PASS");
    else begin
      $display("icache_tb: FAILURES = %0d", errors);
      $fatal(1);
    end
    $finish;
  end
endmodule
`default_nettype wire
