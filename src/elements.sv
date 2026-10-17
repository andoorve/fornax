module register #(
    parameter WIDTH = 32
) (
    input wire clk,
    input wire [WIDTH-1 : 0] d_in,
    input wire en,

    output wire [WIDTH-1:0] d_out
);

  reg [WIDTH-1 : 0] store;

  assign d_out = store;

  always_ff @(posedge clk) begin
    if (en) begin
      store <= d_in;
    end
  end

endmodule

module demux #(
    parameter WIDTH = 32,
    parameter NUM_OUTPUTS = 32
) (
    input wire [WIDTH-1 : 0] d_in,
    input wire [$clog2(NUM_OUTPUTS)-1:0] sel,

    output wire [WIDTH-1 : 0] d_out[NUM_OUTPUTS-1 : 0]
);

  generate
    for (genvar i = 0; i < NUM_OUTPUTS; i = i + 1) begin : demux5_loop
      assign d_out[i] = (sel == i) ? d_in : '0;
    end
  endgenerate

endmodule

module mux #(
    parameter WIDTH = 32,
    parameter NUM_INPUTS = 32
) (
    input wire [WIDTH-1 : 0] d_in[NUM_INPUTS-1 : 0],
    input wire [$clog2(NUM_INPUTS)-1:0] sel,

    output wire [WIDTH-1 : 0] d_out
);
  assign d_out = d_in[sel];

endmodule
