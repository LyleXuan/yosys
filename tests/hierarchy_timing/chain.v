// Hierarchical chain. Each stage is one inverter. With the hierarchy kept,
// a per-module delay target cannot see that s3 is three stages downstream
// of the primary input.
module stage(input [7:0] a, output [7:0] y);
	assign y = ~a;
endmodule

module top(input clk, input [7:0] a, output reg [7:0] y);
	wire [7:0] s0, s1, s2, s3;
	stage u0(.a(a), .y(s0));
	stage u1(.a(s0), .y(s1));
	stage u2(.a(s1), .y(s2));
	stage u3(.a(s2), .y(s3));
	always @(posedge clk)
		y <= s3;
endmodule
