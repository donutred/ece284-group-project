// Created by prof. Mingu Kang @VVIP Lab in UCSD ECE department
// Please do not spread this code without permission
//
// Differential mode: a_signed selects how the 4-bit activation is read.
//   a_signed = 0 : unsigned 0..15   (X0 high / low nibbles)
//   a_signed = 1 : signed  -8..7    (differential frame dX = Xi - X0)
// Only the pad bit changes, so the multiplier is shared by both modes.
module mac (out, a, b, c, a_signed);

parameter bw = 4;
parameter psum_bw = 16;

output signed [psum_bw-1:0] out;
input signed  [bw-1:0] a;  // activation
input signed  [bw-1:0] b;  // weight
input signed  [psum_bw-1:0] c;
input         a_signed;


wire signed [2*bw:0] product;
wire signed [psum_bw-1:0] psum;
wire signed [bw:0]   a_pad;

assign a_pad = {a_signed & a[bw-1], a}; // zero-extend (unsigned) or sign-extend (signed)
assign product = a_pad * b;

assign psum = product + c;
assign out = psum;

endmodule
