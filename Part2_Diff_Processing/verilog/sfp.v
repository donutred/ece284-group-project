// Special function processor for differential-frame processing.
//
// One accumulator per output channel, widened from psum_bw (16) to acc_bw (20)
// because an 8-bit frame overflows 16 bits:
//   |Y0| <= 72 terms * 255 * 8 = 146,880   -> needs 19 signed bits
//   |Yi| <= |Y0| + 72 * 8 * 8  = 151,488   -> still 19 signed bits
//
// Each cycle with acc = 1 adds one operand:
//   ysel = 0, shift4 = 0 :  acc += psum            (low nibble pass, dX pass, baseline)
//   ysel = 0, shift4 = 1 :  acc += psum << 4       (high nibble pass: 16 * W*X0_high)
//   ysel = 1             :  acc += y_in            (stored Y0, for Yi = Y0 + W*dXi)
// clr zeroes the accumulators without resetting the rest of the core, so the
// weights in the PEs survive. raw = 1 bypasses the ReLU (the differential flow reconstructs
// the raw convolution output); raw = 0 keeps the baseline behaviour.
module sfp #(
    parameter col     = 8,
    parameter psum_bw = 16,
    parameter acc_bw  = 20
)(
    input  clk,
    input  reset,
    input  acc,
    input  clr,
    input  shift4,
    input  ysel,
    input  raw,
    input  [col*psum_bw-1:0] in,     // PMEM Q
    input  [col*acc_bw-1:0]  y_in,   // YMEM Q
    output [col*acc_bw-1:0]  out
);

    genvar i;
    generate
        for (i = 0; i < col; i = i + 1) begin : sfp_lane
            reg  signed [acc_bw-1:0]  psum_q;
            wire signed [psum_bw-1:0] in_lane = in[(i+1)*psum_bw-1 : i*psum_bw];
            wire signed [acc_bw-1:0]  y_lane  = y_in[(i+1)*acc_bw-1 : i*acc_bw];
            wire signed [acc_bw-1:0]  in_ext  = in_lane;            // sign-extend
            wire signed [acc_bw-1:0]  operand = ysel   ? y_lane :
                                                shift4 ? (in_ext <<< 4) :
                                                         in_ext;

            always @(posedge clk) begin
                if (reset | clr)
                    psum_q <= {acc_bw{1'b0}};
                else if (acc)
                    psum_q <= psum_q + operand;
            end

            assign out[(i+1)*acc_bw-1 : i*acc_bw] =
                (!raw && psum_q[acc_bw-1]) ? {acc_bw{1'b0}} : psum_q;
        end
    endgenerate

endmodule
