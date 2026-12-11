// Differential-frame corelet: baseline weight-stationary corelet extended for differential
// video-frame processing. Bits [33:0] of the instruction are unchanged.
//
//   inst[34] act_signed  PE activation is signed (dX passes) / unsigned (X0 nibbles)
//   inst[35] sfu_clr     zero the SFU accumulators (no core reset, weights stay)
//   inst[36] sfu_shift4  SFU adds psum << 4 (high-nibble pass)
//   inst[37] sfu_ysel    SFU adds the stored Y0 word instead of a psum
//   inst[38] sfu_raw     bypass ReLU on the SFU output
module corelet #(
    parameter row     = 8,
    parameter col     = 8,
    parameter bw      = 4,
    parameter psum_bw = 16,
    parameter acc_bw  = 20
)(
    input  clk,
    input  reset,
    input  [38:0] inst,
    input  [row*bw-1:0] data_in,             // From XMEM -> L0
    input  [col*psum_bw-1:0] data_in_acc,    // From PMEM -> SFU
    input  [col*acc_bw-1:0]  data_in_y,      // From YMEM (stored Y0) -> SFU
    output [col*psum_bw-1:0] data_out,       // From OFIFO -> PMEM
    output ofifo_valid,                      // From OFIFO -> core_tb
    output [col*acc_bw-1:0]  sfp_data_out    // From SFU -> YMEM / core_tb
);

    // Instruction Bits
    wire sfu_raw    = inst[38];
    wire sfu_ysel   = inst[37];
    wire sfu_shift4 = inst[36];
    wire sfu_clr    = inst[35];
    wire act_signed = inst[34];
    wire acc_en     = inst[33];
    wire ofifo_rd   = inst[6];
    wire l0_rd      = inst[3];
    wire l0_wr      = inst[2];
    wire execute    = inst[1];
    wire load       = inst[0];
    wire [1:0] inst_w = {execute, load};

    //tie up wires
    wire [row*bw-1:0]      l0_out;
    wire                   l0_ready;
    wire                   l0_full;

    wire [col*psum_bw-1:0] mac_out;
    wire [col-1:0]         mac_valid;

    wire                   ofifo_ready;
    wire                   ofifo_full;

    //L0 Input/Weight FIFO
    l0 #(
        .row(row),
        .bw(bw)
    ) l0_instance (
        .clk     (clk),
        .reset   (reset),
        .wr      (l0_wr),
        .rd      (l0_rd),
        .in      (data_in),
        .out     (l0_out),
        .o_ready (l0_ready),
        .o_full  (l0_full)
    );

    // MAC Array (WS)
    mac_array #(
        .bw      (bw),
        .psum_bw (psum_bw),
        .col     (col),
        .row     (row)
    ) mac_array_instance (
        .clk        (clk),
        .reset      (reset),
        .act_signed (act_signed),
        .in_w       (l0_out),
        .in_n       ({(col*psum_bw){1'b0}}),
        .inst_w     (inst_w),
        .out_s      (mac_out),
        .valid      (mac_valid)
    );

    //OFIFO
    ofifo #(
        .col(col),
        .bw (psum_bw)
    ) ofifo_instance (
        .clk     (clk),
        .reset   (reset),
        .wr      (mac_valid),
        .rd      (ofifo_rd),
        .in      (mac_out),
        .out     (data_out),
        .o_ready (ofifo_ready),
        .o_full  (ofifo_full),
        .o_valid (ofifo_valid)
    );

    // SFU Row
    sfp #(
        .col     (col),
        .psum_bw (psum_bw),
        .acc_bw  (acc_bw)
    ) sfp_instance (
        .clk    (clk),
        .reset  (reset),
        .acc    (acc_en),
        .clr    (sfu_clr),
        .shift4 (sfu_shift4),
        .ysel   (sfu_ysel),
        .raw    (sfu_raw),
        .in     (data_in_acc),
        .y_in   (data_in_y),
        .out    (sfp_data_out)
    );

endmodule
