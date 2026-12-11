// Differential-frame core: corelet + XMEM + PMEM + YMEM.
//
// Instruction bus [51:0]; [33:0] is the baseline core layout.
//   [51:41] A_ymem      [40] WEN_ymem   [39] CEN_ymem
//   [38] sfu_raw  [37] sfu_ysel  [36] sfu_shift4  [35] sfu_clr  [34] act_signed
//   [33] acc  [32] CEN_pmem  [31] WEN_pmem  [30:20] A_pmem
//   [19] CEN_xmem  [18] WEN_xmem  [17:7] A_xmem
//   [6] ofifo_rd  [3] l0_rd  [2] l0_wr  [1] execute  [0] load
//
// Memories
//   XMEM  32b x 2048 : activations (X0 high, X0 low, dX1, dX2, dX3) and weights
//   PMEM 128b x 2048 : partial sums of the pass in flight, 8 output channels x 16b
//                      (one pass = 324 words for an 18x18 padded input)
//   YMEM 160b x 2048 : dedicated output bank, 8 output channels x acc_bw (20b).
//                      Region 0 holds Y0 (reused by every differential frame),
//                      regions 1..3 hold W*dXi and then the reconstructed Yi.
//                      4 x 256 words are used for 16x16 outputs.
module core # (
    parameter bw      = 4,
    parameter psum_bw = 16,
    parameter acc_bw  = 20,
    parameter col     = 8,
    parameter row     = 8
)(
    input  clk,
    input  reset,
    input  [51:0] inst,
    input  [bw*row-1:0] D_xmem,
    output ofifo_valid,
    output [col*acc_bw-1:0] sfp_out
);

    localparam YW = col*acc_bw;            // 160
    localparam YB = (YW + 31) / 32;        // 5 x 32b banks

    //Inst bit slicing
    wire [10:0] A_ymem   = inst[51:41];
    wire        WEN_ymem = inst[40];
    wire        CEN_ymem = inst[39];

    wire        CEN_pmem = inst[32];
    wire        WEN_pmem = inst[31];
    wire [10:0] A_pmem   = inst[30:20];

    wire        CEN_xmem = inst[19];
    wire        WEN_xmem = inst[18];
    wire [10:0] A_xmem   = inst[17:7];

    wire [bw*row-1:0]      xmem_out;   // XMEM Q -> corelet data_in (L0)
    wire [col*psum_bw-1:0] pmem_in;    // corelet data_out (OFIFO) -> PMEM D
    wire [col*psum_bw-1:0] pmem_out;   // PMEM Q -> corelet data_in_acc (SFU)
    wire [YB*32-1:0]       ymem_in;    // SFU out -> YMEM D
    wire [YB*32-1:0]       ymem_out;   // YMEM Q -> SFU y_in

    assign ymem_in = {{(YB*32-YW){1'b0}}, sfp_out};

    //XMEM
    sram_32b_w2048 xmem_instance (
        .CLK (clk),
        .CEN (CEN_xmem),
        .WEN (WEN_xmem),
        .A   (A_xmem),
        .D   (D_xmem),
        .Q   (xmem_out)
    );

    //PMEM (need 4x32 for 128bit)
    genvar i;
    generate
        for (i = 0; i < 4; i = i + 1) begin : pmem_bank
            sram_32b_w2048 pmem_instance (
                .CLK (clk),
                .CEN (CEN_pmem),
                .WEN (WEN_pmem),
                .A   (A_pmem),
                .D   (pmem_in[(i+1)*32-1 : i*32]),
                .Q   (pmem_out[(i+1)*32-1 : i*32])
            );
        end
    endgenerate

    //YMEM (5x32 for 160bit): stored Y0 and reconstructed Y1..Y3
    generate
        for (i = 0; i < YB; i = i + 1) begin : ymem_bank
            sram_32b_w2048 ymem_instance (
                .CLK (clk),
                .CEN (CEN_ymem),
                .WEN (WEN_ymem),
                .A   (A_ymem),
                .D   (ymem_in[(i+1)*32-1 : i*32]),
                .Q   (ymem_out[(i+1)*32-1 : i*32])
            );
        end
    endgenerate

    //Corelet
    corelet #(
        .row     (row),
        .col     (col),
        .bw      (bw),
        .psum_bw (psum_bw),
        .acc_bw  (acc_bw)
    ) corelet_instance (
        .clk          (clk),
        .reset        (reset),
        .inst         (inst[38:0]),
        .data_in      (xmem_out),
        .data_in_acc  (pmem_out),
        .data_in_y    (ymem_out[YW-1:0]),
        .data_out     (pmem_in),
        .ofifo_valid  (ofifo_valid),
        .sfp_data_out (sfp_out)
    );

endmodule
