// Created by prof. Mingu Kang @VVIP Lab in UCSD ECE department
// Please do not spread this code without permission
// core_tb.v -- self-checking end-to-end testbench for core.v
//
// stimuli generated inside the TB (no activation/weight/out/acc .txt files needed).
// to be updated once text generation is ready
// Workload: one 3x3 conv layer, weight-stationary
//   input  : 6x6 pixels (len_nij = 36) x 8 input channels, unsigned 4b
//   weight : 3x3 (len_kij = 9) x 8 out ch x 8 in ch, signed 4b
//   output : 4x4 pixels (len_onij = 16) x 8 out ch, ReLU(sum)
//
// Memory map:
//   XMEM[0   .. 35]          activations, word n = pixel n, nibble r = in ch r
//   XMEM[1024.. 1031]        weights of the current kij, word c = out ch c
//   PMEM[kij*36 + nij]       partial sum of pixel nij for kernel offset kij
//
// Checks
//   * every PMEM write (OFIFO -> PMEM) against the golden per-kij psum
//     -> localises bugs to the MAC/OFIFO path, and counts the writes
//   * ofifo_valid drained to 0 after each kij
//   * every output pixel sfp_out against golden ReLU(sum over kij)
`timescale 1ns/1ps

module core_tb;

parameter bw       = 4;
parameter psum_bw  = 16;
parameter len_kij  = 9;
parameter len_onij = 16;
parameter col      = 8;
parameter row      = 8;
parameter len_nij  = 36;
parameter ni_dim   = 6;    // input width/height
parameter no_dim   = 4;    // output width/height
parameter k_dim    = 3;    // kernel width/height
parameter W_BASE   = 11'd1024;

reg clk   = 0;
reg reset = 1;

wire [33:0] inst_q;

reg [bw*row-1:0] D_xmem_q = 0;
reg CEN_xmem = 1, WEN_xmem = 1;  reg [10:0] A_xmem = 0;
reg CEN_xmem_q = 1, WEN_xmem_q = 1;  reg [10:0] A_xmem_q = 0;
reg CEN_pmem = 1, WEN_pmem = 1;  reg [10:0] A_pmem = 0;
reg CEN_pmem_q = 1, WEN_pmem_q = 1;  reg [10:0] A_pmem_q = 0;
reg ofifo_rd_q = 0, ififo_wr_q = 0, ififo_rd_q = 0;
reg l0_rd_q = 0, l0_wr_q = 0, execute_q = 0, load_q = 0, acc_q = 0;

reg [bw*row-1:0] D_xmem = 0;
reg ofifo_rd = 0, ififo_wr = 0, ififo_rd = 0;
reg l0_rd = 0, l0_wr = 0, execute = 0, load = 0, acc = 0;

wire ofifo_valid;
wire [col*psum_bw-1:0] sfp_out;

assign inst_q[33]    = acc_q;
assign inst_q[32]    = CEN_pmem_q;
assign inst_q[31]    = WEN_pmem_q;
assign inst_q[30:20] = A_pmem_q;
assign inst_q[19]    = CEN_xmem_q;
assign inst_q[18]    = WEN_xmem_q;
assign inst_q[17:7]  = A_xmem_q;
assign inst_q[6]     = ofifo_rd_q;
assign inst_q[5]     = ififo_wr_q;
assign inst_q[4]     = ififo_rd_q;
assign inst_q[3]     = l0_rd_q;
assign inst_q[2]     = l0_wr_q;
assign inst_q[1]     = execute_q;
assign inst_q[0]     = load_q;

core #(.bw(bw), .psum_bw(psum_bw), .col(col), .row(row)) core_instance (
    .clk         (clk),
    .inst        (inst_q),
    .ofifo_valid (ofifo_valid),
    .D_xmem      (D_xmem_q),
    .sfp_out     (sfp_out),
    .reset       (reset));

// one-cycle instruction/data register stage, exactly as in the template
always @(posedge clk) begin
    D_xmem_q   <= D_xmem;
    CEN_xmem_q <= CEN_xmem;
    WEN_xmem_q <= WEN_xmem;
    A_xmem_q   <= A_xmem;
    CEN_pmem_q <= CEN_pmem;
    WEN_pmem_q <= WEN_pmem;
    A_pmem_q   <= A_pmem;
    ofifo_rd_q <= ofifo_rd;
    ififo_wr_q <= ififo_wr;
    ififo_rd_q <= ififo_rd;
    l0_rd_q    <= l0_rd;
    l0_wr_q    <= l0_wr;
    execute_q  <= execute;
    load_q     <= load;
    acc_q      <= acc;
end

always #5 clk = ~clk;   // TB drives on negedge

// ---------------------------------------------------------------- data/golden
reg        [bw-1:0] X [0:len_nij-1][0:row-1];             // X[nij][ic]
reg signed [bw-1:0] W [0:len_kij-1][0:col-1][0:row-1];    // W[kij][oc][ic]
integer psum_gold [0:len_kij-1][0:len_nij-1][0:col-1];
integer out_gold  [0:len_onij-1][0:col-1];

integer seed, errors, checks, pmem_writes;
integer t, i, j, n, r, c, kij, o, s, xv, wv;
reg [bw*row-1:0] word;
reg signed [psum_bw-1:0] got, expv;

task tick; begin @(negedge clk); end endtask

task do_reset;
begin
    tick; reset = 1;
    repeat (10) tick;
    reset = 0;
    tick;
end
endtask

// input pixel index feeding output pixel o for kernel offset kij
function integer nij_of(input integer o_idx, input integer kij_idx);
    nij_of = ((o_idx / no_dim) + (kij_idx / k_dim)) * ni_dim
           +  (o_idx % no_dim) + (kij_idx % k_dim);
endfunction

task gen_data;
begin
    for (n = 0; n < len_nij; n = n + 1)
        for (r = 0; r < row; r = r + 1)
            X[n][r] = $random(seed);
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (r = 0; r < row; r = r + 1)
                W[kij][c][r] = $random(seed);

    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (n = 0; n < len_nij; n = n + 1)
            for (c = 0; c < col; c = c + 1) begin
                s = 0;
                for (r = 0; r < row; r = r + 1) begin
                    xv = X[n][r]; wv = W[kij][c][r];
                    s  = s + xv * wv;
                end
                psum_gold[kij][n][c] = s;
            end

    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            s = 0;
            for (kij = 0; kij < len_kij; kij = kij + 1)
                s = s + psum_gold[kij][nij_of(o, kij)][c];
            out_gold[o][c] = (s < 0) ? 0 : s;
        end
end
endtask

// XMEM[base .. base+len-1] -> L0. SRAM Q appears one cycle after the read is
// issued (plus the TB register stage), so l0_wr trails the read by one cycle.
task xmem_to_l0(input [10:0] base, input integer len);
begin
    for (t = 0; t < len + 1; t = t + 1) begin
        tick;
        if (t < len) begin CEN_xmem = 0; WEN_xmem = 1; A_xmem = base + t; end
        else         begin CEN_xmem = 1; WEN_xmem = 1; end
        l0_wr = (t > 0);
    end
    tick; l0_wr = 0; A_xmem = 0;
end
endtask

// ---------------------------------------------------------------- PMEM write monitor
// The PMEM banks sample pmem_in on the posedge where CEN_q = WEN_q = 0.
integer mc;                       // monitor-private loop variable
reg signed [psum_bw-1:0] m_got, m_exp;
always @(posedge clk) begin
    if (!reset && CEN_pmem_q == 1'b0 && WEN_pmem_q == 1'b0) begin
        pmem_writes = pmem_writes + 1;
        for (mc = 0; mc < col; mc = mc + 1) begin
            m_got  = core_instance.pmem_in[mc*psum_bw +: psum_bw];
            m_exp  = psum_gold[A_pmem_q / len_nij][A_pmem_q % len_nij][mc];
            checks = checks + 1;
            if (m_got !== m_exp) begin
                errors = errors + 1;
                $display("[%0t] PSUM ERROR kij %0d nij %0d col %0d: got %0d expected %0d",
                         $time, A_pmem_q / len_nij, A_pmem_q % len_nij, mc, m_got, m_exp);
            end
        end
    end
end

// ---------------------------------------------------------------- main
initial begin
    seed = 284; errors = 0; checks = 0; pmem_writes = 0;

`ifdef DUMP
    $dumpfile("core_tb.vcd");
    $dumpvars(0, core_tb);
`endif

    gen_data;
    do_reset;

    /////// Activation data writing to XMEM ///////
    for (t = 0; t < len_nij; t = t + 1) begin
        for (r = 0; r < row; r = r + 1) word[r*bw +: bw] = X[t][r];
        tick; D_xmem = word; WEN_xmem = 0; CEN_xmem = 0; A_xmem = t;
    end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

    for (kij = 0; kij < len_kij; kij = kij + 1) begin
        do_reset;   // clears PE load_ready flags, L0 and OFIFO

        /////// Kernel data writing to XMEM ///////
        for (t = 0; t < col; t = t + 1) begin
            for (r = 0; r < row; r = r + 1) word[r*bw +: bw] = W[kij][t][r];
            tick; D_xmem = word; WEN_xmem = 0; CEN_xmem = 0; A_xmem = W_BASE + t;
        end
        tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

        /////// Kernel data writing to L0 ///////
        xmem_to_l0(W_BASE, col);

        /////// Kernel loading to PEs ///////
        // column c latches the c-th value it sees, so 2*col-1 load cycles
        tick; l0_rd = 1; load = 1;
        repeat (2*col - 1) tick;

        ////// intermission to finish the skewed kernel load //////
        load = 0; l0_rd = 0;
        repeat (row + col + 4) tick;

        /////// Activation data writing to L0 ///////
        xmem_to_l0(11'd0, len_nij);

        /////// Execution ///////
        tick; l0_rd = 1; execute = 1;
        repeat (len_nij) tick;
        l0_rd = 0; execute = 0;
        repeat (row + col + 4) tick;
        if (ofifo_valid !== 1'b1) begin
            errors = errors + 1;
            $display("[%0t] ERROR kij %0d: ofifo_valid low after execution", $time, kij);
        end

        //////// OFIFO READ -> PMEM ////////
        // FIFO pops two cycles after ofifo_rd (TB reg + ofifo rd_en reg);
        // PMEM writes one cycle after CEN/WEN (TB reg), so PMEM trails by one.
        for (t = 0; t < len_nij + 1; t = t + 1) begin
            tick;
            ofifo_rd = (t < len_nij);
            if (t > 0) begin CEN_pmem = 0; WEN_pmem = 0; A_pmem = kij*len_nij + t - 1; end
        end
        tick; CEN_pmem = 1; WEN_pmem = 1; A_pmem = 0; ofifo_rd = 0;
        repeat (3) tick;
        if (ofifo_valid !== 1'b0) begin
            errors = errors + 1;
            $display("[%0t] ERROR kij %0d: ofifo_valid still high after drain", $time, kij);
        end
    end

    if (pmem_writes != len_kij*len_nij) begin
        errors = errors + 1;
        $display("ERROR: %0d PMEM writes, expected %0d", pmem_writes, len_kij*len_nij);
    end

    ////////// Accumulation + verification //////////
    $display("############ Verification Start during accumulation #############");
    for (o = 0; o < len_onij; o = o + 1) begin
        tick; reset = 1;     // clear SFU accumulators
        tick; reset = 0;

        // read PMEM for 9 kij; acc lags the read by one cycle (SRAM latency)
        for (j = 0; j < len_kij + 1; j = j + 1) begin
            tick;
            if (j < len_kij) begin CEN_pmem = 0; WEN_pmem = 1; A_pmem = kij_addr(o, j); end
            else             begin CEN_pmem = 1; WEN_pmem = 1; end
            acc = (j > 0);
        end
        tick; acc = 0;
        repeat (2) tick;

        i = 0;
        for (c = 0; c < col; c = c + 1) begin
            got  = sfp_out[c*psum_bw +: psum_bw];
            expv = out_gold[o][c];
            checks = checks + 1;
            if (got !== expv) begin
                i = 1; errors = errors + 1;
                $display("   col %0d: sfp_out %0d expected %0d", c, got, expv);
            end
        end
        if (i == 0) $display("%2d-th output featuremap Data matched! :D", o);
        else        $display("%2d-th output featuremap Data ERROR!!", o);
    end

    $display("==================================================");
    if (errors == 0) begin
        $display("############ No error detected ##############");
        $display("core_tb PASSED  (%0d checks, %0d PMEM writes)", checks, pmem_writes);
    end else
        $display("core_tb FAILED  (%0d errors / %0d checks)", errors, checks);
    $display("==================================================");

    repeat (10) tick;
    $finish;
end

function [10:0] kij_addr(input integer o_idx, input integer kij_idx);
    kij_addr = kij_idx * len_nij + nij_of(o_idx, kij_idx);
endfunction

initial begin
    #5_000_000;
    $display("core_tb TIMEOUT");
    $finish;
end

endmodule
