// core_tb_mem.v -- file-driven, self-checking testbench for verilog/core/core.v (WS)
//
// Same flow as core_tb.v, but the stimulus comes from the notebook exports
// instead of $random:
//   activation.txt : 3 '#' header lines + 36 lines (padded 6x6 nij),
//                    32b per line, row7 nibble first (MSB) .. row0 (LSB)
//   weight.txt     : 3 '#' header lines + 72 lines, line kij*8+c = out ch c,
//                    32b per line, row(=in ch)7 nibble first .. row0
//   out.txt        : 3 '#' header lines + 16 lines (output nij 0..15),
//                    128b per line, col7 first (MSB) .. col0, ReLU'd int psum
// File paths default to ../software/*.txt (run from verilog/); override with
//   +ACT=<path> +WGT=<path> +OUT=<path>
//
// Checks
//   * out.txt agrees with ReLU(conv(activation.txt, weight.txt)) computed here
//     (catches export/format bugs before the hardware is blamed)
//   * every PMEM write (OFIFO -> PMEM) against the golden per-kij psum
//   * ofifo_valid high after execute / low after drain, for every kij
//   * every output pixel sfp_out against out.txt
`timescale 1ns/1ps

module core_tb_mem;

parameter bw       = 4;
parameter psum_bw  = 16;
parameter len_kij  = 9;
parameter len_onij = 16;
parameter col      = 8;
parameter row      = 8;
parameter len_nij  = 36;
parameter ni_dim   = 6;
parameter no_dim   = 4;
parameter k_dim    = 3;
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

always #5 clk = ~clk;

// ---------------------------------------------------------------- data/golden
reg        [bw*row-1:0]      act_word [0:len_nij-1];          // raw activation.txt lines
reg        [bw*row-1:0]      wgt_word [0:len_kij*col-1];      // raw weight.txt lines
reg        [col*psum_bw-1:0] out_word [0:len_onij-1];         // raw out.txt lines
reg        [bw-1:0] X [0:len_nij-1][0:row-1];                 // X[nij][ic]
reg signed [bw-1:0] W [0:len_kij-1][0:col-1][0:row-1];        // W[kij][oc][ic]
integer psum_gold [0:len_kij-1][0:len_nij-1][0:col-1];
integer out_gold  [0:len_onij-1][0:col-1];                    // from out.txt

integer errors, checks, pmem_writes, file_mismatch;
integer t, i, j, n, r, c, kij, o, s, xv, wv;
reg [bw*row-1:0] word;
reg signed [psum_bw-1:0] got, expv;
reg [8*256-1:0] act_file, wgt_file, out_file;

task tick; begin @(negedge clk); end endtask

task do_reset;
begin
    tick; reset = 1;
    repeat (10) tick;
    reset = 0;
    tick;
end
endtask

function integer nij_of(input integer o_idx, input integer kij_idx);
    nij_of = ((o_idx / no_dim) + (kij_idx / k_dim)) * ni_dim
           +  (o_idx % no_dim) + (kij_idx % k_dim);
endfunction

// ---------------------------------------------------------------- file reader
// Reads up to `max` binary data lines (skipping '#' comment / blank lines).
// Data is returned through the file_buf array, 128b wide (narrower words are
// right-aligned). Returns the number of data lines read.
reg [127:0] file_buf [0:255];
reg [8*200-1:0] line;
integer fd, rc, nlines;
reg [127:0] val;

task read_bin_file(input [8*256-1:0] fname, input integer max, output integer count);
begin
    count = 0;
    fd = $fopen(fname, "r");
    if (fd == 0) begin
        $display("FATAL: cannot open %0s", fname);
        $finish;
    end
    while (!$feof(fd) && count < max) begin
        line = 0;
        rc = $fgets(line, fd);
        if (rc > 0) begin
            // skip comment lines: find first non-space char
            if (first_char(line) != "#" && first_char(line) != 0) begin
                rc = $sscanf(line, "%b", val);
                if (rc == 1) begin
                    file_buf[count] = val;
                    count = count + 1;
                end
            end
        end
    end
    $fclose(fd);
end
endtask

// first printable character of a $fgets string (strings are right-aligned)
function [7:0] first_char(input [8*200-1:0] s);
    integer k;
    reg found;
    begin
        first_char = 0; found = 0;
        for (k = 199; k >= 0; k = k - 1)
            if (!found && s[k*8 +: 8] != 0 && s[k*8 +: 8] != " " &&
                s[k*8 +: 8] != "\t" && s[k*8 +: 8] != "\n" && s[k*8 +: 8] != "\r") begin
                first_char = s[k*8 +: 8]; found = 1;
            end
    end
endfunction

task load_files;
begin
    if (!$value$plusargs("ACT=%s", act_file)) act_file = "../software/activation.txt";
    if (!$value$plusargs("WGT=%s", wgt_file)) wgt_file = "../software/weight.txt";
    if (!$value$plusargs("OUT=%s", out_file)) out_file = "../software/out.txt";

    read_bin_file(act_file, len_nij, nlines);
    if (nlines != len_nij) begin $display("FATAL: %0s has %0d data lines, expected %0d", act_file, nlines, len_nij); $finish; end
    for (n = 0; n < len_nij; n = n + 1) act_word[n] = file_buf[n][bw*row-1:0];

    read_bin_file(wgt_file, len_kij*col, nlines);
    if (nlines != len_kij*col) begin $display("FATAL: %0s has %0d data lines, expected %0d", wgt_file, nlines, len_kij*col); $finish; end
    for (n = 0; n < len_kij*col; n = n + 1) wgt_word[n] = file_buf[n][bw*row-1:0];

    read_bin_file(out_file, len_onij, nlines);
    if (nlines != len_onij) begin $display("FATAL: %0s has %0d data lines, expected %0d", out_file, nlines, len_onij); $finish; end
    for (n = 0; n < len_onij; n = n + 1) out_word[n] = file_buf[n][col*psum_bw-1:0];

    // unpack: nibble/lane i sits at bits [i*w +: w] (row0 / col0 = LSB)
    for (n = 0; n < len_nij; n = n + 1)
        for (r = 0; r < row; r = r + 1)
            X[n][r] = act_word[n][r*bw +: bw];
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (r = 0; r < row; r = r + 1)
                W[kij][c][r] = wgt_word[kij*col + c][r*bw +: bw];
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            got = out_word[o][c*psum_bw +: psum_bw];
            out_gold[o][c] = got;
        end

    // golden per-kij psums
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

    // consistency: out.txt == ReLU(sum_kij psum) computed from the inputs
    file_mismatch = 0;
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            s = 0;
            for (kij = 0; kij < len_kij; kij = kij + 1)
                s = s + psum_gold[kij][nij_of(o, kij)][c];
            if (s < 0) s = 0;
            if (s != out_gold[o][c]) begin
                file_mismatch = file_mismatch + 1;
                if (file_mismatch <= 8)
                    $display("FILE MISMATCH o %0d col %0d: out.txt %0d, conv(act,wgt) %0d",
                             o, c, out_gold[o][c], s);
            end
        end
    if (file_mismatch == 0)
        $display("Files loaded: out.txt == ReLU(conv(activation.txt, weight.txt)) for all %0d values",
                 len_onij*col);
    else begin
        errors = errors + file_mismatch;
        $display("ERROR: %0d out.txt values disagree with conv(activation, weight)", file_mismatch);
    end
end
endtask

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
integer mc;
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
    errors = 0; checks = 0; pmem_writes = 0;

`ifdef DUMP
    $dumpfile("core_tb_mem.vcd");
    $dumpvars(0, core_tb_mem);
`endif

    load_files;
    do_reset;

    /////// Activation data writing to XMEM (straight from activation.txt) ///////
    for (t = 0; t < len_nij; t = t + 1) begin
        tick; D_xmem = act_word[t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = t;
    end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

    for (kij = 0; kij < len_kij; kij = kij + 1) begin
        do_reset;

        /////// Kernel data writing to XMEM (weight.txt lines kij*8 .. kij*8+7) ///////
        for (t = 0; t < col; t = t + 1) begin
            tick; D_xmem = wgt_word[kij*col + t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = W_BASE + t;
        end
        tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

        xmem_to_l0(W_BASE, col);

        tick; l0_rd = 1; load = 1;
        repeat (2*col - 1) tick;
        load = 0; l0_rd = 0;
        repeat (row + col + 4) tick;

        xmem_to_l0(11'd0, len_nij);

        tick; l0_rd = 1; execute = 1;
        repeat (len_nij) tick;
        l0_rd = 0; execute = 0;
        repeat (row + col + 4) tick;
        if (ofifo_valid !== 1'b1) begin
            errors = errors + 1;
            $display("[%0t] ERROR kij %0d: ofifo_valid low after execution", $time, kij);
        end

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

    ////////// Accumulation + verification against out.txt //////////
    $display("############ Verification Start during accumulation #############");
    for (o = 0; o < len_onij; o = o + 1) begin
        tick; reset = 1;
        tick; reset = 0;

        for (j = 0; j < len_kij + 1; j = j + 1) begin
            tick;
            if (j < len_kij) begin CEN_pmem = 0; WEN_pmem = 1; A_pmem = j*len_nij + nij_of(o, j); end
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
        $display("core_tb_mem PASSED  (%0d checks, %0d PMEM writes)", checks, pmem_writes);
    end else
        $display("core_tb_mem FAILED  (%0d errors / %0d checks)", errors, checks);
    $display("==================================================");

    repeat (10) tick;
    $finish;
end

initial begin
    #5_000_000;
    $display("core_tb_mem TIMEOUT");
    $finish;
end

endmodule
