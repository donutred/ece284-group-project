// core_tb.v -- self-checking testbench for the differential-frame core (core.v)
// Differential input processing for video frames.
//
// Run from ../sim (iveri filelist, irun). All files are opened by name there:
//   weight_kij0.txt .. weight_kij8.txt            (32b lines, row7 first, 8 lines each)
//   x0_high.txt x0_low.txt dx1.txt dx2.txt dx3.txt (32b lines, row7 first)
//   y0.txt y1.txt y2.txt y3.txt                   (160b lines, col7 first, 20b signed)
// The stimulus and golden files are written by ../sim/gen_differential.py; the
// deltas dXi = Xi - X0 are computed there (host side), not in RTL.
// +DIR=<dir> reads the files from another directory.
//
// Frame size: the provided frames are 8 x 16 x 16; with zero padding 1 the
// array sees an 18x18 input (len_nij = 324) and produces a 16x16 output
// (len_onij = 256). Override ni_dim / no_dim for other sizes.
//
// Flow (the testbench is the controller, as in the baseline testbench)
//   1. All five activation sets are written to XMEM once:
//        XMEM[s*len_nij + nij], s = 0 X0_high, 1 X0_low, 2..4 dX1..dX3
//   2. For each kernel offset kij: load W[kij] into the PEs once, then run the
//      five passes back to back with no reset and no weight reload.
//        passes 0,1 : act_signed = 0 (unsigned nibbles)
//        passes 2-4 : act_signed = 1 (signed deltas)
//      A pass is streamed in bursts of 36 pixels (the L0 / OFIFO depth is 64);
//      each burst drains OFIFO -> PMEM[nij]. PMEM only holds the pass in flight.
//   3. After every pass the SFU folds the psums into the output bank:
//        pass 0 (X0_high): YMEM[o]        += psum << 4     (Step 1, shift-and-add)
//        pass 1 (X0_low) : YMEM[o]        += psum
//        pass 2..4 (dXi) : YMEM[i*256+o]  += psum          (Step 2, W*dXi)
//   4. Step 3: Yi[o] = YMEM[o] (stored Y0) + YMEM[i*256+o] (W*dXi), written
//      back to YMEM[i*256+o]. Y0 is computed once and reused by all frames.
//   5. Every YMEM word is read back through the SFU and compared with y*.txt.
//
// Checks
//   * y*.txt agree with the values recomputed here from the stimulus + weights
//   * every PMEM write against the golden per-pass psum
//   * every YMEM write against the expected running / final value
//   * YMEM read-back of all Y0..Y3 words against y0.txt..y3.txt
//   * the PE weight registers never change during the five passes of a kij
`timescale 1ns/1ps

module core_tb;

parameter bw       = 4;
parameter psum_bw  = 16;
parameter acc_bw   = 20;
parameter len_kij  = 9;
parameter col      = 8;
parameter row      = 8;
parameter ni_dim   = 18;                      // padded input width/height
parameter no_dim   = 16;                      // output width/height
parameter k_dim    = 3;
parameter len_nij  = ni_dim * ni_dim;         // 324
parameter len_onij = no_dim * no_dim;         // 256
parameter burst    = 36;                      // pixels per L0/OFIFO burst
parameter n_set    = 5;                       // X0_high, X0_low, dX1, dX2, dX3
parameter n_frame  = 4;                       // Y0..Y3
parameter W_BASE   = 11'd2040;                // weights live above the activations

reg clk   = 0;
reg reset = 1;

wire [51:0] inst_q;

reg [bw*row-1:0] D_xmem = 0, D_xmem_q = 0;
reg CEN_xmem = 1, WEN_xmem = 1;      reg [10:0] A_xmem = 0;
reg CEN_xmem_q = 1, WEN_xmem_q = 1;  reg [10:0] A_xmem_q = 0;
reg CEN_pmem = 1, WEN_pmem = 1;      reg [10:0] A_pmem = 0;
reg CEN_pmem_q = 1, WEN_pmem_q = 1;  reg [10:0] A_pmem_q = 0;
reg CEN_ymem = 1, WEN_ymem = 1;      reg [10:0] A_ymem = 0;
reg CEN_ymem_q = 1, WEN_ymem_q = 1;  reg [10:0] A_ymem_q = 0;
reg ofifo_rd = 0, l0_rd = 0, l0_wr = 0, execute = 0, load = 0, acc = 0;
reg ofifo_rd_q = 0, l0_rd_q = 0, l0_wr_q = 0, execute_q = 0, load_q = 0, acc_q = 0;
reg act_signed = 0, sfu_clr = 0, sfu_shift4 = 0, sfu_ysel = 0, sfu_raw = 1;
reg act_signed_q = 0, sfu_clr_q = 0, sfu_shift4_q = 0, sfu_ysel_q = 0, sfu_raw_q = 1;

wire ofifo_valid;
wire [col*acc_bw-1:0] sfp_out;

assign inst_q[51:41] = A_ymem_q;
assign inst_q[40]    = WEN_ymem_q;
assign inst_q[39]    = CEN_ymem_q;
assign inst_q[38]    = sfu_raw_q;
assign inst_q[37]    = sfu_ysel_q;
assign inst_q[36]    = sfu_shift4_q;
assign inst_q[35]    = sfu_clr_q;
assign inst_q[34]    = act_signed_q;
assign inst_q[33]    = acc_q;
assign inst_q[32]    = CEN_pmem_q;
assign inst_q[31]    = WEN_pmem_q;
assign inst_q[30:20] = A_pmem_q;
assign inst_q[19]    = CEN_xmem_q;
assign inst_q[18]    = WEN_xmem_q;
assign inst_q[17:7]  = A_xmem_q;
assign inst_q[6]     = ofifo_rd_q;
assign inst_q[5]     = 1'b0;          // ififo_wr (unused)
assign inst_q[4]     = 1'b0;          // ififo_rd (unused)
assign inst_q[3]     = l0_rd_q;
assign inst_q[2]     = l0_wr_q;
assign inst_q[1]     = execute_q;
assign inst_q[0]     = load_q;

core #(.bw(bw), .psum_bw(psum_bw), .acc_bw(acc_bw), .col(col), .row(row)) core_instance (
    .clk         (clk),
    .inst        (inst_q),
    .ofifo_valid (ofifo_valid),
    .D_xmem      (D_xmem_q),
    .sfp_out     (sfp_out),
    .reset       (reset));

// one-cycle instruction/data register stage, as in the baseline testbench
always @(posedge clk) begin
    D_xmem_q     <= D_xmem;
    CEN_xmem_q   <= CEN_xmem;   WEN_xmem_q <= WEN_xmem;   A_xmem_q <= A_xmem;
    CEN_pmem_q   <= CEN_pmem;   WEN_pmem_q <= WEN_pmem;   A_pmem_q <= A_pmem;
    CEN_ymem_q   <= CEN_ymem;   WEN_ymem_q <= WEN_ymem;   A_ymem_q <= A_ymem;
    ofifo_rd_q   <= ofifo_rd;
    l0_rd_q      <= l0_rd;      l0_wr_q    <= l0_wr;
    execute_q    <= execute;    load_q     <= load;       acc_q    <= acc;
    act_signed_q <= act_signed; sfu_clr_q  <= sfu_clr;
    sfu_shift4_q <= sfu_shift4; sfu_ysel_q <= sfu_ysel;   sfu_raw_q <= sfu_raw;
end

always #5 clk = ~clk;   // TB drives on negedge

// ---------------------------------------------------------------- data/golden
reg        [bw*row-1:0] act_word [0:n_set-1][0:len_nij-1];       // raw stimulus lines
reg        [bw*row-1:0] wgt_word [0:len_kij*col-1];
reg signed [bw-1:0]     W [0:len_kij-1][0:col-1][0:row-1];       // W[kij][oc][ic]
integer A        [0:n_set-1][0:len_nij-1][0:row-1];              // activation value
integer psum_gold[0:n_set-1][0:len_kij-1][0:len_nij-1][0:col-1];
integer y_gold   [0:n_frame-1][0:len_onij-1][0:col-1];           // recomputed here
integer y_file   [0:n_frame-1][0:len_onij-1][0:col-1];           // from y*.txt
integer y_run    [0:n_frame-1][0:len_onij-1][0:col-1];           // expected YMEM contents
integer exp_word [0:col-1];                                      // expected next YMEM write

integer errors, checks, pmem_writes, ymem_writes, file_mismatch;
integer cyc, passes, kernel_loads, t_mark;
integer load_cycles, pass_cycles, fold_cycles, final_cycles, conv_cycles, diff_cycles;
integer t, i, j, n, r, c, kij, o, s, f, v, b, blen, region, first;
reg [bw*row-1:0] word;
reg signed [acc_bw-1:0] got;
reg signed [bw-1:0] nib;
reg [8*256-1:0] dir, fname;

always @(posedge clk) cyc = cyc + 1;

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

// ---------------------------------------------------------------- file reader
// Reads binary data lines (skipping '#' comment and blank lines) into file_buf.
reg [col*acc_bw-1:0] file_buf [0:1023];
reg [col*acc_bw-1:0] val;
reg [8*400-1:0] line;
integer fd, rc, nlines;

function [7:0] first_char(input [8*400-1:0] str);
    integer k;
    reg found;
    begin
        first_char = 0; found = 0;
        for (k = 399; k >= 0; k = k - 1)
            if (!found && str[k*8 +: 8] != 0 && str[k*8 +: 8] != " " &&
                str[k*8 +: 8] != "\t" && str[k*8 +: 8] != "\n" && str[k*8 +: 8] != "\r") begin
                first_char = str[k*8 +: 8]; found = 1;
            end
    end
endfunction

task read_bin_file(input [8*256-1:0] name, input integer n_expect);
begin
    nlines = 0;
    fd = $fopen(name, "r");
    if (fd == 0) begin
        $display("FATAL: cannot open %0s", name);
        $display("       run from the sim folder, or pass +DIR=<dir with the text files>");
        $finish;
    end
    while (!$feof(fd) && nlines < 1024) begin
        line = 0;
        rc = $fgets(line, fd);
        if (rc > 0 && first_char(line) != "#" && first_char(line) != 0) begin
            rc = $sscanf(line, "%b", val);
            if (rc == 1) begin file_buf[nlines] = val; nlines = nlines + 1; end
        end
    end
    $fclose(fd);
    if (nlines != n_expect) begin
        $display("FATAL: %0s has %0d data lines, expected %0d", name, nlines, n_expect);
        $finish;
    end
end
endtask

task load_files;
begin
    if (!$value$plusargs("DIR=%s", dir)) dir = ".";

    for (kij = 0; kij < len_kij; kij = kij + 1) begin
        $sformat(fname, "%0s/weight_kij%0d.txt", dir, kij);
        read_bin_file(fname, col);
        for (n = 0; n < col; n = n + 1) wgt_word[kij*col + n] = file_buf[n][bw*row-1:0];
    end
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (r = 0; r < row; r = r + 1)
                W[kij][c][r] = wgt_word[kij*col + c][r*bw +: bw];

    for (s = 0; s < n_set; s = s + 1) begin
        case (s)
            0: $sformat(fname, "%0s/x0_high.txt", dir);
            1: $sformat(fname, "%0s/x0_low.txt", dir);
            default: $sformat(fname, "%0s/dx%0d.txt", dir, s - 1);
        endcase
        read_bin_file(fname, len_nij);
        for (n = 0; n < len_nij; n = n + 1) begin
            act_word[s][n] = file_buf[n][bw*row-1:0];
            for (r = 0; r < row; r = r + 1) begin
                nib = act_word[s][n][r*bw +: bw];
                // nibble sets are unsigned, delta sets are signed
                if (s < 2) A[s][n][r] = act_word[s][n][r*bw +: bw];
                else       A[s][n][r] = nib;
            end
        end
    end

    for (f = 0; f < n_frame; f = f + 1) begin
        $sformat(fname, "%0s/y%0d.txt", dir, f);
        read_bin_file(fname, len_onij);
        for (o = 0; o < len_onij; o = o + 1)
            for (c = 0; c < col; c = c + 1) begin
                got = file_buf[o][c*acc_bw +: acc_bw];
                y_file[f][o][c] = got;
            end
    end

    // golden per-pass psums
    for (s = 0; s < n_set; s = s + 1)
        for (kij = 0; kij < len_kij; kij = kij + 1)
            for (n = 0; n < len_nij; n = n + 1)
                for (c = 0; c < col; c = c + 1) begin
                    v = 0;
                    for (r = 0; r < row; r = r + 1)
                        v = v + A[s][n][r] * W[kij][c][r];
                    psum_gold[s][kij][n][c] = v;
                end

    // golden Y0 = 16*(W*X0_high) + W*X0_low, Yi = Y0 + W*dXi
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            v = 0;
            for (kij = 0; kij < len_kij; kij = kij + 1)
                v = v + 16 * psum_gold[0][kij][nij_of(o, kij)][c]
                      +      psum_gold[1][kij][nij_of(o, kij)][c];
            y_gold[0][o][c] = v;
            for (f = 1; f < n_frame; f = f + 1) begin
                v = y_gold[0][o][c];
                for (kij = 0; kij < len_kij; kij = kij + 1)
                    v = v + psum_gold[f + 1][kij][nij_of(o, kij)][c];
                y_gold[f][o][c] = v;
            end
        end

    file_mismatch = 0;
    for (f = 0; f < n_frame; f = f + 1)
        for (o = 0; o < len_onij; o = o + 1)
            for (c = 0; c < col; c = c + 1)
                if (y_file[f][o][c] != y_gold[f][o][c]) begin
                    file_mismatch = file_mismatch + 1;
                    if (file_mismatch <= 8)
                        $display("FILE MISMATCH Y%0d o %0d col %0d: file %0d, recomputed %0d",
                                 f, o, c, y_file[f][o][c], y_gold[f][o][c]);
                end
    if (file_mismatch == 0)
        $display("Files loaded: y0..y3.txt agree with the stimulus and weights (%0d values)",
                 n_frame*len_onij*col);
    else begin
        errors = errors + file_mismatch;
        $display("ERROR: %0d golden values disagree with the stimulus files", file_mismatch);
    end
end
endtask

// XMEM[base .. base+len-1] -> L0 (l0_wr trails the SRAM read by one cycle)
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

// ---------------------------------------------------------------- SFU sequencer
// A list of operands is added into the (cleared) SFU accumulators, one per
// cycle. op_src = 0 reads PMEM, 1 reads YMEM; op_shift = 1 adds psum << 4.
reg        op_src   [0:3];
reg        op_shift [0:3];
reg [10:0] op_addr  [0:3];
integer    n_ops;

task sfu_run;
begin
    tick; sfu_clr = 1;
    tick; sfu_clr = 0;
    for (j = 0; j < n_ops + 1; j = j + 1) begin
        tick;
        CEN_pmem = 1; WEN_pmem = 1; CEN_ymem = 1; WEN_ymem = 1;
        if (j < n_ops) begin
            if (op_src[j]) begin CEN_ymem = 0; A_ymem = op_addr[j];      end
            else           begin CEN_pmem = 0; A_pmem = op_addr[j];      end
        end
        // the SRAM output is one cycle behind the read, so the SFU controls trail it
        acc = (j > 0);
        if (j > 0) begin sfu_shift4 = op_shift[j-1]; sfu_ysel = op_src[j-1]; end
    end
    tick; acc = 0; sfu_shift4 = 0; sfu_ysel = 0;
    repeat (2) tick;
end
endtask

// SFU accumulators -> YMEM[addr]
task ymem_write(input [10:0] addr);
begin
    tick; CEN_ymem = 0; WEN_ymem = 0; A_ymem = addr;
    tick; CEN_ymem = 1; WEN_ymem = 1;
    tick;
end
endtask

// compare the SFU output with the golden word of frame fi, output pixel oi
task check_sfp(input integer fi, input integer oi, input integer from_file);
    integer cc, e, bad;
begin
    bad = 0;
    for (cc = 0; cc < col; cc = cc + 1) begin
        got = sfp_out[cc*acc_bw +: acc_bw];
        e   = from_file ? y_file[fi][oi][cc] : y_gold[fi][oi][cc];
        checks = checks + 1;
        if (got !== e) begin
            bad = 1; errors = errors + 1;
            if (errors <= 40)
                $display("   Y%0d pixel %0d col %0d: sfp_out %0d expected %0d", fi, oi, cc, got, e);
        end
    end
    if (bad && errors <= 40) $display("Y%0d output pixel %0d ERROR", fi, oi);
end
endtask

// ---------------------------------------------------------------- monitors
integer mc;
reg signed [psum_bw-1:0] m_got;
reg signed [acc_bw-1:0]  m_ygot;
integer m_exp;

// PMEM write: every word against the golden psum of the pass in flight
always @(posedge clk) begin
    if (!reset && CEN_pmem_q == 1'b0 && WEN_pmem_q == 1'b0) begin
        pmem_writes = pmem_writes + 1;
        for (mc = 0; mc < col; mc = mc + 1) begin
            m_got  = core_instance.pmem_in[mc*psum_bw +: psum_bw];
            m_exp  = psum_gold[s][kij][A_pmem_q][mc];
            checks = checks + 1;
            if (m_got !== m_exp) begin
                errors = errors + 1;
                if (errors <= 40)
                    $display("[%0t] PSUM ERROR set %0d kij %0d nij %0d col %0d: got %0d expected %0d",
                             $time, s, kij, A_pmem_q, mc, m_got, m_exp);
            end
        end
    end
end

// YMEM write: every word against the value the testbench expects to store
always @(posedge clk) begin
    if (!reset && CEN_ymem_q == 1'b0 && WEN_ymem_q == 1'b0) begin
        ymem_writes = ymem_writes + 1;
        for (mc = 0; mc < col; mc = mc + 1) begin
            m_ygot = core_instance.ymem_in[mc*acc_bw +: acc_bw];
            m_exp  = exp_word[mc];
            checks = checks + 1;
            if (m_ygot !== m_exp) begin
                errors = errors + 1;
                if (errors <= 40)
                    $display("[%0t] YMEM ERROR addr %0d (region %0d pixel %0d) col %0d: got %0d expected %0d",
                             $time, A_ymem_q, A_ymem_q / len_onij, A_ymem_q % len_onij, mc, m_ygot, m_exp);
            end
        end
    end
end

// Weights must stay in the PEs for all five passes of a kernel offset: watch
// one weight register per row/column corner and every load strobe.
reg hold_w = 0;
integer w_changes, load_strobes;
wire [bw-1:0] b00 = core_instance.corelet_instance.mac_array_instance.row_num[1].mac_row_instance.col_num[1].mac_tile_instance.b_q;
wire [bw-1:0] b77 = core_instance.corelet_instance.mac_array_instance.row_num[8].mac_row_instance.col_num[8].mac_tile_instance.b_q;
wire [bw-1:0] b34 = core_instance.corelet_instance.mac_array_instance.row_num[4].mac_row_instance.col_num[5].mac_tile_instance.b_q;
always @(b00 or b77 or b34) if (hold_w) w_changes = w_changes + 1;
always @(posedge clk) if (hold_w && (load_q || reset)) load_strobes = load_strobes + 1;

// ---------------------------------------------------------------- main
initial begin
    errors = 0; checks = 0; pmem_writes = 0; ymem_writes = 0; cyc = 0;
    passes = 0; kernel_loads = 0; w_changes = 0; load_strobes = 0;
    load_cycles = 0; pass_cycles = 0; fold_cycles = 0; final_cycles = 0;
    s = 0; kij = 0;

`ifdef DUMP
    $dumpfile("core_tb.vcd");
    $dumpvars(0, core_tb);
`endif

    if (n_set*len_nij > W_BASE) begin
        $display("FATAL: activation sets (%0d words) overlap the weights in XMEM", n_set*len_nij);
        $finish;
    end

    load_files;
    for (f = 0; f < n_frame; f = f + 1)
        for (o = 0; o < len_onij; o = o + 1)
            for (c = 0; c < col; c = c + 1) y_run[f][o][c] = 0;
    do_reset;

    /////// All activation sets -> XMEM (X0 high, X0 low, dX1, dX2, dX3) ///////
    for (s = 0; s < n_set; s = s + 1)
        for (t = 0; t < len_nij; t = t + 1) begin
            tick; D_xmem = act_word[s][t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = s*len_nij + t;
        end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;
    s = 0;

    for (kij = 0; kij < len_kij; kij = kij + 1) begin
        t_mark = cyc;
        do_reset;   // frees the PE weight registers for the next kernel offset

        /////// Kernel data -> XMEM -> L0 -> PEs (once per kij) ///////
        for (t = 0; t < col; t = t + 1) begin
            tick; D_xmem = wgt_word[kij*col + t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = W_BASE + t;
        end
        tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

        xmem_to_l0(W_BASE, col);
        tick; l0_rd = 1; load = 1;
        repeat (2*col - 1) tick;
        load = 0; l0_rd = 0;
        repeat (row + col + 4) tick;
        kernel_loads = kernel_loads + 1;
        load_cycles = load_cycles + cyc - t_mark;
        hold_w = 1;

        /////// Five passes with the same weights ///////
        for (s = 0; s < n_set; s = s + 1) begin
            t_mark = cyc;
            act_signed = (s >= 2);       // nibbles unsigned, deltas signed
            tick;

            for (b = 0; b < len_nij; b = b + burst) begin
                blen = (len_nij - b < burst) ? len_nij - b : burst;

                xmem_to_l0(s*len_nij + b, blen);

                tick; l0_rd = 1; execute = 1;
                repeat (blen) tick;
                l0_rd = 0; execute = 0;
                repeat (row + col + 4) tick;
                if (ofifo_valid !== 1'b1) begin
                    errors = errors + 1;
                    $display("[%0t] ERROR kij %0d set %0d: ofifo_valid low after execution", $time, kij, s);
                end

                //////// OFIFO -> PMEM[nij] ////////
                for (t = 0; t < blen + 1; t = t + 1) begin
                    tick;
                    ofifo_rd = (t < blen);
                    if (t > 0) begin CEN_pmem = 0; WEN_pmem = 0; A_pmem = b + t - 1; end
                end
                tick; CEN_pmem = 1; WEN_pmem = 1; A_pmem = 0; ofifo_rd = 0;
                repeat (3) tick;
                if (ofifo_valid !== 1'b0) begin
                    errors = errors + 1;
                    $display("[%0t] ERROR kij %0d set %0d: ofifo_valid still high after drain", $time, kij, s);
                end
            end
            passes = passes + 1;
            pass_cycles = pass_cycles + cyc - t_mark;
            t_mark = cyc;

            //////// SFU: fold this pass into the output bank ////////
            // Step 1: region 0 accumulates Y0 = 16*(W*X0_high) + (W*X0_low)
            // Step 2: region i accumulates W*dXi
            region = (s < 2) ? 0 : s - 1;
            first  = (kij == 0) && (s != 1);      // nothing stored yet for this region
            for (o = 0; o < len_onij; o = o + 1) begin
                n_ops = 0;
                if (!first) begin
                    op_src[n_ops] = 1; op_shift[n_ops] = 0;
                    op_addr[n_ops] = region*len_onij + o;  n_ops = n_ops + 1;
                end
                op_src[n_ops] = 0; op_shift[n_ops] = (s == 0);
                op_addr[n_ops] = nij_of(o, kij);  n_ops = n_ops + 1;
                for (c = 0; c < col; c = c + 1) begin
                    y_run[region][o][c] = y_run[region][o][c]
                                        + ((s == 0) ? 16 : 1) * psum_gold[s][kij][nij_of(o, kij)][c];
                    exp_word[c] = y_run[region][o][c];
                end
                sfu_run;
                ymem_write(region*len_onij + o);
            end
            fold_cycles = fold_cycles + cyc - t_mark;
        end
        hold_w = 0;
    end
    act_signed = 0;
    s = 0; kij = 0;

    if (pmem_writes != n_set*len_kij*len_nij) begin
        errors = errors + 1;
        $display("ERROR: %0d PMEM writes, expected %0d", pmem_writes, n_set*len_kij*len_nij);
    end
    if (w_changes != 0 || load_strobes != 0) begin
        errors = errors + 1;
        $display("ERROR: weights disturbed between passes (%0d changes, %0d load/reset strobes)",
                 w_changes, load_strobes);
    end
    $display("Steps 1-2: %0d passes over %0d kernel loads, %0d PMEM writes; Y0 and W*dX1..3 stored in YMEM",
             passes, kernel_loads, pmem_writes);

    ////////// Step 3: Yi = Y0 + W*dXi, stored in YMEM[i*len_onij + o] //////////
    t_mark = cyc;
    for (f = 1; f < n_frame; f = f + 1) begin
        i = errors;
        for (o = 0; o < len_onij; o = o + 1) begin
            op_src[0] = 1; op_shift[0] = 0; op_addr[0] = o;                  // stored Y0
            op_src[1] = 1; op_shift[1] = 0; op_addr[1] = f*len_onij + o;     // W*dXi
            n_ops = 2;
            for (c = 0; c < col; c = c + 1) exp_word[c] = y_gold[f][o][c];
            sfu_run;
            check_sfp(f, o, 0);
            ymem_write(f*len_onij + o);
        end
        $display("Step 3: Y%0d = Y0 + W*dX%0d  %0s", f, f, (errors == i) ? "ok" : "ERROR");
    end
    final_cycles = cyc - t_mark;

    if (ymem_writes != (n_set*len_kij + n_frame - 1)*len_onij) begin
        errors = errors + 1;
        $display("ERROR: %0d YMEM writes, expected %0d", ymem_writes, (n_set*len_kij + n_frame - 1)*len_onij);
    end

    ////////// Read every stored word back and compare with y0..y3.txt //////////
    for (f = 0; f < n_frame; f = f + 1) begin
        i = errors;
        for (o = 0; o < len_onij; o = o + 1) begin
            n_ops = 1; op_src[0] = 1; op_shift[0] = 0; op_addr[0] = f*len_onij + o;
            sfu_run;
            check_sfp(f, o, 1);
        end
        if (errors == i) $display("Y%0d: all %0d stored values match y%0d.txt", f, len_onij*col, f);
        else             $display("Y%0d: MISMATCH against y%0d.txt", f, f);
    end

    // Conventional = every frame processed as two unsigned nibble passes, with
    // the same per-pass and per-fold cost as measured above (calculated, not run).
    diff_cycles = load_cycles + pass_cycles + fold_cycles + final_cycles;
    conv_cycles = load_cycles + (pass_cycles + fold_cycles) / passes * (2*n_frame*len_kij);
    $display("==================================================");
    $display("frames %0d, input %0dx%0d, output %0dx%0d", n_frame, ni_dim, ni_dim, no_dim, no_dim);
    $display("passes: differential %0d  (2 for X0 + 1 per delta frame, x %0d kij)", passes, len_kij);
    $display("        conventional %0d  (2 nibble passes x %0d frames, x %0d kij)", 2*n_frame*len_kij, n_frame, len_kij);
    $display("cycles: kernel loads %0d, array passes %0d, SFU folds %0d, Step 3 adds %0d",
             load_cycles, pass_cycles, fold_cycles, final_cycles);
    $display("        differential total %0d (measured)", diff_cycles);
    $display("        conventional total %0d (calculated from the measured per-pass cost)", conv_cycles);
    $display("        saving %0d.%0d%%", (conv_cycles - diff_cycles)*100/conv_cycles,
             ((conv_cycles - diff_cycles)*1000/conv_cycles) % 10);
    if (errors == 0) begin
        $display("############ No error detected ##############");
        $display("Data matched: hardware Y0, Y1, Y2, Y3 equal y0.txt .. y3.txt exactly");
        $display("core_tb PASSED  (%0d checks)", checks);
    end else
        $display("core_tb FAILED  (%0d errors / %0d checks)", errors, checks);
    $display("==================================================");

    repeat (10) tick;
    $finish;
end

initial begin
    #100_000_000;
    $display("core_tb TIMEOUT");
    $finish;
end

endmodule
