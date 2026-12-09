// core_all_alphas_final_random_tb.v -- self-checking testbench for verilog/core_all_alphas_final/
// TB 1 of 2: ENTIRELY SELF-GENERATED STIMULUS (seeded random layers + requant test values).
//
// Alphas covered (45-bit instruction):
//   Alpha 1        WS/OS reconfigurable array                    inst[34]    mode
//   Alpha 2        on-the-fly PSUM accumulation, windowed:       inst[44]    win_rd (xmem_agen)
//                  only the 16 useful pixels per kij are read     inst[40:35] kij/acc_wb/otf_en
//   Minor alpha 2  zero gating: activations AND weights           inst[41]    zg_en
//   Minor alpha 1  SFU requantization (M / 2^S)                   inst[42]    rq_cfg (+ sfp_q_out)
//   Minor alpha 3  2-bit / 4-bit activation mode (WS)             inst[43]    a2b
//
// Stimulus (+SEED=<n>, default 284):
//   Dataset A "rand-4b": 8 input channels, 4-bit activations (zero border, ~half of the
//     interior 0), 4-bit weights -8..7 (~a quarter 0).
//     Runs: WS base, WS a2, OS, each with zero gating off and on.
//   Dataset B "rand-2b": 16 input channels, 2-bit activations (zero border), weights -7..7.
//     Runs: 4b WS base x2t (reference), 2b WS base, 2b WS a2, 2b WS a2 +ZG.
//   Requant: M / S config words from ../software/requant_test_values/
//     requant_4b.txt (dataset A, 4-bit codes)    +RQ4=
//     requant_2b.txt (dataset B, 2-bit codes)    +RQ2=
//     requant_sweep.txt (edge and mid configs, re-applied to the last run's outputs)  +RQSWEEP=
//   Hardware codes must equal min((ReLU*M + 2^(S-1)) >> S, qmax) exactly.
//
// Checks: every PMEM write; alpha 2 window addresses (AGEN ERROR), pop mapping and
// per-kij buffer contents; ReLU outputs vs the TB's golden conv; requant codes;
// PE weight registers after every WS load; zero-gating invariants and exact
// gated / skipped MAC counts; exact MAC, XMEM-read and OFIFO-write counts; OS c_q
// writes; identical results across all runs of a dataset.
`timescale 1ns/1ps

module core_all_alphas_final_random_tb;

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
parameter ICMAX    = 16;
parameter W_BASE   = 11'd1024;
parameter CFG_ADDR = 11'd2000;
parameter A2_BASE  = 100;        // alpha 2 runs keep their activations here (exercises the agen base)
integer act_base = 0;
parameter OS_LEN   = row * len_kij;
parameter OS_PRE   = 54;
parameter OS_REF   = OS_LEN - OS_PRE;
parameter NRUN     = 10;

reg clk   = 0;
reg reset = 1;

wire [44:0] inst_q;

reg [bw*row-1:0] D_xmem_q = 0;
reg CEN_xmem = 1, WEN_xmem = 1;  reg [10:0] A_xmem = 0;
reg CEN_xmem_q = 1, WEN_xmem_q = 1;  reg [10:0] A_xmem_q = 0;
reg CEN_pmem = 1, WEN_pmem = 1;  reg [10:0] A_pmem = 0;
reg CEN_pmem_q = 1, WEN_pmem_q = 1;  reg [10:0] A_pmem_q = 0;
reg ofifo_rd_q = 0, ififo_wr_q = 0, ififo_rd_q = 0;
reg l0_rd_q = 0, l0_wr_q = 0, execute_q = 0, load_q = 0, acc_q = 0, mode_q = 0;
reg otf_q = 0, acc_wb_q = 0;  reg [3:0] kij_q = 0;
reg zg_q = 0, rq_cfg_q = 0, a2b_q = 0, win_rd_q = 0;

reg [bw*row-1:0] D_xmem = 0;
reg ofifo_rd = 0, ififo_wr = 0, ififo_rd = 0;
reg l0_rd = 0, l0_wr = 0, execute = 0, load = 0, acc = 0, mode = 0;
reg otf = 0, acc_wb = 0;  reg [3:0] kij_i = 0;
reg zg = 0, rq_cfg = 0, a2b = 0, win_rd = 0;

wire ofifo_valid;
wire [col*psum_bw-1:0] sfp_out;
wire [col*bw-1:0]      sfp_q_out;

assign inst_q[44]    = win_rd_q;
assign inst_q[43]    = a2b_q;
assign inst_q[42]    = rq_cfg_q;
assign inst_q[41]    = zg_q;
assign inst_q[40:37] = kij_q;
assign inst_q[36]    = acc_wb_q;
assign inst_q[35]    = otf_q;
assign inst_q[34]    = mode_q;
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
    .sfp_q_out   (sfp_q_out),
    .reset       (reset));

always @(posedge clk) begin
    D_xmem_q   <= D_xmem;
    CEN_xmem_q <= CEN_xmem;
    WEN_xmem_q <= WEN_xmem;
    A_xmem_q   <= A_xmem;
    win_rd_q   <= win_rd;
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
    mode_q     <= mode;
    otf_q      <= otf;
    acc_wb_q   <= acc_wb;
    kij_q      <= kij_i;
    zg_q       <= zg;
    rq_cfg_q   <= rq_cfg;
    a2b_q      <= a2b;
end

always #5 clk = ~clk;

// ---------------------------------------------------------------- dataset
integer ds;                                                    // 0 = files, 1 = synth
integer icn;                                                   // input channels
reg        [bw-1:0] X [0:len_nij-1][0:ICMAX-1];                // X[nij][ic]
reg signed [bw-1:0] W [0:len_kij-1][0:col-1][0:ICMAX-1];       // W[kij][oc][ic]
integer raw_gold  [0:len_onij-1][0:col-1];
integer out_gold  [0:len_onij-1][0:col-1];
integer q_gold    [0:len_onij-1][0:col-1];                     // hardware formula
integer qm_gold   [0:len_onij-1][0:col-1];                     // model float formula
integer file_out  [0:len_onij-1][0:col-1];
integer psum_run  [0:1][0:len_kij-1][0:len_nij-1][0:col-1];    // per tile, per run
integer part_gold [0:len_kij-1][0:len_onij-1][0:col-1];        // sum over kij' <= kij (1 tile)
reg [col*bw-1:0] os_wgt [0:OS_LEN-1];
reg [row*bw-1:0] os_act [0:1][0:OS_LEN-1];
integer zOS;

// requant config of the current dataset
real    rq_ratio;
integer rq_M, rq_S, rq_q2b;
real    ds_ratio [0:1];
integer ds_M [0:1], ds_S [0:1], ds_q2b [0:1];
integer max_relu;

// ---------------------------------------------------------------- run bookkeeping
integer flow_r, ntiles_r, m2b_r;            // current run: 0 WS base / 1 WS a2 / 2 OS
integer res_raw [0:NRUN-1][0:len_onij-1][0:col-1];
integer res_out [0:NRUN-1][0:len_onij-1][0:col-1];
integer res_q   [0:NRUN-1][0:len_onij-1][0:col-1];
integer run_cyc [0:NRUN-1], run_err [0:NRUN-1], run_pw [0:NRUN-1], run_pr [0:NRUN-1];
integer run_pass [0:NRUN-1], run_rqd [0:NRUN-1];
reg     ran     [0:NRUN-1];
integer st_ops [0:NRUN-1], st_g [0:NRUN-1], st_al [0:NRUN-1], st_ta [0:NRUN-1];
integer st_tp  [0:NRUN-1], st_cl [0:NRUN-1], st_tc [0:NRUN-1];

integer errors, checks, file_mismatch, cyc, t0, err_base, run_id;
integer pmem_writes, pmem_reads, e_ops, e_g, e_sk, rq_diff;
integer e_nx, e_xr, e_ow;
integer run_xr [0:NRUN-1], run_ow [0:NRUN-1];
integer t, i, j, n, r, c, kij, ic, o, p, s, a, b, tile, seed, seed0, zi, xv, wv;
reg signed [psum_bw-1:0] got, expv;
reg [8*256-1:0] act_file, wgt_file, out_file;
reg pm_final = 0;

wire signed [psum_bw-1:0] sfp_raw [0:col-1];
genvar g;
generate
    for (g = 0; g < col; g = g + 1) begin : tap
        assign sfp_raw[g] = core_instance.corelet_instance.sfp_instance.sfp_lane[g].psum_q;
    end
endgenerate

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

function integer nij_of(input integer o_idx, input integer kij_idx);
    nij_of = ((o_idx / no_dim) + (kij_idx / k_dim)) * ni_dim
           +  (o_idx % no_dim) + (kij_idx % k_dim);
endfunction

// round half to even (torch.round)
function integer round_even(input real x);
    integer f;
    real d;
    begin
        f = $rtoi(x);                 // x >= 0 here
        d = x - f;
        if (d > 0.5)       round_even = f + 1;
        else if (d < 0.5)  round_even = f;
        else               round_even = (f % 2 == 0) ? f : f + 1;
    end
endfunction

// ---------------------------------------------------------------- word builders
// activation word: 4-bit mode -> lane r = X[nij][tile*8 + r]
//                  2-bit mode -> lane r = {X[nij][r+8], X[nij][r]} (2 bits each)
function [row*bw-1:0] act_word(input integer nn, input integer tl, input integer m2);
    integer rr;
    begin
        act_word = 0;
        for (rr = 0; rr < row; rr = rr + 1)
            if (m2) act_word[rr*bw +: bw] = {X[nn][rr+8][1:0], X[nn][rr][1:0]};
            else    act_word[rr*bw +: bw] = X[nn][tl*8 + rr];
    end
endfunction

// weight word t of kernel kk: 4-bit mode -> 8 words, word t = column t
//                             2-bit mode -> 16 words, word 2c = W[c][r], 2c+1 = W[c][r+8]
function [row*bw-1:0] wgt_word(input integer kk, input integer tt, input integer tl, input integer m2);
    integer rr;
    begin
        wgt_word = 0;
        for (rr = 0; rr < row; rr = rr + 1)
            if (m2) wgt_word[rr*bw +: bw] = W[kk][tt/2][rr + 8*(tt%2)];
            else    wgt_word[rr*bw +: bw] = W[kk][tt][tl*8 + rr];
    end
endfunction

// MACs skipped by zero gating (zero activation OR zero weight)
// win = 1: alpha 2 windowed schedule (16 pixels nij_of(o, kij) per kij)
function integer ws_skips(input integer nt, input integer m2, input integer win);
    integer tl, kk, nn, rr, cc;
    reg [row*bw-1:0] aw;
    reg wz;
    begin
        ws_skips = 0;
        for (tl = 0; tl < nt; tl = tl + 1)
            for (kk = 0; kk < len_kij; kk = kk + 1)
                for (nn = 0; nn < (win ? len_onij : len_nij); nn = nn + 1) begin
                    aw = act_word(win ? nij_of(nn, kk) : nn, tl, m2);
                    for (rr = 0; rr < row; rr = rr + 1)
                        for (cc = 0; cc < col; cc = cc + 1) begin
                            wz = m2 ? (W[kk][cc][rr] == 0 && W[kk][cc][rr+8] == 0)
                                    : (W[kk][cc][tl*8 + rr] == 0);
                            if (aw[rr*bw +: bw] == 0 || wz) ws_skips = ws_skips + 1;
                        end
                end
    end
endfunction

function integer os_skips(input integer dummy);
    integer pp, tt, rr, cc;
    begin
        os_skips = 0;
        for (pp = 0; pp < 2; pp = pp + 1)
            for (tt = 0; tt < OS_LEN; tt = tt + 1)
                for (rr = 0; rr < row; rr = rr + 1)
                    for (cc = 0; cc < col; cc = cc + 1)
                        if (os_act[pp][tt][rr*bw +: bw] == 0 || os_wgt[tt][cc*bw +: bw] == 0)
                            os_skips = os_skips + 1;
    end
endfunction

// zero activation lanes the array will see in a run (per pass over all kij)
function integer zero_lanes(input integer nt, input integer m2);
    integer tl, nn, rr;
    reg [row*bw-1:0] w;
    begin
        zero_lanes = 0;
        for (tl = 0; tl < nt; tl = tl + 1)
            for (nn = 0; nn < len_nij; nn = nn + 1) begin
                w = act_word(nn, tl, m2);
                for (rr = 0; rr < row; rr = rr + 1)
                    if (w[rr*bw +: bw] == 0) zero_lanes = zero_lanes + 1;
            end
    end
endfunction

// zero activation lanes the array sees over all kij in the windowed schedule
function integer win_zero_lanes(input integer nt, input integer m2);
    integer tl, kk, oo, rr;
    reg [row*bw-1:0] w;
    begin
        win_zero_lanes = 0;
        for (tl = 0; tl < nt; tl = tl + 1)
            for (kk = 0; kk < len_kij; kk = kk + 1)
                for (oo = 0; oo < len_onij; oo = oo + 1) begin
                    w = act_word(nij_of(oo, kk), tl, m2);
                    for (rr = 0; rr < row; rr = rr + 1)
                        if (w[rr*bw +: bw] == 0) win_zero_lanes = win_zero_lanes + 1;
                end
    end
endfunction

// zero weights of the current dataset (8 channels, 4-bit layer)
function integer zero_wgts(input integer dummy);
    integer kk, cc, ii;
    begin
        zero_wgts = 0;
        for (kk = 0; kk < len_kij; kk = kk + 1)
            for (cc = 0; cc < col; cc = cc + 1)
                for (ii = 0; ii < row; ii = ii + 1)
                    if (W[kk][cc][ii] == 0) zero_wgts = zero_wgts + 1;
    end
endfunction

// ---------------------------------------------------------------- file reader
reg [127:0] file_buf [0:255];
reg [8*200-1:0] line;
integer fd, rc, nlines;
reg [127:0] val;

function [7:0] first_char(input [8*200-1:0] str);
    integer k;
    reg found;
    begin
        first_char = 0; found = 0;
        for (k = 199; k >= 0; k = k - 1)
            if (!found && str[k*8 +: 8] != 0 && str[k*8 +: 8] != " " &&
                str[k*8 +: 8] != "\t" && str[k*8 +: 8] != "\n" && str[k*8 +: 8] != "\r") begin
                first_char = str[k*8 +: 8]; found = 1;
            end
    end
endfunction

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
        if (rc > 0 && first_char(line) != "#" && first_char(line) != 0) begin
            rc = $sscanf(line, "%b", val);
            if (rc == 1) begin
                file_buf[count] = val;
                count = count + 1;
            end
        end
    end
    $fclose(fd);
end
endtask

// same, but a missing file is not fatal: count = -1
task try_read_bin_file(input [8*256-1:0] fname, input integer max, output integer count);
begin
    fd = $fopen(fname, "r");
    if (fd == 0)
        count = -1;
    else begin
        $fclose(fd);
        read_bin_file(fname, max, count);
    end
end
endtask

// ---------------------------------------------------------------- dataset setup
task load_files;
    reg [bw*row-1:0] wd;
begin
    if (!$value$plusargs("ACT=%s", act_file)) act_file = "../software/activation.txt";
    if (!$value$plusargs("WGT=%s", wgt_file)) wgt_file = "../software/weight.txt";
    if (!$value$plusargs("OUT=%s", out_file)) out_file = "../software/out.txt";
    ds = 0; icn = row;

    read_bin_file(act_file, len_nij, nlines);
    if (nlines != len_nij) begin $display("FATAL: %0s has %0d data lines", act_file, nlines); $finish; end
    for (n = 0; n < len_nij; n = n + 1)
        for (r = 0; r < row; r = r + 1)
            X[n][r] = file_buf[n][r*bw +: bw];

    read_bin_file(wgt_file, len_kij*col, nlines);
    if (nlines != len_kij*col) begin $display("FATAL: %0s has %0d data lines", wgt_file, nlines); $finish; end
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (r = 0; r < row; r = r + 1)
                W[kij][c][r] = file_buf[kij*col + c][r*bw +: bw];

    read_bin_file(out_file, len_onij, nlines);
    if (nlines != len_onij) begin $display("FATAL: %0s has %0d data lines", out_file, nlines); $finish; end
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            got = file_buf[o][c*psum_bw +: psum_bw];
            file_out[o][c] = got;
        end
end
endtask

// random 8-channel 4-bit layer: zero padding border, about half of the interior
// activations 0, about a quarter of the weights 0 (exercises both kinds of gating)
task gen_rand4;
    integer v;
begin
    ds = 0; icn = row;
    for (n = 0; n < len_nij; n = n + 1)
        for (ic = 0; ic < ICMAX; ic = ic + 1) begin
            v = $random(seed);
            if (ic >= row || n / ni_dim == 0 || n / ni_dim == ni_dim-1 || n % ni_dim == 0 || n % ni_dim == ni_dim-1)
                X[n][ic] = 0;
            else
                X[n][ic] = v[8] ? v[3:0] : 4'd0;
        end
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (ic = 0; ic < ICMAX; ic = ic + 1) begin
                v = $random(seed);
                W[kij][c][ic] = (ic >= row || v[9:8] == 2'b00) ? 4'sd0 : (v[3:0] - 8);   // -8..7
            end
end
endtask

// random 16-channel 2-bit layer (minor alpha 3)
task gen_synth;
    integer v;
begin
    ds = 1; icn = ICMAX;
    for (n = 0; n < len_nij; n = n + 1)
        for (ic = 0; ic < ICMAX; ic = ic + 1) begin
            v = $random(seed);
            if (n / ni_dim == 0 || n / ni_dim == ni_dim-1 || n % ni_dim == 0 || n % ni_dim == ni_dim-1)
                X[n][ic] = 0;                                   // zero padding border
            else
                X[n][ic] = v & 3;                               // 2-bit activation
        end
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (c = 0; c < col; c = c + 1)
            for (ic = 0; ic < ICMAX; ic = ic + 1) begin
                v = $random(seed);
                W[kij][c][ic] = ((v & 15) % 15) - 7;            // -7..7
            end
end
endtask

// conv golden over all icn channels
task compute_golden;
begin
    max_relu = 0;
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            s = 0;
            for (kij = 0; kij < len_kij; kij = kij + 1)
                for (ic = 0; ic < icn; ic = ic + 1) begin
                    xv = X[nij_of(o, kij)][ic]; wv = W[kij][c][ic];   // integers: signed multiply
                    s = s + xv * wv;
                end
            raw_gold[o][c] = s;
            out_gold[o][c] = (s < 0) ? 0 : s;
            if (out_gold[o][c] > max_relu) max_relu = out_gold[o][c];
        end
end
endtask

// per-tile psums for a run (1 tile = all icn channels, 2 tiles = 8 + 8)
task compute_psum(input integer nt);
    integer lo, hi;
begin
    for (tile = 0; tile < nt; tile = tile + 1) begin
        lo = (nt == 1) ? 0 : tile*row;
        hi = (nt == 1) ? icn : tile*row + row;
        for (kij = 0; kij < len_kij; kij = kij + 1)
            for (n = 0; n < len_nij; n = n + 1)
                for (c = 0; c < col; c = c + 1) begin
                    s = 0;
                    for (ic = lo; ic < hi; ic = ic + 1) begin
                        xv = X[n][ic]; wv = W[kij][c][ic];
                        s = s + xv * wv;
                    end
                    psum_run[tile][kij][n][c] = s;
                end
    end
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            s = 0;
            for (kij = 0; kij < len_kij; kij = kij + 1) begin
                if (nt == 1) s = s + psum_run[0][kij][nij_of(o, kij)][c];
                part_gold[kij][o][c] = s;
            end
        end
end
endtask

task build_os_streams;
begin
    for (kij = 0; kij < len_kij; kij = kij + 1)
        for (ic = 0; ic < row; ic = ic + 1) begin
            t = kij*row + ic;
            for (c = 0; c < col; c = c + 1)
                os_wgt[t][c*bw +: bw] = W[kij][c][ic];
            for (p = 0; p < 2; p = p + 1)
                for (r = 0; r < row; r = r + 1)
                    os_act[p][t][r*bw +: bw] = X[nij_of(p*row + r, kij)][ic];
        end
    zOS = 0;
    for (p = 0; p < 2; p = p + 1)
        for (t = 0; t < OS_LEN; t = t + 1)
            for (r = 0; r < row; r = r + 1)
                if (os_act[p][t][r*bw +: bw] == 0) zOS = zOS + 1;
end
endtask

// M / 2^S from the ratio (largest S that keeps M in 8 bits), then the goldens
task set_requant(input real ratio, input integer q2b);
    real pw;
    integer mm, sh;
begin
    rq_ratio = ratio; rq_q2b = q2b;
    rq_S = 0; rq_M = 0; pw = 1.0;
    for (sh = 0; sh < 32; sh = sh + 1) begin
        mm = $rtoi(ratio * pw + 0.5);
        if (mm <= 255 && mm >= 1) begin rq_S = sh; rq_M = mm; end
        pw = pw * 2.0;
    end
    rq_goldens;
end
endtask

// goldens for the current rq_M / rq_S / rq_q2b / rq_ratio
//   q_gold  : the hardware integer formula (exact check)
//   qm_gold : model codes min(round_half_even(ReLU * ratio), qmax); replaced by
//             out_requant.txt when the notebook's export is used
task rq_goldens;
    integer qmax, mm, sh;
begin
    qmax = rq_q2b ? 3 : 15;
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            s = (out_gold[o][c] * rq_M + ((rq_S == 0) ? 0 : (1 << (rq_S - 1)))) >>> rq_S;
            q_gold[o][c]  = (s > qmax) ? qmax : s;
            s = round_even(out_gold[o][c] * rq_ratio);
            qm_gold[o][c] = (s > qmax) ? qmax : s;
        end
    ds_ratio[ds] = rq_ratio; ds_M[ds] = rq_M; ds_S[ds] = rq_S; ds_q2b[ds] = rq_q2b;
    mm = 0; sh = 0;
    for (o = 0; o < len_onij; o = o + 1)
        for (c = 0; c < col; c = c + 1) begin
            if (q_gold[o][c] == 0)    mm = mm + 1;
            if (q_gold[o][c] == qmax) sh = sh + 1;
        end
    $display("requant golden codes: %0d / %0d are 0, %0d clamp at %0d, the rest in between",
             mm, len_onij*col, sh, qmax);
    $display("requant (dataset %0s): ratio %0.6f -> M = %0d, S = %0d (M/2^S = %0.6f), qmax = %0d",
             ds ? "rand-2b" : "rand-4b", rq_ratio, rq_M, rq_S, rq_M * 1.0 / (2.0 ** rq_S), qmax);
end
endtask

// requant from the notebook export: requant.txt = {q2b, S, M}, out_requant.txt =
// the codes features[30] computes (16 lines x 8 lanes x 4 bits, lane c = channel c)
reg [8*256-1:0] rq_file, qout_file;
integer rq_src;                       // 0 placeholder, 1 +RQ_RATIO, 2 notebook files
task rq_from_files(output integer ok);
    integer nl, qmax;
begin
    ok = 0;
    if (!$value$plusargs("RQ=%s", rq_file))     rq_file   = "../software/requant.txt";
    if (!$value$plusargs("QOUT=%s", qout_file)) qout_file = "../software/out_requant.txt";
    try_read_bin_file(rq_file, 1, nl);
    if (nl == 1) begin
        rq_M = file_buf[0][7:0]; rq_S = file_buf[0][12:8]; rq_q2b = file_buf[0][13];
        rq_ratio = rq_M * 1.0 / (2.0 ** rq_S);
        try_read_bin_file(qout_file, len_onij, nl);
        if (nl != len_onij) begin
            $display("ERROR: %0s found but %0s has %0d code lines (expected %0d)",
                     rq_file, qout_file, nl, len_onij);
            errors = errors + 1;
        end else begin
            $display("requant from notebook export: %0s (M %0d, S %0d) and %0s", rq_file, rq_M, rq_S, qout_file);
            rq_goldens;
            qmax = rq_q2b ? 3 : 15;
            for (o = 0; o < len_onij; o = o + 1)
                for (c = 0; c < col; c = c + 1) begin
                    qm_gold[o][c] = file_buf[o][c*bw +: bw];
                    if (qm_gold[o][c] > qmax) begin
                        errors = errors + 1;
                        $display("ERROR: %0s o %0d col %0d code %0d above %0d", qout_file, o, c, qm_gold[o][c], qmax);
                    end
                end
            ok = 1;
        end
    end
end
endtask

// requant config word {q2b, S, M} from a file; the model codes are the float
// formula with ratio = M / 2^S (no separate golden-code file)
task rq_from_cfg(input [8*256-1:0] fname, input integer exp_q2b);
    integer nl;
begin
    read_bin_file(fname, 1, nl);
    if (nl != 1) begin $display("FATAL: %0s has no config word", fname); $finish; end
    rq_M = file_buf[0][7:0]; rq_S = file_buf[0][12:8]; rq_q2b = file_buf[0][13];
    rq_ratio = rq_M * 1.0 / (2.0 ** rq_S);
    checks = checks + 1;
    if (rq_q2b != exp_q2b) begin
        errors = errors + 1;
        $display("RQ ERROR: %0s has q2b = %0d, this dataset needs %0d", fname, rq_q2b, exp_q2b);
    end
    $display("requant config from %0s", fname);
    rq_goldens;
end
endtask

// does a text file contain the word PLACEHOLDER (in a comment)?
function has_placeholder(input [8*200-1:0] ln);
    integer k;
    begin
        has_placeholder = 0;
        for (k = 0; k <= 200 - 11; k = k + 1)
            if (ln[k*8 +: 88] == "PLACEHOLDER") has_placeholder = 1;
    end
endfunction

task file_placeholder(input [8*256-1:0] fname, output integer ph);
begin
    ph = 0;
    fd = $fopen(fname, "r");
    if (fd != 0) begin
        while (!$feof(fd)) begin
            line = 0;
            rc = $fgets(line, fd);
            if (rc > 0 && has_placeholder(line)) ph = 1;
        end
        $fclose(fd);
    end
end
endtask

// ---------------------------------------------------------------- data movers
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

// alpha 2 window: 16 reads with win_rd (inst[44]) set and A_xmem held at the
// tile base; xmem_agen in core.v supplies base + nij_of(o, kij), o = 0..15
integer agen_base;
task xmem_to_l0_win(input integer tl, input integer kk);
begin
    agen_base = act_base + tl*len_nij;
    for (t = 0; t < len_onij + 1; t = t + 1) begin
        tick;
        if (t < len_onij) begin CEN_xmem = 0; WEN_xmem = 1; A_xmem = act_base + tl*len_nij; win_rd = 1; end
        else              begin CEN_xmem = 1; WEN_xmem = 1; win_rd = 0; end
        l0_wr = (t > 0);
    end
    tick; l0_wr = 0; A_xmem = 0;
end
endtask

// address generator monitor: every windowed read must hit base + nij_of(k, kij)
integer agen_k = 0, agen_rds, e_addr;
always @(posedge clk) begin
    if (reset)
        agen_k = 0;
    else if (win_rd_q && !CEN_xmem_q && WEN_xmem_q) begin
        e_addr = agen_base + nij_of(agen_k % len_onij, kij_q);
        checks = checks + 1;
        if (core_instance.xmem_addr !== e_addr[10:0]) begin
            errors = errors + 1;
            $display("[%0t] AGEN ERROR kij %0d read %0d: XMEM address %0d expected %0d",
                     $time, kij_q, agen_k, core_instance.xmem_addr, e_addr);
        end
        agen_k   = agen_k + 1;
        agen_rds = agen_rds + 1;
    end
end

task xmem_to_ififo(input [10:0] base, input integer len);
begin
    for (t = 0; t < len + 1; t = t + 1) begin
        tick;
        if (t < len) begin CEN_xmem = 0; WEN_xmem = 1; A_xmem = base + t; end
        else         begin CEN_xmem = 1; WEN_xmem = 1; end
        ififo_wr = (t > 0);
    end
    tick; ififo_wr = 0; A_xmem = 0;
end
endtask

task ofifo_to_pmem(input [10:0] base, input integer len);
begin
    for (t = 0; t < len + 1; t = t + 1) begin
        tick;
        ofifo_rd = (t < len);
        if (t > 0) begin CEN_pmem = 0; WEN_pmem = 0; A_pmem = base + t - 1; end
    end
    tick; CEN_pmem = 1; WEN_pmem = 1; A_pmem = 0; ofifo_rd = 0;
end
endtask

// requant config: write {q2b, S, M} to XMEM, read it back, latch with rq_cfg
task rq_load;
begin
    tick; D_xmem = 0; D_xmem[13] = rq_q2b[0]; D_xmem[12:8] = rq_S[4:0]; D_xmem[7:0] = rq_M[7:0];
          WEN_xmem = 0; CEN_xmem = 0; A_xmem = CFG_ADDR;
    tick; WEN_xmem = 1; CEN_xmem = 0; A_xmem = CFG_ADDR;
    tick; CEN_xmem = 1; A_xmem = 0; rq_cfg = 1;
    tick; rq_cfg = 0;
    tick;
    checks = checks + 1;
    if (core_instance.corelet_instance.sfp_instance.rq_m   !== rq_M[7:0] ||
        core_instance.corelet_instance.sfp_instance.rq_s   !== rq_S[4:0] ||
        core_instance.corelet_instance.sfp_instance.rq_q2b !== rq_q2b[0]) begin
        errors = errors + 1;
        $display("[%0t] RQ ERROR: config not loaded (M %0d S %0d q2b %0d)", $time,
                 core_instance.corelet_instance.sfp_instance.rq_m,
                 core_instance.corelet_instance.sfp_instance.rq_s,
                 core_instance.corelet_instance.sfp_instance.rq_q2b);
    end
end
endtask

// ---------------------------------------------------------------- PE weight check
// After every WS load, every PE must hold its weight (and 2nd weight in 2-bit mode)
event   chk_load;
integer chk_k, chk_ic0, chk_m2b;

// ---------------------------------------------------------------- one WS kernel pass
task ws_kernel(input integer k, input integer tl, input integer m2, input integer win);
    integer nw, nx;
begin
    do_reset;
    nw = m2 ? 2*col : col;
    for (t = 0; t < nw; t = t + 1) begin
        tick; D_xmem = wgt_word(k, t, tl, m2); WEN_xmem = 0; CEN_xmem = 0; A_xmem = W_BASE + t;
    end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

    xmem_to_l0(W_BASE, nw);
    tick; l0_rd = 1; load = 1;
    repeat ((m2 ? 3*col : 2*col) - 1) tick;     // last PE captures at 2(c) / 3(c)+1
    load = 0; l0_rd = 0;
    repeat (row + col + 4) tick;
    chk_k = k; chk_ic0 = m2 ? 0 : tl*row; chk_m2b = m2;
    -> chk_load;

    // alpha 2 window: only the 16 pixels that land on an output for this kij
    nx = win ? len_onij : len_nij;
    if (win) xmem_to_l0_win(tl, k);
    else     xmem_to_l0(act_base + tl*len_nij, len_nij);
    tick; l0_rd = 1; execute = 1;
    repeat (nx) tick;
    l0_rd = 0; execute = 0;
    repeat (row + col + 4) tick;
end
endtask

// ---------------------------------------------------------------- PMEM monitor
integer mc;
reg signed [psum_bw-1:0] m_got, m_exp;
integer xmem_reads, ofifo_wrs;
always @(posedge clk) begin
    if (CEN_xmem_q == 1'b0 && WEN_xmem_q == 1'b1)
        xmem_reads = xmem_reads + 1;
    if (!reset && core_instance.corelet_instance.mac_valid[0] === 1'b1)
        ofifo_wrs = ofifo_wrs + 1;
    if (!reset && CEN_pmem_q == 1'b0 && WEN_pmem_q == 1'b1)
        pmem_reads = pmem_reads + 1;
    if (!reset && CEN_pmem_q == 1'b0 && WEN_pmem_q == 1'b0) begin
        pmem_writes = pmem_writes + 1;
        for (mc = 0; mc < col; mc = mc + 1) begin
            m_got = core_instance.pmem_in[mc*psum_bw +: psum_bw];
            if (pm_final) m_exp = raw_gold[A_pmem_q][mc];
            else          m_exp = psum_run[A_pmem_q / (len_kij*len_nij)]
                                          [(A_pmem_q % (len_kij*len_nij)) / len_nij]
                                          [A_pmem_q % len_nij][mc];
            checks = checks + 1;
            if (m_got !== m_exp) begin
                errors = errors + 1;
                $display("[%0t] PMEM write ERROR addr %0d col %0d: got %0d expected %0d",
                         $time, A_pmem_q, mc, m_got, m_exp);
            end
        end
    end
end

// ---------------------------------------------------------------- alpha 2 pop monitor
integer a2_pops, a2_keeps, a2_kij;
integer e_nij, e_o;
reg     a2_mon = 0;
reg signed [psum_bw-1:0] pm_got, pm_exp;
always @(posedge clk) begin
    if (a2_mon && !reset && core_instance.corelet_instance.acc_pop) begin
        // windowed schedule: pop number = output pixel, its input pixel is nij_of(o, kij)
        e_o    = a2_pops;
        e_nij  = nij_of(e_o, a2_kij);
        checks = checks + 1;
        if (core_instance.corelet_instance.acc_o_idx !== e_o[3:0]) begin
            errors = errors + 1;
            $display("[%0t] A2 MAP ERROR kij %0d pop %0d: o_idx %0d", $time, a2_kij, a2_pops,
                     core_instance.corelet_instance.acc_o_idx);
        end
        for (mc = 0; mc < col; mc = mc + 1) begin
            pm_got = core_instance.corelet_instance.ofifo_out[mc*psum_bw +: psum_bw];
            pm_exp = psum_run[0][a2_kij][e_nij][mc];
            checks = checks + 1;
            if (pm_got !== pm_exp) begin
                errors = errors + 1;
                $display("[%0t] A2 POP ERROR kij %0d o %0d (nij %0d) col %0d: got %0d expected %0d",
                         $time, a2_kij, a2_pops, e_nij, mc, pm_got, pm_exp);
            end
        end
        a2_keeps = a2_keeps + 1;
        a2_pops = a2_pops + 1;
    end
end

// ---------------------------------------------------------------- per-PE monitor
// gating activity + invariants (minor alpha 2) and weight-register check (minor alpha 3)
integer mac_ops, mac_gated, a_loads, c_loads, tg_a, tg_p, tg_c;
integer mac_skip, mac_wskip;                 // zero gating: all skipped MACs, weight-only skips
integer st_sk [0:NRUN-1], st_ws [0:NRUN-1];
reg     mon_on = 0;

function integer popc(input [15:0] v);
    integer k;
    begin
        popc = 0;
        for (k = 0; k < 16; k = k + 1) popc = popc + (v[k] === 1'b1);
    end
endfunction

genvar gr, gc;
generate
for (gr = 1; gr <= row; gr = gr + 1) begin : mon_r
    for (gc = 1; gc <= col; gc = gc + 1) begin : mon_c
        wire [bw-1:0]      aq  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.a_q;
        wire [bw-1:0]      bq  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.b_q;
        wire [bw-1:0]      b2q = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.b2_q;
        wire [bw-1:0]      oe  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.out_e;
        wire [2*bw:0]      pr  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.mac_instance.product;
        wire [psum_bw-1:0] cq  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.c_q;
        wire [1:0]         iq  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.inst_q;
        wire               zq  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.zero_q;
        wire               al  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.a_load;
        wire               cl  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.c_load;
        wire               md  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.mode;
        wire               sk  = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.skip;
        wire [psum_bw-1:0] osv = core_instance.corelet_instance.mac_array_instance.row_num[gr].mac_row_instance.col_num[gc].mac_tile_instance.out_s;
        reg [bw-1:0]      a_prev = 0;
        reg [2*bw:0]      p_prev = 0;
        reg [psum_bw-1:0] c_prev = 0;
        reg               pv = 0;
        reg [bw-1:0]      w_exp;

        always @(posedge clk) begin
            if (reset)
                pv = 0;
            else if (mon_on) begin
                if (pv) begin
                    tg_a = tg_a + popc(aq ^ a_prev);
                    tg_p = tg_p + popc(pr ^ p_prev);
                    tg_c = tg_c + popc(cq ^ c_prev);
                end
                if (al) a_loads = a_loads + 1;
                if (md && cl) c_loads = c_loads + 1;
                if (iq[1]) begin
                    mac_ops = mac_ops + 1;
                    if (sk) begin
                        mac_skip = mac_skip + 1;
                        if (!zq) begin
                            // weight-only skip: the product it replaces must really be 0
                            mac_wskip = mac_wskip + 1;
                            checks = checks + 1;
                            if (pr !== 0 || (!md && osv !== cq)) begin
                                errors = errors + 1;
                                $display("[%0t] ZW ERROR PE(%0d,%0d): weight skip with product %0d, out_s %0d, c_q %0d",
                                         $time, gr-1, gc-1, pr, osv, cq);
                            end
                        end
                    end
                    if (zq) begin
                        mac_gated = mac_gated + 1;
                        checks = checks + 1;
                        if (oe !== {bw{1'b0}} || (pv && aq !== a_prev)) begin
                            errors = errors + 1;
                            $display("[%0t] ZG ERROR PE(%0d,%0d): gated MAC with out_e %0d, a_q %0d -> %0d",
                                     $time, gr-1, gc-1, oe, a_prev, aq);
                        end
                    end
                end
                pv = 1;
            end
            a_prev = aq; p_prev = pr; c_prev = cq;
        end

        always @(chk_load) begin
            w_exp  = W[chk_k][gc-1][chk_ic0 + gr-1];
            checks = checks + 1;
            if (bq !== w_exp) begin
                errors = errors + 1;
                $display("[%0t] LOAD ERROR PE(%0d,%0d) kij %0d: b_q %0d expected %0d",
                         $time, gr-1, gc-1, chk_k, bq, w_exp);
            end
            if (chk_m2b) begin
                w_exp  = W[chk_k][gc-1][gr-1 + row];
                checks = checks + 1;
                if (b2q !== w_exp) begin
                    errors = errors + 1;
                    $display("[%0t] LOAD ERROR PE(%0d,%0d) kij %0d: b2_q %0d expected %0d",
                             $time, gr-1, gc-1, chk_k, b2q, w_exp);
                end
            end
        end
    end
end
endgenerate

// ---------------------------------------------------------------- SFU readout
task check_sfp(input integer o_idx);
    integer bad, qg, dq;
begin
    bad = 0;
    for (c = 0; c < col; c = c + 1) begin
        got  = sfp_out[c*psum_bw +: psum_bw];
        expv = out_gold[o_idx][c];
        qg   = sfp_q_out[c*bw +: bw];
        res_out[run_id][o_idx][c] = got;
        res_raw[run_id][o_idx][c] = sfp_raw[c];
        res_q[run_id][o_idx][c]   = qg;
        checks = checks + 2;
        if (got !== expv) begin
            bad = 1; errors = errors + 1;
            $display("   col %0d: sfp_out %0d expected %0d", c, got, expv);
        end
        if (qg !== q_gold[o_idx][c]) begin
            bad = 1; errors = errors + 1;
            $display("   col %0d: sfp_q_out %0d expected %0d (M/2^S formula)", c, qg, q_gold[o_idx][c]);
        end
        dq = qg - qm_gold[o_idx][c];
        if (dq != 0) rq_diff = rq_diff + 1;
        if (dq > 1 || dq < -1) begin
            bad = 1; errors = errors + 1;
            $display("   col %0d: sfp_q_out %0d vs model %0d differs by more than 1", c, qg, qm_gold[o_idx][c]);
        end
    end
    if (bad) $display("%2d-th output featuremap ERROR", o_idx);
end
endtask

task sfu_check_one(input [10:0] addr, input integer o_idx);
begin
    tick; reset = 1;
    tick; reset = 0;
    tick; CEN_pmem = 0; WEN_pmem = 1; A_pmem = addr;
    tick; CEN_pmem = 1; acc = 1;
    tick; acc = 0;
    repeat (2) tick;
    check_sfp(o_idx);
end
endtask

// ---------------------------------------------------------------- run framing
task begin_run(input integer id, input integer fl, input integer nt, input integer m2);
begin
    run_id = id; ran[id] = 1;
    flow_r = fl; ntiles_r = nt; m2b_r = m2;
    err_base = errors; pmem_writes = 0; pmem_reads = 0; rq_diff = 0;
    mac_ops = 0; mac_gated = 0; a_loads = 0; c_loads = 0; tg_a = 0; tg_p = 0; tg_c = 0;
    mac_skip = 0; mac_wskip = 0; xmem_reads = 0; ofifo_wrs = 0; agen_rds = 0;
    compute_psum(nt);
    $display("################ %0s (zg_en = %0d) ################", run_name(id), zg);
    mon_on = 1;
    t0 = cyc;
end
endtask

task end_run;
begin
    run_cyc[run_id] = cyc - t0;
    run_pw[run_id]  = pmem_writes;
    run_pr[run_id]  = pmem_reads;
    run_rqd[run_id] = rq_diff;
    run_pass[run_id] = (flow_r == 2) ? 2 : ntiles_r * len_kij;
    mon_on = 0;
    st_ops[run_id] = mac_ops; st_g[run_id] = mac_gated; st_al[run_id] = a_loads;
    st_ta[run_id]  = tg_a;    st_tp[run_id] = tg_p;     st_cl[run_id] = c_loads;
    st_tc[run_id]  = tg_c;    st_sk[run_id] = mac_skip; st_ws[run_id] = mac_wskip;

    run_xr[run_id] = xmem_reads; run_ow[run_id] = ofifo_wrs;
    // alpha 2 (flow 1) executes the 16-pixel window per kij, the baseline all 36
    e_nx  = (flow_r == 1) ? len_onij : len_nij;
    e_ops = (flow_r == 2) ? 2*OS_LEN*row*col : ntiles_r*len_kij*e_nx*row*col;
    e_g   = (zg == 0) ? 0 : (flow_r == 2) ? col*zOS :
            (flow_r == 1) ? col*win_zero_lanes(ntiles_r, m2b_r) : len_kij*col*zero_lanes(ntiles_r, m2b_r);
    e_sk  = (zg == 0) ? 0 : (flow_r == 2) ? os_skips(0) : ws_skips(ntiles_r, m2b_r, flow_r == 1);
    if (flow_r != 2) begin
        // XMEM: 1 requant config read + per kij pass (weights + executed pixels)
        e_xr = 1 + ntiles_r*len_kij*((m2b_r ? 2*col : col) + e_nx);
        e_ow = ntiles_r*len_kij*e_nx;
        checks = checks + 1;
        if (xmem_reads != e_xr || ofifo_wrs != e_ow ||
            agen_rds != ((flow_r == 1) ? ntiles_r*len_kij*len_onij : 0)) begin
            errors = errors + 1;
            $display("A2 ERROR %0s: %0d XMEM reads (%0d generated) / %0d OFIFO writes, expected %0d / %0d",
                     run_name(run_id), xmem_reads, agen_rds, ofifo_wrs, e_xr, e_ow);
        end
    end
    checks = checks + 1;
    if (mac_skip != e_sk) begin
        errors = errors + 1;
        $display("ZW ERROR %0s: %0d MACs skipped, expected %0d", run_name(run_id), mac_skip, e_sk);
    end
    checks = checks + 1;
    if (mac_ops != e_ops || mac_gated != e_g) begin
        errors = errors + 1;
        $display("ZG ERROR %0s: %0d MAC ops / %0d gated, expected %0d / %0d",
                 run_name(run_id), mac_ops, mac_gated, e_ops, e_g);
    end
    if (flow_r == 2) begin
        checks = checks + 1;
        if (c_loads != e_ops - e_sk) begin
            errors = errors + 1;
            $display("ZG ERROR %0s: %0d c_q writes, expected %0d", run_name(run_id), c_loads, e_ops - e_sk);
        end
    end
    run_err[run_id] = errors - err_base;
    $display("%0s: %0s, %0d cycles, %0d MAC ops (%0d activation-gated, %0d skipped incl. %0d zero-weight only)", run_name(run_id),
             run_err[run_id] ? "FAIL" : "PASS", run_cyc[run_id], mac_ops, mac_gated, mac_skip, mac_wskip);
end
endtask

// ================================================================ WS run
//   fl 0 = baseline (OFIFO -> PMEM, SFU accumulates), 1 = alpha 2 (on-the-fly)
//   nt input-channel tiles (1 or 2), m2 = 2-bit activation mode
task run_ws(input integer id, input integer fl, input integer nt, input integer m2);
begin
    mode = 0; otf = (fl == 1); a2b = m2; pm_final = (fl == 1);
    act_base = (fl == 1) ? A2_BASE : 0;
    do_reset;
    begin_run(id, fl, nt, m2);
    rq_load;

    for (tile = 0; tile < nt; tile = tile + 1)
        for (n = 0; n < len_nij; n = n + 1) begin
            tick; D_xmem = act_word(n, tile, m2); WEN_xmem = 0; CEN_xmem = 0; A_xmem = act_base + tile*len_nij + n;
        end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

    for (tile = 0; tile < nt; tile = tile + 1)
        for (kij = 0; kij < len_kij; kij = kij + 1) begin
            kij_i = kij;
            if (fl == 1) begin a2_kij = kij; a2_pops = 0; a2_keeps = 0; a2_mon = 1; end
            ws_kernel(kij, tile, m2, fl == 1);
            a2_mon = 0;
            if (fl == 0) begin
                if (ofifo_valid !== 1'b1) begin
                    errors = errors + 1;
                    $display("[%0t] BASE ERROR kij %0d: ofifo_valid low after execution", $time, kij);
                end
                ofifo_to_pmem((tile*len_kij + kij)*len_nij, len_nij);
                repeat (3) tick;
                if (ofifo_valid !== 1'b0) begin
                    errors = errors + 1;
                    $display("[%0t] BASE ERROR kij %0d: ofifo_valid high after drain", $time, kij);
                end
            end else begin
                if (ofifo_valid !== 1'b0 || a2_pops != len_onij || a2_keeps != len_onij) begin
                    errors = errors + 1;
                    $display("[%0t] A2 ERROR kij %0d: %0d pops / %0d kept, ofifo_valid %b",
                             $time, kij, a2_pops, a2_keeps, ofifo_valid);
                end
                for (o = 0; o < len_onij; o = o + 1)
                    for (c = 0; c < col; c = c + 1) begin
                        got = core_instance.corelet_instance.psum_acc_instance.buf_q[o][c*psum_bw +: psum_bw];
                        checks = checks + 1;
                        if (got !== part_gold[kij][o][c]) begin
                            errors = errors + 1;
                            $display("[%0t] A2 BUF ERROR kij %0d o %0d col %0d: got %0d expected %0d",
                                     $time, kij, o, c, got, part_gold[kij][o][c]);
                        end
                    end
            end
        end

    if (fl == 0) begin
        if (pmem_writes != nt*len_kij*len_nij) begin
            errors = errors + 1;
            $display("BASE ERROR: %0d PMEM writes, expected %0d", pmem_writes, nt*len_kij*len_nij);
        end
        for (o = 0; o < len_onij; o = o + 1) begin
            tick; reset = 1;
            tick; reset = 0;
            for (j = 0; j < nt*len_kij + 1; j = j + 1) begin
                tick;
                if (j < nt*len_kij) begin
                    CEN_pmem = 0; WEN_pmem = 1;
                    A_pmem = j*len_nij + nij_of(o, j % len_kij);   // j = tile*9 + kij
                end else begin CEN_pmem = 1; WEN_pmem = 1; end
                acc = (j > 0);
            end
            tick; acc = 0;
            repeat (2) tick;
            check_sfp(o);
        end
    end else begin
        if (pmem_writes != 0) begin
            errors = errors + 1;
            $display("A2 ERROR: %0d PMEM writes during compute", pmem_writes);
        end
        for (o = 0; o < len_onij; o = o + 1) begin
            tick; CEN_pmem = 0; WEN_pmem = 0; A_pmem = o; acc_wb = 1;
        end
        tick; CEN_pmem = 1; WEN_pmem = 1; A_pmem = 0; acc_wb = 0;
        tick;
        for (o = 0; o < len_onij; o = o + 1)
            sfu_check_one(o, o);
    end
    otf = 0; a2b = 0;
    end_run;
end
endtask

// ================================================================ OS run (files dataset)
task run_os(input integer id);
begin
    mode = 1; otf = 0; a2b = 0; pm_final = 1;
    do_reset;
    begin_run(id, 2, 1, 0);
    rq_load;

    for (t = 0; t < OS_LEN; t = t + 1) begin
        tick; D_xmem = os_wgt[t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = W_BASE + t;
    end
    tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

    for (p = 0; p < 2; p = p + 1) begin
        if (p > 0) do_reset;
        for (t = 0; t < OS_LEN; t = t + 1) begin
            tick; D_xmem = os_act[p][t]; WEN_xmem = 0; CEN_xmem = 0; A_xmem = t;
        end
        tick; WEN_xmem = 1; CEN_xmem = 1; A_xmem = 0;

        xmem_to_ififo(W_BASE, OS_PRE);
        xmem_to_l0(11'd0, OS_PRE);

        for (t = 0; t < OS_LEN + 1; t = t + 1) begin
            tick;
            execute  = (t < OS_LEN);
            l0_rd    = (t < OS_LEN);
            ififo_rd = (t < OS_LEN);
            if (t < OS_REF) begin
                CEN_xmem = 0; WEN_xmem = 1; A_xmem = W_BASE + OS_PRE + t;
            end else if (t < 2*OS_REF) begin
                CEN_xmem = 0; WEN_xmem = 1; A_xmem = OS_PRE + (t - OS_REF);
            end else begin
                CEN_xmem = 1; WEN_xmem = 1; A_xmem = 0;
            end
            ififo_wr = (t >= 1)          && (t <= OS_REF);
            l0_wr    = (t >= OS_REF + 1) && (t <= 2*OS_REF);
        end
        execute = 0; l0_rd = 0; ififo_rd = 0; ififo_wr = 0; l0_wr = 0;

        repeat (row + col + 4) tick;
        tick; load = 1;
        repeat (row) tick;
        load = 0;
        repeat (2) tick;
        if (ofifo_valid !== 1'b1) begin
            errors = errors + 1;
            $display("[%0t] OS ERROR pass %0d: ofifo_valid low after drain", $time, p);
        end
        ofifo_to_pmem(p*row, row);
        repeat (3) tick;
    end
    if (pmem_writes != len_onij) begin
        errors = errors + 1;
        $display("OS ERROR: %0d PMEM writes, expected %0d", pmem_writes, len_onij);
    end
    for (o = 0; o < len_onij; o = o + 1)
        sfu_check_one(o, o);
    end_run;
end
endtask

// ================================================================ compare / report
function real pct(input integer num, input integer den);
    pct = (den == 0) ? 0.0 : 100.0 * num / den;
endfunction

function [8*15-1:0] run_name(input integer id);
    case (id)
        0: run_name = "WS base";
        1: run_name = "WS a2";
        2: run_name = "OS";
        3: run_name = "WS base +ZG";
        4: run_name = "WS a2 +ZG";
        5: run_name = "OS +ZG";
        6: run_name = "4b WS base x2t";
        7: run_name = "2b WS base";
        8: run_name = "2b WS a2";
        default: run_name = "2b WS a2 +ZG";
    endcase
endfunction

task compare_group(input integer lo, input integer hi);
    integer ref_id, raw_d, out_d, q_d;
begin
    ref_id = -1;
    for (a = lo; a <= hi; a = a + 1)
        if (ran[a] && ref_id < 0) ref_id = a;
    for (a = lo; a <= hi; a = a + 1)
        if (ran[a] && a != ref_id) begin
            raw_d = 0; out_d = 0; q_d = 0;
            for (o = 0; o < len_onij; o = o + 1)
                for (c = 0; c < col; c = c + 1) begin
                    if (res_raw[a][o][c] != res_raw[ref_id][o][c]) raw_d = raw_d + 1;
                    if (res_out[a][o][c] != res_out[ref_id][o][c]) out_d = out_d + 1;
                    if (res_q[a][o][c]   != res_q[ref_id][o][c])   q_d   = q_d + 1;
                end
            errors = errors + raw_d + out_d + q_d;
            $display("%-15s vs %-15s: mismatches pre-ReLU %0d, ReLU %0d, requant %0d (of %0d)",
                     run_name(a), run_name(ref_id), raw_d, out_d, q_d, len_onij*col);
        end
end
endtask

task zg_pair(input integer off, input integer on);
begin
    if (ran[off] && ran[on]) begin
        checks = checks + 2;
        if (run_cyc[off] != run_cyc[on] || run_pw[off] != run_pw[on] || run_pr[off] != run_pr[on]) begin
            errors = errors + 1;
            $display("ZG ERROR %0s: gating changed cycles or PMEM traffic", run_name(off));
        end
        if (st_al[on] != st_al[off] - st_g[on]) begin
            errors = errors + 1;
            $display("ZG ERROR %0s: a_q loads %0d -> %0d, expected %0d fewer",
                     run_name(off), st_al[off], st_al[on], st_g[on]);
        end
        $display("gating on %-11s: %0d / %0d MACs gated (%0.1f%%), a_q loads %0.1f%%, product toggles %0.1f%%%0s",
                 run_name(off), st_g[on], st_ops[on], pct(st_g[on], st_ops[on]),
                 pct(st_al[on] - st_al[off], st_al[off]), pct(st_tp[on] - st_tp[off], st_tp[off]),
                 "");
        $display("                         zero weights: +%0d MACs skipped (activation or weight zero: %0d, %0.1f%%)",
                 st_ws[on], st_sk[on], pct(st_sk[on], st_ops[on]));
        if (off == 2)
            $display("                         OS c_q writes %0d -> %0d (%0.1f%%)",
                     st_cl[off], st_cl[on], pct(st_cl[on] - st_cl[off], st_cl[off]));
    end
end
endtask

task report;
begin
    $display("");
    $display("################ Comparison (same dataset => identical results) ################");
    compare_group(0, 5);
    compare_group(6, 9);

    $display("");
    $display("---------------- runs ----------------");
    $display("run              data      result   cycles   kij passes   XMEM reads   OFIFO writes   PMEM writes   PMEM reads   requant != model");
    for (a = 0; a < NRUN; a = a + 1)
        if (ran[a])
            $display("%-15s  %-8s  %-6s  %7d   %10d   %10d   %12d   %11d   %10d   %8d / %0d", run_name(a),
                     (a < 6) ? "rand-4b" : "rand-2b", run_err[a] ? "FAIL" : "PASS", run_cyc[a],
                     run_pass[a], run_xr[a], run_ow[a], run_pw[a], run_pr[a], run_rqd[a], len_onij*col);

    $display("");
    $display("---------------- per alpha ----------------");
    if (ran[0] && ran[2])
        $display("alpha 1  (OS vs WS base)          : cycles %0d -> %0d (%0.1f%% fewer), PMEM accesses %0d -> %0d",
                 run_cyc[0], run_cyc[2], pct(run_cyc[0] - run_cyc[2], run_cyc[0]),
                 run_pw[0] + run_pr[0], run_pw[2] + run_pr[2]);
    if (ran[0] && ran[1])
        $display("alpha 2  (WS a2 vs WS base)       : cycles %0d -> %0d (%0.1f%% fewer), PMEM accesses %0d -> %0d",
                 run_cyc[0], run_cyc[1], pct(run_cyc[0] - run_cyc[1], run_cyc[0]),
                 run_pw[0] + run_pr[0], run_pw[1] + run_pr[1]);
    if (ran[0] && ran[1])
        $display("alpha 2 window                    : %0d of %0d input pixels executed per kij; MAC ops %0d -> %0d, XMEM reads %0d -> %0d, OFIFO writes %0d -> %0d",
                 len_onij, len_nij, st_ops[0], st_ops[1], run_xr[0], run_xr[1], run_ow[0], run_ow[1]);
    zg_pair(0, 3);
    zg_pair(1, 4);
    zg_pair(2, 5);
    zg_pair(8, 9);
    $display("minor 1  (requant)                : rand-4b M %0d S %0d, rand-2b M %0d S %0d (2-bit codes), from %0s; sweep: %0d configs",
             ds_M[0], ds_S[0], ds_M[1], ds_S[1], "requant_test_values/", n_sweep);
    $display("                                    hardware == M/2^S formula on every pixel of every run; differences vs float model listed per run");
    if (ran[6] && ran[7])
        $display("minor 3  (2b x1 pass vs 4b x2 tiles): cycles %0d -> %0d (%0.1f%% fewer), kij passes %0d -> %0d, PMEM accesses %0d -> %0d",
                 run_cyc[6], run_cyc[7], pct(run_cyc[6] - run_cyc[7], run_cyc[6]),
                 run_pass[6], run_pass[7], run_pw[6] + run_pr[6], run_pw[7] + run_pr[7]);
    if (ran[6] && ran[8])
        $display("minor 3 + alpha 2 (2b WS a2 vs 4b x2): cycles %0d -> %0d (%0.1f%% fewer), PMEM accesses %0d -> %0d",
                 run_cyc[6], run_cyc[8], pct(run_cyc[6] - run_cyc[8], run_cyc[6]),
                 run_pw[6] + run_pr[6], run_pw[8] + run_pr[8]);
    $display("--------------------------------------------");
end
endtask

// ---------------------------------------------------------------- requant sweep
// Every config word of requant_sweep.txt is loaded through XMEM (rq_cfg) and the
// 16 finished outputs still in PMEM (last run) are re-read through the SFU:
// sfp_q_out must equal min((ReLU*M + 2^(S-1)) >> S, qmax) on every lane.
reg [8*256-1:0] rq4_file, rq2_file, sweep_file;
integer n_sweep, sw, sw_bad, qg, qe;
reg [13:0] sweep_word [0:31];
task rq_sweep;
begin
    read_bin_file(sweep_file, 32, n_sweep);
    if (n_sweep < 1) begin $display("FATAL: %0s has no config words", sweep_file); $finish; end
    for (sw = 0; sw < n_sweep; sw = sw + 1) sweep_word[sw] = file_buf[sw][13:0];
    $display("");
    $display("################ requant sweep: %0d configs from %0s on the last run's PMEM outputs ################",
             n_sweep, sweep_file);
    for (sw = 0; sw < n_sweep; sw = sw + 1) begin
        rq_M = sweep_word[sw][7:0]; rq_S = sweep_word[sw][12:8]; rq_q2b = sweep_word[sw][13];
        rq_load;
        sw_bad = 0;
        for (o = 0; o < len_onij; o = o + 1) begin
            tick; reset = 1;
            tick; reset = 0;
            tick; CEN_pmem = 0; WEN_pmem = 1; A_pmem = o;
            tick; CEN_pmem = 1; acc = 1;
            tick; acc = 0;
            repeat (2) tick;
            for (c = 0; c < col; c = c + 1) begin
                s  = (out_gold[o][c] * rq_M + ((rq_S == 0) ? 0 : (1 << (rq_S - 1)))) >>> rq_S;
                qe = (s > (rq_q2b ? 3 : 15)) ? (rq_q2b ? 3 : 15) : s;
                qg = sfp_q_out[c*bw +: bw];
                checks = checks + 1;
                if (qg !== qe) begin
                    errors = errors + 1; sw_bad = sw_bad + 1;
                    $display("   RQ SWEEP ERROR config %0d (M %0d S %0d q2b %0d) o %0d col %0d: got %0d expected %0d",
                             sw, rq_M, rq_S, rq_q2b, o, c, qg, qe);
                end
            end
        end
        $display("config %2d: q2b %0d S %2d M %3d (M/2^S = %0.6f): %0s", sw, rq_q2b, rq_S, rq_M,
                 rq_M * 1.0 / (2.0 ** rq_S), sw_bad ? "FAIL" : "PASS (128 codes)");
    end
end
endtask

// ---------------------------------------------------------------- main
initial begin
    errors = 0; checks = 0; cyc = 0; pmem_writes = 0; pmem_reads = 0;
    a2_pops = 0; a2_keeps = 0; a2_kij = 0; rq_diff = 0; n_sweep = 0;
    for (a = 0; a < NRUN; a = a + 1) begin ran[a] = 0; run_err[a] = 0; end
    if (!$value$plusargs("SEED=%d", seed)) seed = 284;
    seed0 = seed;
    if (!$value$plusargs("RQ4=%s", rq4_file))       rq4_file   = "../software/requant_test_values/requant_4b.txt";
    if (!$value$plusargs("RQ2=%s", rq2_file))       rq2_file   = "../software/requant_test_values/requant_2b.txt";
    if (!$value$plusargs("RQSWEEP=%s", sweep_file)) sweep_file = "../software/requant_test_values/requant_sweep.txt";

`ifdef DUMP
    $dumpfile("core_all_alphas_final_random_tb.vcd");
    $dumpvars(0, core_all_alphas_final_random_tb);
`endif

    // ---------------- dataset A: random 8 ch, 4-bit (alphas 1, 2, zero gating, requant)
    gen_rand4;
    compute_golden;
    build_os_streams;
    $display("Random 4-bit layer (seed %0d): %0d / %0d zero activation lanes, %0d / %0d zero weights, max ReLU output %0d",
             seed0, zero_lanes(1, 0), len_nij*row, zero_wgts(0), len_kij*col*row, max_relu);
    rq_from_cfg(rq4_file, 0);

    for (zi = 0; zi < 2; zi = zi + 1) begin
        zg = zi;
        run_ws(0 + 3*zi, 0, 1, 0);
        run_ws(1 + 3*zi, 1, 1, 0);
        run_os(2 + 3*zi);
    end
    zg = 0;

    // ---------------- dataset B: random 16 ch, 2-bit (minor alpha 3, with alpha 2, gating, 2-bit requant)
    gen_synth;
    compute_golden;
    $display("Random 2-bit layer (seed %0d): 16 input channels, %0d / %0d zero activation lanes in 2-bit packing, max ReLU output %0d",
             seed0, zero_lanes(1, 1), len_nij*row, max_relu);
    rq_from_cfg(rq2_file, 1);
    run_ws(6, 0, 2, 0);          // 4-bit mode, two 8-channel tiles (reference)
    run_ws(7, 0, 1, 1);          // 2-bit mode, one pass
    run_ws(8, 1, 1, 1);          // 2-bit mode + alpha 2
    zg = 1;
    run_ws(9, 1, 1, 1);          // 2-bit mode + alpha 2 + gating
    zg = 0;

    // ---------------- requant sweep over the test configs
    rq_sweep;

    report;

    $display("==================================================");
    if (errors == 0) begin
        $display("############ No error detected ##############");
        $display("core_all_alphas_final_random_tb PASSED  (%0d checks, seed %0d)", checks, seed0);
    end else
        $display("core_all_alphas_final_random_tb FAILED  (%0d errors / %0d checks, seed %0d)", errors, checks, seed0);
    $display("==================================================");

    repeat (10) tick;
    $finish;
end

initial begin
    #100_000_000;
    $display("core_all_alphas_final_random_tb TIMEOUT");
    $finish;
end

endmodule
