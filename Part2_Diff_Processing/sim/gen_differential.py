"""Stimulus and golden-output generator (differential video frames).

Reads the four provided 8-bit frames X0.txt..X3.txt and the weights
weight_kij0.txt..weight_kij8.txt from this folder, and writes the files the
testbench (../verilog/core_tb.v) consumes, also into this folder:

  x0_high.txt x0_low.txt   X0 split into unsigned 4-bit nibbles
  dx1.txt dx2.txt dx3.txt   dXi = Xi - X0, saturated to signed 4 bits [-8, 7]
  y0.txt                golden Y0 = 16*(W*X0_high) + (W*X0_low)
  y1.txt y2.txt y3.txt  golden Yi = Y0 + W*dXi  (raw convolution, no ReLU)

Input frames (differential_input_batch): 2048 decimal integers, one per line,
tensor [8, 16, 16] = (C, H, W), channel-first, row-major, unsigned 8-bit.

The 3x3 convolution uses zero padding 1 as in the VGG layer and in the baseline design, so
a 16x16 frame becomes an 18x18 padded input (324 pixels) and a 16x16 output
(256 pixels). --pad 0 gives a 14x14 output instead.

Stimulus lines are 32 bits, row7 first .. row0 last, 4 bits per row (the same
layout as activation.txt), one line per padded input pixel. Golden lines are
160 bits, col7 first .. col0 last, 20-bit two's complement per output channel,
one line per output pixel.

Delta generation is done here, i.e. by the host; the hardware never sees Xi.

Usage
  python gen_differential.py                       # regenerate everything in this folder
  python gen_differential.py --weights-from <weight.txt>
        first split a 72-line weight.txt (as written by the training notebook)
        into weight_kij0.txt..weight_kij8.txt
  python gen_differential.py --synthetic <dir>     # write made-up test frames, then exit

Pure standard library, no numpy needed.
"""
import argparse
import math
import os
import random
import sys

ROWS = 8          # input channels  = array rows
COLS = 8          # output channels = array columns
KDIM = 3
LEN_KIJ = KDIM * KDIM
ACC_BW = 20

# set by set_dims() once the frame size is known
NF = NI = NO = LEN_NIJ = LEN_ONIJ = 0


def set_dims(frame_dim, pad):
    global NF, NI, NO, LEN_NIJ, LEN_ONIJ
    NF = frame_dim                    # frame width/height
    NI = frame_dim + 2 * pad          # padded input width/height
    NO = NI - KDIM + 1                # output width/height
    LEN_NIJ, LEN_ONIJ = NI * NI, NO * NO


def data_lines(path):
    with open(path) as f:
        return [ln.strip() for ln in f if ln.strip() and not ln.lstrip().startswith("#")]


def split_weights(src, out_dir):
    """72-line weight.txt -> weight_kij0.txt..weight_kij8.txt (8 lines each)."""
    lines = data_lines(src)
    if len(lines) != LEN_KIJ * COLS:
        sys.exit(f"{src}: {len(lines)} data lines, expected {LEN_KIJ * COLS}")
    for kij in range(LEN_KIJ):
        with open(os.path.join(out_dir, f"weight_kij{kij}.txt"), "w") as f:
            f.write(f"#kij{kij}col0row7[msb-lsb],kij{kij}col0row6[msb-lsb],....,kij{kij}col0row0[msb-lsb]#\n")
            f.write(f"#kij{kij}col1row7[msb-lsb],kij{kij}col1row6[msb-lsb],....,kij{kij}col1row0[msb-lsb]#\n")
            f.write("#................#\n")
            f.write("\n".join(lines[kij * COLS:(kij + 1) * COLS]) + "\n")
    print(f"wrote weight_kij0..{LEN_KIJ - 1}.txt from {src}")


def read_weights(w_dir):
    """weight_kij0..8.txt -> W[kij][oc][ic], signed 4-bit."""
    lines = []
    for kij in range(LEN_KIJ):
        path = os.path.join(w_dir, f"weight_kij{kij}.txt")
        if not os.path.exists(path):
            sys.exit(f"missing {path}")
        part = data_lines(path)
        if len(part) != COLS:
            sys.exit(f"{path}: {len(part)} data lines, expected {COLS}")
        lines += part
    W = [[[0] * ROWS for _ in range(COLS)] for _ in range(LEN_KIJ)]
    for idx, ln in enumerate(lines):
        kij, oc = divmod(idx, COLS)
        for ic in range(ROWS):
            v = int(ln[(ROWS - 1 - ic) * 4:(ROWS - ic) * 4], 2)   # row7 first
            W[kij][oc][ic] = v - 16 if v >= 8 else v
    return W


def read_values(path):
    """Xi.txt -> flat list of unsigned 8-bit integers (channel-first, row-major)."""
    try:
        vals = [int(ln) for ln in data_lines(path)]
    except ValueError as e:
        sys.exit(f"{path}: expected one decimal integer per line ({e})")
    dim = math.isqrt(len(vals) // ROWS)
    if not vals or dim * dim * ROWS != len(vals):
        sys.exit(f"{path}: {len(vals)} values is not {ROWS} x N x N")
    bad = [v for v in vals if not 0 <= v <= 255]
    if bad:
        sys.exit(f"{path}: value {bad[0]} is not unsigned 8-bit")
    return vals, dim


def to_pixels(vals, pad):
    """flat [C][H][W] -> zero-padded X[nij][ic]."""
    X = [[0] * ROWS for _ in range(LEN_NIJ)]
    for ic in range(ROWS):
        for y in range(NF):
            for x in range(NF):
                X[(y + pad) * NI + (x + pad)][ic] = vals[(ic * NF + y) * NF + x]
    return X


def nij_of(o, kij):
    return ((o // NO) + (kij // KDIM)) * NI + (o % NO) + (kij % KDIM)


def conv(W, X):
    """Raw convolution: Y[o][oc] = sum over kij, ic of W[kij][oc][ic] * X[nij][ic]."""
    Y = [[0] * COLS for _ in range(LEN_ONIJ)]
    for o in range(LEN_ONIJ):
        for kij in range(LEN_KIJ):
            x = X[nij_of(o, kij)]
            for oc in range(COLS):
                w = W[kij][oc]
                Y[o][oc] += sum(w[ic] * x[ic] for ic in range(ROWS))
    return Y


def write_act(path, X, title):
    with open(path, "w") as f:
        f.write(f"#{title}: time0row7[msb-lsb],time0row6[msb-lsb],....,time0row0[msb-lsb]#\n")
        f.write("#time1row7[msb-lsb],time1row6[msb-lsb],....,time1row0[msb-lsb]#\n")
        f.write("#................#\n")
        for px in X:
            f.write("".join(format(px[r] & 0xF, "04b") for r in reversed(range(ROWS))) + "\n")


def write_y(path, Y, title):
    lim = 1 << (ACC_BW - 1)
    with open(path, "w") as f:
        f.write(f"#{title}: time0col7[msb-lsb],time0col6[msb-lsb],....,time0col0[msb-lsb]#\n")
        f.write(f"#{ACC_BW}-bit two's complement per column, raw convolution output (no ReLU)#\n")
        f.write("#................#\n")
        for o in range(LEN_ONIJ):
            for v in Y[o]:
                if not -lim <= v < lim:
                    sys.exit(f"{title}: {v} does not fit in {ACC_BW} bits")
            f.write("".join(format(Y[o][c] & (2 * lim - 1), f"0{ACC_BW}b")
                            for c in reversed(range(COLS))) + "\n")


def write_synthetic(out_dir, dim=16, seed=284):
    """Made-up frames in the provided file format, for exercising the flow."""
    os.makedirs(out_dir, exist_ok=True)
    rng = random.Random(seed)
    x0 = [rng.randrange(256) for _ in range(ROWS * dim * dim)]
    frames = [x0]
    for _ in range(3):
        # small frame-to-frame change; a few deltas fall outside [-8, 7]
        frames.append([min(255, max(0, v + rng.choice([0, 0, rng.randint(-6, 6), rng.randint(-20, 20)])))
                       for v in x0])
    for i, fr in enumerate(frames):
        with open(os.path.join(out_dir, f"X{i}.txt"), "w") as f:
            f.write("\n".join(str(v) for v in fr) + "\n")
    print(f"wrote synthetic X0..X3 ({ROWS}x{dim}x{dim}) to {out_dir}")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", default=here, help="directory holding X0.txt..X3.txt")
    ap.add_argument("--weights", default=here, help="directory holding weight_kij0.txt..weight_kij8.txt")
    ap.add_argument("--weights-from", metavar="FILE", help="split this 72-line weight.txt into the weight_kij files first")
    ap.add_argument("--out", default=here, help="directory for the generated files")
    ap.add_argument("--pad", type=int, choices=(0, 1), default=1, help="zero padding of the 3x3 conv (default 1)")
    ap.add_argument("--synthetic", metavar="DIR", help="write made-up X0..X3 into DIR and exit")
    args = ap.parse_args()

    if args.synthetic:
        write_synthetic(args.synthetic)
        return

    if args.weights_from:
        split_weights(args.weights_from, args.weights)

    raw_frames = []
    for i in range(4):
        path = os.path.join(args.inputs, f"X{i}.txt")
        if not os.path.exists(path):
            sys.exit(f"missing {path}: put the provided X0.txt..X3.txt in {args.inputs}")
        vals, dim = read_values(path)
        if raw_frames and dim != raw_frames_dim:
            sys.exit(f"{path}: frame size differs from X0")
        raw_frames_dim = dim
        raw_frames.append(vals)

    set_dims(raw_frames_dim, args.pad)
    print(f"frames: {ROWS} x {NF} x {NF}, padding {args.pad} -> input {NI}x{NI} ({LEN_NIJ} pixels), "
          f"output {NO}x{NO} ({LEN_ONIJ} pixels)")
    print(f"testbench parameters: ni_dim={NI} no_dim={NO}")

    W = read_weights(args.weights)
    X = [to_pixels(v, args.pad) for v in raw_frames]

    os.makedirs(args.out, exist_ok=True)
    x0_hi = [[v >> 4 for v in px] for px in X[0]]
    x0_lo = [[v & 0xF for v in px] for px in X[0]]
    write_act(os.path.join(args.out, "x0_high.txt"), x0_hi, "X0 high nibble (unsigned)")
    write_act(os.path.join(args.out, "x0_low.txt"), x0_lo, "X0 low nibble (unsigned)")

    y_hi, y_lo = conv(W, x0_hi), conv(W, x0_lo)
    Y0 = [[16 * y_hi[o][c] + y_lo[o][c] for c in range(COLS)] for o in range(LEN_ONIJ)]
    assert Y0 == conv(W, X[0]), "nibble recombination must equal the full 8-bit convolution"
    write_y(os.path.join(args.out, "y0.txt"), Y0, "golden Y0")
    flat0 = [v for px in Y0 for v in px]
    print(f"Y0 range [{min(flat0)}, {max(flat0)}]")

    n_act = ROWS * NF * NF
    print("\nError of the differential result against W*Xi computed with the full 8-bit Xi")
    print("frame   saturated dX          max |err|        MSE   SQNR (dB)")
    print(f"Y0      {'-':>20}  {0:9d}   {0.0:8.3f}   exact")
    for i in (1, 2, 3):
        raw = [[X[i][n][r] - X[0][n][r] for r in range(ROWS)] for n in range(LEN_NIJ)]
        dx = [[max(-8, min(7, v)) for v in px] for px in raw]
        nsat = sum(a != b for pr, pd in zip(raw, dx) for a, b in zip(pr, pd))
        write_act(os.path.join(args.out, f"dx{i}.txt"), dx, f"dX{i} = X{i} - X0, signed 4-bit, saturated")

        yd = conv(W, dx)
        Yi = [[Y0[o][c] + yd[o][c] for c in range(COLS)] for o in range(LEN_ONIJ)]
        write_y(os.path.join(args.out, f"y{i}.txt"), Yi, f"golden Y{i} = Y0 + W*dX{i}")

        ref = conv(W, X[i])
        errs = [Yi[o][c] - ref[o][c] for o in range(LEN_ONIJ) for c in range(COLS)]
        sig = sum(v * v for px in ref for v in px)
        noise = sum(e * e for e in errs)
        mse = noise / len(errs)
        sqnr = f"{10 * math.log10(sig / noise):8.2f}" if noise else "   exact"
        sat = f"{nsat} / {n_act} ({100 * nsat / n_act:.2f}%)"
        print(f"Y{i}      {sat:>20}  {max(abs(e) for e in errs):9d}   {mse:8.3f}   {sqnr}")
    print(f"\nwrote x0_high, x0_low, dx1..3, y0..3 (.txt) to {os.path.abspath(args.out)}")


if __name__ == "__main__":
    main()
