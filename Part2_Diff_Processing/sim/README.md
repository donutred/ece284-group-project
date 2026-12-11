# Part2_Diff_Processing/sim

Run the simulation from this folder:

```
iveri filelist
irun
```

## Files

| File | Content |
|---|---|
| `filelist` | Every design file plus `../verilog/core_tb.v`, relative to this folder. |
| `weight_kij0.txt` to `weight_kij8.txt` | Weights W, one file per kernel position. 8 lines (output channels), 32 bits each: row 7 first, 4-bit signed per input channel. |
| `x0_high.txt`, `x0_low.txt` | High and low nibbles of X0, unsigned 4-bit. |
| `dx1.txt`, `dx2.txt`, `dx3.txt` | dXi = Xi - X0, saturated to signed 4-bit. |
| `y0.txt` | Golden Y0 = 16 x (W x X0_high) + (W x X0_low). |
| `y1.txt`, `y2.txt`, `y3.txt` | Golden Yi = Y0 + W x dXi. |
| `X0.txt` to `X3.txt` | The provided frames: 2,048 unsigned 8-bit integers each, tensor [8, 16, 16], channel-first, row-major. `X_frames_README.txt` is the note that came with them. |
| `gen_differential.py` | Generates the stimulus and golden files and prints the accuracy analysis. |

## Formats

- Stimulus files (`x0_*.txt`, `dx*.txt`): 3 comment lines, then 324 lines, one per pixel of the zero-padded 18 x 18 input in row-major order. Each line is 32 bits: row 7 first, 4 bits per input channel.
- Golden files (`y*.txt`): 3 comment lines, then 256 lines, one per pixel of the 16 x 16 output in row-major order. Each line is 160 bits: column 7 first, 20-bit two's complement per output channel. Values are raw psums, with no ReLU.

## Regenerating the files

```
python gen_differential.py
```

This reads `X0.txt` to `X3.txt` and `weight_kij0.txt` to `weight_kij8.txt` from this folder and rewrites the stimulus and golden files. It needs only the Python standard library. To rebuild the weight files from the Part 1 notebook output first:

```
python gen_differential.py --weights-from ../../Part1_Vanilla/software/weight.txt
```

The script prints, for each frame, the number of dXi values that saturate at 4 bits and the max error, MSE and SQNR of the reconstructed Yi against W x Xi computed with the full 8-bit Xi. Output for the provided frames:

```
frames: 8 x 16 x 16, padding 1 -> input 18x18 (324 pixels), output 16x16 (256 pixels)
Y0 range [-5577, 5110]

frame   saturated dX          max |err|        MSE   SQNR (dB)
Y0                         -          0      0.000   exact
Y1          0 / 2048 (0.00%)          0      0.000      exact
Y2          0 / 2048 (0.00%)          0      0.000      exact
Y3          0 / 2048 (0.00%)          0      0.000      exact
```
