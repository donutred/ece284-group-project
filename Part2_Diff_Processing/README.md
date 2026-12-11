# Part2_Diff_Processing

Project Part 2: differential input processing for video frames.

## Contents

- `verilog/`: the full design, extended from `Part1_Vanilla/hardware`, and `core_tb.v` for this part. It compiles on its own.
- `sim/`: `filelist`, the weights, the stimulus and expected-output files, the provided frames `X0.txt` to `X3.txt`, and `gen_differential.py`, which generates the stimulus and expected outputs.

## How to run

```
cd Part2_Diff_Processing/sim
iveri filelist
irun
```

The testbench prints `Data matched` and `core_tb PASSED` when the hardware Y0 to Y3 equal `y0.txt` to `y3.txt` exactly, followed by the pass and cycle counts.

## What the design computes

The provided frames are 8 channels x 16 x 16. With zero padding of 1 (as in Part 1), the array sees an 18 x 18 input (324 pixels) and produces a 16 x 16 output (256 pixels) with 8 output channels.

For each of the 9 kernel positions, W is loaded into the PEs once and five passes run with no reload and no reset:

1. **Y0 = 16 x (W x X0_high) + (W x X0_low)**: two passes with unsigned 4-bit activations. The SFP shifts the high-nibble psums left by 4 and adds the low-nibble psums. Y0 is stored in a dedicated memory (YMEM).
2. **W x dXi** for i = 1, 2, 3: one pass each with signed 4-bit activations.
3. **Yi = Y0 + W x dXi**: the SFP reads the stored Y0 and adds W x dXi. The outputs are raw psums, with no ReLU.

## Where dXi is computed

**dXi = Xi - X0 is computed by the host, not in RTL.** `sim/gen_differential.py` computes it, saturates it to signed 4 bits (-8 to 7) and writes `dx1.txt` to `dx3.txt`. The testbench, emulating the host or DRAM, loads those files into the activation SRAM. The hardware never sees Xi.

## Pass and cycle counts

From the simulation on the provided frames (4 frames, 9 kernel positions):

| | Conventional | Differential |
|---|---|---|
| Passes per kernel position | 8 (2 per frame) | 5 (2 for X0, 1 per delta frame) |
| Total array passes | 72 | 45 |
| Total cycles | 289,899 | 189,872 |

The differential method uses 34.5% fewer cycles. The differential cycle count is measured in simulation. The conventional count is calculated from the measured per-pass cost; it is not simulated.

Breakdown of the differential cycles: kernel loads 603, array passes 55,125, SFP accumulation into YMEM 125,696, final Y0 + W x dXi additions 8,448.

## RTL changes from Part 1

| Block | Change |
|---|---|
| PE (`mac.v`, `mac_tile.v`) | `act_signed` mode bit: the 4-bit activation is read as unsigned (X0 nibbles) or signed (dX). |
| SFP (`sfp.v`) | Shift-and-add (`shift4`), add from the stored-Y0 memory (`ysel`), clear without a core reset (`clr`), ReLU bypass (`raw`). Accumulator widened from 16 to 20 bits. |
| Memory (`core.v`) | New YMEM, 160 bits wide (8 channels x 20 bits): region 0 holds Y0, regions 1 to 3 hold W x dXi and then Yi. The activation SRAM holds X0_high, X0_low, dX1, dX2 and dX3 together. The psum SRAM holds only the pass in flight. |
| Control | Instruction bus widened to 52 bits: `[34]` act_signed, `[35]` sfu_clr, `[36]` sfu_shift4, `[37]` sfu_ysel, `[38]` sfu_raw, `[39]` CEN_ymem, `[40]` WEN_ymem, `[51:41]` A_ymem. Bits `[33:0]` are unchanged from Part 1. |

A pass of 324 pixels is streamed in bursts of 36, because the L0 and OFIFO depth is 64.

## File names

The stimulus and expected-output files use the suggested names: `x0_high.txt`, `x0_low.txt`, `dx1.txt` to `dx3.txt`, `y0.txt` to `y3.txt`, and `weight_kij0.txt` to `weight_kij8.txt`. Formats are in `sim/README.md`.

## Accuracy

On the provided frames no dXi value saturates at 4 bits (0 of 2,048 per frame; all deltas are between -7 and 7), so Y1 to Y3 equal W x Xi computed with the full 8-bit Xi exactly: max error 0, MSE 0. The full analysis is in the report in `Part4_docs`.
