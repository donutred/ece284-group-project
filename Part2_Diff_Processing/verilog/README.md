# Part2_Diff_Processing/verilog

Every design file for the differential-frame core, plus its testbench. This folder compiles without any files from `Part1_Vanilla`. Every file here is listed in `../sim/filelist`.

| File | Compared with Part 1 |
|---|---|
| `core.v` | Changed: adds YMEM (stored Y0 and reconstructed Y1 to Y3), 52-bit instruction bus. |
| `corelet.v` | Changed: new mode bits passed to the array and the SFP. |
| `mac.v`, `mac_tile.v`, `mac_row.v`, `mac_array.v` | Changed: `act_signed` selects unsigned or signed 4-bit activations. |
| `sfp.v` | Changed: shift-and-add, stored-Y0 add, clear, ReLU bypass, 20-bit accumulator. |
| `l0.v`, `ofifo.v`, `fifo_depth64.v`, `fifo_mux_*.v`, `sram_32b_w2048.v` | Unchanged. |
| `core_tb.v` | New testbench for this part. |
