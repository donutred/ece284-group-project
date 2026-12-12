# Part 1: Vanilla Hardware (8×8 Weight-Stationary Systolic Array)

Baseline 4-bit Weight-Stationary (WS) systolic array (`core.v` / `corelet.v`) executing the squeezed 8→8 channel `features[27]` layer of VGG16.

* **Files:**
  * `verilog/`: RTL source files (`core.v`, `corelet.v`, `l0.v`, `mac_array.v`, `mac_row.v`, `mac_tile.v`, `mac.v`, `ofifo.v`, `sfp.v`, `sram_32b_w2048.v`, FIFOs) and primary testbench (`core_tb_mem.v`).
  * `sim/`: `filelist` and exported VGG16 `.txt` files (`activation.txt`, `weight.txt`, `out.txt`).
  * `supplemental_random_tb/`: Supplemental self-checking testbench with self-generating (fixed-seed random) inputs and its own `filelist` for additional verification beyond the exported VGG16 layer.

* **How to Run:**
  ```bash
  # Primary testbench (VGG16 layer files)
  cd sim
  iveri filelist
  irun

  # Supplemental self-generating testbench
  cd ../supplemental_random_tb
  iveri filelist
  irun
  ```

* **Results:**
  * **Verification:** Primary TB passes with **0 errors** across **2,720 checks** (2,126 cycles). Supplemental random TB also passes with **0 errors**.