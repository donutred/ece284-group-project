# Alpha 1: Reconfigurable WS / OS Dataflow

* **Idea:** Adds runtime-selectable Weight-Stationary (`inst[34] = 0`) and Output-Stationary (`inst[34] = 1`) execution on the same 8×8 systolic array. In OS mode, a new `ififo` streams weights southward while partial sums accumulate locally inside each PE (`c_q`) and drain once to `ofifo`, allowing the core to adapt to both early (spatially large) and deep (channel-heavy) CNN layers.

* **Type:** Hardware

* **Files:**
  * `hardware/verilog/`: Self-contained RTL for the reconfigurable core (`core.v`, `corelet.v`, `mac_array.v`, `mac_row.v`, `mac_tile.v`, `mac.v`, `l0.v`, `ififo.v`, `ofifo.v`, `fifo_depth64.v`, `fifo_mux_*.v`, `sfp.v`, `sram_32b_w2048.v`) and self-checking testbench (`core_wsos_tb_mem.v`).
  * `hardware/sim/`: `filelist` and Layer 27 test vectors (`activation.txt`, `weight.txt`, `out.txt`).

* **How to run:**
  ```bash
  cd hardware/sim
  iveri filelist
  irun

* **Result:**
  * **Verification:** `core_wsos_tb_mem PASSED` with `0` errors across both WS and OS modes against `out.txt` (all 16 output pixels × 8 channels):
    ```text
    ==================================================
    WS mode: PASSED  (0 errors, 2104 cycles)
    OS mode: PASSED  (0 errors, 801 cycles)
    ############ No error detected ##############
    core_wsos_tb_mem PASSED  (2976 checks)
    ==================================================
    ```
  * **Layer 27 Performance:** OS mode reduces PMEM writes by **20×** (`16` vs. `324`), cuts cycle count by **2.6×** (`801` vs. `2,104`), and achieves **1.85× faster** layer latency at Slow-corner Fmax (`8.8 µs` vs. `16.2 µs`).
