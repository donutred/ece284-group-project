# Output Stationary (OS) Testbench Integration Guide

This guide documents the RTL interface updates, architectural constraints, data formatting, and cycle-level execution sequence required to verify the reconfigurable Weight Stationary (WS) / Output Stationary (OS) systolic array accelerator.

---

## 1. Instruction Bus Updates (`inst[34:0]`)

The top-level `core.v` instruction bus is widened from `[33:0]` to **`[34:0]`**. All existing WS bit positions (`[33:0]`) remain unchanged, so the baseline WS testbench only needs `inst_q` widened to `[34:0]` with `inst_q[34] = 1'b0`.

| Bit(s) | Signal | WS Mode (`mode = 0`) | OS Mode (`mode = 1`) |
| :--- | :--- | :--- | :--- |
| **`34`** | `mode` | `0` (Weight Stationary) | `1` (Output Stationary) |
| **`33`** | `acc_en` | Accumulate 9 `kij` psums in SFU | Pulse `1` for **1 cycle** per row (ReLU only) |
| **`32:20`** | `PMEM` ctrl | `{CEN_pmem, WEN_pmem, A_pmem[10:0]}` | Same |
| **`19:7`** | `XMEM` ctrl | `{CEN_xmem, WEN_xmem, A_xmem[10:0]}` | Same |
| **`6`** | `ofifo_rd` | Pop OFIFO to PMEM | Same |
| **`5`** | `ififo_wr` | Keep `0` | Push `XMEM` weights into `IFIFO` |
| **`4`** | `ififo_rd` | Keep `0` | Stream weights North → South into MAC array |
| **`3:2`** | `l0_rd`, `l0_wr` | Read/write `L0` | Same (activations only in OS) |
| **`1`** | `execute` | Stream activations & accumulate | Stream activations + weights & accumulate in `c_q` |
| **`0`** | `load` / `drain` | Load weights into `b_q` | **`drain_en`**: Hold `1` for 8 cycles to drain `c_q` to `OFIFO` |

---

## 2. Key Architectural Constraints & Gotchas

* **Shared `XMEM` Output Bus:** `L0` and `IFIFO` both read from `xmem_out`. They cannot be written on the same clock cycle—always keep `l0_wr` and `ififo_wr` mutually exclusive.
* **64-Entry FIFO Limit (3/4 + 1/4 Refill):** Each OS dot product streams `row × kij = 8 × 9 = 72` cycles of weights and activations, which exceeds `fifo_depth64`'s capacity. Pre-load **3/4 (54 entries)** into `IFIFO` and `L0`, then refill the remaining **1/4 (18 entries)** from `XMEM` *while* popping and executing (`wr = 1` and `rd = 1` simultaneously).
* **Reset Between Pass 1 and Pass 2:** In OS mode, `c_q` accumulates in place and only clears on `reset`. Pulse `reset` after Pass 1 finishes writing to `PMEM` so Pass 2 does not accumulate on top of Pass 1's sums. (`sram_32b_w2048` has no reset pin, so weights in `XMEM` and Pass 1 outputs in `PMEM` are preserved.)
* **Wavefront Flush Before Draining:** In `mac_tile.v`, `out_s` switches from forwarding weights (`b_q`) to exposing the accumulated sum (`c_q`) only when `inst_q[1] == 0`. After de-asserting `execute` (`inst[1] = 0`), wait **at least `row + col` (16+) idle cycles** so the final execute wavefront exits PE `(7, 7)` before asserting `drain_en` (`inst[0] = 1`).
* **SFU (`sfp.v`) Usage:** No RTL changes are needed for `sfp.v`. In OS mode, simply pulse `reset` (clearing `psum_q` to `0`) and assert `acc_en = 1` for **1 cycle** per `PMEM` word to latch `0 + pmem_out` and apply ReLU.
* **Reference Timeline Note:** In the Phase 2 reference timeline diagram, the text captions under *Weight Push to IFIFO* and *Activation Push to L0* are swapped. Follow the box titles: **Weights live at `XMEM` addr `1024+` → `IFIFO`**, and **Activations live at `XMEM` addr `0+` → `L0`**.
* **NOTE:** For more information about the OS dataflow, check slide 13 of the project presentation slide deck. It also has detailed diagrams of the WS dataflows as well.

---

## 3. Input & Weight Data Formatting (OS Mode)

In OS mode, each PE `(r, c)` is stationary for **output pixel `r`** (`0..7`) and **output channel `c`** (`0..7`). Time (`t = 0..71`) sweeps across `ic` (input channels, `0..7`) and `kij` (kernel positions, `0..8`):

* **Weight File (`IFIFO`):** 72 lines total. Line `t` packs eight 4-bit weights for the 8 output channels (`col 0..7`) at the same `(ic, kij)` index.
* **Activation Files (`L0`):** Two sets of 72 lines—Pass 1 covering output pixels `0..7`, and Pass 2 covering output pixels `8..15`. Line `t` packs eight 4-bit activations for the 8 output pixels (`row 0..7`) corresponding to that `(ic, kij)` index.

---

## 4. Step-by-Step OS Execution Sequence

Keep `mode = 1` (`inst[34] = 1'b1`) asserted throughout the entire OS run.

### Phase 1: Load Weights to `XMEM` (1×)
1. Pulse `reset`.
2. Write all `72` weight lines from the weight file into `XMEM` starting at **address `1024`** (`CEN_xmem = 0`, `WEN_xmem = 0`).

### Phase 2: Compute & Drain (2× — Pass 1: pixels `0..7`, Pass 2: pixels `8..15`)
1. **Load Activations to `XMEM`:** Write the `72` activation lines for the current pass into `XMEM` starting at **address `0`**.
2. **Pre-load 3/4 of `IFIFO` (54 cycles):** Read `XMEM` addresses `1024..1077` (`CEN_xmem = 0`, `WEN_xmem = 1`) and assert `ififo_wr = 1` (accounting for 1-cycle SRAM read latency).
3. **Pre-load 3/4 of `L0` (54 cycles):** Read `XMEM` addresses `0..53` and assert `l0_wr = 1`.
4. **Execute + Refill Remaining 1/4 (72 cycles total):**
   * Assert `l0_rd = 1`, `ififo_rd = 1`, and `execute = 1` (`inst[1] = 1`) continuously for **72 cycles**. *(Note: `l0.rd_en[0]`, `ififo.rd_en[0]`, and `mac_array.inst_w_temp[1:0]` each have a 1-cycle register delay, so asserting them on the same cycle keeps the wavefronts aligned—verify this alignment in GTKWave.)*
   * **Cycles `0..17` (18 cycles):** Simultaneously read the last 1/4 of weights from `XMEM` (`1078..1095`) and assert `ififo_wr = 1`.
   * **Cycles `18..35` (18 cycles):** Simultaneously read the last 1/4 of activations from `XMEM` (`54..71`) and assert `l0_wr = 1`.
   * **Cycles `36..71` (36 cycles):** Keep `l0_wr = 0` and `ififo_wr = 0` while `l0_rd`, `ififo_rd`, and `execute` finish draining the remaining 36 entries.
5. **Wavefront Flush (Idle):** De-assert `l0_rd`, `ififo_rd`, and `execute` to `0`. Wait **~20 clock cycles** for the final wavefront to exit PE `(7, 7)`.
6. **Drain MAC Array to `OFIFO` (8 cycles):** Assert `inst[0] = 1` (`drain_en = 1`) for **exactly `row` (8) cycles**, then drop it to `0`. `drain_cnt` automatically steps `0..7` and pushes all 8 rows into `OFIFO`.
7. **Pop `OFIFO` to `PMEM` (8 cycles):** Wait for `ofifo_valid == 1`, then assert `ofifo_rd = 1` with `CEN_pmem = 0`, `WEN_pmem = 0` for **8 cycles**, writing to `PMEM` addresses `0..7` (Pass 1) and `8..15` (Pass 2).
8. **Reset Before Pass 2:** Pulse `reset` after Pass 1 finishes writing to `PMEM`, then repeat Phase 2 for Pass 2.

### Phase 3: ReLU & Verification in `SFU` (1×)
1. Loop over `PMEM` addresses `0..15` (all 16 output pixels):
   * Pulse `reset` (clears `sfp.psum_q` to `0`).
   * Read 1 word from `PMEM` (`CEN_pmem = 0`, `WEN_pmem = 1`) and assert `acc_en = 1` (`inst[33] = 1`) for **1 cycle** so `sfp` latches the psum and applies ReLU.
   * Compare `sfp_out` (128-bit, 8 output channels) against the golden `out.txt` row.