# Alphas 1–5 (Final Unified Core)

Final unified RTL core integrating all five alpha optimizations into a single configurable 45-bit instruction architecture, while remaining 100% backward-compatible with the baseline Weight-Stationary (WS) flow.

* **Idea:** Combines five independently selectable optimizations controlled via instruction bits `inst[44:34]`:
  1. **Alpha 1 — Reconfigurable WS/OS Dataflow (`inst[34]`):** Switches the $8\times8$ systolic array between Weight-Stationary and Output-Stationary modes using an added `ififo.v` weight feeder to cut cycles and PMEM traffic on small feature maps.
  2. **Alpha 2 — Complete On-the-Fly PSUM Accumulation + Windowed XMEM Reads (`inst[40:35]`, `inst[44]`):** Pairs a $16\times128$-bit on-chip accumulator (`psum_acc.v`) with a hardware windowed address generator (`xmem_agen.v` in `core.v`) so only the 16 useful input pixels per `kij` are fetched and accumulated on-the-fly.
  3. **Alpha 3 (Minor Alpha 1) — SFU Requantization (`inst[42]`):** Adds a configurable $(M, S, q_{2b})$ integer requantizer in `sfp.v` ($q = \min((\text{ReLU}(acc)\cdot M + 2^{S-1}) \gg S,\ q_{\max})$) to output next-layer 4-bit/2-bit codes directly without host round-trips. *(Note: The purely software quantization-scale extraction notebook and exported files for Alpha 3 are also placed in the dedicated `alpha3/` folder.)*
  4. **Alpha 4 (Minor Alpha 2) — Zero-Activation & Zero-Weight Gating (`inst[41]`):** Suppresses operand-register loads and MAC/accumulator updates in `mac_tile.v` whenever an incoming activation or stored weight is zero.
  5. **Alpha 5 (Minor Alpha 3) — 2-bit / 4-bit Activation Mode (`inst[43]`):** Stores two weights per PE and splits the $4\times4$ multiply into two $2\times4$ multiplies ($a_{\text{lo}}\cdot b + a_{\text{hi}}\cdot b_2$), doubling input channels processed per pass.

* **Type:** Hardware (RTL) + Software (requantization scale extraction in `alpha3/`).

* **Files:**
  * `hardware/verilog/`: 18 Verilog source and primary testbench files:
    * Top/Core: `core.v`, `corelet.v`, `xmem_agen.v`, `psum_acc.v`, `sfp.v`
    * Array & FIFOs: `mac_array.v`, `mac_row.v`, `mac_tile.v`, `mac.v`, `l0.v`, `ififo.v`, `ofifo.v`, `fifo_depth64.v`, `fifo_mux_2_1.v`, `fifo_mux_8_1.v`, `fifo_mux_16_1.v`, `sram_32b_w2048.v`
    * Primary Testbench: `core_all_alphas_final_files_tb.v` (verifies all alphas against the exported VGG16 `features[27]` layer files and a derived 16-channel 2-bit layer).
  * `hardware/sim/`: `filelist` and required `.txt` stimulus/golden files (`activation.txt`, `weight.txt`, `out.txt`, `requant.txt`, `out_requant.txt`).
  * `supplemental_random_tb/` *(Supplemental)*: Contains `core_all_alphas_final_random_tb.v`, a more extensive self-generating testbench that runs seeded random 4-bit (8-ch) and 2-bit (16-ch) datasets, checks every PMEM write, AGEN address, PE weight register, and zero-gating invariant, and performs an 11-configuration requantization sweep (`requant_4b.txt`, `requant_2b.txt`, `requant_sweep.txt`) including edge cases like $S=31$ and tie rounding.
  * `alpha3/`: Software-only requantization notebook (`project_requant.ipynb`) and extracted scale/golden files (`requant.txt`, `out_requant.txt`).

* **How to run:**
  * **Primary testbench (VGG16 layer files):**
    ```bash
    cd hardware/sim
    iveri filelist
    irun
    ```
  * **Supplemental extensive random testbench:**
    ```bash
    cd supplemental_random_tb
    iveri filelist
    irun
    ```
    *(Optional: pass `+SEED=<n>` to test additional random seeds.)*

---

## Results

### Verification
* **Primary TB (`core_all_alphas_final_files_tb.v`):** **PASS** — **0 errors** across **73,139 checks**.
* **Supplemental Random TB (`core_all_alphas_final_random_tb.v`):** **PASS** — **0 errors** across **69,797 checks** (including all 11 requantization sweep configurations).

### Simulation Summary (`features[27]` Layer)
* **Alpha 1 (WS/OS):** Reduces cycle count from **2,104 to 806 cycles (−62%)** and PMEM accesses from **468 to 32**.
* **Alpha 2 (On-the-Fly PSUM + `xmem_agen.v`):** Reduces WS cycles from **2,104 to 1,270 (−40%)**, PMEM accesses from **468 to 32 (−93%)**, XMEM reads from **397 to 217 (−45%)**, and MAC ops from **20,736 to 9,216**.
* **Alpha 3 (SFU Requantization):** Matches PyTorch's next-layer 4-bit codes on **128/128** values ($M=171, S=9$) and passes all **11/11** sweep configs.
* **Alpha 4 (Zero Gating):** On 74–84% post-ReLU zero activations, cuts operand-register loads by **~64%** and OS `c_q` writes from **9,216 to 1,942 (−79%)**.
* **Alpha 5 (2-bit/4-bit Mode):** Processes $2\times$ input channels per pass, cutting a 16-channel 2-bit layer from **4,116 to 2,325 cycles (−43.5%)**, and **1,486 cycles** with Alpha 2 enabled.
