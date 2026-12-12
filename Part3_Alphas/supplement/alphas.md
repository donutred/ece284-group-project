# Alphas

| Alpha | Title | Status |
|---|---|---|
| Alpha 1 | Reconfigurable output stationary / input stationary array configurations | Method, advantages and hardware cost still to be filled |
| Alpha 2 | Hardware PSUM mapping with on-the-fly accumulation | In progress |
| Minor Alpha 1 | SFU output requantization | In progress |
| Minor Alpha 2 | Zero activation sparsity gating | In progress |
| Minor Alpha 3 | Configurable 4-bit/2-bit activation modes | In progress |

---

## Alpha 1: Reconfigurable Output Stationary / Input Stationary Array Configurations

### Purpose

To allow the array to be configured for output stationary or input stationary computation through a selectable instruction register bit.

### Method

TBF

### Advantages

TBF

### Hardware cost

TBF

---

## Alpha 2: Hardware PSUM mapping with on-the-fly accumulation (In Progress)

### Purpose

To allow the hardware itself to identify the relevant PSUMs for each output pixel using the `kij` and `nij` values.

### Method

**Current architecture**

- Waits until all PSUMs are accumulated in the OFIFO.
- Drains all PSUMs (36 * 9 = 324 writes) into PMEM.
- The testbench performs 16 * 9 = 144 reads for PSUMs specific to the kernel output pixels and feeds them to the SFU.

**Proposed architecture**

- As soon as the 8 output channel PSUMs for each input channel are available, pop them into an accumulator buffer.
- The accumulator buffer holds only the relevant PSUMs and discards the rest.
- The accumulator buffer uses the range below to select the relevant PSUM outputs:

```python
Hin, Hout = 6, 4  # input size 6, output size 4
for oij in range(Hout):
    start = Hin * (oij + ki) + kj
    keep  = range(start, start + Hout)
```

For the first kernel output, this is represented in the diagrams below. The highlighted (bold) input pixels are the ones relevant for `kij` = 3.

[![PSUM pixel mapping: kernel, input pixels and output pixels for kij = 3](images/alpha2_psum_pixel_mapping.png)](images/alpha2_psum_pixel_mapping.png)

Text version of the same diagram:

**Kernel `kij`** (3 x 3)

| 0 | 1 | 2 |
|---|---|---|
| **3** | 4 | 5 |
| 6 | 7 | 8 |

**Input pixels `nij`** (6 x 6)

| 0 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| 0 | 1 | 2 | 3 | 4 | 5 |
| **6** | **7** | **8** | **9** | 10 | 11 |
| **12** | **13** | **14** | **15** | 16 | 17 |
| **18** | **19** | **20** | **21** | 22 | 23 |
| **24** | **25** | **26** | **27** | 28 | 29 |
| 30 | 31 | 32 | 33 | 34 | 35 |

**Output pixels `oij`** (4 x 4)

| **0** | **1** | **2** | **3** |
|---|---|---|---|
| **4** | **5** | **6** | **7** |
| **8** | **9** | **10** | **11** |
| **12** | **13** | **14** | **15** |

### Advantages

- Reduces PMEM activity from 324 writes and 144 reads to only 16 writes, as the final PSUMs are available directly on the accumulator output.
  - This also reduces active PMEM storage from 324 words to just 16 words.
- Reduces total cycle duration, as the FIFO drain and accumulation happen in parallel with the PSUM execution:

[![Cycle timing: existing flow versus proposed on-the-fly accumulation](images/alpha2_cycle_timing.png)](images/alpha2_cycle_timing.png)

Text version of the same timing diagram:

```text
Existing : [        Execute (n cycles)       ][Delay][           OFIFO to PMEM           ]

Proposed : [        Execute (n cycles)       ][Delay]
                         [     Drain + Accumulate    ]
```

### Hardware cost

- Accumulate buffer would need an extra 16 bits * 8 output channels * 16 output pixels = 2048 bits.
- Additional counter for filling PSUMs.

---

## Minor Alpha 1: SFU Output Requantization (In Progress)

### Purpose

To quantize the 16-bit PSUM output to 4-bit activations, allowing the output of one core to feed directly into the next core.

### Method

In `sfp.v`, the following changes can be made:

- The next layer expects a value `q_next = round( Δx·Δw·acc / Δx_next )`.
- We can choose `M` (8 b) and `S` (5 b) as config registers per layer such that `M / 2^S ≈ Δx·Δw / Δx_next`.
- This allows us to estimate `q_next ≈ (acc × M) / 2^S`.
- `q_next` can be clamped to [0, 15] to give the 4-bit input for the next layer.
- Adding a mux and comparator to the accumulate buffer to perform 2x2 maxpool.
- (Optional) write to a segment of xmem and feed the address forward.

### Advantages

- The core can run two consecutive layers with no inputs from the software side.

### Hardware cost

- 8 16x8 requant multipliers.
- 8 24-bit S-stage shifters.
- 8 4-bit 3:1 clamp and 2:1 max pool select muxes.

---

## Minor Alpha 2: Zero activation sparsity gating (In Progress)

### Purpose

To cut dynamic power on the zeros that ReLU produces (often 40–60% of activations).

### Method

In `mac_tile.v`, when the incoming activation is 0:

- Hold `a_q` at its old value.
- Set the `zero_q` flag.
- `out_e = zero_q ? 0 : a_q` keeps the eastward value correct.
- `mac_out = zero_q ? c_q : a·b + c` bypasses the multiply.

### Advantages

- Multiplier switching drops roughly in proportion to sparsity, with identical results.

### Hardware cost

- 1 flag register and 2 muxes per PE.

---

## Minor Alpha 3: Configurable 4-bit/2-bit activation modes (In Progress)

### Purpose

To allow the hardware to operate on either 2-bit or 4-bit quantized activations.

### Method

In `mac_tile.v`, adding an extra `b2_q` register allows storage of a 2nd weight with its own load flag.

- The lower 2-bit nibble of the activation multiplies as is.
- The upper 2-bit nibble is fed to a mux which chooses between:
  - Direct multiplication with the 2nd weight (2-bit).
  - Shift 2 bits and multiply with the 1st weight (4-bit).

### Advantages

- Each PE now holds 2 weights, enabling 2x input channels per pass.

### Hardware cost

- 4-bit register and 2:1 mux extra per PE.
