# AXI4-Lite-AXI-Stream-Scatter-Gather-DMA-Engine
A synthesizable, full-duplex **Memory-Mapped to Stream (MM2S)** and **Stream to Memory-Mapped (S2MM)** DMA controller written in SystemVerilog, featuring a 2-deep elastic skid buffer, hardware Scatter-Gather descriptor chaining, and a 100%-covered self-checking verification environment.
## Key Features
* **AXI4-Lite Control Interface:** Decoupled `AW`/`W` write channel handling, single-cycle `B` response, and registered `AR`/`R` readback across 12 memory-mapped registers (`0x00`–`0x2C`).
* **Zero-Bubble MM2S Engine with 2-Deep Elastic Skid Buffer:** Sustains 1 beat/cycle throughput from a 1-cycle-latency synchronous SRAM and absorbs downstream `m_axis_tready` backpressure without dropping or duplicating words.
* **Framing-Aware S2MM Engine:** Tracks incoming AXI-Stream beats against programmed burst lengths and asserts `s2mm_err` if `s_axis_tlast` arrives early or late.
* **Hardware Scatter-Gather Controller:** Autonomously fetches 2-word descriptors (`{dst_addr, src_addr}`, `{reserved, len}`) from SRAM, chains multiple transfers without CPU intervention, and halts cleanly with `sg_err` on zero-length descriptors.
* **Bare-Metal C HAL (`simple_dma.h`):** Ready-to-integrate MMIO register definitions, packed descriptor structs, and polling helpers.

## Register Map (`0x00` – `0x2C`)

| Offset | Name | Access | Description |
| :--- | :--- | :--- | :--- |
| `0x00` | `MM2S_CTRL` | RW / W1P | `[0]` Start pulse, `[1]` Interrupt enable |
| `0x04` | `MM2S_STAT` | RO | `[0]` Busy, `[1]` Done |
| `0x08` | `MM2S_SRC` | RW | `[15:0]` Source SRAM word address |
| `0x0C` | `MM2S_LEN` | RW | `[15:0]` Transfer length in 32-bit words |
| `0x10` | `S2MM_CTRL` | RW / W1P | `[0]` Start pulse, `[1]` Interrupt enable |
| `0x14` | `S2MM_STAT` | RO | `[0]` Busy, `[1]` Done, `[2]` Framing error |
| `0x18` | `S2MM_DST` | RW | `[15:0]` Destination SRAM word address |
| `0x1C` | `S2MM_LEN` | RW | `[15:0]` Expected length in 32-bit words |
| `0x20` | `SG_CTRL` | RW / W1P | `[0]` Start Scatter-Gather chain |
| `0x24` | `SG_STAT` | RO | `[0]` Busy, `[1]` Done, `[2]` Descriptor error |
| `0x28` | `SG_BASE` | RW | `[15:0]` Base SRAM word address of descriptor table |
| `0x2C` | `SG_COUNT` | RW | `[15:0]` Number of descriptors to execute |

## Verification & Coverage Sign-Off
Verified with **Verilator 5.044 (`--binary -Wall --assert`)** with **0 lint warnings** and **15/15 (100.00%)** functional coverage:
1. **Direct-Mode Bursts:** 1-beat, 4-beat, 10-beat, and 20-beat transfers under randomized single-cycle and sustained 4-cycle backpressure stalls.
2. **Scatter-Gather Chaining:** 4-descriptor autonomous chain (`1`, `4`, `12`, and `24` beats) verified bit-for-bit against golden SRAM contents.
3. **Fault Injection:** Zero-length descriptor test confirming immediate halt and `sg_err = 1` assertion.

```text
[DIRECT_TB] PASS: 1 beats (0x0000 -> 0x0080)
[DIRECT_TB] PASS: 4 beats (0x0004 -> 0x0084)
[DIRECT_TB] PASS: 10 beats (0x0010 -> 0x0090)
[DIRECT_TB] PASS: 20 beats (0x0020 -> 0x00a0)
[SG_TB] PASS: All 4 chained Scatter-Gather descriptors verified!
[ERR_TB] PASS: Zero-length descriptor cleanly flagged sg_err=1!
[COV] Functional Coverage Score: 15/15 (100.00%)
```

## Quick Start (Verilator)
```bash
verilator --binary -Wall --assert simple_dma.sv testbench.sv -o Vsim
./obj_dir/Vsim
```
