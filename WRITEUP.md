# Camaleón (`tt_um_lurayd_camaleon`): A Self-Configuring, Zero-Jitter Universal Protocol Emulator ASIC on IHP 130 nm CMOS5L

**Author:** Luis Gonzalez (`@LURAYD`)  
**Target Shuttle:** Tiny Tapeout `ttihp27a` — IHP `ihp-sg13cmos5l` (130 nm CMOS, `8×4` tiles, 50 MHz)  
**Repository:** [github.com/LURAYD/camaleon](https://github.com/LURAYD/camaleon)  
**License:** Apache-2.0  

---

## Abstract

**Camaleón** is a 50 MHz, single-clock synchronous protocol emulator ASIC designed for the **Jane Street Protocol Emulator ASIC Competition** on Tiny Tapeout (`ttihp27a`, IHP 130 nm CMOS5L, `8×4` tiles). Rather than implementing hardwired UART, SPI, and I²C blocks or forcing a slow software CPU to bit-bang pins, Camaleón combines:

1. **Four parallel Spatial Wire Cells (`WC0–WC3`)** driven by dual-split pulse-width timers (`T_SPLIT0`, `T_SPLIT1`), a 16-bit `LUT4` line coder, open-drain wait-for-release clock stretching, hardware **Manchester IEEE 802.3 RX with mid-bit CDR** and **USB Low-Speed NRZI RX**, and **zero-dead-cycle double-buffered packet streaming (`tx_shadow`)**.
2. **A pure-hardware In-Situ Protocol Inference Engine (`LEARN`)** that observes an unknown serial wire without dividers or multipliers, infers bit period ($T_{\min}$), idle polarity, frame length, static header/framing masks, and secondary-pin response latency, and self-configures a Wire Cell in a single clock cycle (`OP_APPLY_LEARN`).
3. **A 0.0 ns jitter Autonomous Hardware Reflex Transponder (`UNIT_REFLEX`, `WC0 → WC1`)** that triggers deterministic hardware-timed replies with payload forwarding completely decoupled from Micro-FSM SRAM, CRC, or FIFO stalls.
4. **A 32-bit binary Micro-FSM orchestrator** executing from one hardened **IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` 16-kbit SRAM** macro alongside a programmable 1-to-32-bit **MSB-aligned nibble-serial CRC engine** and four Host-SPI-accessible FIFOs.

Across four independent verification layers—**10 cycle-accurate Python golden suites**, **9 `cocotb` RTL tests**, **3 unmodified third-party `cocotbext` protocol oracles (UART, SPI, I²C)**, and **18 automated hardware fault-injection mutants (`18/18 = 100.0%` killed)**—Camaleón demonstrates full-duplex standard protocols, unforeseen encodings (WS2812, Dallas 1-Wire, 10BASE-T Manchester, USB NRZI), blind protocol reverse-engineering, and deterministic `0.0 ns` turnaround jitter within ~1,456 flip-flops (~16% of the `8×4` standard-cell budget).

---

## I. Silicon Lineage & Design Motivation

Camaleón is the third generation of a continuous hardware research lineage built around **divider-free, streaming $O(1)$-memory spatial correlation**:

| Generation | Project / Tapeout | Process / Area | Core Hardware Principle |
| :--- | :--- | :--- | :--- |
| **Gen 0** | `T_LUIS` (Thesis) | X-FAB XT018 (180 nm) | Focal-plane optical speckle correlation via streaming register accumulation without frame buffers or hardware dividers. |
| **Gen 1** | `ISCPE-10` (`tt_um_lurayd_iscpe`, `LURAYD/DETECTOR`) | Sky130 `ttsky26d` (`1×1` tile, Mux 203, taped out) | Proved `ACC_AND`/`ACC_OR` bitwise static-mask protocol inference and single-tile routing discipline (~241 FFs). |
| **Gen 2** | **Camaleón v2** (`tt_um_lurayd_camaleon`) | IHP `sg13cmos5l` (`8×4` tiles + 16 kb SRAM) | Full universal protocol emulator: 4 Spatial Wire Cells, `LEARN` + `APPLY_LEARN`, `tx_shadow`, Manchester/NRZI RX + CDR, `UNIT_REFLEX` (0.0 ns jitter), MSB-aligned CRC-32, Host SPI + 4 FIFOs. |

Most protocol emulators fall into one of two extremes:
- **Hardwired multi-peripheral SoCs** excel at UART/SPI/I²C but cannot adapt to unforeseen physical encodings (WS2812 asymmetric PWM, 1-Wire open-drain slots, Manchester, NRZI, or proprietary framing).
- **Pure bit-banging microcontrollers** are flexible but suffer from instruction-fetch jitter, poor high-rate full-duplex concurrency, and high host intervention.

Camaleón resolves this tradeoff by separating **cycle-exact physical-layer waveform synthesis/recovery** (Spatial Wire Cells + `UNIT_REFLEX`) from **transaction-level control flow** (32-bit Micro-FSM in 512×32 SRAM) and **blind physical-layer discovery** (`LEARN`).

---

## II. Microarchitecture & Formal Formulation

```mermaid
flowchart LR
    Host["Host SPI Mode 0<br/>(ui_in[2:0], uo_out[1:0])"] --> SPI["iscpe_host_spi<br/>(Burst SRAM & FIFO)"]
    SPI <--> SRAM["IHP 512×32 SRAM<br/>(RM_IHPSG13_1P_512x32)"]
    SPI <--> FIFOs["4× Hardware FIFOs<br/>(TX0, RX1, STAT2, AUX3)"]
    SRAM --> FSM["iscpe_micro_fsm<br/>(32-bit ISA, 4×32b Regs)"]
    FIFOs <--> FSM
    FSM --> CRC["iscpe_crc<br/>(MSB-Aligned 4b/cyc)"]
    FSM --> LEARN["iscpe_learn<br/>(4-Bin Hist + ACC_AND/OR)"]
    FSM --> WCs["4× Spatial Wire Cells<br/>(WC0/1: 32b+FUZZ+SHADOW<br/>WC2/3: 16b)"]
    LEARN -- "1-cycle APPLY_LEARN" --> WCs
    WCs -- "WC0 ev_match / pay" --> REFLEX["UNIT_REFLEX<br/>(0.0 ns Jitter Trigger)"]
    REFLEX -- "cmd_start + load_tx" --> WCs
    WCs <--> PADS["19 Protocol Pads<br/>(P0..7 Bidi, P8..12 In, P13..18 Out+Loopback)<br/>2-FF Sync + 1-FF Pad Reg"]
```

### 1. Spatial Wire Cells (`src/iscpe_wire_cell.v`)

Each Wire Cell (`WC0/WC1`: 32-bit + `FUZZ` + `tx_shadow`; `WC2/WC3`: 16-bit) operates strictly on `posedge clk` at 50 MHz (`20 ns` tick resolution). For a logical bit $b_{\text{raw}} \in \{0,1\}$, bit timer $t \in [0, T_{\text{eff}})$, previous line state $b_{\text{prev}}$, and auxiliary state bit $q$, the instantaneous line output is:

$$\phi(t) = \mathbb{1}\!\left[t \ge T_{\text{split}}(b_{\text{raw}})\right], \qquad y(t) = \text{LUT4}\!\left[\,8\,b_{\text{raw}} + 4\,b_{\text{prev}} + 2\,\phi(t) + q\,\right]$$

where $T_{\text{split}}(0) = \text{t\_split0}$ and $T_{\text{split}}(1) = \text{t\_split1}$. A single 16-bit `LUT4` constant spans all target line codings with zero dedicated protocol datapaths:

| Encoding / Protocol | `LUT4` | `t_split0 / t_split1` | Notes |
| :--- | :---: | :---: | :--- |
| NRZ (UART, SPI, I²C) | `0xFF00` | $T/2,\; T/2$ | Open-drain + `CLK_INTERNAL_STRETCH` for I²C |
| IEEE 802.3 Manchester (10BASE-T) | `0xCC33` | $T/2,\; T/2$ | Bit `1`: `0→1`, Bit `0`: `1→0`; hardware RX + mid-bit CDR |
| USB Low-Speed NRZI | `0xF00F` | $T/2,\; T/2$ | Bit `0` toggles line, Bit `1` holds; hardware RX (`rx_enc=2`) |
| WS2812 Asymmetric PWM | `0x3333` | $20,\; 40$ ($T=62$) | Exact 400 ns / 800 ns high pulses @ 50 MHz |
| Dallas 1-Wire Open-Drain | `0xCCCC` | $T_{\text{long}},\; T_{\text{short}}$ | Push-pull-free open-drain write & pulse-width RX |

**Single-Stage Output Registration (v2 Fix):** `out_data`, `oe_data`, `out_clk`, and `oe_clk` are purely combinational inside `iscpe_wire_cell.v` and registered exactly once at `pad_out` / `pad_oe` in `src/project.v`. Every bit—including the final bit of every frame—holds its exact programmed width `period` with zero 1-cycle truncation and zero spurious SCL glitches on I²C handoffs.

**Zero-Dead-Cycle Packet Streaming (`tx_shadow`):** On `WC0` and `WC1` (`HAS_SHADOW=1`), issuing `OP_WC_LOAD` while `active == 1` writes into `tx_shadow` and sets `tx_shadow_valid`. On the final clock tick of the active frame (`finishing == 1`), `tx_data <= tx_shadow` reloads atomically with `active <= 1`, eliminating all inter-frame dead cycles. Hardware backpressure asserts:

$$\text{shadow\_full} = \text{active} \land (\text{tx\_shadow\_valid} \lor \text{load\_tx})$$

which stalls back-to-back `OP_WC_LOAD` instructions in `iscpe_micro_fsm.v` without pipeline hazards or software `NOP`s.

**Hardware Manchester RX + Mid-Bit CDR & NRZI RX (`rx_enc[1:0]`):**
- `rx_enc = 1` (Manchester): samples the first half-bit at $t = \lfloor T_{\text{split0}}/2 \rfloor$ (`first_half_rx`), flags any missing mid-bit transition (`first_half_rx == rx_in`) into `mismatch_cnt`, and re-centers the bit timer to $T_{\text{split0}} + 1$ whenever a mid-bit edge arrives within $\pm 1$ tick of $T_{\text{split0}}$ (`cdr_hit`).
- `rx_enc = 2` (NRZI): decodes $b_k = \mathbb{1}[\text{rx\_in} = b_{\text{prev}}]$ and preserves `prev_bit <= rx_in` across bit boundaries.

### 2. Divider-Free, Multiplier-Free Hardware `LEARN` Engine (`src/iscpe_learn.v`)

Observing any protocol pin `P0..P18` through a 3-FF hysteresis deglitcher:
1. **Bit-Period Calibration (`ST_CAL`):** Measures inter-edge pulse widths $w \ge \text{glitch\_min}$ and clusters them into a 4-bin hardware histogram with $\pm 12.5\%$ tolerance computed purely by bit-shift ($\text{tol}_i = \max(1, w_i \gg 3)$). The minimum bin confirmed $\ge 2$ times locks $T_{\min}$.
2. **Multiplier-Free EOP Detection:** End-of-packet silence threshold uses power-of-2 shifts (`eop_gap = t_min << eop_sh`, `eop_sh` $\in \{1,2,3,4\}$), eliminating all hardware multipliers.
3. **Structural Mask Extraction (`ST_CAPTURE`):** Samples $N$ frames at bit centers using 3-sample majority voting and updates two 32-bit running accumulators:
   $$\text{ACC\_AND} \leftarrow \text{ACC\_AND} \land F_k, \qquad \text{ACC\_OR} \leftarrow \text{ACC\_OR} \lor F_k$$
   $$\text{STATIC\_MASK} = \neg(\text{ACC\_AND} \oplus \text{ACC\_OR}) \land (2^L - 1), \qquad \text{STATIC\_VAL} = \text{ACC\_AND} \land (2^L - 1)$$
   Bits that remain invariant across all $N$ frames (start bits, preambles, sync headers, stop bits) automatically receive mask `1`; payload bits receive mask `0`.
4. **1-Cycle Self-Configuration (`OP_APPLY_LEARN`):** Transfers $(T_{\min}, L, \text{idle\_lvl}, \text{STATIC\_MASK}, \text{STATIC\_VAL})$ directly into any Wire Cell in `WC_TX_MIMIC` or `WC_RX_MATCH` mode and loads the measured secondary-pin response latency (`resp_delay`) into `R3`.

### 3. 0.0 ns Jitter Autonomous Hardware Reflex Transponder (`UNIT_REFLEX`)

In real-time transponders and low-latency protocol responders, routing an RX-completion event through a Micro-FSM introduces variable jitter depending on SRAM fetch stalls, active CRC computations, or FIFO polling. `UNIT_REFLEX` (`csr_unit = 6` in `src/project.v`) monitors `WC0`'s `ev_match` (or `ev_done`) directly in hardware, counts down an exact 16-bit `reflex_delay`, and drives `WC1`'s `cmd_start` (and optional `load_tx` forwarding `WC0.rx_payload`) on the exact target clock edge—achieving **0.0 ns turnaround jitter** regardless of Micro-FSM background load.

### 4. MSB-Aligned $O(W)$ Nibble-Serial CRC (`src/iscpe_crc.v`)

Supporting arbitrary 1-to-32-bit polynomials (`CRC-5`, `CRC-8`, `CRC-16-CCITT`, `IEEE 802.3 CRC-32`) naively requires variable-index bit taps and a 32×32 dynamic bit-reversal crossbar, which caused multi-hour Yosys ABC optimization in v1. In v2, `crc_reg` is stored **MSB-aligned to bit 31** ($\text{shift\_up} = 32 - W$, lower $32-W$ bits mathematically guaranteed zero):
- The 4-bit nibble step always taps fixed bit `next_crc[31]` (`0` dynamic muxes).
- `ref_out = 1` reduces to a **0-gate wire reversal** (`rev_crc[i] = crc_reg[31 - i]`), which automatically places the reflected $W$-bit CRC right-aligned in bits `[W-1:0]`.

---

## III. Physical Design on IHP SG13CMOS5L (`8×4` Tiles)

Hardening an IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` macro inside Tiny Tapeout's single-layer vertical `Metal4` PDN (`FP_PDN_MULTILAYER = 0`, no user `TopMetal1`) requires three targeted LibreLane plugin steps packaged in [`librelane_plugin_camaleon/`](librelane_plugin_camaleon/__init__.py) and enabled in [`src/config.json`](src/config.json):

1. **`Camaleon.ExtendPowerStripes` (`+OpenROAD.GeneratePDN`):** Replaces `pdngen`'s cut power stubs with full-height `Metal4` `VPWR`/`VGND` stripes aligned directly to the SRAM's `VDD!`, `VDDARRAY!`, and `VSS!` columns (macro placed on the `44.96 µm` pitch grid at `[273.12, 3.78]`, orientation `FS`), satisfying both macro power delivery and Tiny Tapeout's `pin_check.py`.
2. **`Camaleon.BuffersOnSramPins` (`+OpenROAD.CTS`):** Because IHP CMOS5L leaves `LAYERS_RC` empty and the SRAM macro enforces tight `0.5952 ns` slow-corner input slew and `0.064 pF` output load limits, this step places one `sg13cmos5l_buf_2` beside each of the **108 live signal pins** (`76` inputs + `32` outputs) of `u_sram.ram_a` and freezes the short pin nets via `RSZ_DONT_TOUCH_RX: "^sram_pin_net_"`, enabling clean `MAX_SLEW_VIOLATION_CORNERS: ["*"]` and `MAX_CAP_VIOLATION_CORNERS: ["*"]` sign-off across all three PVT corners.
3. **`Camaleon.DiodesOnSramPins` (`+OpenROAD.ResizerTimingPostCTS`):** Places `sg13cmos5l_antennanp/A` diodes at the buffer input of every SRAM input net prior to global routing, plus patches Netgen's stray `\VDD!` JSON escape in LVS reporting.

*Attribution:* `odb_stripes.py`, `odb_sram_diodes.py`, and the Netgen JSON escape workaround are adapted under Apache-2.0 from Ken Pettit (`kdp1965/ihp-um-janestreet-prism`) and Mike Kovetsky (`MikeKovetsky/protoemu`), with `odb_sram_buffers.py` adapted for Camaleón's single-macro (`MACROS=1`) architecture.

### Estimated Resource Budget (`8×4` IHP CMOS5L Tiles)

| Subsystem | Flip-Flops | Notes |
| :--- | ---: | :--- |
| `WC0` + `WC1` (32-bit + FUZZ + `tx_shadow`) | 408 | Full-featured primary Wire Cells |
| `WC2` + `WC3` (16-bit) | 232 | Auxiliary concurrent Wire Cells |
| `LEARN` Engine | 210 | 4-bin histogram + 32b `ACC_AND`/`ACC_OR` |
| `Micro-FSM` Orchestrator | 148 | 4×32b regs, PC/LINK, timers, pin override |
| `CRC` Engine (MSB-aligned, 4b/cyc) | 96 | 0 crossbars, 0 dynamic taps |
| `UNIT_REFLEX` Controller | 52 | 0.0 ns jitter `WC0 → WC1` reflex |
| Host SPI + 4× FIFOs + Pad Sync/Regs | 310 | 2-FF sync + 1-FF output regs on 19 pins |
| **Total Standard-Cell Flip-Flops** | **1,456** | **~3,600 comb cells (~16% of 32k cell budget)** |
| **Hard SRAM Macros** | **1** | `RM_IHPSG13_1P_512x32_c2_bm_bist` (16 kbit) |

---

## IV. Multi-Layer Verification & Real Bugs Caught

Camaleón is verified by four independent, CI-enforced layers (`.github/workflows/test.yaml`):

| Verification Layer | Suite | Scope | Result |
| :--- | :--- | :--- | :---: |
| **1. Golden Model** | [`tests/test_scenarios.py`](tests/test_scenarios.py) | UART (±2% drift), SPI Master↔Target, I²C + 250-cyc stretch, WS2812, Manchester + CRC-32, LEARN→MIMIC→FUZZ, Blind UART Auto-Learn, 1-Wire + 3-FF Maj, Host SPI boot, Gapless `tx_shadow` Manchester/NRZI, 0.0 ns `REFLEX` + `soft_rst` + SPI bursts | **10 / 10 PASS** |
| **2. RTL Simulation** | [`test/test.py`](test/test.py) | Full-chip `tt_um_lurayd_camaleon` Verilog-2005 + IHP SRAM behavioral model via `cocotb` / Icarus | **9 / 9 PASS** |
| **3. Third-Party Oracles** | [`test/oracle/test_oracles.py`](test/oracle/test_oracles.py) | Unmodified `cocotbext-uart` (`UartSource`/`UartSink`), `cocotbext-spi` (`SpiSlaveBase`), `cocotbext-i2c` (`I2cMemory` 0x50 EEPROM) wired directly to physical DUT pads | **3 / 3 PASS** |
| **4. Mutation Testing** | [`tests/test_mutants.py`](tests/test_mutants.py) | 18 targeted hardware fault injections across WC, LEARN, CRC, REFLEX, SPI, and top-level loopback | **18 / 18 (100.0%) KILLED** |

### Real Hardware & Testbench Bugs Caught During v1 → v2 Hardening

1. **Last-Bit 1-Cycle TX Truncation (`iscpe_wire_cell.v`):** In v1, registered `out_data` inside `WireCell` was overwritten with `idle_out` on `finishing`, truncating the final bit to `period - 1` cycles. Moving pin drive to combinational logic registered once at `pad_out`/`pad_oe` restored exact `period`-cycle bit symmetry.
2. **Back-to-Back `OP_CRC_FEED → OP_CRC_READ` Race (`iscpe_micro_fsm.v`):** Because `crc_feed_start` is registered 1 cycle before `u_crc.busy` rises, an adjacent `OP_CRC_READ` could read stale CRC state. Fixed via `crc_busy_eff = crc_busy || crc_feed_start` and verified in RTL Test 8.
3. **Back-to-Back `OP_FIFO_PULL` 1-Cycle FWFT Hazard (`iscpe_micro_fsm.v`):** Caught directly by RTL Test 9 (`0xDEADBEEF` read twice on consecutive `OP_FIFO_PULL` instructions while `fifo0_pop` was advancing `rptr`). Fixed by including `fifo0_pop` / `fifo3_pop` in `stall_fifo_pull` and `stall_wc_load`.
4. **Speculative `CMD_FIFO1_POP` Double-Pop (`iscpe_host_spi.v`):** Caught by RTL Tests 2 & 6 when adding multi-word SPI burst pops. Moving `fifo1_pop` from `pop_sub == 0` to `pop_sub == 1` eliminated speculative pops on single-word CS# transfers while preserving seamless multi-word bursts.
5. **Off-by-1 EMI Glitch Placement (`tests/test_scenarios.py`):** Caught by automated mutation test `M04_WC_bypass_majority_filter` surviving on the first run; aligning the 1-cycle EMI spike to the exact post-2-FF-sync sample cycle (`40 + 2*40 + 21`) raised the mutation kill score from `17/18` to **`18/18 (100.0%)`**.

---

## V. Competitive Positioning & Honest Scope Limits

| Capability | Fixed UART/SPI/I²C | Software MCU Bit-Bang | Table/FSM-Only Emulator | **Camaleón v2** |
| :--- | :---: | :---: | :---: | :---: |
| Standard UART / SPI / I²C + Stretch | Yes | Limited | Yes | **Yes (3rd-party oracle verified)** |
| Unforeseen PWM / 1-Wire / Manchester / NRZI | No | Jittery | Partial | **Yes (LUT4 + Dual-Split + HW RX/CDR)** |
| Gapless Multi-Byte Streaming | Yes | No | Yes | **Yes (`tx_shadow`, 0 dead cycles)** |
| Deterministic Turnaround Jitter | Fixed | High (ISR) | Low | **0.0 ns (`UNIT_REFLEX` hardware bypass)** |
| Blind Unknown-Protocol Auto-Learn | No | Offline SW | No | **Yes (Pure-HW `LEARN` + 1-cyc `APPLY_LEARN`)** |
| In-Line Fuzzing / Fault Injection | No | Software | Rare | **Yes (Hardware bit-flip + timing delta)** |

**Honest Scope Limits:** Camaleón targets digital single-ended serial protocols up to ~12.5 Mbps (with 50 MHz system clock, `>= 4` ticks/bit for clean internal sampling) and frame payloads up to 32 bits per Wire Cell burst (chained seamlessly via `tx_shadow`). It does **not** include analog differential transceivers (USB D+/D- analog PHY, CAN transceivers, LVDS SERDES), multi-megabyte packet buffers, or clock-data recovery for multi-hundred-MHz links.

---

## VI. References

1. L. Gonzalez, *Arquitectura y Aportes Digitales — Procesador de Correlación de Speckle Óptico (`T_LUIS`, X-FAB XT018)*, Thesis Technical Report.
2. L. Gonzalez, *ISCPE-10 (`tt_um_lurayd_iscpe`)*, Tiny Tapeout Sky130 `ttsky26d` `1×1` Tapeout (`LURAYD/DETECTOR`).
3. Jane Street & Tiny Tapeout, *Protocol Emulator ASIC Competition*, `ttihp27a` (`ihp-sg13cmos5l`, `8×4` tiles), 2026–2027.
4. K. Pettit, `ihp-um-janestreet-prism` (IHP CMOS5L SRAM Metal4 PDN & antenna diode LibreLane plugin, Apache-2.0), 2026.
5. M. Kovetsky, `protoemu` (IHP CMOS5L SRAM pin-buffer LibreLane plugin, Apache-2.0), 2026.
6. A. Forencich, `cocotbext-uart`, `cocotbext-i2c`; S. H. / `cocotbext-spi` third-party verification frameworks.
