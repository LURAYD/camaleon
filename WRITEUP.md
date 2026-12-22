# Camaleón (`tt_um_lurayd_camaleon`): A Self-Configuring Protocol Emulator ASIC with Fixed-Cycle Replies on IHP 130 nm CMOS5L

**Author:** Luis Gonzalez (`@LURAYD`)  
**Target Shuttle:** Tiny Tapeout `ttihp27a` — IHP `ihp-sg13cmos5l` (130 nm CMOS, `8×4` tiles, 50 MHz)  
**Repository:** [github.com/LURAYD/camaleon](https://github.com/LURAYD/camaleon)  
**License:** Apache-2.0  

---

## Abstract

**Camaleón** is a 50 MHz, single-clock synchronous protocol emulator ASIC designed for the **Jane Street Protocol Emulator ASIC Competition** on Tiny Tapeout (`ttihp27a`, IHP 130 nm CMOS5L, `8×4` tiles). Rather than implementing hardwired UART, SPI, and I²C blocks or forcing a slow software CPU to bit-bang pins, Camaleón combines:

1. **Four parallel Spatial Wire Cells (`WC0–WC3`)** driven by dual-split pulse-width timers (`T_SPLIT0`, `T_SPLIT1`), a 16-bit `LUT4` line coder, open-drain wait-for-release clock stretching, hardware **Manchester IEEE 802.3 RX with mid-bit CDR** and **USB Low-Speed NRZI RX**, programmable **bit stuffing** for USB, CAN and HDLC-style framing, and **zero-dead-cycle double-buffered packet streaming (`tx_shadow`)**.
2. **A pure-hardware In-Situ Protocol Inference Engine (`LEARN`)** that observes an unknown serial wire without dividers or multipliers, infers bit period ($T_{\min}$), idle polarity, frame length, static header/framing masks, and secondary-pin response latency, and self-configures a Wire Cell in a single clock cycle (`OP_APPLY_LEARN`).
3. **An autonomous hardware reflex transponder (`UNIT_REFLEX`, `WC0 → WC1`)** that triggers deterministic hardware-timed replies with payload forwarding completely decoupled from Micro-FSM SRAM, CRC, or FIFO stalls.
4. **A 32-bit binary Micro-FSM orchestrator** executing from one hardened **IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` 16-kbit SRAM** macro alongside a programmable 1-to-32-bit **MSB-aligned nibble-serial CRC engine** and four Host-SPI-accessible FIFOs.

The affine reply unit learns stateless byte transformations from observed frame pairs and abstains on uncovered requests. The verification suite includes 11 baseline Python scenarios, an affine model check, a bit-stuffing check, twelve protocol programs run against simulated parts, 45 full-chip RTL tests, two boundary benches, four tests using three third-party protocol libraries and 18 mutations of the Python model. For direct REFLEX requests, the measured WC0-event-to-WC1-output delay in the internal-clock tests was the programmed delay plus two cycles. The separate affine path delivered all 494 held-out replies across two transformations at the programmed 11-cycle deadline from acceptance. Generic synthesis with Yosys 0.71 produced 3,570 flip-flops and one black-box SRAM after flattening.

---

## I. Silicon Lineage & Design Motivation

Camaleón is the third generation of a continuous hardware research lineage built around **divider-free, streaming $O(1)$-memory spatial correlation**:

| Generation | Project / Tapeout | Process / Area | Core Hardware Principle |
| :--- | :--- | :--- | :--- |
| **Gen 0** | `T_LUIS` (Thesis) | X-FAB XT018 (180 nm) | Focal-plane optical speckle correlation via streaming register accumulation without frame buffers or hardware dividers. |
| **Gen 1** | `ISCPE-10` (`tt_um_lurayd_iscpe`, `LURAYD/DETECTOR`) | Sky130 `ttsky26d` (`1×1` tile, Mux 203, taped out) | Proved `ACC_AND`/`ACC_OR` bitwise static-mask protocol inference and single-tile routing discipline (~241 FFs). |
| **Gen 2** | **Camaleón v2** (`tt_um_lurayd_camaleon`) | IHP `sg13cmos5l` (`8×4` tiles + 16 kb SRAM) | Full universal protocol emulator: 4 Spatial Wire Cells, `LEARN` + `APPLY_LEARN`, `tx_shadow`, Manchester/NRZI RX + CDR, `UNIT_REFLEX` (fixed-cycle launch), MSB-aligned CRC-32, Host SPI + 4 FIFOs. |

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
    WCs -- "WC0 + WC2 pairs" --> AFF["Affine reply unit"]
    AFF -- "covered byte at deadline" --> WCs
    WCs -- "WC0 ev_match / pay" --> REFLEX["UNIT_REFLEX<br/>(fixed-cycle trigger)"]
    REFLEX -- "cmd_start + load_tx" --> WCs
    WCs <--> PADS["19 Protocol Pads<br/>(P0..7 Bidi, P8..12 In, P13..18 Out+Loopback)<br/>2-FF Sync + 1-FF Pad Reg"]
```

### 1. Spatial Wire Cells (`src/iscpe_wire_cell.v`)

Each Wire Cell (`WC0/WC1`: 32-bit + `FUZZ` + `tx_shadow`; `WC2/WC3`: 16-bit) operates strictly on `posedge clk` at 50 MHz (`20 ns` tick resolution). For a logical bit $b_{\text{raw}} \in \{0,1\}$, bit timer $t \in [0, T_{\text{eff}})$, previous line state $b_{\text{prev}}$, and fixed address bit $q=0$, the instantaneous line output is:

$$\phi(t) = \mathbb{1}\!\left[t \ge T_{\text{split}}(b_{\text{raw}})\right], \qquad y(t) = \text{LUT4}\!\left[\,8\,b_{\text{raw}} + 4\,b_{\text{prev}} + 2\,\phi(t) + q\,\right]$$

where $T_{\text{split}}(0) = \text{t\_split0}$ and $T_{\text{split}}(1) = \text{t\_split1}$. The CSR retains its 16-bit layout for compatibility. In this revision `state_ff` stays zero, so the eight even entries implement a three-input function. External-clock operation also fixes the phase at zero.

| Encoding / Protocol | `LUT4` | `t_split0 / t_split1` | Notes |
| :--- | :---: | :---: | :--- |
| NRZ (UART, SPI, I²C) | `0xFF00` | $T/2,\; T/2$ | Open-drain + `CLK_INTERNAL_STRETCH` for I²C |
| Manchester, IEEE 802.3 polarity | `0xCC33` | $T/2,\; T/2$ | Bit `1`: `0→1`, Bit `0`: `1→0`; hardware RX + mid-bit CDR. TX verified at 6 cycles/bit (8.33 Mbps at 50 MHz) with CRC-32 |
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

**Bit Stuffing (CSR `stuff`, 30):** Many protocols insert an extra bit after a run of identical bits so that the receiver keeps seeing edges. USB inserts a 0 after six 1s, CAN inserts the opposite bit after five equal bits, and HDLC inserts a 0 after five 1s. A fixed table of line codes cannot express this, because the inserted bit depends on the history of the data. Each wire cell therefore counts the current run at the end of every data bit. `stuff[2:0]` sets the run length $N$ (0 disables stuffing) and `stuff[3]` chooses between counting ones (USB, HDLC) and counting equal bits (CAN). When the run reaches $N$, the next bit slot carries the stuff bit and the data index does not advance:

$$s = \begin{cases} 0 & \text{ones mode} \\ \lnot b_{\text{run}} & \text{equal-bits mode} \end{cases}$$

The transmitter sends $s$ through the same `LUT4`, so stuffing happens before NRZI or Manchester coding, as USB requires. The receiver samples the slot, checks that it carries $s$, counts a mismatch into `mismatch_cnt` otherwise, and does not store it. A stuff bit triggered by the last data bit is still sent before the frame ends. The run counter survives a `tx_shadow` reload, so a packet longer than 32 bits is stuffed as one stream; `START_WC` resets it. The cost is 10 flip-flops per cell (run counter, run value, slot flag, last received bit, and the 4-bit CSR).

### 2. Divider-Free, Multiplier-Free Hardware `LEARN` Engine (`src/iscpe_learn.v`)

Observing any protocol pin `P0..P18` through a 3-FF hysteresis deglitcher:
1. **Bit-Period Calibration (`ST_CAL`):** Measures inter-edge pulse widths $w \ge \text{glitch\_min}$ and clusters them into a 4-bin hardware histogram with $\pm 12.5\%$ tolerance computed purely by bit-shift ($\text{tol}_i = \max(1, w_i \gg 3)$). The minimum bin confirmed $\ge 2$ times locks $T_{\min}$.
2. **Multiplier-Free EOP Detection:** End-of-packet silence threshold uses power-of-2 shifts (`eop_gap = t_min << eop_sh`, `eop_sh` $\in \{1,2,3,4\}$), eliminating all hardware multipliers. Calibration and capture share a saturating 20-bit counter. Pulses above 65,535 clocks are excluded from the 16-bit histogram. The 16-bit response delay saturates at 65,535 clocks.
3. **Structural Mask Extraction (`ST_CAPTURE`):** Samples $N$ frames at bit centers using 3-sample majority voting and updates two 32-bit running accumulators:
   $$\text{ACC\_AND} \leftarrow \text{ACC\_AND} \land F_k, \qquad \text{ACC\_OR} \leftarrow \text{ACC\_OR} \lor F_k$$
   $$\text{STATIC\_MASK} = \neg(\text{ACC\_AND} \oplus \text{ACC\_OR}) \land (2^L - 1), \qquad \text{STATIC\_VAL} = \text{ACC\_AND} \land (2^L - 1)$$
   Bits that remain invariant across all $N$ frames (start bits, preambles, sync headers, stop bits) automatically receive mask `1`; payload bits receive mask `0`.
4. **1-Cycle Self-Configuration (`OP_APPLY_LEARN`):** Transfers $(T_{\min}, L, \text{idle\_lvl}, \text{STATIC\_MASK}, \text{STATIC\_VAL})$ directly into any Wire Cell in `WC_TX_MIMIC` or `WC_RX_MATCH` mode and loads the measured secondary-pin response latency (`resp_delay`) into `R3`.

### 3. Autonomous hardware reply arbitration (`UNIT_REFLEX`)

Unit 6 accepts a WC0 completion or match when WC1 is idle, configured for transmission and free of an arriving firmware command. One request can be outstanding. The first accepted payload and its deadline survive subsequent triggers. An instruction still in decode that would modify WC1 waits until the reply finishes, including any FIFO pop or other cells in its start/stop mask. A new delay applies to future requests. Writing control cancels a pending request even at expiry. An active transmission continues until completion or reset.

With dedicated pins, internally timed TX and output initially disabled, RTL test 12 observed the first registered output enable exactly `delay + 2` cycles after WC0 completion for delays 0, 8 and 13. The two stages are command acceptance and pad registration. Test 9 measured zero cycle variation over four echoes with CRC work. Neither observation measures analog jitter, asynchronous input uncertainty or external clock progress. The host can inspect rejections, unread RX overwrites and current reservation through [STATUS_READ](docs/ARCHITECTURE_SPEC.md).

### 4. MSB-Aligned $O(W)$ Nibble-Serial CRC (`src/iscpe_crc.v`)

Supporting arbitrary 1-to-32-bit polynomials (`CRC-5`, `CRC-8`, `CRC-16-CCITT`, `IEEE 802.3 CRC-32`) naively requires variable-index bit taps and a 32×32 dynamic bit-reversal crossbar, which caused multi-hour Yosys ABC optimization in v1. In v2, `crc_reg` is stored **MSB-aligned to bit 31** ($\text{shift\_up} = 32 - W$, lower $32-W$ bits mathematically guaranteed zero):
- The 4-bit nibble step always taps fixed bit `next_crc[31]` (`0` dynamic muxes).
- `ref_out = 1` reduces to a **0-gate wire reversal** (`rev_crc[i] = crc_reg[31 - i]`), which automatically places the reflected $W$-bit CRC right-aligned in bits `[W-1:0]`.

### 5. Learning an affine reply from observed traffic

The [unit 7 datapath](src/iscpe_affine.v) models a stateless byte transformation $y = Ax \oplus b$ over GF(2). WC0 and WC2 extract request and response bytes using configured framing masks. Training pairs the two completion events within a programmable window. In check mode the basis is frozen and a mismatching or uncovered observation blocks subsequent replies until reset. Response mode permits partial coverage under an explicit affine assumption.

The reducer appends a constant one to each input, then eliminates one pivot per cycle, starting at the constant coordinate. Row $i$ stores eight response bits and $8-i$ residual input bits. Omitting known zeros and the pivot saves 45 of the 153 row bits. The resulting 108 data bits and nine validity bits describe at most nine independent observations. A dependent pair with a nonzero output residual contradicts the learned relation. A query missing a pivot has no unique response under the model, so the controller leaves P0 undriven. For positive rank $r$, exactly $2^{r-1}$ byte inputs are covered.

For example, observing `00 → 4E`, `01 → 49` and `02 → 40` determines `03 → 47` by XOR of the three observations. Input `04` remains uncovered. The reducer always takes nine clocks. A result at edge $n+9$ can launch WC1 at $n+10$ and reach the registered pad at $n+11$, where $n$ is acceptance of the registered WC0 event. Longer deadlines reuse the same countdown and byte register used during pairing. The [interface specification](docs/ARCHITECTURE_SPEC.md) describes admission, collisions and sticky errors.

**Scope.** Test 18 uses a programmed NRZ envelope and a fixed byte location. The autonomous experiment below infers the period and line code within a fixed byte envelope. The controller assumes that the reference transmitter has been disconnected before enabling a reply. Nine independent pairs identify an affine map but cannot establish that an unknown device is affine or stateless. A quadratic perturbation hidden from the nine examples caused 64 errors among 256 queries in the differential test. The analogous cubic perturbation caused 32 errors and escaped all 28 two-bit checks. An independent validation set or a known device model is needed to justify deployment.

### 6. Time-interleaved line-code discovery

The [autonomous program](model/auto_reply.py) measures the shortest confirmed pulse interval $q$ using LEARN. It then arms all four receivers on the same falling edge with period $4q$. Receiver $j$ records eleven samples at offsets $jq+\lfloor q/2\rfloor$ within successive groups. Bit $i$ of that receiver thus holds slot $4i+j$. This reuses the four existing raw receive registers to inspect a complete 40-slot PWM frame and four guard slots.

At fixed $q$, the three supported templates are disjoint. PWM requires slot 20 low. Both other formats have returned to idle there. Manchester requires slot 18 low at the start of the stop symbol, while NRZ is already idle. The program also checks every fixed slot, every Manchester pair and both middle samples of each PWM symbol. Two isolated frames must agree. The program then configures the cells at period $q$, $2q$ or $4q$ and collects pairs until rank nine, up to 32 attempts. Two further pairs must agree with the frozen basis before service starts. A new read-only instruction, `OBSERVE`, copies the interval, idle level, rank and error into an existing register.

The method assumes enough transitions to expose the shortest interval, high idle gaps, a common period and encoding on both inputs, and one LSB-first byte per frame. A harmonic interval can alias one format into another. In a model counterexample, NRZ byte `0x66` at eight clocks per bit produced a 16-clock estimate. Two all-zero probes passed, but twelve consistent echo pairs reached only rank three and the program halted without driving P0. Template agreement and finite validation cannot guarantee identification under arbitrary traffic.

---

## III. Physical Design on IHP SG13CMOS5L (`8×4` Tiles)

Hardening an IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` macro inside Tiny Tapeout's single-layer vertical `Metal4` PDN (`FP_PDN_MULTILAYER = 0`, no user `TopMetal1`) requires three targeted LibreLane plugin steps packaged in [`librelane_plugin_camaleon/`](librelane_plugin_camaleon/__init__.py) and enabled in [`src/config.json`](src/config.json):

1. **`Camaleon.ExtendPowerStripes` (`+OpenROAD.GeneratePDN`):** Replaces `pdngen`'s cut power stubs with full-height `Metal4` `VPWR`/`VGND` stripes aligned directly to the SRAM's `VDD!`, `VDDARRAY!`, and `VSS!` columns (macro placed on the `44.96 µm` pitch grid at `[3.36, 3.78]`, orientation `FS`, the bottom-left corner), satisfying both macro power delivery and Tiny Tapeout's `pin_check.py`.
2. **`Camaleon.BuffersOnSramPins` (`+OpenROAD.CTS`):** Because IHP CMOS5L leaves `LAYERS_RC` empty and the SRAM macro enforces tight `0.5952 ns` slow-corner input slew and `0.064 pF` output load limits, this step places one `sg13cmos5l_buf_2` beside each of the **108 live signal pins** (`76` inputs + `32` outputs) of `u_sram.ram_a` and freezes the short pin nets via `RSZ_DONT_TOUCH_RX: "^sram_pin_net_"`, enabling clean `MAX_CAP_VIOLATION_CORNERS: ["*"]` sign-off across all three PVT corners (slew: see *Layout and timing closure*).
3. **`Camaleon.DiodesOnSramPins` (`+OpenROAD.ResizerTimingPostCTS`):** Places `sg13cmos5l_antennanp/A` diodes at the buffer input of every SRAM input net prior to global routing, plus patches Netgen's stray `\VDD!` JSON escape in LVS reporting.

### Layout and timing closure

Run [`50581024139`](https://github.com/LURAYD/camaleon/actions/runs/50581024139) (LibreLane `3.1.0.dev4`, pinned in the GDS workflow) is the first build to complete the flow. Three changes got it there:

1. **SRAM in the corner.** Metal3 is the tile's only horizontal routing layer, and the macro blocks it over 417 × 189 µm. At `[273.12, 3.78]` the SRAM had logic on both sides, global routing ended with 1,174 Metal3 overflow, and 318 of 326 detailed-routing errors were shorts over the macro. At `[3.36, 3.78]` (Ken Pettit's spot on the same stripe grid) overflow is 0 and detailed routing ends with 0 errors. LVS is clean.
2. **Hold uncertainty 0.10 ns.** [`src/base.sdc`](src/base.sdc) is LibreLane's base SDC with `set_clock_uncertainty -hold 0.10` (setup keeps 0.25 ns). Clocks are propagated after CTS, so the measured skew (0.13 ns) is already in every hold check. At 0.25 ns, 3,278 flip-flops failed fast-corner hold by 44 ps on average and repair added 3,727 buffers (+10% area). In that run repair added 59, and hold is met in all three corners with 0.05 ns or more.
3. **Initial typical-corner setup sign-off.** Run [`50695706615`](https://github.com/LURAYD/camaleon/actions/runs/50695706615) later achieved +4.78 ns setup at typical and +9.88 ns at fast, with −4.27 ns on the worst of 516 failing endpoints at slow (1.08 V, 125 °C). Its timing checker accepted setup at typical only.

**Current 50 MHz target.** Setup, hold, slew and capacitance must pass in all three corners. Each Wire Cell tracks its logical bit address in a six-bit register. LEARN counts pulse widths from one and computes four candidate averages in parallel. The micro-FSM selects register write data independently of stall detection. These changes preserve the instruction and pin schedules. The resizer targets extra setup slack after CTS and global routing to cover the delay added by detailed routing. The extracted timing report for each build determines whether it meets the 20 ns period.

*Attribution:* `odb_stripes.py`, `odb_sram_diodes.py`, and the Netgen JSON escape workaround are adapted under Apache-2.0 from Ken Pettit (`kdp1965/ihp-um-janestreet-prism`) and Mike Kovetsky (`MikeKovetsky/protoemu`), with `odb_sram_buffers.py` adapted for Camaleón's single-macro (`MACROS=1`) architecture.

### Generic RTL resource counts

Yosys 0.71, with the 512×32 SRAM treated as a black box, gives the following hierarchical counts. The FIFO storage alone accounts for 896 register bits.

| Subsystem | Flip-flops |
| :--- | ---: |
| WC0 and WC1 | 798 |
| WC2 and WC3 | 542 |
| LEARN | 316 |
| Micro-FSM | 354 |
| CRC | 175 |
| REFLEX and sticky status | 71 |
| Host SPI, four FIFOs and pad registers | 1,112 |
| Affine reducer and controller | 215 |
| **Hierarchical total** | **3,583** |
| **Flattened total** | **3,570** |

With the affine unit enabled in both builds, sharing registers and narrowing the receive paths reduced the flattened count from 3,810 to 3,506 flip-flops (−304, 8.0%) and from 30,088 to 29,405 generic combinational primitives (−683, 2.3%). The micro-FSM issues one destination write per instruction and shares its registered data across destinations (−144 bits). SPI uses the completed receive accumulator directly (−88). WC2 and WC3 zero-extend 16-bit results at the read port (−64). The affine reducer reuses its final byte during the valid cycle (−8). Adding autonomous discovery to that compact baseline kept the same 3,506 flip-flops and changed the generic primitive count from 29,405 to 29,395 (+29 multiplexers, +2 OR, +1 NOT, −42 AND). The 207-word program fits the existing 512-word SRAM. Bit stuffing then added 40 flip-flops (3,506 to 3,546, +1.1%) and 493 generic cells (+1.5%). Registering the bit addresses added 24 flip-flops (3,546 to 3,570). Shared buses can increase fanout. These generic counts do not measure routed area or timing.

```sh
yosys -p 'read_verilog src/*.v; synth -top tt_um_lurayd_camaleon -noabc; stat'
yosys -p 'read_verilog src/*.v; synth -top tt_um_lurayd_camaleon -flatten -noabc; check -assert; stat; select -count t:*DFF*'
```

---

## IV. Multi-Layer Verification & Real Bugs Caught

Camaleón is verified by four CI verification layers (`.github/workflows/test.yaml`):

| Verification Layer | Suite | Scope | Result |
| :--- | :--- | :--- | :---: |
| **1. Golden Model** | [`tests/test_scenarios.py`](tests/test_scenarios.py) | UART (±2% drift), SPI Master↔Target, I²C + 250-cyc stretch, WS2812, Manchester + CRC-32, LEARN→MIMIC→FUZZ, Blind UART Auto-Learn, 1-Wire + 3-FF Maj, Host SPI boot, Gapless `tx_shadow` Manchester/NRZI, REFLEX arbitration, RX overrun, reset and SPI bursts | **11 / 11 PASS** |
| **2. RTL Simulation** | [`test/test.py`](test/test.py) | Full-chip `tt_um_lurayd_camaleon` Verilog-2005 + IHP SRAM behavioral model via `cocotb` / Icarus | **45 / 45 PASS** |
| **Bit stuffing** | [`tests/test_bit_stuffing.py`](tests/test_bit_stuffing.py) + RTL test 26 | Three loopback cases compare bit centers against a reference stuffer for USB-style NRZI and CAN-style equal-bit runs. A fourth checks missing-stuff detection. Two external-clock cases check both raw data and payload when the last sample coincides with frame completion. | **6 / 6 cases** |
| **Protocol programs** | [`tests/test_protocols.py`](tests/test_protocols.py) + 18 RTL tests | USB low speed, CAN, JTAG, SWD, MDIO, PS/2, HDLC, I²S, Quad SPI, LIN, SENT and MIL-STD-1553B against [simulated parts](tests/devices.py), including wrong parity, wrong checksum, missing answers and refused requests | **18 / 18 cases** |
| **3. Third-Party Oracles** | [`test/oracle/test_oracles.py`](test/oracle/test_oracles.py) | Unmodified `cocotbext-uart` (`UartSource`/`UartSink`), `cocotbext-spi` (`SpiSlaveBase`), `cocotbext-i2c` (`I2cMemory` 0x50 EEPROM) wired directly to physical DUT pads | **4 / 4 PASS** |
| **4. Mutation Testing** | [`tests/test_mutants.py`](tests/test_mutants.py) | 18 targeted Python model mutations across WC, LEARN, CRC, REFLEX, SPI, and top-level loopback | **18 / 18 (100.0%) KILLED** |

**Autonomous experiment.** Test 24 loads one image over SPI and reboots it without rewriting SRAM for NRZ at 8 clocks/bit, Manchester at 12 and PWM at 16 and 52. Each run observes four acquisition frames, ten training pairs including a duplicate, two validation pairs and three previously unseen requests. All twelve replies matched the independent pad oracle at the programmed 11-cycle deadline. Test 25 checks silence after a timeout, contradictory formats, a corrupted PWM stop at slot 38 and a wrong validation response. The [model test](tests/test_auto_reply.py) compares the assembled classifier with an enumerated dictionary of 768 valid 44-slot patterns and all 33,792 single-slot flips. Some flips yield another valid payload. This test checks template membership given sampled slots, excluding timing recovery.

**Replacing a working device.** [Test 27](test/test.py) connects P0 to the same wire as the reference answers. The reference is the Q&A watchdog table published for the TI TPS6593-Q1 (SLVSE83B, table 8-9): 16 questions with four answers each, carried here as 8N1 bytes instead of SPI or I²C. The program hears 36 requests, which determine a rank-seven map. The reference is then removed. After two unanswered requests, Camaleón answers all 64 correctly, including 28 that it never heard. The test fails if both devices drive the wire at once. The [demo page](docs/takeover.html) replays a model run, and the [specification](docs/ARCHITECTURE_SPEC.md#takeover) lists the limits.

**Twelve more protocols without new hardware.** Each program in [`examples/`](examples/README.md) takes 24 to 92 of the 512 words. The part at the other end of the wires is a [separate simulation](tests/devices.py) that sees only pin levels. It has its own CRC, line decoding and timing code, and it stops the test when a rule of the protocol is broken. The model test runs every protocol at its real bit rate and fails if both sides drive a pin to different levels. The RTL tests repeat the same 18 cases through the host SPI port, with shorter bit times for PS/2, LIN and SENT because those take up to 816,000 clocks. We wrote both sides, so a rule that we misread could be wrong in both. The published USB GET_DESCRIPTOR packet is the one external vector.

Writing the parts exposed five faults in the first version of the programs: LIN started a new frame before the last stop bit of the response had ended, PS/2 sent a second command before reading the reply to the first, a PS/2 command could start while the keyboard was still clocking a byte, SWD did not reconnect after a request without an answer, and SENT pulses were off by three clocks.

**Transfer across encodings.** [Test 22](test/test.py) trains the seeded CRC-8 mapping once using nine NRZ pairs. The same 93-word image reconfigures the wire cells for Manchester and then low-pulse PWM. Each stage checks a training pair with the basis frozen and queries all 247 held-out inputs in shuffled order (seed 2702). The test compares every P0 data and enable sample with an independent waveform generator. All 494 replies start 11 clocks after WC0 acceptance under concurrent CRC work. The first driven samples are at indices 94 and 93 respectively, relative to the stimulus start. Acceptance depends on the receive encoding. A Manchester symbol missing its mid-bit transition elicited no reply. The experiment assumes eight clocks per bit, idle gaps and known encoding changes. The firmware specifies the line codes.

**Write isolation.** Test 23 loads two words in one FIFO3 burst, alternates register and immediate writes to distinct destinations, and checks both 16-bit receive paths through 32-bit reads. It also checks 128 consecutive driven cycles on P0 against a 32-bit frame assembled from the expected mask, static value and transmit data. In a separate local comparison against the pre-compaction RTL, Yosys 0.71 proved all equivalence points for the micro-FSM (780), SPI slave (232) and affine reducer (175). Both versions masked inactive data outputs to zero using their respective write strobes, CSR width select or reply enable. Control outputs remained unmasked. This comparison excludes the wire cells and top-level arbitration.

**Final RX sample.** With external clock CPHA=1, five data zeros followed by a stuffed one previously returned raw `0x00` and payload `0x20`. The final-sample bypass now uses the same data-slot enable as the receive register. Test 26 checks that both reads return zero and that an ordinary fifth data bit of one still produces `0x10`.

**Held-out experiment.** Test 18 uses the same 41-word firmware image twice. The reference is a seeded CRC-8 in one run and an XOR/rotation transform in the other. Each run trains from nine wire pairs at eight clocks per bit, then sends the 247 remaining inputs in shuffled order (seed 2701) with concurrent CRC work. The test checks every P0 data and enable cycle with no host command during the campaign. Both runs returned 247/247 correct frames, with one observed launch offset. Tests 19–21 cover a partial basis, failed validation, inconsistent training, invalid pairs and a deadline below the minimum. [The core differential test](tests/test_affine_core.py) checks 16,696 vectors including 32 random affine maps using XOR-subset enumeration. [The controller bench](test/tb_affine_control.v) checks a deadline collision and 34 reset offsets.

Tests 10–17 cover FIFO reservations, duplex reload, collisions around a reply deadline, busy WC1, FIFO replay, RX overrun, command priority and reset. The Python model applies instructions directly. The RTL tests exercise the extra registered command stage and establish edge-by-edge priority. The SPI oracle uses the unmodified `SpiSlaveBase` shifter. In mode 0 the test fixture preloads the first MISO bit before the leading edge. Mode 1 uses a continuous 24-bit word, LUT value `0xFC30` and an idle value equal to the final MOSI bit to hold it across the last falling edge. [The timer bench](test/tb_bounds.v) checks signed FUZZ clipping to 2 through 65,535 clocks and LEARN at the 65,536-clock EOP boundary. [The FIFO harness](test/fifo_formal.sv) uses a separate reference queue including the pending write. Yosys SAT checked ordering, availability and backpressure for 16 steps with one data bit and arbitrary requests, pops and synchronous soft resets. This bounded check covers the FIFO with a registered producer. It does not establish eventual delivery or verify the whole controller.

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
| Deterministic Turnaround Jitter | Fixed | High (ISR) | Low | **0 cycles observed on accepted replies** |
| Autonomous line-code discovery | Implementation dependent | Software | Implementation dependent | **NRZ, Manchester and low-pulse PWM with a fixed byte envelope** |
| In-Line Fuzzing / Fault Injection | No | Software | Rare | **Yes (Hardware bit-flip + timing delta)** |
| Bit stuffing (USB, CAN, HDLC) | Per protocol | Software, costly at speed | Implementation dependent | **Yes (run length 1–7, ones or equal bits, TX insert + RX check)** |

### Quantitative Comparison vs. Conventional 256×8 Table Baseline

To evaluate the hardware and sample-efficiency trade-off against a conventional lookup-table responder under identical protocol rules, [`test/table_baseline.v`](test/table_baseline.v) implements a fair 256×8 register-table core (`table_reply`) and wrapper (`iscpe_table`) matching the exact ports, pairing window, conflict detection, and abstention semantics of [`src/iscpe_affine.v`](src/iscpe_affine.v) (with no reset on the 2,048 data bits, matching `affine_reply`'s unreset basis rows). Both designs are synthesized with Yosys 0.71 (`synth -top <mod> -flatten -noabc`) and compared side-by-side in [`test/tb_table_baseline.v`](test/tb_table_baseline.v):

| Metric | Camaleón (`affine_reply` / `iscpe_affine`) | Conventional Table (`table_reply` / `iscpe_table`) | Delta / Trade-off |
| :--- | :---: | :---: | :--- |
| **Core flip-flops** | **148** | 2,324 | **15.7× fewer** (−93.6%) |
| **Core combinational primitives** | **433** (581 total cells) | 4,239 (6,563 total cells) | **9.8× fewer** (−89.8%) |
| **Controller flip-flops** (same interface) | **215** | 2,391 | **11.1× fewer** (−91.0%) |
| **Controller combinational primitives** | **1,201** (1,417 total cells) | 5,004 (7,396 total cells) | **4.17× fewer** (−76.0%) |
| **Full-chip FF impact** | **3,570 FFs** | 5,746 FFs (+2,176 net) | **+61.0% total chip FFs** (single 1P SRAM already executes the 207-word Micro-FSM) |
| **Scaling in payload width $N$** | $O(N^2)$ FFs · $N+1$ examples | $O(N \cdot 2^N)$ bits · $2^N$ examples | Quadratic vs. exponential |
| **Minimum pad reply deadline** | 11 cycles (220 ns @ 50 MHz) | **3 cycles** (60 ns @ 50 MHz) | Table is 8 cycles faster below 11 cycles; identical for gaps $\ge 11$ cycles |
| **Coverage after $k = 9$ pairs (`CRC8-Affine`)** | **256 / 256 (100%)** | 9 / 256 (3.5%) | **96.5% fewer training examples** |

**Model-class trade-off:** On out-of-model non-affine transformations (degree-2 quadratic, degree-3 cubic, and a nonlinear S-Box), `k = 9` basis pairs carry zero redundancy so Camaleón incurs errors on unseen inputs before validation. Once $k \ge 16$ pairs are observed (or validation runs), Camaleón asserts `conflict = 1` and safely abstains on all 256/256 queries (0 wrong outputs), whereas a 256×8 table can memorize arbitrary non-affine maps provided all 256 pairs are explicitly observed.

### Robustness Under Clock Drift, EMI Glitches, and Adversarial Traffic

The reproducible campaign in [`tests/benchmark_comparison.py`](tests/benchmark_comparison.py) stresses the full autonomous stack (`LEARN` + 44-slot `_classify` + `AFF_TRAIN` + `AFF_CHECK` + 20 unseen queries) as well as programmed service-phase reception:

- **Autonomous clock drift (`q = 10`):**
  - **NRZ:** `20/20` correct replies from `0%` to `+5.0%` (`wrong = 0`); safe silence (`20/20 silent, wrong = 0`) from `-1.0%` to `-4.0%`. **Explicit quantization limit:** at `-5.0%`, `LEARN` quantizes the discrete interval to `q = 9` instead of `9.5`, passes `_classify`, and produces `20/20 wrong` relative to a nominal 50 MHz decoder.
  - **Manchester (CDR):** `20/20` correct from `-1.0%` to `+2.0%`; safe silence (`wrong = 0`) outside that range during open-loop acquisition.
  - **PWM:** `20/20` correct at `0%` and `+1.0%`; safe silence (`wrong = 0`) outside due to accumulated phase drift across the 40-slot open-loop probe window.
- **Service-phase clock drift (`period = 16`, 20 queries):** Programmed NRZ achieves `20/20` from `-4.0%` to `+6.0%`, while Manchester with hardware mid-bit CDR achieves symmetric **`-6.0%` to `+6.0%`** (`20/20`), with safe silence (`wrong = 0`) beyond those bounds.
- **EMI / line glitches (1–3 cycles injected on `P8` at `q = 10`):** Glitches of 1–2 cycles during `LEARN` are absorbed by the 3-FF hysteresis filter with `20/20` correct replies across NRZ, Manchester, and PWM (a 3-cycle glitch in NRZ `LEARN` fails consensus and halts silently with `wrong = 0`). Glitches of 1–3 cycles during `train` and `query` still yield `20/20` correct replies; glitches hitting the sampled probe slot in Manchester and PWM are caught by structural checks and rejected silently (`wrong = 0`).
- **Adversarial & ambiguous traffic:** Harmonic aliasing (`0x66` locking `t_min = 16` at true `q = 8`, as well as `0xAA` and `0x55`) halts cleanly with `replies = 0`. Under 2-pair autonomous `AFF_CHECK`, both the degree-2 quadratic and nonlinear S-Box maps are poisoned and blocked (`silent = 20, wrong = 0`), while the degree-3 cubic perturbation escapes 2-pair validation (`17/20` correct, `3/20` wrong), matching the theoretical scope bound in Section II.5.

**Honest Scope Limits:** Camaleón targets digital single-ended serial protocols up to ~12.5 Mbps (50 MHz system clock, at least 4 cycles per bit for clean internal sampling) and frame payloads up to 32 bits per Wire Cell burst, chained without gaps through `tx_shadow`. It does **not** include analog differential transceivers (USB D+/D- analog PHY, CAN transceivers, LVDS SERDES), multi-megabyte packet buffers, or clock-data recovery for multi-hundred-MHz links.

**10BASE-T.** The Manchester encoder and the IEEE 802.3 CRC-32 are in place, but full-rate 10BASE-T is not. At 50 MHz, 10 Mbps Manchester needs 2.5-cycle half-bits, which the integer `t_split` timers cannot produce. The tested transmitter runs at 6 cycles per bit (8.33 Mbps). Exact 10 Mbps would need a 60 MHz clock, at which timing has not been closed. Link pulses and the differential line driver are not implemented, and hardware Manchester receive with clock recovery has been tested at 12 to 20 cycles per bit.

**Protocol programs.** All twelve have been tested in simulation only, and each covers one role:

- **USB low speed:** the host side of one SETUP transaction, at 1.515 Mbit/s (1 % above nominal, inside the 1.5 % limit). Data stages, keep-alive signaling and the device role are not implemented.
- **CAN:** transmits frames of eight bytes. It has no receiver, arbitration, error frames or retransmission. Arbitration needs a transmitter that stops at the first bit where the bus differs from what it sent; the cells count such differences but do not stop on them.
- **HDLC and SENT:** transmit only.
- **LIN:** the commander reads a response with the enhanced checksum. It does not write to a responder.
- **MIL-STD-1553B:** the bus controller sends receive commands (data to the terminal). Terminal-to-controller transfers are not implemented.
- **Quad SPI:** reads eight bytes per request.
- **I²S:** runs at 48.8 kHz, because 50 MHz has no integer divider for 48 kHz.

CAN, LIN and MIL-STD-1553B need external transceivers.

---

## VI. Use of AI Tools

AI coding agents were used throughout the project: OpenAI Codex, Google Antigravity and Anthropic Claude Code. The author defined the architecture (wire cells, LEARN, the micro-FSM ISA and the affine reply unit), chose what to build and test, and reviewed the results. The agents drafted and refactored RTL, the Python model, tests and documentation. They also ran simulations and synthesis, and diagnosed failed LibreLane runs from the CI logs. For example, they traced a detailed-routing failure to excessive hold-repair margins.

AI-written RTL checked only by AI-written tests can share the same misunderstanding. The verification plan was built to catch that:

- **Independent oracles.** The UART, SPI and I²C tests drive the pads with unmodified third-party `cocotbext` libraries, not with models written for this project.
- **Two implementations.** The Python model and the Verilog RTL are written separately, and the cocotb tests compare the RTL against waveform checkers rather than against the model's internal state.
- **Mutation testing.** Deliberate faults in the model must make at least one test fail (18 of 18 do), so a test that passes trivially is exposed.
- **Formal and equivalence checks.** Yosys SAT and equivalence proofs (Section IV) do not depend on any test author.
- **Reported limits.** The numbers in this document come from the CI suites and the scripts referenced next to them, including the limits and failures reported in Sections II and V.

---

## VII. References

1. L. Gonzalez, *Arquitectura y Aportes Digitales — Procesador de Correlación de Speckle Óptico (`T_LUIS`, X-FAB XT018)*, Thesis Technical Report.
2. L. Gonzalez, *ISCPE-10 (`tt_um_lurayd_iscpe`)*, Tiny Tapeout Sky130 `ttsky26d` `1×1` Tapeout (`LURAYD/DETECTOR`).
3. Jane Street & Tiny Tapeout, *Protocol Emulator ASIC Competition*, `ttihp27a` (`ihp-sg13cmos5l`, `8×4` tiles), 2026–2027.
4. K. Pettit, `ihp-um-janestreet-prism` (IHP CMOS5L SRAM Metal4 PDN & antenna diode LibreLane plugin, Apache-2.0), 2026.
5. M. Kovetsky, `protoemu` (IHP CMOS5L SRAM pin-buffer LibreLane plugin, Apache-2.0), 2026.
6. A. Forencich, `cocotbext-uart`, `cocotbext-i2c`; S. H. / `cocotbext-spi` third-party verification frameworks.
