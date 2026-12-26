# Design notes

Detail behind [WRITEUP.md](../WRITEUP.md): equations, implementation choices, every experiment and the measurements. The pins, instructions and host commands are in the [specification](ARCHITECTURE_SPEC.md).

- [Background](#background)
- [Wire cells](#wire-cells)
- [LEARN](#learn)
- [REFLEX](#reflex)
- [CRC](#crc)
- [Affine reply unit](#affine-reply-unit)
- [Line-code discovery](#line-code-discovery)
- [Physical design](#physical-design)
- [Generic RTL resource counts](#generic-rtl-resource-counts)
- [Experiments](#experiments)
- [Faults found while hardening the design](#faults-found-while-hardening-the-design)
- [Comparison with a 256×8 table](#comparison-with-a-2568-table)
- [Drift, glitches and adversarial traffic](#drift-glitches-and-adversarial-traffic)
- [10BASE-T](#10base-t)

## Background

Camaleón is the third design in a line that extracts structure from a signal with registers only, without dividers or frame buffers.

| Generation | Project / Tapeout | Process / Area | Core Hardware Principle |
| :--- | :--- | :--- | :--- |
| **Gen 0** | `T_LUIS` (Thesis) | X-FAB XT018 (180 nm) | Focal-plane optical speckle correlation via streaming register accumulation without frame buffers or hardware dividers. |
| **Gen 1** | `ISCPE-10` (`tt_um_lurayd_iscpe`, `LURAYD/DETECTOR`) | Sky130 `ttsky26d` (`1×1` tile, Mux 203, taped out) | Proved `ACC_AND`/`ACC_OR` bitwise static-mask protocol inference and single-tile routing discipline (~241 FFs). |
| **Gen 2** | **Camaleón v2** (`tt_um_lurayd_camaleon`) | IHP `sg13cmos5l` (`8×4` tiles + 16 kb SRAM) | Full universal protocol emulator: 4 Spatial Wire Cells, `LEARN` + `APPLY_LEARN`, `tx_shadow`, Manchester/NRZI RX + CDR, `UNIT_REFLEX` (fixed-cycle launch), MSB-aligned CRC-32, Host SPI + 4 FIFOs. |

## Wire cells

Source: [`src/iscpe_wire_cell.v`](../src/iscpe_wire_cell.v).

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

The transmitter sends $s$ through the same `LUT4`, so stuffing happens before NRZI or Manchester coding, as USB requires. The receiver samples the slot, checks that it carries $s$, counts a mismatch into `mismatch_cnt` otherwise, and does not store it. A stuff bit triggered by the last data bit is still sent before the frame ends. The run counter survives a `tx_shadow` reload, so a packet longer than 32 bits is stuffed as one stream; `START_WC` resets it. The cost is 10 flip-flops per cell (run counter, run value, slot flag, last received bit, and the 4-bit CSR). $N$ can be 1 to 7 when counting ones and 2 to 7 when counting equal bits. A cell has one run counter, so it can stuff in one direction at a time.

## LEARN

Source: [`src/iscpe_learn.v`](../src/iscpe_learn.v). It uses no dividers or multipliers.

Observing any protocol pin `P0..P18` through a 3-FF hysteresis deglitcher:
1. **Bit-Period Calibration (`ST_CAL`):** Measures inter-edge pulse widths $w \ge \text{glitch\_min}$ and clusters them into a 4-bin hardware histogram with $\pm 12.5\%$ tolerance computed purely by bit-shift ($\text{tol}_i = \max(1, w_i \gg 3)$). The minimum bin confirmed $\ge 2$ times locks $T_{\min}$.
2. **Multiplier-Free EOP Detection:** End-of-packet silence threshold uses power-of-2 shifts (`eop_gap = t_min << eop_sh`, `eop_sh` $\in \{1,2,3,4\}$), eliminating all hardware multipliers. Calibration and capture share a saturating 20-bit counter. Pulses above 65,535 clocks are excluded from the 16-bit histogram. The 16-bit response delay saturates at 65,535 clocks.
3. **Structural Mask Extraction (`ST_CAPTURE`):** Samples $N$ frames at bit centers using 3-sample majority voting and updates two 32-bit running accumulators:
   $$\text{ACC\_AND} \leftarrow \text{ACC\_AND} \land F_k, \qquad \text{ACC\_OR} \leftarrow \text{ACC\_OR} \lor F_k$$
   $$\text{STATIC\_MASK} = \neg(\text{ACC\_AND} \oplus \text{ACC\_OR}) \land (2^L - 1), \qquad \text{STATIC\_VAL} = \text{ACC\_AND} \land (2^L - 1)$$
   Bits that remain invariant across all $N$ frames (start bits, preambles, sync headers, stop bits) automatically receive mask `1`; payload bits receive mask `0`.
4. **1-Cycle Self-Configuration (`OP_APPLY_LEARN`):** Transfers $(T_{\min}, L, \text{idle\_lvl}, \text{STATIC\_MASK}, \text{STATIC\_VAL})$ directly into any Wire Cell in `WC_TX_MIMIC` or `WC_RX_MATCH` mode and loads the measured secondary-pin response latency (`resp_delay`) into `R3`.

## REFLEX

Unit 6 accepts a WC0 completion or match when WC1 is idle, configured for transmission and free of an arriving firmware command. One request can be outstanding. The first accepted payload and its deadline survive subsequent triggers. An instruction still in decode that would modify WC1 waits until the reply finishes, including any FIFO pop or other cells in its start/stop mask. A new delay applies to future requests. Writing control cancels a pending request even at expiry. An active transmission continues until completion or reset.

With dedicated pins, internally timed TX and output initially disabled, RTL test 12 observed the first registered output enable exactly `delay + 2` cycles after WC0 completion for delays 0, 8 and 13. The two stages are command acceptance and pad registration. Test 9 measured zero cycle variation over four echoes with CRC work. Neither observation measures analog jitter, asynchronous input uncertainty or external clock progress. The host can inspect rejections, unread RX overwrites and current reservation through [STATUS_READ](ARCHITECTURE_SPEC.md).

## CRC

Source: [`src/iscpe_crc.v`](../src/iscpe_crc.v).

Supporting arbitrary 1-to-32-bit polynomials (`CRC-5`, `CRC-8`, `CRC-16-CCITT`, `IEEE 802.3 CRC-32`) naively requires variable-index bit taps and a 32×32 dynamic bit-reversal crossbar, which caused multi-hour Yosys ABC optimization in v1. In v2, `crc_reg` is stored **MSB-aligned to bit 31** ($\text{shift\_up} = 32 - W$, lower $32-W$ bits mathematically guaranteed zero):
- The 4-bit nibble step always taps fixed bit `next_crc[31]` (`0` dynamic muxes).
- `ref_out = 1` reduces to a **0-gate wire reversal** (`rev_crc[i] = crc_reg[31 - i]`), which automatically places the reflected $W$-bit CRC right-aligned in bits `[W-1:0]`.

## Affine reply unit

The [unit 7 datapath](../src/iscpe_affine.v) models a stateless byte transformation $y = Ax \oplus b$ over GF(2). WC0 and WC2 extract request and response bytes using configured framing masks. Training pairs the two completion events within a programmable window. In check mode the basis is frozen and a mismatching or uncovered observation blocks subsequent replies until reset. Response mode permits partial coverage under an explicit affine assumption.

The reducer appends a constant one to each input, then eliminates one pivot per cycle, starting at the constant coordinate. Row $i$ stores eight response bits and $8-i$ residual input bits. Omitting known zeros and the pivot saves 45 of the 153 row bits. The resulting 108 data bits and nine validity bits describe at most nine independent observations. A dependent pair with a nonzero output residual contradicts the learned relation. A query missing a pivot has no unique response under the model, so the controller leaves P0 undriven. For positive rank $r$, exactly $2^{r-1}$ byte inputs are covered.

For example, observing `00 → 4E`, `01 → 49` and `02 → 40` determines `03 → 47` by XOR of the three observations. Input `04` remains uncovered. The reducer always takes nine clocks. A result at edge $n+9$ can launch WC1 at $n+10$ and reach the registered pad at $n+11$, where $n$ is acceptance of the registered WC0 event. Longer deadlines reuse the same countdown and byte register used during pairing. The [interface specification](ARCHITECTURE_SPEC.md) describes admission, collisions and sticky errors.

**Scope.** Test 18 uses a programmed NRZ envelope and a fixed byte location. The autonomous experiment below infers the period and line code within a fixed byte envelope. The controller assumes that the reference transmitter has been disconnected before enabling a reply. Nine independent pairs identify an affine map but cannot establish that an unknown device is affine or stateless. A quadratic perturbation hidden from the nine examples caused 64 errors among 256 queries in the differential test. The analogous cubic perturbation caused 32 errors and escaped all 28 two-bit checks. An independent validation set or a known device model is needed to justify deployment.

## Line-code discovery

The [autonomous program](../model/auto_reply.py) measures the shortest confirmed pulse interval $q$ using LEARN. It then arms all four receivers on the same falling edge with period $4q$. Receiver $j$ records eleven samples at offsets $jq+\lfloor q/2\rfloor$ within successive groups. Bit $i$ of that receiver thus holds slot $4i+j$. This reuses the four existing raw receive registers to inspect a complete 40-slot PWM frame and four guard slots.

At fixed $q$, the three supported templates are disjoint. PWM requires slot 20 low. Both other formats have returned to idle there. Manchester requires slot 18 low at the start of the stop symbol, while NRZ is already idle. The program also checks every fixed slot, every Manchester pair and both middle samples of each PWM symbol. Two isolated frames must agree. The program then configures the cells at period $q$, $2q$ or $4q$ and collects pairs until rank nine, up to 32 attempts. Two further pairs must agree with the frozen basis before service starts. A new read-only instruction, `OBSERVE`, copies the interval, idle level, rank and error into an existing register.

The method assumes enough transitions to expose the shortest interval, high idle gaps, a common period and encoding on both inputs, and one LSB-first byte per frame. A harmonic interval can alias one format into another. In a model counterexample, NRZ byte `0x66` at eight clocks per bit produced a 16-clock estimate. Two all-zero probes passed, but twelve consistent echo pairs reached only rank three and the program halted without driving P0. Template agreement and finite validation cannot guarantee identification under arbitrary traffic.

## Physical design

Hardening an IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` macro inside Tiny Tapeout's single-layer vertical `Metal4` PDN (`FP_PDN_MULTILAYER = 0`, no user `TopMetal1`) requires three targeted LibreLane plugin steps packaged in [`librelane_plugin_camaleon/`](../librelane_plugin_camaleon/__init__.py) and enabled in [`src/config.json`](../src/config.json):

1. **`Camaleon.ExtendPowerStripes` (`+OpenROAD.GeneratePDN`):** Replaces `pdngen`'s cut power stubs with full-height `Metal4` `VPWR`/`VGND` stripes aligned directly to the SRAM's `VDD!`, `VDDARRAY!`, and `VSS!` columns (macro placed on the `44.96 µm` pitch grid at `[3.36, 3.78]`, orientation `FS`, the bottom-left corner), satisfying both macro power delivery and Tiny Tapeout's `pin_check.py`.
2. **`Camaleon.BuffersOnSramPins` (`+OpenROAD.CTS`):** Because IHP CMOS5L leaves `LAYERS_RC` empty and the SRAM macro enforces tight `0.5952 ns` slow-corner input slew and `0.064 pF` output load limits, this step places one `sg13cmos5l_buf_2` beside each of the **108 live signal pins** (`76` inputs + `32` outputs) of `u_sram.ram_a` and freezes the short pin nets via `RSZ_DONT_TOUCH_RX: "^sram_pin_net_"`, enabling clean `MAX_CAP_VIOLATION_CORNERS: ["*"]` sign-off across all three PVT corners (slew was met in all corners later, see below).
3. **`Camaleon.DiodesOnSramPins` (`+OpenROAD.ResizerTimingPostCTS`):** Places `sg13cmos5l_antennanp/A` diodes at the buffer input of every SRAM input net prior to global routing, plus patches Netgen's stray `\VDD!` JSON escape in LVS reporting.

### Layout and timing closure

Run [`50581024139`](https://github.com/LURAYD/camaleon/actions/runs/50581024139) (LibreLane `3.1.0.dev4`, pinned in the GDS workflow) is the first build to finish detailed routing and LVS without errors. Three points shaped it and the next builds:

1. **SRAM in the corner.** Metal3 is the tile's only horizontal routing layer, and the macro blocks it over 417 × 189 µm. At `[273.12, 3.78]` the SRAM had logic on both sides, global routing ended with 1,174 Metal3 overflow, and 318 of 326 detailed-routing errors were shorts over the macro. At `[3.36, 3.78]` (Ken Pettit's spot on the same stripe grid) overflow is 0 and detailed routing ends with 0 errors. LVS is clean.
2. **Hold uncertainty 0.10 ns.** [`src/base.sdc`](../src/base.sdc) is LibreLane's base SDC with `set_clock_uncertainty -hold 0.10` (setup keeps 0.25 ns). Clocks are propagated after CTS, so the measured skew (0.13 ns) is already in every hold check. At 0.25 ns, 3,278 flip-flops failed fast-corner hold by 44 ps on average and repair added 3,727 buffers (+10% area). In that run repair added 59, and hold is met in all three corners with 0.05 ns or more.
3. **Initial typical-corner setup sign-off.** Run [`50695706615`](https://github.com/LURAYD/camaleon/actions/runs/50695706615) later achieved +4.78 ns setup at typical and +9.88 ns at fast, with −4.27 ns on the worst of 516 failing endpoints at slow (1.08 V, 125 °C). Its timing checker accepted setup at typical only.

**Setup in the slow corner.** Later builds require setup, hold, slew and capacitance to pass in all three corners. Five RTL revisions took the failing slow-corner endpoints from 516 to 93, 17, 13, 10 and 0:

- Each wire cell keeps its logical bit address in a six-bit register.
- LEARN counts pulse widths from one and computes four candidate averages in parallel.
- The micro-FSM selects register write data independently of stall detection, and the ALU has its own bidirectional shifter instead of sharing the one of the CRC.
- Write-back and read acknowledgement are qualified next to the registers that use them.

These changes keep the instruction and pin schedules. Yosys proved the three changed modules equivalent to their earlier version, except for a stuffing fix made on purpose. The resizer also targets extra setup slack after CTS and global routing, to cover the delay added by detailed routing.

Run [`50932811755`](https://github.com/LURAYD/camaleon/actions/runs/50932811755) (commit `ee42e0d`) is the first with all corners clean:

| Corner | Setup | Hold | Slew and capacitance violations |
| --- | ---: | ---: | ---: |
| Slow (1.08 V, 125 °C) | +1.161 ns | +0.263 ns | 0 |
| Typical (1.20 V, 25 °C) | +8.090 ns | +0.124 ns | 0 |
| Fast (1.32 V, −40 °C) | +10.887 ns | +0.045 ns | 0 |

It has 36,917 standard cells, of which 3,568 are flip-flops, and 49 % utilization of the core. Detailed routing ends with 0 errors and LVS with 0 differences. The report still lists 251 fanout warnings: 250 clock buffers and one net with 10 loads for a limit of 8. None of them breaks a slew or capacitance limit.

*Attribution:* `odb_stripes.py`, `odb_sram_diodes.py`, and the Netgen JSON escape workaround are adapted under Apache-2.0 from Ken Pettit (`kdp1965/ihp-um-janestreet-prism`) and Mike Kovetsky (`MikeKovetsky/protoemu`), with `odb_sram_buffers.py` adapted for Camaleón's single-macro (`MACROS=1`) architecture.

## Generic RTL resource counts

Yosys 0.71, with the 512×32 SRAM treated as a black box, gives the following hierarchical counts for commit `cfe957c`. The placed netlist of `ee42e0d` has 3,568 flip-flops. The FIFO storage alone accounts for 896 register bits.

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

## Experiments

The test numbers refer to [`test/test.py`](../test/test.py). The summary of all suites is in [WRITEUP.md](../WRITEUP.md#3-verification).

**Autonomous experiment.** Test 24 loads one image over SPI and reboots it without rewriting SRAM for NRZ at 8 clocks/bit, Manchester at 12 and PWM at 16 and 52. Each run observes four acquisition frames, ten training pairs including a duplicate, two validation pairs and three previously unseen requests. All twelve replies matched the independent pad oracle at the programmed 11-cycle deadline. Test 25 checks silence after a timeout, contradictory formats, a corrupted PWM stop at slot 38 and a wrong validation response. The [model test](../tests/test_auto_reply.py) compares the assembled classifier with an enumerated dictionary of 768 valid 44-slot patterns and all 33,792 single-slot flips. Some flips yield another valid payload. This test checks template membership given sampled slots, excluding timing recovery.

**Replacing a working device.** [Test 27](../test/test.py) connects P0 to the same wire as the reference answers. The reference is the Q&A watchdog table published for the TI TPS6593-Q1 (SLVSE83B, table 8-9): 16 questions with four answers each, carried here as 8N1 bytes. In the real part the microcontroller controls the bus: it reads the question and writes the answer over SPI or I²C. Here the reference sends each question by itself. The program hears 36 requests, which determine a rank-seven map. The reference is then removed. After two unanswered requests, Camaleón answers all 64 correctly, including 28 that it never heard. The test fails if both devices drive the wire at once. The [demo page](takeover.html) replays a model run, and the [specification](ARCHITECTURE_SPEC.md#takeover) lists the limits.

**Twelve more protocols without new hardware.** Each program in [`examples/`](../examples/README.md) takes 24 to 92 of the 512 words. The part at the other end of the wires is a [separate simulation](../tests/devices.py) that sees only pin levels. It has its own CRC, line decoding and timing code, and it stops the test when a rule of the protocol is broken. The model test runs every protocol at its real bit rate and fails if both sides drive a pin to different levels. The RTL tests repeat the same 18 cases through the host SPI port, with shorter bit times for PS/2, LIN and SENT because those take up to 816,000 clocks. We wrote both sides, so a rule that we misread could be wrong in both. The published USB GET_DESCRIPTOR packet is the one external vector.

Writing the parts exposed five faults in the first version of the programs: LIN started a new frame before the last stop bit of the response had ended, PS/2 sent a second command before reading the reply to the first, a PS/2 command could start while the keyboard was still clocking a byte, SWD did not reconnect after a request without an answer, and SENT pulses were off by three clocks.

**Transfer across encodings.** [Test 22](../test/test.py) trains the seeded CRC-8 mapping once using nine NRZ pairs. The same 93-word image reconfigures the wire cells for Manchester and then low-pulse PWM. Each stage checks a training pair with the basis frozen and queries all 247 held-out inputs in shuffled order (seed 2702). The test compares every P0 data and enable sample with an independent waveform generator. All 494 replies start 11 clocks after WC0 acceptance under concurrent CRC work. The first driven samples are at indices 94 and 93 respectively, relative to the stimulus start. Acceptance depends on the receive encoding. A Manchester symbol missing its mid-bit transition elicited no reply. The experiment assumes eight clocks per bit, idle gaps and known encoding changes. The firmware specifies the line codes.

**Write isolation.** Test 23 loads two words in one FIFO3 burst, alternates register and immediate writes to distinct destinations, and checks both 16-bit receive paths through 32-bit reads. It also checks 128 consecutive driven cycles on P0 against a 32-bit frame assembled from the expected mask, static value and transmit data. In a separate local comparison against the pre-compaction RTL, Yosys 0.71 proved all equivalence points for the micro-FSM (780), SPI slave (232) and affine reducer (175). Both versions masked inactive data outputs to zero using their respective write strobes, CSR width select or reply enable. Control outputs remained unmasked. This comparison excludes the wire cells and top-level arbitration.

**Final RX sample.** With external clock CPHA=1, five data zeros followed by a stuffed one previously returned raw `0x00` and payload `0x20`. The final-sample bypass now uses the same data-slot enable as the receive register. Test 26 checks that both reads return zero and that an ordinary fifth data bit of one still produces `0x10`.

**Held-out experiment.** Test 18 uses the same 41-word firmware image twice. The reference is a seeded CRC-8 in one run and an XOR/rotation transform in the other. Each run trains from nine wire pairs at eight clocks per bit, then sends the 247 remaining inputs in shuffled order (seed 2701) with concurrent CRC work. The test checks every P0 data and enable cycle with no host command during the campaign. Both runs returned 247/247 correct frames, with one observed launch offset. Tests 19–21 cover a partial basis, failed validation, inconsistent training, invalid pairs and a deadline below the minimum. [The core differential test](../tests/test_affine_core.py) checks 16,696 vectors including 32 random affine maps using XOR-subset enumeration. [The controller bench](../test/tb_affine_control.v) checks a deadline collision and 34 reset offsets.

Tests 10–17 cover FIFO reservations, duplex reload, collisions around a reply deadline, busy WC1, FIFO replay, RX overrun, command priority and reset. The Python model applies instructions directly. The RTL tests exercise the extra registered command stage and establish edge-by-edge priority. The SPI oracle uses the unmodified `SpiSlaveBase` shifter. In mode 0 the test fixture preloads the first MISO bit before the leading edge. Mode 1 uses a continuous 24-bit word, LUT value `0xFC30` and an idle value equal to the final MOSI bit to hold it across the last falling edge. [The timer bench](../test/tb_bounds.v) checks signed FUZZ clipping to 2 through 65,535 clocks and LEARN at the 65,536-clock EOP boundary. [The FIFO harness](../test/fifo_formal.sv) uses a separate reference queue including the pending write. Yosys SAT checked ordering, availability and backpressure for 16 steps with one data bit and arbitrary requests, pops and synchronous soft resets. This bounded check covers the FIFO with a registered producer. It does not establish eventual delivery or verify the whole controller.

## Faults found while hardening the design

1. **Last-Bit 1-Cycle TX Truncation (`iscpe_wire_cell.v`):** In v1, registered `out_data` inside `WireCell` was overwritten with `idle_out` on `finishing`, truncating the final bit to `period - 1` cycles. Moving pin drive to combinational logic registered once at `pad_out`/`pad_oe` restored exact `period`-cycle bit symmetry.
2. **Back-to-Back `OP_CRC_FEED → OP_CRC_READ` Race (`iscpe_micro_fsm.v`):** Because `crc_feed_start` is registered 1 cycle before `u_crc.busy` rises, an adjacent `OP_CRC_READ` could read stale CRC state. Fixed via `crc_busy_eff = crc_busy || crc_feed_start` and verified in RTL Test 8.
3. **Back-to-Back `OP_FIFO_PULL` 1-Cycle FWFT Hazard (`iscpe_micro_fsm.v`):** Caught directly by RTL Test 9 (`0xDEADBEEF` read twice on consecutive `OP_FIFO_PULL` instructions while `fifo0_pop` was advancing `rptr`). Fixed by including `fifo0_pop` / `fifo3_pop` in `stall_fifo_pull` and `stall_wc_load`.
4. **Speculative `CMD_FIFO1_POP` Double-Pop (`iscpe_host_spi.v`):** Caught by RTL Tests 2 & 6 when adding multi-word SPI burst pops. Moving `fifo1_pop` from `pop_sub == 0` to `pop_sub == 1` eliminated speculative pops on single-word CS# transfers while preserving seamless multi-word bursts.
5. **Off-by-1 EMI Glitch Placement (`tests/test_scenarios.py`):** Caught by automated mutation test `M04_WC_bypass_majority_filter` surviving on the first run; aligning the 1-cycle EMI spike to the exact post-2-FF-sync sample cycle (`40 + 2*40 + 21`) raised the mutation kill score from `17/18` to **`18/18 (100.0%)`**.

## Comparison with a 256×8 table

To evaluate the hardware and sample-efficiency trade-off against a lookup table held in flip-flops under identical protocol rules, [`test/table_baseline.v`](../test/table_baseline.v) implements a 256×8 register-table core (`table_reply`) and wrapper (`iscpe_table`) matching the exact ports, pairing window, conflict detection, and abstention semantics of [`src/iscpe_affine.v`](../src/iscpe_affine.v) (with no reset on the 2,048 data bits, matching `affine_reply`'s unreset basis rows). Both designs are synthesized with Yosys 0.71 (`synth -top <mod> -flatten -noabc`) and compared side-by-side in [`test/tb_table_baseline.v`](../test/tb_table_baseline.v):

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

**What this comparison leaves out.** Flip-flops are an expensive way to store a table. In the chip's SRAM, 256 answers and 256 valid bits take 72 words of 32 bits, and the takeover program leaves 292 of 512 free. That version needs arbitration for the single port and was not built. A microcontroller can also run the same elimination from the same nine independent examples. It was not measured. Against software the unit offers a fixed reply time, not fewer examples.

**Model-class trade-off:** On out-of-model non-affine transformations (degree-2 quadratic, degree-3 cubic, and a nonlinear S-Box), `k = 9` basis pairs carry zero redundancy so Camaleón incurs errors on unseen inputs before validation. Once $k \ge 16$ pairs are observed (or validation runs), Camaleón asserts `conflict = 1` and safely abstains on all 256/256 queries (0 wrong outputs), whereas a 256×8 table can memorize arbitrary non-affine maps provided all 256 pairs are explicitly observed.

## Drift, glitches and adversarial traffic

The reproducible campaign in [`tests/benchmark_comparison.py`](../tests/benchmark_comparison.py) stresses the full autonomous stack (`LEARN` + 44-slot `_classify` + `AFF_TRAIN` + `AFF_CHECK` + 20 unseen queries) as well as programmed service-phase reception:

- **Autonomous clock drift (`q = 10`):**
  - **NRZ:** `20/20` correct replies from `0%` to `+5.0%` (`wrong = 0`); safe silence (`20/20 silent, wrong = 0`) from `-1.0%` to `-4.0%`. **Explicit quantization limit:** at `-5.0%`, `LEARN` quantizes the discrete interval to `q = 9` instead of `9.5`, passes `_classify`, and produces `20/20 wrong` relative to a nominal 50 MHz decoder.
  - **Manchester (CDR):** `20/20` correct from `-1.0%` to `+2.0%`; safe silence (`wrong = 0`) outside that range during open-loop acquisition.
  - **PWM:** `20/20` correct at `0%` and `+1.0%`; safe silence (`wrong = 0`) outside due to accumulated phase drift across the 40-slot open-loop probe window.
- **Service-phase clock drift (`period = 16`, 20 queries):** Programmed NRZ achieves `20/20` from `-4.0%` to `+6.0%`, while Manchester with hardware mid-bit CDR achieves symmetric **`-6.0%` to `+6.0%`** (`20/20`), with safe silence (`wrong = 0`) beyond those bounds.
- **EMI / line glitches (1–3 cycles injected on `P8` at `q = 10`):** Glitches of 1–2 cycles during `LEARN` are absorbed by the 3-FF hysteresis filter with `20/20` correct replies across NRZ, Manchester, and PWM (a 3-cycle glitch in NRZ `LEARN` fails consensus and halts silently with `wrong = 0`). Glitches of 1–3 cycles during `train` and `query` still yield `20/20` correct replies; glitches hitting the sampled probe slot in Manchester and PWM are caught by structural checks and rejected silently (`wrong = 0`).
- **Adversarial & ambiguous traffic:** Harmonic aliasing (`0x66` locking `t_min = 16` at true `q = 8`, as well as `0xAA` and `0x55`) halts cleanly with `replies = 0`. Under 2-pair autonomous `AFF_CHECK`, both the degree-2 quadratic and nonlinear S-Box maps are poisoned and blocked (`silent = 20, wrong = 0`), while the degree-3 cubic perturbation escapes 2-pair validation (`17/20` correct, `3/20` wrong), as the scope paragraph of the [affine reply unit](#affine-reply-unit) predicts.

## 10BASE-T

The Manchester encoder and the IEEE 802.3 CRC-32 are in place, but full-rate 10BASE-T is not. At 50 MHz, 10 Mbps Manchester needs 2.5-cycle half-bits, which the integer `t_split` timers cannot produce. The tested transmitter runs at 6 cycles per bit (8.33 Mbps). Exact 10 Mbps would need a 60 MHz clock, at which timing has not been closed. Link pulses and the differential line driver are not implemented, and hardware Manchester receive with clock recovery has been tested at 12 to 20 cycles per bit.
