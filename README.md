# Camaleón v2: Self-Configuring, Zero-Jitter Universal Protocol Emulator ASIC

**Target:** Jane Street Protocol Emulator ASIC Competition — Tiny Tapeout `ttihp27a` (`ihp-sg13cmos5l`, `8×4` tiles, `tt_um_lurayd_camaleon`, 50 MHz).  
**Technical Paper / Competition Writeup:** [`WRITEUP.md`](WRITEUP.md)

## Architecture Overview
- **4 Spatial Wire Cells (`WC0`–`WC3`):** `WC0/1` (32-bit + `FUZZ` + double-buffered 0-dead-cycle `tx_shadow`) and `WC2/3` (16-bit) with universal `LUT4` line coder (NRZ, NRZI, Manchester 802.3, PWM, 1-Wire), dual-split timer (`T_SPLIT0`/`T_SPLIT1`), open-drain & wait-for-release clock stretching (`CLK_INTERNAL_STRETCH`), hardware **Manchester IEEE 802.3 RX (+ mid-bit CDR)** & **USB Low-Speed NRZI RX** (`rx_enc`), 3-FF RX majority filter (`rx_maj_en`), PWM/1-Wire pulse-width RX decoder (`rx_pwm_mode`), and on-the-fly `STATIC_MASK`/`STATIC_VAL` extraction & mismatch counting (`mismatch_cnt`).
- **0.0 ns Jitter Hardware Reflex Transponder (`UNIT_REFLEX`, `WC0 → WC1`):** Autonomous hardware reply trigger with programmable 16-bit cycle delay and direct payload forwarding, completely decoupled from Micro-FSM SRAM/CRC/FIFO stalls.
- **Divider-Free, Multiplier-Free Hardware `LEARN` Engine:** 3-FF hysteresis deglitchers, 4-bin ±12.5% pulse-width histogram, `ACC_AND`/`ACC_OR` invariant ring, secondary-pin `RESP_DELAY` capture, and 1-cycle `APPLY_LEARN`.
- **32-bit Micro-FSM + MSB-Aligned Nibble-Serial CRC:** Backed by 1× `RM_IHPSG13_1P_512x32_c2_bm_bist` (`512×32` SRAM), 1–32-bit MSB-aligned CRC/LFSR (`4 bits/cycle`, zero-gate `ref_out`), 4× hardware FIFOs, and Host SPI Mode 0 Slave with multi-word burst support and full subsystem `soft_rst`.

## Directory Layout
- `WRITEUP.md`: IEEE / competition-grade technical paper covering silicon lineage (`T_LUIS → ISCPE-10 → Camaleón`), formal equations, IHP physical design, verification results, and real bugs caught.
- `src/`: Synthesizable Verilog-2005 RTL (`project.v` + `iscpe_*.v`), `config.json`, `pdn_cfg.tcl`, and SRAM blackbox `RM_IHPSG13_1P_512x32_c2_bm_bist_bb.v`.
- `librelane_plugin_camaleon/`: LibreLane IHP CMOS5L SRAM sign-off plugin (`ExtendPowerStripes`, `BuffersOnSramPins`, `DiodesOnSramPins`, Netgen LVS JSON escape fix).
- `model/`: Cycle-accurate Python golden model (`isa.py`, `wire_cell.py`, `learn_unit.py`, `micro_fsm.py`, `crc_unit.py`, `host_spi.py`, `chip.py`).
- `tests/`: `test_scenarios.py` (10/10 golden suites) and `test_mutants.py` (18/18 hardware mutants killed).
- `test/`: `cocotb` RTL/GL testbench (`test.py`, 9/9 tests) + `test/oracle/` third-party `cocotbext` UART/SPI/I²C oracle tests (3/3 tests).
- `docs/`: `ARCHITECTURE_SPEC.md` and Tiny Tapeout `info.md`.
- `.github/workflows/`: `gds.yaml`, `test.yaml`, and `docs.yaml` for `ttihp27a`.

## Running Verification
```bash
# 1. Python golden model (10/10 scenario suites)
python tests/test_scenarios.py

# 2. Automated 18-mutant hardware fault-injection suite (18/18 killed)
python tests/test_mutants.py

# 3. cocotb RTL verification (9/9 tests, Icarus Verilog)
cd test && make

# 4. Unmodified third-party cocotbext protocol oracles (UART, SPI, I2C — 3/3 tests)
cd test/oracle && make
```
