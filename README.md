# ISCPE-32: In-Situ Self-Configuring Spatial Protocol Emulator

**Target:** Jane Street Protocol Emulator ASIC Competition — Tiny Tapeout `ttihp27a` (`ihp-sg13cmos5l`, `8×4` tiles, `tt_um_lurayd_iscpe32`, 50 MHz).

## Architecture Overview
- **4 Spatial Wire Cells (`WC0`–`WC3`):** `WC0/1` (32-bit + `FUZZ`) and `WC2/3` (16-bit) with universal `LUT4` line coder (NRZ, NRZI, Manchester 802.3, PWM, 1-Wire), dual-split timer (`T_SPLIT0`/`T_SPLIT1`), open-drain & clock stretching (`CLK_INTERNAL_STRETCH`), 3-FF RX majority filter (`rx_maj_en`), PWM/1-Wire pulse-width RX decoder (`rx_pwm_mode`), and on-the-fly `STATIC_MASK`/`STATIC_VAL` extraction & mismatch counting (`mismatch_cnt`).
- **Hardware `LEARN` Engine:** 3-FF hysteresis deglitchers, 4-bin ±12.5% pulse-width histogram, `ACC_AND`/`ACC_OR` invariant ring, secondary-pin `RESP_DELAY` capture, and 1-cycle `APPLY_LEARN`.
- **32-bit Micro-FSM + Nibble-Serial CRC:** Backed by 1× `RM_IHPSG13_1P_512x32_c2_bm_bist` (`512×32` SRAM) + 1–32-bit programmable CRC/LFSR (`4 bits/cycle`) + Host SPI Mode 0 Slave (`ui_in[2:0]`, `uo_out[1:0]`).

## Directory Layout
- `src/`: Synthesizable Verilog-2005 RTL (`project.v` + `iscpe_*.v`), `config.json`, `pdn_cfg.tcl`, and SRAM blackbox `RM_IHPSG13_1P_512x32_c2_bm_bist_bb.v`.
- `model/`: Cycle-accurate Python golden model (`isa.py`, `wire_cell.py`, `learn_unit.py`, `micro_fsm.py`, `crc_unit.py`, `host_spi.py`, `chip.py`).
- `tests/test_scenarios.py`: 8 end-to-end Python golden-model verification suites.
- `test/`: `cocotb` RTL/GL testbench (`tb.v`, `test.py`, `Makefile`, `ihp_sram/`).
- `docs/`: `ARCHITECTURE_SPEC.md` and Tiny Tapeout `info.md`.
- `.github/workflows/`: `gds.yaml`, `test.yaml`, and `docs.yaml` for `ttihp27a`.

## Running Verification
```bash
# 1. Python golden model (8 scenario suites)
python tests/test_scenarios.py

# 2. cocotb RTL verification (Icarus Verilog)
cd test && make
```
