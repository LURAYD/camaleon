# ISCPE-32: In-Situ Self-Configuring Spatial Protocol Emulator

## How it works

**ISCPE-32** is a programmable, self-configuring protocol emulator ASIC targeting the Jane Street Protocol Emulator ASIC Competition on Tiny Tapeout (`ihp-sg13cmos5l`, 8×4 tiles, 50 MHz).

Instead of bit-banging every edge in a conventional CPU or hardcoding fixed peripherals, ISCPE-32 combines three layers:

1. **4 Spatial Wire Cells (`WC0`–`WC3`):** Parallel 1-bit physical waveform engines (`WC0`/`WC1` 32-bit with `FUZZ`, `WC2`/`WC3` 16-bit) featuring a `LUT4` universal line coder (NRZ, NRZI, Manchester IEEE 802.3, PWM, 1-Wire), dual-split timing (`T_SPLIT0`, `T_SPLIT1`), native open-drain & clock stretching (`WAIT_RELEASE`), 3-FF RX majority noise filtering, PWM/1-Wire pulse-width RX decoding, and on-the-fly `STATIC_MASK`/`STATIC_VAL` payload extraction & mismatch scoring.
2. **Hardware `LEARN` Engine:** Observes an unknown serial wire (and optional secondary response pin), rejects EMI glitches with a 3-FF hysteresis deglitcher, infers bit period `T_MIN` via a 4-bin ±12.5% pulse-width histogram, separates fixed framing bits from variable payload via `ACC_AND`/`ACC_OR`, measures response latency `RESP_DELAY`, and self-configures a Wire Cell in 1 clock cycle (`APPLY_LEARN`).
3. **32-bit Micro-FSM (`512×32` IHP SRAM) + Nibble-Serial CRC/LFSR:** Orchestrates transactions (I²C START/STOP/ACK, SPI CS#, frame chaining, 20-bit timeouts) using 1× `RM_IHPSG13_1P_512x32_c2_bm_bist` macro and a 1–32-bit programmable CRC/LFSR (4 bits/cycle).

## How to test

1. Connect the Tiny Tapeout demo board RP2040/RP2350 to the Host SPI interface:
   - `ui_in[0]` = `SPI_SCK`, `ui_in[1]` = `SPI_MOSI`, `ui_in[2]` = `SPI_CS_N`
   - `uo_out[0]` = `SPI_MISO`, `uo_out[1]` = `HOST_IRQ`
2. Use SPI command `0x10` (`SRAM_WRITE`) to load compiled 32-bit protocol firmware into the `512×32` SRAM, `0x20` (`FIFO0_PUSH`) to queue TX words, and `0x01` (`CTRL_WRITE` with `0x05`) to start the Micro-FSM.
3. Monitor `HOST_IRQ` (`uo_out[1]`) or poll `0x02` (`STATUS_READ`), then pop decoded payloads or link-quality scores via `0x30` (`FIFO1_POP`) / `0x31` (`FIFO2_POP`).

## External hardware

- Standard Tiny Tapeout demo board (RP2040/RP2350) for Host SPI control.
- External pull-up resistors (e.g., 4.7 kΩ) on `uio[0..1]` when running open-drain I²C or Dallas 1-Wire demos.
