# Camaleón v2: Self-Configuring Protocol Emulator ASIC

**Target:** Jane Street Protocol Emulator ASIC Competition — Tiny Tapeout `ttihp27a` (`ihp-sg13cmos5l`, `8×4` tiles, `tt_um_lurayd_camaleon`, 50 MHz).  
**Technical Paper / Competition Writeup:** [`WRITEUP.md`](WRITEUP.md)

## In one minute

Camaleón implements serial protocols in firmware. A 32-bit micro-FSM runs from a 512×32 SRAM loaded over SPI and controls four **wire cells**. Each cell is a small waveform engine. A 16-entry lookup table selects the line code, two split timers place the edge inside each bit, and a mask marks the fixed start, stop or sync bits. The cells produce and sample waveforms with cycle-exact timing while the FSM handles transactions, chip selects, ACKs and CRC.

Because the line code, bit timing and framing are registers rather than fixed logic, a new protocol is a new program. The same unchanged hardware runs all of these. Each is checked pin by pin in the cycle-accurate Python model, and all except 1-Wire and the SPI target role are also checked in the Verilog RTL with cocotb:

| Protocol | What is demonstrated |
| --- | --- |
| UART 8N1 | TX and RX at the same time, 115200 baud, ±2 % baud error |
| SPI mode 0 | Controller and target (external clock), two chips wired together, plus a third-party `cocotbext-spi` oracle |
| I²C | Open-drain START/STOP, ACK readback, 400 kHz class, 250-cycle clock stretching, third-party EEPROM oracle |
| WS2812 | Exact 400 ns / 800 ns pulse widths |
| Dallas 1-Wire | Open-drain write slots and pulse-width reception |
| Manchester | IEEE 802.3 polarity, gapless multi-byte TX, hardware RX with mid-bit clock recovery, CRC-32 |
| NRZI | USB low-speed line code, TX and hardware RX |
| Bit stuffing | USB rule (0 after six 1s) across chained frames, CAN rule (complement after five equal bits), missing-stuff detection |
| USB low speed | Host SETUP transaction with SYNC, PIDs, CRC-5, CRC-16 and end of packet, handshake read back |
| CAN 2.0A | Data frames with stuffing and CRC-15 at 500 kbit/s and 1 Mbit/s, ACK slot read back |
| JTAG | IDCODE, BYPASS and a register write and read through scans of 1 to 32 bits |
| SWD | Connection sequence, DP and AP access, parity, FAULT and no-answer recovery |
| MDIO | Clause 22 register read and write at 2.5 MHz |
| PS/2 | Keyboard bytes with parity and framing checks, commands with the keyboard's ACK bit |
| HDLC | Flags, zero insertion and FCS-16 with no gap between bytes, 1 Mbit/s |
| I²S | 16-bit stereo in both directions, 48.8 kHz |
| Quad SPI | Fast Read Quad Output (0x6B), four cells receiving in the same clock |
| LIN 2.x | Commander: break, sync, protected identifier, response with enhanced checksum |
| SENT | Sensor frames with calibration pulse and CRC-4 |
| MIL-STD-1553B | Bus controller: syncs, Manchester words with parity, status word check, 1 Mbit/s |

The last twelve are firmware only, 24 to 92 words each. Their [limits](WRITEUP.md#5-limits) are listed in the writeup. They run against [simulated parts](tests/devices.py) written for this project from each protocol's rules, not against real devices.

Two features go beyond firmware-defined protocols:

- **LEARN** watches an unknown line and measures the bit period, idle level, frame length and fixed bits. It can configure a wire cell from those measurements in one instruction.
- **Learned replies** infer an affine byte mapping from observed request/response pairs and answer at a fixed cycle deadline.

**Start here:**

- [Demo](#demo-learn-a-part-then-replace-it): Camaleón learns a part from its wires and replaces it
- [examples/](examples/README.md): programming guide, the assembler, and one program per protocol
- [docs/ARCHITECTURE_SPEC.md](docs/ARCHITECTURE_SPEC.md): pins, ISA and host SPI commands
- [WRITEUP.md](WRITEUP.md): how it works, what is new, verification, layout and limits, in ten minutes
- [docs/DESIGN_NOTES.md](docs/DESIGN_NOTES.md): equations, experiments and measurements
- [fpga/](fpga/README.md): the learning demo on a Basys 3 board, with its measurements

## Demo: learn a part, then replace it

![Camaleón listens to a microcontroller, then answers in its place](docs/takeover.svg)

Some power-management chips expect the right answer to a question from their microcontroller, and reset the board when the answers stop. In this simulation Camaleón listens to 36 of those exchanges. The microcontroller is then removed, and after two unanswered requests Camaleón answers on the same wire. It gives all 64 right answers, 28 of which it never heard. No host takes part after the program is loaded. Without Camaleón the same board resets.

```sh
python examples/takeover.py
python examples/takeover.py --alone
```

[`docs/takeover.html`](docs/takeover.html) replays the run request by request (download it and open it in a browser). The [220-word program](model/auto_reply.py) contains neither the table nor the bit time. The answers are the Q&A watchdog table published for the TI TPS6593-Q1 (SLVSE83B, table 8-9). In the real part, the microcontroller reads the question and writes the answer over SPI or I²C. Here the safety chip sends each question by itself as one 8N1 frame, and the question order and fail limit are ours. The demo tests the learning, not a replacement for that part. [RTL test 27](test/test.py) runs the same board on the Verilog.

This works because every answer bit is an XOR of request bits plus a constant, so seven independent examples fix all 64 answers. The [limits](docs/ARCHITECTURE_SPEC.md#takeover) matter: a device that breaks its rule only on a request that was never heard cannot be detected. This is a bench tool. Do not use it to defeat a watchdog in a safety system.

## Discover the line code and learn a reply

[Autonomous firmware](model/auto_reply.py) uses one 207-word image for NRZ, Manchester and low-pulse PWM. It listens on P8, measures a recurring pulse interval, then samples two isolated requests with all four wire cells. Once the two classifications agree, it reuses the cells to learn from P8/P9 pairs. It waits for rank nine and two further matching pairs before enabling replies on P0. No host command selects the format, period or function.

```python
from model.auto_reply import auto_reply_program
from model.isa import assemble_to_words

words = assemble_to_words(auto_reply_program())
```

The [traffic contract](docs/ARCHITECTURE_SPEC.md#autonomous-discovery) assumes isolated idle-high frames, a shared encoding and period, one LSB-first byte, and a stateless affine response. The reference output must be isolated from P0. RTL tests 24 and 25 cover detection, validation and refusal to transmit. Autonomous discovery added no flip-flops; the whole design synthesizes to 3,570.

## Learn a byte response from nine examples

[Unit 7](src/iscpe_affine.v) observes request and response frames, learns a stateless affine byte transformation and answers covered queries at a programmed deadline. It can also check a frozen basis against independent observations. A contradiction or failed check blocks further learned replies until reset.

In [RTL test 18](test/test.py), the same 41-word program learned two different transforms in separate runs. Each run used nine independent examples on P8 and P9 and tested all 247 unseen requests. All 494 replies matched at P0, starting 11 cycles after internal acceptance (220 ns at the simulated 50 MHz). The test uses preconfigured framing and concurrent CRC work. An arbitrary nonlinear or stateful device can disagree on previously unseen requests.

[RTL test 22](test/test.py) trains once in NRZ and reuses the same frozen transform in Manchester and low-pulse PWM. A single 93-word program selects each encoding, checks one known pair, and answers all 247 unseen inputs per encoding without further host commands. The test checks all 80 data and enable cycles per reply and verifies silence for a malformed Manchester symbol.

```python
from model.affine import reply_program
from model.isa import AFF_TRAIN, AFF_CHECK, AFF_RESPOND, assemble_to_words

words = assemble_to_words(reply_program(
    [(AFF_TRAIN, 9, 96), (AFF_RESPOND, 247, 11)], crc_load=True
))

# Test 22 inserts one malformed Manchester request before the 247 valid ones.
transfer_words = assemble_to_words(reply_program([
    (AFF_TRAIN, 9, 96),
    (AFF_CHECK, 1, 96, "manchester"),
    (AFF_RESPOND, 248, 11, "manchester"),
    (AFF_CHECK, 1, 96, "pwm"),
    (AFF_RESPOND, 247, 11, "pwm"),
], crc_load=True))
```

The [interface contract](docs/ARCHITECTURE_SPEC.md) covers pairing windows, output ownership, validation, and SPI command `0x41`. The [resource table](docs/DESIGN_NOTES.md#generic-rtl-resource-counts) shows the cost of the new path.

## Architecture Overview
- **4 Spatial Wire Cells (`WC0`–`WC3`):** `WC0/1` (32-bit + `FUZZ` + double-buffered 0-dead-cycle `tx_shadow`) and `WC2/3` (16-bit) with a 16-bit `LUT4` register with three variable inputs (NRZ, NRZI, Manchester 802.3, PWM, 1-Wire), dual-split timer (`T_SPLIT0`/`T_SPLIT1`), open-drain & wait-for-release clock stretching (`CLK_INTERNAL_STRETCH`), hardware **Manchester IEEE 802.3 RX (+ mid-bit CDR)** & **USB Low-Speed NRZI RX** (`rx_enc`), 3-FF RX majority filter (`rx_maj_en`), PWM/1-Wire pulse-width RX decoder (`rx_pwm_mode`), and on-the-fly `STATIC_MASK`/`STATIC_VAL` extraction & mismatch counting (`mismatch_cnt`).
- **Fixed-cycle Hardware Reflex Transponder (`UNIT_REFLEX`, `WC0 → WC1`):** Autonomous hardware reply trigger with programmable 16-bit cycle delay and direct payload forwarding, completely decoupled from Micro-FSM SRAM/CRC/FIFO stalls.
- **Divider-Free, Multiplier-Free Hardware `LEARN` Engine:** 3-FF hysteresis deglitchers, 4-bin ±12.5% pulse-width histogram, `ACC_AND`/`ACC_OR` invariant ring, secondary-pin `RESP_DELAY` capture, and 1-cycle `APPLY_LEARN`.
- **32-bit Micro-FSM + MSB-Aligned Nibble-Serial CRC:** Backed by 1× `RM_IHPSG13_1P_512x32_c2_bm_bist` (`512×32` SRAM), 1–32-bit MSB-aligned CRC/LFSR (`4 bits/cycle`, zero-gate `ref_out`), 4× hardware FIFOs, and Host SPI Mode 0 Slave with multi-word burst support and full subsystem `soft_rst`.

## Reply and receive status

REFLEX reserves WC1 from acceptance through TX completion. Configure a TX-capable mode and dedicate its pins to the reply. A second trigger is dropped while the slot is in use. Firmware writes to WC1 wait and retry. Writing REFLEX `ctrl` cancels a pending reply, while writing `delay` changes subsequent requests only.

The first response byte of Host SPI `STATUS_READ` (0x02) uses the three previously reserved low bits. Bit 2 reports WC1 reservation, bit 1 reports an unread RX result overwritten on any cell, and bit 0 reports a rejected or canceled REFLEX request. Bits 1 and 0 stay set until reset. Host `CTRL_WRITE` with 0x02 resets all subsystems, including a transmission waiting on a stopped external clock. See the [interface contract](docs/ARCHITECTURE_SPEC.md).

## Directory Layout
- `WRITEUP.md`: The competition write-up, with figures.
- `src/`: Synthesizable Verilog-2005 RTL (`project.v` + `iscpe_*.v`), `config.json`, `pdn_cfg.tcl`, and SRAM blackbox `RM_IHPSG13_1P_512x32_c2_bm_bist_bb.v`.
- `librelane_plugin_camaleon/`: LibreLane IHP CMOS5L SRAM sign-off plugin (`ExtendPowerStripes`, `BuffersOnSramPins`, `DiodesOnSramPins`, Netgen LVS JSON escape fix).
- `model/`: Cycle-accurate Python golden model (`isa.py`, `wire_cell.py`, `learn_unit.py`, `micro_fsm.py`, `crc_unit.py`, `host_spi.py`, `chip.py`).
- `examples/`: Programming guide, `build.py` (assemble to `.hex` + host load bytes), one program per protocol, and the takeover demo.
- `tests/`: `test_scenarios.py` (11/11 golden suites) and `test_bit_stuffing.py` (USB/CAN stuffing against a reference stuffer), `test_protocols.py` (twelve protocol programs against the simulated parts in `devices.py`), and `test_mutants.py` (18/18 Python model mutants killed).
- `test/`: `cocotb` RTL/GL testbench (`test.py`, 45/45 tests) + `test/oracle/` third-party `cocotbext` UART/SPI/I²C oracle tests (4/4 tests).
- `docs/`: `ARCHITECTURE_SPEC.md`, `DESIGN_NOTES.md`, Tiny Tapeout `info.md`, the replay of the takeover demo (`takeover.html`) and the write-up figures (`python docs/figures.py` redraws them from the model).
- `.github/workflows/`: `gds.yaml`, `test.yaml`, and `docs.yaml` for `ttihp27a`.

## Running Verification
```bash
# 1. Python golden model (11/11 scenario suites) and bit stuffing
python tests/test_scenarios.py
python tests/test_bit_stuffing.py

# USB, CAN, JTAG, SWD, MDIO, PS/2, HDLC, I2S, Quad SPI, LIN, SENT and MIL-STD-1553B programs
python tests/test_protocols.py

# Affine firmware, differential core checks and deadline/reset bench
python tests/test_affine.py
python tests/test_auto_reply.py
python tests/test_takeover.py
python tests/test_affine_core.py
iverilog -g2005 -s tb_affine_control -o /tmp/control.vvp src/iscpe_affine.v test/tb_affine_control.v
vvp /tmp/control.vvp

# Conventional 256x8 table baseline comparison & drift/EMI/ambiguity benchmark
iverilog -g2005 -s tb_table_compare -o /tmp/table_cmp.vvp src/iscpe_affine.v test/table_baseline.v test/tb_table_baseline.v
vvp /tmp/table_cmp.vvp
python tests/benchmark_comparison.py

# 2. Mutation testing of the Python model (18/18 killed)
python tests/test_mutants.py

# 3. cocotb RTL verification (45/45 tests, Icarus Verilog)
(cd test && make)

# 4. Unmodified third-party cocotbext protocol oracles (UART, SPI, I2C — 4/4 tests)
(cd test/oracle && make)

# 5. FUZZ saturation, long pulses, EOP and response delay
iverilog -g2005 -s tb_bounds -o /tmp/bounds.vvp src/iscpe_wire_cell.v src/iscpe_learn.v test/tb_bounds.v
vvp /tmp/bounds.vvp

# 6. Optional bounded FIFO check (Yosys 0.71, one data bit, 16 steps)
yosys -p 'read_verilog -formal -sv src/iscpe_fifo.v test/fifo_formal.sv; prep -top fifo_formal -flatten; memory_map; opt; async2sync; chformal -lower; sat -seq 16 -prove-asserts -verify'
```
