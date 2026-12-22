# Programming Camaleón

A Camaleón program is a list of 32-bit words in the 512×32 SRAM. The micro-FSM executes it one instruction at a time. It configures the four **wire cells** (WC0–WC3), which generate and sample the waveforms with cycle-exact timing. The FSM does not toggle pins bit by bit. It sets a cell's line code, timing and frame template, starts it, and waits for an event. Supporting a new protocol therefore means writing a new program, not changing the hardware.

## Toolchain

The assembler is [`model/isa.py`](../model/isa.py). A program is a Python list of tuples `(MNEMONIC, args...)` plus `"label:"` strings. Branch targets are written `"@label"`. `assemble_to_words()` expands macros (for example 32-bit immediates and `WAIT_EV` with a timeout), resolves labels and returns the SRAM image. `disassemble_word()` decodes a word back to text.

```sh
python examples/build.py uart          # writes examples/build/uart.hex (one word per line)
python examples/build.py i2c_write -l  # also prints the disassembly
```

`build.py` also prints the host SPI bytes that load the image and start the FSM.

## Example programs

| Name | File | Protocol | Size | Verified by |
| --- | --- | --- | ---: | --- |
| `uart` | [uart.py](uart.py) | UART 8N1 TX on P0 and RX on P8 at the same time, 115200 baud | 36 words | `test_uart_full_duplex_and_drift` (±2 % baud error) |
| `spi_controller` | [spi.py](spi.py) | SPI mode 0 controller, 2.5 MHz, CS# by firmware | 27 words | `test_spi_master_and_target` |
| `spi_target` | [spi.py](spi.py) | SPI mode 0 target clocked by the external SCLK | 17 words | same test, two chips wired together |
| `i2c_write` | [i2c.py](i2c.py) | I²C controller write, ~416 kHz, open drain, ACK readback, clock stretching | 40 words | `test_i2c_master_with_clock_stretching` |
| `auto_reply` | [../model/auto_reply.py](../model/auto_reply.py) | Detects NRZ, Manchester or PWM, then learns and answers a byte protocol | 207 words | RTL tests 24–25, `tests/test_auto_reply.py` |
| `takeover` | [../model/auto_reply.py](../model/auto_reply.py), board in [takeover.py](takeover.py) | Learns a working device from its wires and replaces it when it stops answering | 220 words | RTL test 27, `tests/test_takeover.py` |
| `usb` | [usb.py](usb.py) | USB 1.1 low-speed host, one SETUP transaction. P0 = D+, P1 = D- | 84 words | `tests/test_protocols.py`, RTL `test_protocol_usb*` |
| `can` | [can.py](can.py) | CAN 2.0A data frame transmitter, 500 kbit/s. P0 = TXD, P8 = RXD | 51 words | `tests/test_protocols.py`, RTL `test_protocol_can*` |
| `jtag` | [jtag.py](jtag.py) | JTAG scans of 1 to 32 bits, 2.5 MHz. P0..P3 = TCK, TMS, TDI, TDO | 24 words | `tests/test_protocols.py`, RTL `test_protocol_jtag*` |
| `swd` | [swd.py](swd.py) | ARM Serial Wire Debug host, 2.5 MHz. P0 = SWCLK, P1 = SWDIO | 92 words | `tests/test_protocols.py`, RTL `test_protocol_swd*` |
| `mdio` | [mdio.py](mdio.py) | Ethernet PHY management, clause 22, 2.5 MHz. P0 = MDC, P1 = MDIO | 38 words | `tests/test_protocols.py`, RTL `test_protocol_mdio*` |
| `ps2` | [ps2.py](ps2.py) | PS/2 host for a keyboard or mouse. P0 = CLK, P1 = DATA | 64 words | `tests/test_protocols.py`, RTL `test_protocol_ps2*` |
| `hdlc` | [hdlc.py](hdlc.py) | HDLC frame transmitter, 1 Mbit/s. P0 = TXD, P1 = TXC | 35 words | `tests/test_protocols.py`, RTL `test_protocol_hdlc*` |
| `i2s` | [i2s.py](i2s.py) | I²S controller, 16-bit stereo in and out, 48.8 kHz. P0..P3 = BCLK, WS, SD out, SD in | 36 words | `tests/test_protocols.py`, RTL `test_protocol_i2s*` |
| `qspi` | [qspi.py](qspi.py) | Quad SPI flash read (0x6B), 6.25 MHz. P0..P3 = IO0..IO3, P4 = CLK, P5 = CS# | 62 words | `tests/test_protocols.py`, RTL `test_protocol_qspi*` |
| `lin` | [lin.py](lin.py) | LIN 2.x commander reading a responder, 19.2 kbit/s. P0 = TXD, P8 = RXD | 67 words | `tests/test_protocols.py`, RTL `test_protocol_lin*` |
| `sent` | [sent.py](sent.py) | SENT (SAE J2716) sensor, 3 µs tick. P0 = signal | 28 words | `tests/test_protocols.py`, RTL `test_protocol_sent*` |
| `mil1553` | [mil1553.py](mil1553.py) | MIL-STD-1553B bus controller, 1 Mbit/s. P0/P1 = transmitter, P8 = receiver | 83 words | `tests/test_protocols.py`, RTL `test_protocol_mil1553*` |

The docstring at the top of each file lists the pins and what the host pushes and pops. The parts that check the last twelve programs are in [`tests/devices.py`](../tests/devices.py). Each one computes its own CRC, parity and timing, and stops the test on a violation.

The scenario tests in [`tests/test_scenarios.py`](../tests/test_scenarios.py) load exactly these programs and check every pin against independent bus models. The same tests also contain programs for WS2812, 1-Wire, Manchester with CRC-32, USB-style NRZI and the LEARN demo.

## The takeover demo

```sh
python examples/takeover.py          # Camaleón learns, then replaces the microcontroller
python examples/takeover.py --alone  # same board without Camaleón: it resets
python examples/takeover_export.py   # rewrites docs/takeover.html and docs/takeover.svg from the run
```

Open [`docs/takeover.html`](../docs/takeover.html) in a browser to replay the run request by request. `takeover.py` also holds the simulated safety chip and microcontroller. RTL test 27 connects the same two devices to the Verilog.

## Loading a program from the host

The host talks SPI mode 0 on `ui_in[2:0]` (SCK, MOSI, CS_N) and `uo_out[0]` (MISO). Each line below is one CS# transaction:

1. `10 00 00 w0[31:24] w0[23:16] ... ` writes the SRAM from address 0. The address increments automatically.
2. `20 b3 b2 b1 b0` pushes a 32-bit word into FIFO0 (data to transmit). Repeat as needed.
3. `01 05` sets `fsm_run` and `irq_en`. The program starts at address 0.
4. `30 00 00 00 00` pops a received word from FIFO1, and `31 ...` pops a status word from FIFO2. `HOST_IRQ` (`uo_out[1]`) rises when the FSM halts or a FIFO has data.

The full command list is in [ARCHITECTURE_SPEC.md §4](../docs/ARCHITECTURE_SPEC.md#4-host-spi-protocol).

## Writing a new protocol

Most protocols are a few register writes followed by a loop:

1. **Pins.** Set `data_pin`, `rx_pin` and `clk_pin` (P0–P18, or `PIN_NONE`). Set `open_drain` and `clk_open_drain` for wired-AND buses.
2. **Line code.** `lut4` decides what the line looks like for each bit. Use `0xFF00` for NRZ, `0xCC33` for Manchester, `0xF00F` for NRZI and `0x3333` or `0xCCCC` for pulse-width codes. `t_split0` and `t_split1` place the transition inside a bit, separately for 0 and 1. That is how WS2812 gets its 400 ns and 800 ns high times.
3. **Timing.** `period` is the bit time in clock cycles (50 MHz, 20 ns). `sample_offset` is where RX samples. `clk_src` chooses an internal clock, an external clock edge, or an internal clock that waits while another device holds the line low (I²C clock stretching).
4. **Bit stuffing.** Write `stuff` = `0b1110` for USB (insert a 0 after six 1s), `0b1101` for HDLC (after five 1s) or `0b0101` for CAN (insert the opposite bit after five equal bits). The cell inserts stuff bits on TX and checks and removes them on RX.
5. **Framing.** `frame_len` sets the number of bits, up to 32 on WC0/WC1 and 16 on WC2/WC3. `static_mask` and `static_val` mark fixed bits such as start, stop and sync. The cell inserts them on TX (`WC_TX_MIMIC`) and checks them on RX (`WC_RX_MATCH`).
6. **Loop.** Use `WC_LOAD` to load data, `START_WC` to start one or more cells in the same cycle, `WAIT_EV` to wait for the done or match event with a timeout, and `WC_READ` to read the result into a register or FIFO.

For example, the Manchester program in `test_gapless_manchester_and_nrzi_streaming` has the same structure as the UART example. It differs in `lut4 = 0xCC33` on the transmitter and `rx_enc = RX_ENC_MANCHESTER` on the receiver, which turns on the hardware mid-bit decoder and clock recovery.

Programs run on the cycle-accurate Python model with `ProtocolChip().fsm.load_program(prog)` and `chip.step(bus)`. The tests show how to wire pins to bus models. The cocotb tests in [`test/test.py`](../test/test.py) load the same images into the RTL through the host SPI port.
