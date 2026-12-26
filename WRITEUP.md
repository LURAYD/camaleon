# Camaleón: a protocol emulator that learns from the wires

**Luis Gonzalez** ([@LURAYD](https://github.com/LURAYD)) · Tiny Tapeout `ttihp27a`, IHP 130 nm CMOS5L, 8×4 tiles, 50 MHz · [Repository](https://github.com/LURAYD/camaleon) · Apache-2.0

Camaleón is a chip that runs serial protocols as programs. Four waveform engines, the *wire cells*, make and read the edges on the pins in steps of 20 ns. A small processor tells them what to do from a memory of 512 instructions. The same hardware has run 17 protocols, from UART to MIL-STD-1553B. Twelve of them were written after the hardware was finished and needed no change to it.

It can also learn a device. Connected to the wires between two chips, it measures the bit time, recognizes the line code and works out the rule behind the answers, as long as that rule is made only of XORs. If the device is then removed, Camaleón answers in its place, including requests it never heard.

The layout meets 50 MHz in the slow, typical and fast corners and passes the Tiny Tapeout precheck. The learning demo also ran on an FPGA, with [no wrong answer in 10,079 trials](#on-an-fpga). All other results here come from simulation and layout analysis. The chip has not been manufactured yet.

**Contents:** [How it works](#1-how-it-works) · [Learning a device](#2-learning-a-device-from-its-wires) · [Verification](#3-verification) · [Physical design](#4-physical-design) · [Limits](#5-limits) · [Use of AI tools](#6-use-of-ai-tools) · [Details and credits](#7-details-and-credits)

## 1. How it works

![Block diagram: a host loads the program over SPI, the micro-FSM runs it and controls four wire cells on 19 pins, and three learning units watch the cells](docs/architecture.svg)

A host loads the program over SPI and exchanges data through FIFOs. The micro-FSM runs the program: it sets up the wire cells, starts them and waits for their events. The cells keep the bit timing, so a busy program does not disturb a frame that is already on the wire.

### One cell, many line codes

![The bits 1 0 1 1 0 0 1 0 sent by the same wire cell in five line codes](docs/wire-cell.svg)

*The same eight bits from the same cell. Only the settings on the left change. The waveforms come from the chip model.*

A cell can change the level at two moments: the start of a bit and a programmable point inside it, the *split*. The split has one setting for a 0 and another for a 1. A 16-bit table then gives the level from three inputs: the current bit, the level at which the previous bit ended, and whether the split has passed. That covers five very different codes:

- NRZ ignores the split.
- Manchester changes level at the split, in the middle of every bit.
- NRZI looks at the last level: a 0 changes it and a 1 keeps it.
- WS2812 and 1-Wire move the split, so a 0 and a 1 have pulses of different width.

Each cell also handles the parts of a frame that would be hard to do in time from a program:

- **Fixed bits.** A mask marks start, stop and sync bits. The cell inserts them when it sends and checks them when it receives.
- **Bit stuffing.** The cell inserts an extra bit after one to seven 1s (USB, HDLC) or after two to seven equal bits (CAN). When it receives, it checks and removes that bit.
- **Long frames.** Cells 0 and 1 keep the next word ready, so a frame can be longer than 32 bits without a gap.
- **Reception.** The cell can take a majority vote of three samples, decode Manchester, NRZI and pulse widths, and follow the clock of a Manchester signal.
- **Shared lines.** Outputs can be open drain, and the bit timer can wait while another device holds the clock low, as I²C needs.

### Writing a protocol

This is the main loop of the [UART example](examples/uart.py), which sends and receives at the same time:

```python
"loop:",
(OP_WC_LOAD, 0, "FIFO0"),                  # next byte from the host
(OP_START_WC, 0b0011),                     # start TX and RX in the same cycle
(OP_WAIT_EV, EV_WC0_DONE, 20000, "@done"),
(OP_WAIT_EV, EV_WC1_DONE, 20000, "@done"),
(OP_WC_READ, 1, "FIFO1", "payload"),       # received byte to the host
(OP_WC_READ, 1, "FIFO2", "match"),         # were start and stop right?
(OP_DJNZ, "R0", "@loop"),
```

The lines before the loop are register writes: pins, bit time, line code and fixed bits. Writing `CC33` instead of `FF00` to the table makes the transmitter send Manchester. The [programming guide](examples/README.md) covers the assembler and all the examples, and the [specification](docs/ARCHITECTURE_SPEC.md) lists the pins, the 25 instructions and the host commands.

### Protocols run so far

| Protocols | Checked against |
| --- | --- |
| UART, SPI, I²C | Third-party `cocotbext` models, not modified |
| WS2812, 1-Wire | Expected pulse widths, and a second Camaleón as the 1-Wire device |
| USB low speed, CAN, JTAG, SWD, MDIO, PS/2, HDLC, I²S, Quad SPI, LIN, SENT, MIL-STD-1553B | [Simulated parts](tests/devices.py) written for this project |

The last twelve programs take 24 to 92 of the 512 words. Each covers one role of its protocol, listed in [Limits](#5-limits).

## 2. Learning a device from its wires

### The idea

Some devices answer with a function made only of XORs. Examples are the CRC or parity of one byte, a fixed XOR mask, and the question-and-answer watchdogs of some power-management chips. In such a function, the answer to a new request can follow from answers already heard.

The reply unit covers one request byte and one answer byte, with no memory between requests. A scrambler or a checksum over several bytes is out of its reach, even though both are made of XORs.

![Left: three heard answers give a fourth. Right: requests that can be answered after each example, 256 after nine for Camaleón and nine for a table](docs/learning.svg)

*For a one-byte request and a one-byte answer. The orange points are counted in the chip model; a table only knows what it has heard.*

In mathematical terms the function is affine, $y = Ax \oplus b$, and nine independent examples fix it completely. The reply unit solves for it in hardware by Gaussian elimination, one step per clock. It keeps the rule in 108 bits, and a reply can start 11 clocks (220 ns) after the request is accepted.

The unit also knows what it does not know. If the examples heard so far do not determine an answer, it stays silent. If two examples contradict each other, it stops answering until it is reset.

### Finding the line code

The host does not tell the chip the bit time or the line code. A second unit, LEARN, measures the shortest pulse that repeats. The program then uses that time as a slot and has the four wire cells take turns sampling:

![One byte in three line codes, sampled in 44 slots by four wire cells that take turns](docs/discovery.svg)

*The numbers and colors show which cell samples each slot.*

Together the cells see 44 consecutive slots, enough for a whole byte in the longest code. No sampling memory was added: the samples stay in the receive registers that the cells already had.

### Replacing a device

![Camaleón listens to a microcontroller, then answers in its place](docs/takeover.svg)

In this demo a simulated safety chip keeps asking a microcontroller questions and resets the board when the right answers stop. The answers are the table that Texas Instruments publishes for the TPS6593-Q1 watchdog.

The link is not the one of the real part. There, the microcontroller controls the bus: it reads the question and writes the answer over SPI or I²C. Here, the safety chip sends each question by itself in a one-byte UART frame. The demo shows that the chip can learn those answers. It does not show that it can replace the microcontroller of a TPS6593-Q1.

Camaleón hears 36 exchanges. The microcontroller is then removed, and after two unanswered requests Camaleón takes its place. It gives all 64 answers correctly, 28 of which it never heard. No host takes part after the program is loaded. The [demo page](docs/takeover.html) replays the run (download it and open it in a browser), and [`takeover.py`](examples/takeover.py) runs it.

In 400 random simulations with a clean line, the program never gave a wrong answer. It always took over when the device was removed after at least 44 requests. With fewer it sometimes stayed silent, although 36 are enough in the demo.

### On an FPGA

The Verilog of the chip also ran on a Digilent Basys 3 board (Artix-7) at 50 MHz, with the FPGA's block RAM in place of the SRAM macro. The program is the one from the demo, except that its 21 ms waits have no time limit.

One circuit sent random requests over a 57,600-baud UART line and another played the device. In each trial Camaleón heard between 8 and 55 exchanges. The device was then removed, two more requests went out, and every possible request was sent once.

| Rule of the device | Trials | Took over | Answers | Wrong | To requests not heard in that trial |
| --- | ---: | ---: | ---: | ---: | ---: |
| TI watchdog table | 2,683 | 1,720 | 110,016 | 0 | 59,099 |
| LIN identifier parity | 2,438 | 1,571 | 100,544 | 0 | 54,079 |
| CRC-8 of one byte (1-Wire) | 2,478 | 1,490 | 381,056 | 0 | 324,607 |
| A sum, $3x + 37$ modulo 256, not made of XORs | 2,480 | 0 | 0 | 0 | 0 |
| **Total** | **10,079** | **4,781** | **591,616** | **0** | **437,785** |

With the three XOR rules, it took over in every trial with at least 29 exchanges. With fewer it sometimes or always stayed silent. In all 10,079 trials it took over exactly when a short Python model of the program said it would. Every answer started 15 clocks (300 ns) after the request ended on the wire.

This run has limits. The device was a circuit in the same FPGA and shared its clock, so it was not a separate part. Only one line code and one bit time were tried. The FPGA design met 50 MHz with a margin of only 0.012 ns, so it says nothing about higher speeds. The design, the Vivado reports and every recorded request are in [`fpga/`](fpga/README.md).

### Compared with a table and with software

The first two designs below use the same interface and were synthesized with the same tool. The other two were not built or measured for this project.

| | Camaleón's reply unit | 256-entry table in flip-flops | Same table in SRAM | Same method in software |
| --- | ---: | ---: | ---: | ---: |
| Storage | 215 flip-flops | 2,391 flip-flops | 72 words | needs a processor |
| Independent examples to answer every request | 9 | 256 | 256 | 9 |
| Fastest reply | 11 clocks | 3 clocks | not measured | not measured |
| Functions it can learn | affine only | any | any | affine only |

Flip-flops are an expensive way to store a table. In SRAM, 256 answers and their valid bits take 72 words, and the takeover program leaves 292 of the 512 free. The SRAM has one port, so the table would share it with the program.

A small microcontroller can run the same elimination and needs the same nine examples. The unit does not learn from fewer examples than software does. What it adds is a fixed reply time of 220 ns without a processor.

The takeover demo has only 64 possible requests, so a table for it needs 64 entries, not 256.

### Earlier work

The parts of this method were known before:

- **Recording a device.** [US 8,275,599](https://patents.google.com/patent/US8275599B2/en) describes a device that records the answers of a part on a bus and later replays them. It repeats what it recorded.
- **Elimination, one example at a time.** Network coding decoders work this way ([Shojania and Li, 2007](https://iqua.ece.toronto.edu/papers/shojania-iwqos07.pdf)). [Saxena et al. (2013)](https://www.scitepress.org/PublishedPapers/2013/43132/43132.pdf) build an XOR basis row by row in hardware.
- **Finding an XOR rule from messages.** [CRC RevEng](https://reveng.sourceforge.io/readme.htm) does it for CRCs in software. [protocol-emulator-asic](https://github.com/mrnathanhumphrey-droid/protocol-emulator-asic), another entry in this competition, classifies an unknown bus and recovers its CRC on the chip.
- **Identifying a protocol.** [Universal Radio Hacker](https://www.usenix.org/system/files/conference/woot18/woot18-paper-pohl.pdf) and [PROBoter](https://www.schutzwerk.com/en/blog/proboter-04/) do it on a computer.

Camaleón joins these steps in one chip: it measures the bit time, recognizes the line code, learns how answers depend on requests, and takes over without a host.

### Where it fails

- **The rule has an exception.** If a device breaks its XOR rule only on requests that were never heard, Camaleón gives a wrong answer. In one test with such a function, the two check examples missed it and 3 of 20 answers were wrong.
- **The same few requests repeat.** Before it takes over, the program waits for eight examples that agree with what it has learned. A repeated request counts as one of them, although it does not test the rule. In one simulation, a device that does not follow an XOR rule answered the same nine requests four times. Camaleón took over, and 6 of 7 new answers were wrong.
- **The bit time falls between two clocks.** With 9.5 clocks per bit, LEARN measured 9 and all 20 answers were wrong.
- **A noisy example.** UART frames have no parity, so a spike can turn an example into another valid byte. In one simulation with injected spikes no later example exposed it, and some answers were wrong.
- **The traffic does not fit.** The demo expects one byte per frame, quiet gaps between frames, and NRZ, Manchester or low-pulse coding. Other traffic made it stay silent in the tests.

This is a bench tool. It must not be used to defeat a watchdog in a safety system.

## 3. Verification

The main risk is that the design and its tests share the same mistake. The checks were therefore chosen to fail in different ways.

| Check | What it adds | Result |
| --- | --- | ---: |
| [Python model](tests/test_scenarios.py) | A cycle-accurate second version of the chip | 11 / 11 |
| [RTL tests](test/test.py) | The Verilog, driven through its pins and SPI port | 45 / 45 |
| Gate level | The same tests on the netlist after routing | 45 / 45 |
| [Third-party models](test/oracle/test_oracles.py) | UART, SPI and I²C models that nobody here wrote | 4 / 4 |
| [Simulated parts](tests/test_protocols.py) | Twelve protocols, with bad parity, missing answers and refused requests | 18 / 18 |
| [FPGA run](#on-an-fpga) | The learning demo in real hardware at 50 MHz | 0 wrong in 10,079 trials |
| [Mutations](tests/test_mutants.py) | Faults put into the model on purpose, to test the tests | 18 / 18 caught |
| [Reply unit against brute force](tests/test_affine_core.py) | The Verilog solver compared with every XOR combination | 16,696 vectors |

Some of the faults these checks found:

- **Last bit cut short.** The final bit of a frame lasted one clock less than the others.
- **Lost words.** Reading one received word over SPI could remove two from the FIFO.
- **CRC read too early.** An instruction that read the CRC right after feeding it got the old value.
- **Wrong received bit.** A stuffing bit at the very end of a frame could corrupt the data.
- **A weak test.** One mutation survived because a noise pulse was placed one clock off. The test was corrected.
- **Five program faults.** The simulated parts caught programs that sent too early or did not reconnect. For example, LIN started a new frame before the previous stop bit had ended.

The modules changed for timing were also proved equivalent to their earlier Verilog with Yosys, apart from one fix made on purpose. The [design notes](docs/DESIGN_NOTES.md#experiments) describe each experiment.

## 4. Physical design

![Layout of the chip, with the SRAM in the bottom left corner](docs/layout.jpg)

*The routed chip, 1.72 × 0.71 mm. The block at the bottom left is the program memory.*

The chip has 36,917 standard cells, 3,568 of them flip-flops, and one 16-kbit SRAM. They fill 49 % of the area. Routing errors, LVS differences, and slew and capacitance violations are all zero. At 50 MHz the clock period is 20 ns, and the margins are:

| Corner | Setup | Hold |
| --- | ---: | ---: |
| Slow, 1.08 V, 125 °C | +1.16 ns | +263 ps |
| Typical, 1.20 V, 25 °C | +8.09 ns | +124 ps |
| Fast, 1.32 V, −40 °C | +10.89 ns | +45 ps |

*From GDS run [50932811755](https://github.com/LURAYD/camaleon/actions/runs/50932811755). The hardware has not changed since.*

Three changes made it fit:

1. **SRAM in the corner.** With logic on both sides of the SRAM, the only horizontal routing layer overflowed. The build ended with 326 routing errors, 318 of them over the SRAM. In the corner there were none.
2. **Less hold margin.** The default margin counted the clock skew twice and added 3,727 buffers. A margin of 0.10 ns needed 59 in the first build that used it.
3. **Shorter logic paths.** An earlier layout missed 50 MHz in the slow corner on 516 paths, by up to 4.27 ns. Five rounds of changes to the slowest paths brought that to zero without changing any instruction or pin timing.

The SRAM also needed its own power stripes, input buffers and antenna diodes. Those steps are in a small [LibreLane plugin](librelane_plugin_camaleon/__init__.py), adapted from work by Ken Pettit and Mike Kovetsky.

## 5. Limits

- **Speed.** Reception needs at least four clocks per bit, so it stops at 12.5 Mbit/s.
- **10BASE-T Ethernet.** It does not run at full rate. Half a bit would last 2.5 clocks, and the split only takes whole clocks. Manchester transmission was tested up to 8.33 Mbit/s.
- **Electrical levels.** The pins are single-ended digital. CAN, LIN and MIL-STD-1553B need external transceivers.
- **USB low speed.** Host side of one SETUP transaction, 1 % above the nominal rate. There are no data stages, no keep-alive and no device role.
- **CAN.** It transmits frames of eight bytes and reads the acknowledgment. It does not receive, arbitrate or send error frames.
- **HDLC and SENT.** Transmit only.
- **LIN.** Reads from a responder and does not write to one.
- **MIL-STD-1553B.** Sends data to a terminal and does not request data from it.
- **Quad SPI and I²S.** Quad SPI reads eight bytes per request. I²S runs at 48.8 kHz, because 50 MHz does not divide evenly to 48 kHz.
- **Shared mistakes.** The programs and the simulated parts for the last twelve protocols were written in the same project. A rule that was misread could be wrong in both. PS/2, LIN and SENT ran at their real speed only in the Python model.

## 6. Use of AI tools

AI coding agents were used throughout the project: OpenAI Codex, Google Antigravity and Anthropic Claude Code. The author defined the architecture (wire cells, LEARN, the micro-FSM instruction set and the affine reply unit), chose what to build and test, and reviewed the results. The agents drafted and refactored the Verilog, the Python model, the tests and the documentation. They also ran simulations and synthesis, and diagnosed failed layout runs from the logs. For example, they traced a routing failure to hold margins that were too large.

Verilog written by an AI and checked only by tests from an AI can share one misunderstanding. The third-party models, the mutations and the formal checks in [Verification](#3-verification) were added for that reason, because they do not depend on who wrote the tests.

## 7. Details and credits

- [Design notes](docs/DESIGN_NOTES.md): equations, every experiment, resource counts and the robustness measurements.
- [Specification](docs/ARCHITECTURE_SPEC.md): pins, instruction set, host commands and learning interface.
- [Programming guide](examples/README.md): assembler and example programs.

The idea in LEARN of separating fixed bits from data comes from [ISCPE-10](https://github.com/LURAYD/DETECTOR), an earlier Tiny Tapeout chip by the same author.

Third-party work, all under open licenses: the SRAM power and diode steps from [ihp-um-janestreet-prism](https://github.com/kdp1965/ihp-um-janestreet-prism) (Ken Pettit), the SRAM buffer step from [protoemu](https://github.com/MikeKovetsky/proteus), now called Proteus (Mike Kovetsky), and the `cocotbext-uart`, `cocotbext-i2c` and `cocotbext-spi` libraries used as test models. The watchdog answers come from the TI TPS6593-Q1 datasheet (SLVSE83B, table 8-9).
