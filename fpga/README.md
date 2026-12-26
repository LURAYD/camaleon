# The learning demo on an FPGA

This folder runs Camaleón on a Digilent Basys 3 board and holds the measurements quoted in the [write-up](../WRITEUP.md#on-an-fpga). The chip files are copied from [`src/`](../src) without changes. Only the SRAM macro is replaced, by the FPGA's block RAM ([`memoria_fpga.v`](memoria_fpga.v)).

The names and comments in the code are in Spanish.

## See the results without a board

```sh
python3 leer.py 0 results/trials.txt.xz
```

The script computes the right answer to every request by itself and compares it with what the board sent. It also predicts, for each trial, whether Camaleón should have taken over.

[`results/trials.txt.xz`](results/trials.txt.xz) has one line per request, 1,935,106 in total, recorded on 25 December 2026:

```text
008E 0 Q 33 A6 C 000F
```

The fields are the trial, the rule, the phase (`P` with the device present, `Q` after its removal), the request, the answer (`--` if there was none), who answered (`C` for Camaleón, `m` for the device) and the clocks from the end of the request to the start of the answer. Times of day were removed from the file. Nine trials were cut short when a recording started or stopped or a switch moved, and the script leaves them out.

The Vivado 2025.1 reports are next to it: [size](results/utilization.txt), [timing](results/timing.txt) and [estimated power](results/power.txt). The host name and the command line were removed. Vivado gives the power estimate a low confidence, so it should not be quoted as a measurement.

## Simulate the board

This needs Icarus Verilog. It compares the whole board with the Python model of the chip, request by request.

```sh
python3 generar.py
python3 prueba.py
```

## Build and load it

This needs Linux, Vivado with Artix-7 support, and `python3-serial` to record.

```sh
bash hacer.sh
```

The script builds at 50 MHz, repeats at 25 MHz if timing fails, and loads the board. `bash hacer.sh cargar` only loads it again.

| Switch | Up |
| --- | --- |
| SW0 | The device is present. Lower it to remove the device |
| SW1 | 400 requests per second instead of 4 |
| SW2 | The device is an external one on Pmod JA |
| SW3 | Runs trials by itself |
| SW5, SW4 | Rule: 00 TI watchdog, 01 LIN identifier, 10 CRC-8, 11 a sum |
| SW6 | Camaleón disconnected |

To record trials, raise SW1 and SW3, choose a rule and run `python3 leer.py 10` for ten minutes.

[`micro_esp32/`](micro_esp32/micro_esp32.ino) is a program for an external ESP32 as the device. It compiles, but it has not been tried with the board yet.
