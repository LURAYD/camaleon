"""Assemble an example into an SRAM image and the host SPI bytes that load and start it.

    python examples/build.py uart            # writes examples/build/uart.hex
    python examples/build.py spi_target -l   # also prints a disassembly listing
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from examples import (can, hdlc, i2c, i2s, jtag, lin, mdio, mil1553, ps2, qspi, sent, spi, swd, uart,
                      usb)
from model.auto_reply import auto_reply_program, takeover_program
from model.host_spi import CMD_CTRL_WRITE, CMD_SRAM_WRITE
from model.isa import assemble_to_words, disassemble_word

PROGRAMS = {
    "uart": uart.program,
    "spi_controller": spi.controller_program,
    "spi_target": spi.target_program,
    "i2c_write": i2c.write_program,
    "auto_reply": auto_reply_program,
    "takeover": takeover_program,
    **{m.__name__.split(".")[-1]: m.program
       for m in (usb, can, jtag, swd, mdio, ps2, hdlc, i2s, qspi, lin, sent, mil1553)},
}


def load_sequence(words):
    """Host SPI transactions (one list per CS# assertion): SRAM write from word 0, then run."""
    sram = [CMD_SRAM_WRITE, 0x00, 0x00]
    for w in words:
        sram += list(w.to_bytes(4, "big"))
    return [sram, [CMD_CTRL_WRITE, 0x05]]  # 0x05 = fsm_run | irq_en


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", choices=sorted(PROGRAMS))
    ap.add_argument("-l", "--list", action="store_true", help="print disassembly")
    args = ap.parse_args()

    words = assemble_to_words(PROGRAMS[args.name]())
    out = Path(__file__).parent / "build" / f"{args.name}.hex"
    out.parent.mkdir(exist_ok=True)
    out.write_text("".join(f"{w:08x}\n" for w in words))
    print(f"{args.name}: {len(words)}/512 words -> {out}")
    if args.list:
        for i, w in enumerate(words):
            print(f"  {i:3d}: {w:08x}  {disassemble_word(w)}")
    for t in load_sequence(words):
        print("SPI:", " ".join(f"{b:02x}" for b in t[:12]) + (" ..." if len(t) > 12 else ""))


if __name__ == "__main__":
    main()
