"""Draw the figures of WRITEUP.md into docs/*.svg.

    python docs/figures.py

The waveforms and the coverage curve come from the chip model. Only the block diagram is drawn by hand.
docs/takeover.svg comes from examples/takeover_export.py.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from examples import cell
from model.affine import AffineUnit
from model.chip import ProtocolChip
from model.isa import AFF_TRAIN, OP_HALT, OP_LDI, OP_START_WC, OP_WC_LOAD
from model.wire_cell import (
    LUT_MANCHESTER_8023, LUT_NRZ, LUT_NRZI, LUT_PWM_HIGH_FIRST, LUT_PWM_LOW_FIRST, WC_TX,
)

BLUE, ORANGE, INK, MUTED, LINE, GRAY = "#257de0", "#f47230", "#191919", "#666666", "#dcdcdc", "#9c9c9c"
PALE_BLUE, PALE_ORANGE, PALE = "#e9f2fc", "#fdeee6", "#f7f7f7"


class Figure:
    def __init__(self, width, height, label):
        self.size, self.label, self.parts = (width, height), label, []

    def text(self, x, y, body, size=14, fill=INK, weight=400, anchor="start", mono=False):
        family = "ui-monospace,Consolas,monospace" if mono else "system-ui,Segoe UI,sans-serif"
        self.parts.append(f'<text x="{x:g}" y="{y:g}" font-family="{family}" font-size="{size}" fill="{fill}" '
                          f'font-weight="{weight}" text-anchor="{anchor}">{body}</text>')

    def path(self, d, stroke=MUTED, width=1.5, extra=""):
        self.parts.append(f'<path d="{d}" fill="none" stroke="{stroke}" stroke-width="{width}" {extra}/>')

    def rect(self, x, y, w, h, fill="#ffffff", stroke="none", rx=6, extra=""):
        self.parts.append(f'<rect x="{x:g}" y="{y:g}" width="{w:g}" height="{h:g}" rx="{rx}" fill="{fill}" '
                          f'stroke="{stroke}" {extra}/>')

    def dot(self, x, y, r=4, fill=BLUE):
        self.parts.append(f'<circle cx="{x:g}" cy="{y:g}" r="{r}" fill="{fill}" stroke="#ffffff" stroke-width="1"/>')

    def levels(self, levels, x0, width, top, height, stroke=BLUE):
        """Draw a list of 0/1 samples as a digital waveform."""
        d, last = "", None
        for i, level in enumerate(levels):
            if level != last:
                x, y = x0 + i / len(levels) * width, top + (0 if level else height)
                d += f"M{x:.1f} {y:g}" if last is None else f"H{x:.1f}V{y:g}"
                last = level
        self.path(d + f"H{x0 + width:.1f}", stroke, 2.25)

    def save(self, name):
        w, h = self.size
        body = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" role="img" aria-label="{self.label}">'
                '<defs><marker id="a" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" '
                f'orient="auto-start-reverse"><path d="M0 0L8 4L0 8Z" fill="{MUTED}"/></marker></defs>'
                f'<rect x=".5" y=".5" width="{w - 1}" height="{h - 1}" rx="8" fill="#ffffff" stroke="{LINE}"/>'
                + "".join(self.parts) + "</svg>\n")
        (ROOT / "docs" / name).write_text(body, encoding="utf-8", newline="\n")
        print("docs/" + name)


def architecture():
    f = Figure(980, 480, "Block diagram: a host loads the program over SPI, the micro-FSM runs it and controls four "
                         "wire cells on 19 pins, and three learning units watch the cells")

    def box(x, y, w, h, title, note="", fill="#ffffff", stroke=GRAY, extra=""):
        f.rect(x, y, w, h, fill, stroke, extra=extra)
        f.text(x + w / 2, y + h / 2 + (-3 if note else 5), title, 15, weight=600, anchor="middle")
        if note:
            f.text(x + w / 2, y + h / 2 + 17, note, 13, MUTED, anchor="middle")

    def arrow(d, both=False):
        f.path(d, extra='marker-end="url(#a)"' + (' marker-start="url(#a)"' if both else ""))

    f.rect(180, 20, 650, 440, PALE, LINE, 10)
    f.text(196, 44, "Camaleón", 14, MUTED, 600)
    box(20, 150, 126, 70, "Host", "any SPI controller", extra='stroke-dasharray="5 4"')
    box(200, 150, 96, 70, "SPI port")
    box(340, 52, 180, 62, "Program memory", "512 × 32-bit SRAM")
    box(340, 154, 180, 62, "Micro-FSM", "runs the program")
    box(200, 258, 96, 60, "FIFOs", "4 queues")
    box(424, 258, 96, 60, "CRC", "1 to 32 bits")
    f.rect(612, 44, 202, 232, PALE_BLUE, BLUE)
    for i in range(4):
        box(624, 56 + i * 54, 178, 46, f"Wire cell {i}", f"{32 if i < 2 else 16} bits", stroke=BLUE)
    box(866, 44, 94, 232, "19 pins", "P0 to P18", extra='stroke-dasharray="5 4"')
    arrow("M146 185H198", True)
    arrow("M248 150V83H338")
    arrow("M296 185H338")
    arrow("M248 220V256", True)
    arrow("M430 114V152")
    arrow("M296 288H384V218", True)
    arrow("M472 256V218", True)
    arrow("M520 172H610")
    arrow("M612 200H522")
    f.text(566, 163, "settings, start", 12.5, MUTED, anchor="middle")
    f.text(566, 219, "done, data", 12.5, MUTED, anchor="middle")
    arrow("M814 160H864", True)
    f.rect(200, 344, 614, 100, PALE_ORANGE, ORANGE)
    for x, title, note in ((212, "LEARN", "measures an unknown line"), (412, "Reply unit", "works out the answers"),
                           (612, "REFLEX", "answers at a fixed time")):
        box(x, 368, 190, 62, title, note, stroke=ORANGE)
    f.text(212, 361, "Learning and timed replies", 12.5, MUTED)
    arrow("M713 278V342", True)
    f.text(703, 306, "frames in,", 12.5, MUTED, anchor="end")
    f.text(703, 323, "settings and replies out", 12.5, MUTED, anchor="end")
    f.save("architecture.svg")


BITS = [1, 0, 1, 1, 0, 0, 1, 0]


def transmit(lut, period, split0, split1, idle=1):
    """Levels that wire cell 0 puts on P0 while it sends BITS, one sample per clock."""
    chip, word = ProtocolChip(), sum(b << i for i, b in enumerate(BITS))
    chip.reset(0x7FFFF)
    chip.fsm.load_program([
        *cell(0, mode=WC_TX, data_pin=0, lut4=lut, period=period, t_split0=split0, t_split1=split1, frame_len=8,
              idle_out=idle),
        (OP_LDI, "R0", word), (OP_WC_LOAD, 0, "R0"), (OP_START_WC, 1), (OP_HALT,)])
    line = []
    while len(line) < 8 * period:
        out, oe = chip.step(0x7FFFF)
        if oe & 1 or line:
            line.append(out & 1 if oe & 1 else 1)
    return line


def wire_cell():
    f = Figure(980, 480, "The bits 1 0 1 1 0 0 1 0 sent by the same wire cell in five line codes")
    x0, width = 372, 580
    f.text(24, 38, "Line code", 14, MUTED)
    f.text(176, 38, "Table", 14, MUTED)
    f.text(250, 38, "Split 0 / 1", 14, MUTED)
    for i, b in enumerate(BITS):
        f.text(x0 + (i + .5) * width / 8, 38, str(b), 17, weight=600, anchor="middle", mono=True)
    for i in range(9):
        f.path(f"M{x0 + i * width / 8:g} 52V456", LINE, 1)
    rows = (("NRZ", "UART, SPI, I²C", LUT_NRZ, 100, 50, 50), ("Manchester", "Ethernet, 1553", LUT_MANCHESTER_8023, 100, 50, 50),
            ("NRZI", "USB", LUT_NRZI, 100, 50, 50), ("Pulse width", "WS2812 LEDs", LUT_PWM_HIGH_FIRST, 62, 20, 40),
            ("Low pulse", "1-Wire", LUT_PWM_LOW_FIRST, 3500, 3000, 300))
    for i, (name, use, lut, period, split0, split1) in enumerate(rows):
        top = 72 + i * 80
        f.text(24, top + 14, name, 15, weight=600)
        f.text(24, top + 34, use, 13, MUTED)
        f.text(176, top + 22, f"{lut:04X}", 14.5, mono=True)
        f.text(250, top + 22, f"{split0 / period:.0%} / {split1 / period:.0%}", 14)
        f.levels(transmit(lut, period, split0, split1), x0, width, top, 36)
    f.save("wire-cell.svg")


def learning():
    f = Figure(980, 400, "Left: three heard answers give a fourth. Right: requests that can be answered after each "
                         "example, 256 after nine for Camaleón and nine for a table")
    f.text(28, 40, "Three heard answers give a fourth", 16, weight=600)
    known = {0x00: 0x4E, 0x01: 0x49, 0x02: 0x40}
    unit = AffineUnit()
    unit.mode = AFF_TRAIN
    for unit.x, unit.y in known.items():
        unit._complete()
    third = unit.span[256 | 0x03]
    assert third == known[1] ^ known[2] ^ known[0]
    f.text(28, 78, "Request", 13.5, MUTED)
    f.text(150, 78, "Answer", 13.5, MUTED)
    for i, (x, y) in enumerate([*known.items(), (0x03, third)]):
        top, new = 90 + i * 46, i == 3
        f.rect(28, top, 370, 40, PALE_ORANGE if new else PALE, ORANGE if new else LINE)
        f.text(44, top + 26, f"{x:08b}", 15, mono=True)
        f.text(150, top + 26, f"{y:02X}", 16, weight=600, mono=True)
        f.text(196, top + 26, "worked out, never heard" if new else "heard", 14, INK if new else MUTED)
    f.text(28, 306, f"{known[1]:02X} ⊕ {known[2]:02X} ⊕ {known[0]:02X} = {third:02X}", 17, weight=600, mono=True)
    f.text(28, 334, "because 00000011 = 00000001 ⊕ 00000010 ⊕ 00000000", 13, MUTED)
    f.text(28, 362, "⊕ is XOR: bits that differ give 1.", 13, MUTED)

    # Requests the unit can answer after k examples, counted in the chip model.
    unit, covered = AffineUnit(), [0]
    unit.mode = AFF_TRAIN
    for unit.x in (0, 1, 2, 4, 8, 16, 32, 64, 128):
        unit.y = 0x65 ^ ((unit.x << 1) & 255) ^ (unit.x >> 7)
        unit._complete()
        covered.append(sum(k >> 8 for k in unit.span))
    x0, y0, w, h = 500, 330, 400, 262
    f.text(456, 40, "Requests it can answer, out of 256", 16, weight=600)

    def at(k, n):
        return x0 + k / 9 * w, y0 - n / 256 * h
    for n in (0, 64, 128, 192, 256):
        f.path(f"M{x0} {at(0, n)[1]:g}H{x0 + w}", LINE, 1)
        f.text(x0 - 10, at(0, n)[1] + 5, n, 13, MUTED, anchor="end")
    for k in range(10):
        f.text(at(k, 0)[0], y0 + 22, k, 13, MUTED, anchor="middle")
    f.text(x0 + w / 2, y0 + 46, "Independent examples heard", 13.5, MUTED, anchor="middle")
    for series, color in ((range(10), GRAY), (covered, ORANGE)):
        f.path("M" + "L".join(f"{at(k, n)[0]:.1f} {at(k, n)[1]:.1f}" for k, n in enumerate(series)), color, 2.25)
        for k, n in enumerate(series):
            f.dot(*at(k, n), fill=color)
    f.text(at(8, 0)[0] - 12, at(0, 170)[1], "Camaleón", 14.5, weight=600, anchor="end")
    f.text(at(9, 0)[0] + 10, at(0, 256)[1] + 5, covered[9], 14.5, weight=600)
    f.text(at(8, 0)[0], at(0, 24)[1], "Lookup table", 14.5, MUTED, 600, "middle")
    f.text(at(9, 0)[0] + 10, at(0, 9)[1] + 5, 9, 14.5, MUTED, 600)
    f.save("learning.svg")


def discovery():
    """The probe of model/auto_reply.py: cell j samples slots 4i + j."""
    f = Figure(980, 400, "One byte in three line codes, sampled in 44 slots by four wire cells that take turns")
    x0, step = 130, 18.9
    codes = (("Manchester", 1, ("10", "01")), ("NRZ", 0, ("0", "1")), ("Pulse width", 0, ("0111", "0001")))
    colors = (BLUE, ORANGE, "#00b894", "#f2a600")
    f.text(24, 40, "Wire cell", 14, MUTED)
    f.text(24, 66, "Slot", 14, MUTED)
    for slot in range(44):
        x = x0 + (slot + .5) * step
        f.rect(x - 8, 26, 16, 19, colors[slot % 4], rx=3, extra='fill-opacity=".28"')
        f.text(x, 40, slot % 4, 13, anchor="middle", mono=True)
        if slot % 4 == 0 or slot == 18:
            f.text(x, 66, slot, 12.5, INK if slot in (18, 20) else MUTED, 700 if slot in (18, 20) else 400, "middle")
    for slot in (18, 20):
        f.rect(x0 + slot * step, 74, step, 254, "#ececec", rx=2)
    for row, (name, start, symbols) in enumerate(codes):
        bits = [start, *(0x23 >> i & 1 for i in range(8)), 1]
        wave = [int(c) for b in bits for c in symbols[b]]
        wave += [1] * (44 - len(wave))
        top = 96 + row * 80
        f.text(24, top + 24, name, 15, weight=600)
        f.levels(wave, x0, 44 * step, top, 38, MUTED)
        for slot, level in enumerate(wave):
            f.dot(x0 + (slot + .5) * step, top + (0 if level else 38), 4.2, colors[slot % 4])
    f.text(24, 356, "Slot 20 low: pulse width. Slot 18 low: Manchester. Both high: NRZ.", 15, weight=600)
    f.text(24, 380, "The program then checks every slot that the format fixes, on two separate frames.", 13.5, MUTED)
    f.save("discovery.svg")


if __name__ == "__main__":
    architecture()
    wire_cell()
    learning()
    discovery()
