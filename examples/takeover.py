"""Learn a watchdog answerer from the wire, then replace it with no host.

A power-management chip asks a question and its microcontroller must send the
right answer in time, or the board is reset. Camaleon listens to both wires. When the
microcontroller is removed, it answers instead, including questions it never heard.

    python examples/takeover.py          # run the story on the cycle-accurate model
    python examples/takeover.py --alone  # same board without Camaleon

The answers are the published Q&A watchdog table of the TI TPS6593-Q1 (SLVSE83B,
table 8-9), TPS65313-Q1 (SLDS222C, table 11-10) and TCAN1575-Q1 (SLLSFP9B, table 8-12).
Simplifications: in those parts the microcontroller controls the bus, reads the question
and writes the answer over SPI or I2C. Here the safety chip sends each question by itself,
as one 8N1 frame {00, answer count, question}. The question order and the fail limit are ours.
For bench use only. Do not use it to defeat a watchdog in a safety system.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from model.auto_reply import takeover_program as program

# Row = question 0..15. Columns = answers for count 3, 2, 1, 0.
TI_TABLE = [bytes.fromhex(row) for row in (
    "FF0FF000", "B040BF4F", "E919E616", "A656A959", "75857A8A", "3ACA35C5", "63936C9C", "2CDC23D3",
    "D222DD2D", "9D6D9262", "C434CB3B", "8B7B8474", "58A857A7", "17E718E8", "4EBE41B1", "01F10EFE")]
STORY = 9 * 4 + 2 + 16 * 4  # slots: learn, two silences, every question once
QUESTIONS = (0, 1, 2, 4, 8, 3, 6, 12, 11, 5, 10, 7, 14, 15, 13, 9)


def ti_answer(request):
    return TI_TABLE[request & 15][3 - (request >> 4)]


def frame(byte, bit):
    return [b for b in [0] + [(byte >> i) & 1 for i in range(8)] + [1] for _ in range(bit)]


class Receiver:
    """Plain 8N1 receiver. step() returns the byte, -1 on a framing error, or None."""

    def __init__(self, bit):
        self.bit, self.t, self.bits, self.last = bit, None, [], 1

    def step(self, level):
        if self.t is None:
            if self.last and not level:
                self.t, self.bits = 0, []
        else:
            self.t += 1
        self.last = level
        if self.t is not None and self.t % self.bit == self.bit // 2:
            self.bits.append(level)
            if len(self.bits) == 10:
                self.t = None
                good = not self.bits[0] and self.bits[9]
                return sum(b << i for i, b in enumerate(self.bits[1:9])) if good else -1
        return None


class SafetyChip:
    """Asks the questions. A question needs four right answers, each within its slot."""

    SLOT = 64  # bit times between requests

    def __init__(self, bit, answer=ti_answer, order=QUESTIONS, fail_limit=6):
        self.bit, self.answer, self.order, self.fail_limit = bit, answer, order, fail_limit
        self.rx, self.t, self.index, self.count = Receiver(bit), 0, 0, 3
        self.got, self.fails, self.reset = None, 0, False
        self.log = []  # (request, byte received or None)

    @property
    def request(self):
        return self.count << 4 | self.order[self.index % len(self.order)]

    def step(self, answer_wire):
        if self.t == 0:
            self.wave, self.got = frame(self.request, self.bit), None
        out = self.wave[self.t] if self.t < len(self.wave) else 1
        byte = self.rx.step(answer_wire)
        if byte is not None:
            self.got = byte
        self.t += 1
        if self.t == self.SLOT * self.bit:
            self.t = 0
            self.log.append((self.request, self.got))
            if self.got != self.answer(self.request):
                self.fails += 1          # same question again, from the first answer
                self.count = 3
                self.reset |= self.fails > self.fail_limit
            elif self.count:
                self.count -= 1
            else:
                self.fails, self.count, self.index = max(0, self.fails - 1), 3, self.index + 1
        return 1 if self.reset else out


class Microcontroller:
    """The original part: looks every answer up in the published table."""

    def __init__(self, bit, answer=ti_answer, latency=2):
        self.bit, self.answer, self.latency = bit, answer, latency
        self.rx, self.wave, self.present = Receiver(bit), [], True

    def step(self, request_wire):
        byte = self.rx.step(request_wire)
        if byte is not None and byte >= 0:
            self.wave = [1] * (self.latency * self.bit) + frame(self.answer(byte), self.bit)
        return self.wave.pop(0) if self.wave else 1


class Board:
    """Two wires. P8 hears the requests; P0 and P9 share the answer wire."""

    def __init__(self, bit=50, remove_after=9, **parts):
        self.safety = SafetyChip(bit, **parts)
        self.mcu = Microcontroller(bit, self.safety.answer)
        self.remove_after = remove_after  # questions answered before the part is pulled out
        self.request = self.reply = 1
        self.heard = 0                    # requests sent while the original was present
        self.trace = []                   # (request wire, answer wire, driven by Camaleon)

    def step(self, p0=1, p0_oe=0):
        """Advance one clock with the chip's P0 pad. Return the levels at P8 and P9."""
        if self.mcu.present:
            assert not p0_oe, "Camaleon drove the wire while the original was still there"
            if self.safety.index == self.remove_after and not self.mcu.wave:
                self.mcu.present, self.heard = False, len(self.safety.log)
        level = self.mcu.step(self.request) if self.mcu.present else 1
        self.reply = p0 if p0_oe else level
        self.request = self.safety.step(self.reply)
        self.trace.append((self.request, self.reply, p0_oe))
        return self.request, self.reply

    def verdict(self):
        """Judge every slot after the removal, using the safety chip's own log."""
        before, after = self.safety.log[:self.heard], self.safety.log[self.heard:]
        known = {request for request, _ in before}
        silent = [r for r, got in after if got is None]
        wrong = [(r, got) for r, got in after if got is not None and got != self.safety.answer(r)]
        right = [r for r, got in after if got == self.safety.answer(r)]
        return {"heard": len(known), "missed": len(silent), "wrong": len(wrong), "right": len(right),
                "distinct": len(set(right)), "never_heard": len(set(right) - known),
                "fails": self.safety.fails, "reset": self.safety.reset}


def run(board, slots, with_chip=True, each_slot=None):
    """Run on the Python model for a number of request slots. each_slot(chip) follows progress."""
    from model.chip import ProtocolChip
    chip = ProtocolChip()
    chip.reset()
    chip.fsm.load_program(program())
    out = oe = 0
    for _ in range(slots * SafetyChip.SLOT * board.safety.bit):
        p8, p9 = board.step(out & 1, oe & 1 if with_chip else 0)
        out, oe = chip.step(0x7FCFF | p8 << 8 | p9 << 9)
        if each_slot and board.safety.t == 0:
            each_slot(chip)
        if board.safety.reset:
            break
    return chip


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--alone", action="store_true", help="leave Camaleon out of the board")
    args = ap.parse_args()
    board = Board()
    chip = run(board, STORY, with_chip=not args.alone)
    v = board.verdict()
    print(f"Original present: {board.heard} requests, {v['heard']} of the 64 different ones")
    if args.alone:
        print(f"Original removed: {v['missed']} unanswered, board reset = {v['reset']}")
        return
    units, period, rank = chip.host_rx_fifo
    print(f"Camaleon found:   {period} clocks per bit, {rank} independent examples")
    print(f"Original removed: {v['missed']} unanswered, then {v['right']} right and {v['wrong']} wrong")
    print(f"Never heard:      {v['never_heard']} of the {v['distinct']} different requests it answered")
    print(f"Fail count {v['fails']}, board reset = {v['reset']}")


if __name__ == "__main__":
    main()
