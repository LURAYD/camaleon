"""Bit stuffing on the wire cells (CSR "stuff"), checked against an independent reference.

1. USB style: NRZI, insert 0 after six 1s, 24 bits chained through tx_shadow across frames.
2. CAN style: NRZ, insert the complement after five equal bits, including a stuff bit
   triggered by the last data bit of the frame.
3. A receiver expecting stuff bits flags a missing one.
"""

import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from model.chip import EV_WC0_DONE, EV_WC1_DONE, ProtocolChip
from model.isa import (
    OP_CFG_WC, OP_HALT, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import (
    CLK_EXT_RISING, LUT_NRZ, LUT_NRZI, PIN_NONE, RX_ENC_NRZ, RX_ENC_NRZI, RX_START_FALLING, WC_RX, WC_TX,
)

PERIOD = 16
PIN = 14  # dedicated output with internal readback


def stuff_ref(bits, n, ones_only):
    """Reference bit stuffer: returns the bit sequence on the wire (before line coding)."""
    out, run, prev = [], 0, None
    for b in bits:
        out.append(b)
        if ones_only:
            run = run + 1 if b else 0
        else:
            run = run + 1 if b == prev else 1
        prev = b
        if run == n:
            s = 0 if ones_only else 1 - b
            out.append(s)
            prev, run = s, (0 if ones_only else 1)
    return out


def nrzi_ref(bits, idle=1):
    line, lvl = [], idle
    for b in bits:
        if b == 0:
            lvl ^= 1
        line.append(lvl)
    return line


def lsb_bits(words, width):
    return [(w >> i) & 1 for w in words for i in range(width)]


def stuff_program(width, frames, lut, rx_enc, tx_stuff, rx_stuff, rx_len):
    """WC0 transmits `frames` FIFO0 words on P14 (chained via tx_shadow); WC1 reads them back."""
    return [
        (OP_CFG_WC, 0, "data_pin", PIN),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "period", PERIOD),
        (OP_CFG_WC, 0, "t_split0", PERIOD // 2),
        (OP_CFG_WC, 0, "t_split1", PERIOD // 2),
        (OP_CFG_WC, 0, "lut4", lut),
        (OP_CFG_WC, 0, "frame_len", width),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 0, "stuff", tx_stuff),
        (OP_CFG_WC, 1, "data_pin", PIN_NONE),
        (OP_CFG_WC, 1, "rx_pin", PIN),
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "rx_enc", rx_enc),
        (OP_CFG_WC, 1, "period", PERIOD),
        (OP_CFG_WC, 1, "sample_offset", PERIOD // 2),
        (OP_CFG_WC, 1, "idle_out", 1),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", rx_len),
        (OP_CFG_WC, 1, "stuff", rx_stuff),
        (OP_SLEEP, 10),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
    ] + [(OP_WC_LOAD, 0, "FIFO0")] * (frames - 1) + [
        (OP_WAIT_EV, EV_WC1_DONE, 5000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "errors"),
        "fail:",
        (OP_HALT,),
    ]


# (name, words, width, frames, lut, rx_enc, tx_stuff, rx_stuff, rx_len, stuffed wire bits or None)
def cases():
    usb = [0x80, 0xFF, 0x3F]  # LSB first: 0000000 1 | 11111111 | 111111 00 -> 15 ones in a row
    can = 0x83E0              # LSB first: 00000 11111 00000 1, three runs of five equal bits
    can_tail = 0xF800         # eleven zeros then five ones: stuff bit after the last data bit
    return [
        ("usb_nrzi", usb, 8, 3, LUT_NRZI, RX_ENC_NRZI, 0b1110, 0b1110, 24,
         nrzi_ref(stuff_ref(lsb_bits(usb, 8), 6, True))),
        ("can", [can], 16, 1, LUT_NRZ, RX_ENC_NRZ, 0b0101, 0b0101, 16,
         stuff_ref(lsb_bits([can], 16), 5, False)),
        ("can_tail", [can_tail], 16, 1, LUT_NRZ, RX_ENC_NRZ, 0b0101, 0b0101, 16,
         stuff_ref(lsb_bits([can_tail], 16), 5, False)),
        ("missing_stuff", [0x80, 0xFF], 8, 2, LUT_NRZI, RX_ENC_NRZI, 0, 0b1110, 15, None),
    ]


def expected_rx(words, width, rx_len):
    v = 0
    for i, w in enumerate(words):
        v |= w << (i * width)
    return v & ((1 << rx_len) - 1)


def run(words, width, frames, lut, rx_enc, tx_stuff, rx_stuff, rx_len):
    chip = ProtocolChip()
    chip.reset(pull_levels=0x7FFFF)
    chip.host_tx_fifo.extend(words)
    chip.fsm.load_program(stuff_program(width, frames, lut, rx_enc, tx_stuff, rx_stuff, rx_len))
    line = []
    for _ in range(6000):
        out, _oe = chip.step(0x7FFFF)
        line.append((out >> PIN) & 1)
        if chip.fsm.halted:
            break
    assert chip.fsm.halted, "program did not halt"
    t0 = next(i for i in range(1, len(line)) if line[i - 1] == 1 and line[i] == 0)
    return chip, line, t0


def slots(line, t0, n):
    return [line[t0 + k * PERIOD + PERIOD // 2] for k in range(n)]


def check_case(case, line, t0, rx_fifo, status_fifo):
    name, words, width, _frames, _lut, _enc, _ts, _rs, rx_len, wire = case
    if wire is None:  # receiver expects a stuff bit that the transmitter never sent
        assert status_fifo and status_fifo[0] > 0, f"{name}: missing stuff bit not detected"
        return
    got = [line[t0 + k * PERIOD + PERIOD // 2] for k in range(len(wire))]
    assert got == wire, f"{name}: line differs from reference stuffer"
    assert all(v == 1 for v in line[t0 + len(wire) * PERIOD + 1:]), f"{name}: line not idle after frame"
    exp = expected_rx(words, width, rx_len)
    assert rx_fifo == [exp], f"{name}: RX {list(map(hex, rx_fifo))} != {hex(exp)}"
    assert status_fifo == [0], f"{name}: stuff errors {status_fifo}"


def external_rx_program():
    """Sample and advance together on rising P9. Read both result paths via SPI."""
    return [
        (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_CFG_WC, 0, "rx_pin", 8),
        (OP_CFG_WC, 0, "clk_pin", 9),
        (OP_CFG_WC, 0, "clk_src", CLK_EXT_RISING),
        (OP_CFG_WC, 0, "cpha", 1),
        (OP_CFG_WC, 0, "frame_len", 5),
        (OP_CFG_WC, 0, "stuff", 5),
        (OP_START_WC, 1),
        (OP_WAIT_EV, EV_WC0_DONE, 500, "@timeout"),
        (OP_WC_READ, 0, "FIFO1", "raw"),
        (OP_WC_READ, 0, "FIFO2", "payload"),
        "timeout:",
        (OP_HALT,),
    ]


def external_rx_pins(bits):
    for bit in bits:
        for level in (0, 1):
            yield (bit << 8) | (level << 9)


FINAL_SLOTS = [
    ([0, 0, 0, 0, 0, 1], 0),     # trailing stuffed one must be discarded
    ([0, 0, 0, 0, 1], 0x10),     # ordinary last data one must be retained
]


def test_final_slot():
    for bits, expected in FINAL_SLOTS:
        chip = ProtocolChip()
        chip.reset()
        chip.fsm.load_program(external_rx_program())
        for _ in range(64):
            chip.step(0)
        for pins in external_rx_pins(bits):
            for _ in range(6):
                chip.step(pins)
        for _ in range(32):
            chip.step(0)
        assert chip.fsm.halted
        assert chip.host_rx_fifo == [expected] and chip.host_status_fifo == [expected]


def test_reference_stuffer():
    c = {k[0]: k for k in cases()}
    assert len(c["usb_nrzi"][9]) == 24 + 2           # two stuffed zeros in the run of 15 ones
    assert len(c["can"][9]) == 16 + 3                # one stuff bit per run of five
    assert stuff_ref(lsb_bits([0xF800], 16), 5, False)[-1] == 0  # trailing stuff bit


def test_bit_stuffing_model():
    for case in cases():
        _n, words, width, frames, lut, enc, ts, rs, rx_len, _w = case
        chip, line, t0 = run(words, width, frames, lut, enc, ts, rs, rx_len)
        check_case(case, line, t0, chip.host_rx_fifo, chip.host_status_fifo)


if __name__ == "__main__":
    test_final_slot()
    test_reference_stuffer()
    test_bit_stuffing_model()
    print("PASS bit stuffing: USB NRZI across frames, CAN equal-bit with trailing stuff, missing-stuff detection")
