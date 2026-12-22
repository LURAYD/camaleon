"""Run every protocol example against an independent simulated part (tests/devices.py).

cases() is shared with the RTL tests in test/test.py. There the slowest protocols run with
shorter bit times (fast=True). Here all of them run at the real speed.
"""
from concurrent.futures import ProcessPoolExecutor
from os import cpu_count
from pathlib import Path
import sys
from typing import Any, Callable, List, NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import devices as dev
from examples import can, hdlc, i2s, jtag, lin, mdio, mil1553, ps2, qspi, sent, swd, usb
from model.chip import ProtocolChip
from model.isa import assemble_to_words


class Case(NamedTuple):
    program: List[Any]
    device: dev.Device
    send: List[int]                       # words the host pushes to FIFO0
    fifo1: List[int]                      # what the host must read back
    fifo2: List[int]
    check: Callable[[dev.Device], bool]   # what the part must have seen


def cases(fast=False):
    """Fresh cases by name."""
    out = {}

    # GET_DESCRIPTOR(device) with its published packets, then a transfer full of stuff bits,
    # then an address nobody has.
    out["usb"] = Case(
        usb.program(), dev.UsbDevice(5),
        [5, 0x01000680, 0x00400000, 5, 0xFFFFFFFF, 0x7FFFFFFF, 6, 0x01000680, 0x00400000],
        [0xD280, 0xD280, 0], [],
        lambda d: d.setups == [bytes.fromhex("8006000100004000"), bytes.fromhex("ffffffffffffff7f")]
        and d.packets[1] == bytes.fromhex("c38006000100004000dd94"))

    frames = [(0x123, 0x01020304, 0x05060708), (0x000, 0, 0), (0x7FF, 0xFFFFFFFF, 0xFFFFFFFF),
              (0x555, 0xF83E0F83, 0xE0F83E0F)]
    out["can"] = Case(
        can.program(50 if fast else 100), dev.CanNode(50 if fast else 100),
        [w for i, a, b in frames for w in (can.header(i), a, b)], [], [0] * 4,
        lambda d: d.frames == [(i, [0, 0, 0], (a << 32 | b).to_bytes(8, "big")) for i, a, b in frames])
    out["can_alone"] = Case(
        can.program(50), dev.CanNode(50, acknowledge=False), [can.header(0x123), 1, 2], [], [1],
        lambda d: len(d.frames) == 1)

    # Reset, read IDCODE, load BYPASS and send a pattern through it, write and read a register.
    def ir(value):
        return [4, 0b0011, 0, 6, 0b011000, value]

    def dr(value):
        return [3, 0b001, 0, 32, 1 << 31, value, 2, 0b01, 0]
    out["jtag"] = Case(
        jtag.program(), dev.JtagTap(),
        [6, 0b011111, 0, *dr(0), *ir(0xF), *dr(0x9ABCDEF0), *ir(0x8), *dr(0xCAFE1234), *dr(0)],
        [None, None, dev.JtagTap.IDCODE, None, None, None, None, 0x9ABCDEF0 << 1 & 0xFFFFFFFF, None,
         None, None, None, 0, None, None, 0xCAFE1234, None], [],
        lambda d: d.user == 0 and d.ir == 0x8 and d.state == "idle")

    # Identify, clear errors, touch the AP too early (FAULT), power up, read back, bad request.
    out["swd"] = Case(
        swd.program(), dev.SwdTarget(), [0xA5, 0x81, 0x1C, 0x87, 0xA3, 0x23000012, 0xA9, 0x50000001, 0x8D, 0xE5, 0xA5],
        [dev.SwdTarget.DPIDR, 0xF0000001, dev.SwdTarget.DPIDR], [1, 1, 4, 4, 1, 1, 7, 1],
        lambda d: d.aborts == [0x1C])
    out["swd_parity"] = Case(swd.program(), dev.SwdTarget(bad_parity=True), [0xA5],
                             [dev.SwdTarget.DPIDR], [9], lambda d: True)

    out["mdio"] = Case(
        mdio.program(), dev.EthernetPhy(),
        [mdio.read(1, 2), mdio.read(1, 3), mdio.write(1, 0, 0x8E5A), mdio.read(1, 0), mdio.read(4, 2)],
        [0x20007, 0x2C0F1, 0x28E5A, 0x3FFFF], [], lambda d: d.writes == [(0, 0x8E5A)])

    # Scan codes, one with wrong parity and one with a wrong stop bit. Then two commands to set
    # the LEDs, and a command with no keyboard connected.
    half, inhibit = (40, 200) if fast else (2000, 5000)
    out["ps2"] = Case(
        ps2.program(inhibit), dev.Ps2Keyboard(half, [0x1C, 0xF0, 0x5A, 0x5B, 0x29], inhibit, [0x5A], [0x5B]),
        [], [0x1C, 0xF0, 0x15A, 0x15B, 0x29], [], lambda d: not d.commands)
    out["ps2_send"] = Case(
        ps2.program(inhibit), dev.Ps2Keyboard(half, [], inhibit), [0xED, 0x02], [0xFA, 0xFA], [0, 0],
        lambda d: d.commands == [0xED, 0x02])
    out["ps2_absent"] = Case(ps2.program(200, 5000), dev.Device(), [0xED], [], [1], lambda d: True)

    texts = [b"\x03\x3f", b"\x7e\xff\xff\x7d", b"\x01\x00\xf8\x1f\xff"]
    out["hdlc"] = Case(
        hdlc.program(), dev.HdlcReceiver(), [w for t in texts for w in (len(t), *t)], [], [1] * 3,
        lambda d: d.frames == texts)

    music, voice = [0x12345678, 0x8000FFFF, 0x7FFF0001, 0xA5A55A5A], [0xCAFE0001, 0x80017FFE, 0x0F0FF0F0]
    out["i2s"] = Case(
        i2s.program(), dev.I2sCodec(voice), music, [None, *voice, 0, 0, 0, 0], [],
        lambda d: [w for w in d.played if w] == music and set(d.widths) == {16})

    memory = bytes((i * 73 + 41) & 0xFF for i in range(256))
    lanes = [[dev.number([b >> k & 1 for a in memory[at:at + 8] for b in (a >> 4, a & 15)], False)
              for k in range(4)] for at in (0x10, 0x9B)]
    out["qspi"] = Case(qspi.program(), dev.QuadFlash(memory), [0x000010, 0xA5009B], lanes[0] + lanes[1], [],
                       lambda d: d.reads == [0x10, 0xA5009B])

    # Two good answers, a wrong checksum and an identifier nobody answers.
    bit = 40 if fast else 2604
    answers = {0x10: b"\x21\x43", 0x3B: bytes(range(0xF8, 0x100)), 0x05: b"\x00"}
    out["lin"] = Case(
        lin.program(bit), dev.LinResponder(answers, bit, bad_sum=[0x05]), [0x210, 0x83B, 0x105, 0x101],
        [0x21, 0x43, None, *range(0xF8, 0x100), None, 0, None], [0xFF, 0xFF, None, 0],
        lambda d: d.headers == [0x50, 0xFB, 0x85, 0xC1])

    tick = 20 if fast else 150
    out["sent"] = Case(
        sent.program(tick), dev.SentReceiver(tick), [0x3123456, 0x0FFF000, 0xF80A5C7], [], [1] * 3,
        lambda d: d.frames == [(3, (1, 2, 3, 4, 5, 6)), (0, (15, 15, 15, 0, 0, 0)), (15, (8, 0, 10, 5, 12, 7))]
        and max(d.errors) < 0.01)

    words = [0x0000, 0xFFFF, 0xA53C]
    out["mil1553"] = Case(
        mil1553.program(), dev.Terminal1553(9),
        [mil1553.command(9, 4, 3), *words, mil1553.command(9, 1, 1), 0x8001, mil1553.command(10, 1, 1), 5],
        [9 << 11, 9 << 11, 0], [0, 0, 1],
        lambda d: d.messages == [(mil1553.command(9, 4, 3), words), (mil1553.command(9, 1, 1), [0x8001])])
    for fault, flags in ("parity", 1), ("sync", 0b110):
        out["mil1553_" + fault] = Case(
            mil1553.program(), dev.Terminal1553(9, corrupt=fault), [mil1553.command(9, 1, 1), 7], [9 << 11],
            [flags], lambda d: True)
    return out


def same(got, want):
    """None in `want` accepts any word."""
    return len(got) >= len(want) and all(w is None or g == w for g, w in zip(got, want))


def run_model(case, limit=1_500_000, words=None, send_at=0):
    """Run on the Python model until the host has all its answers. Return them and the clocks used."""
    chip, device = ProtocolChip(), case.device
    chip.reset(device.pull)
    chip.fsm.load_words(words or assemble_to_words(case.program))
    send, bus, tail, fifo1, fifo2 = list(case.send), device.pull, 2000, [], []
    for clock in range(limit):
        out, oe = chip.step(bus)
        dev_out, dev_oe = device.step(bus)
        clash = oe & dev_oe & (out ^ dev_out) & 0x1FFF
        assert not clash, f"clock {clock}: both sides drive pins {clash:#x}"
        bus = out & oe | dev_out & dev_oe & ~oe | device.pull & ~(oe | dev_oe)
        while send and clock >= send_at and len(chip.host_tx_fifo) < 8:
            chip.host_tx_fifo.append(send.pop(0))
        while chip.host_rx_fifo:
            fifo1.append(chip.host_rx_fifo.pop(0))
        while chip.host_status_fifo:
            fifo2.append(chip.host_status_fifo.pop(0))
        if len(fifo1) >= len(case.fifo1) and len(fifo2) >= len(case.fifo2) and not send:
            tail -= 1
            if not tail:
                break
    return fifo1, fifo2, clock


def verify(case, fifo1, fifo2):
    assert same(fifo1, case.fifo1), f"FIFO1 {[hex(w) for w in fifo1]}"
    assert same(fifo2, case.fifo2), f"FIFO2 {fifo2}"
    assert case.check(case.device), "the part saw something else"


def check_protocol(name):
    case = cases()[name]
    fifo1, fifo2, clocks = run_model(case)
    verify(case, fifo1, fifo2)
    return f"PASS {name:15s} {len(assemble_to_words(case.program)):3d} words {clocks:8d} clocks"


def check_ps2_collision(clock):
    """The host sends a command while the keyboard sends a byte. Neither may be lost."""
    keyboard = dev.Ps2Keyboard(40, [0x1C], 200)
    case = Case(ps2.program(200), keyboard, [0xED], [None, None], [0], lambda d: d.commands == [0xED])
    fifo1, fifo2, _ = run_model(case, 20000, send_at=clock)
    verify(case, fifo1, fifo2)
    assert sorted(fifo1) == [0x1C, 0xFA], (clock, fifo1)


def test_protocols(names=()):
    with ProcessPoolExecutor(min(8, cpu_count())) as pool:
        for line in pool.map(check_protocol, names or cases()):
            print(line, flush=True)
        if not names:
            # The last clock of the byte falls at clock 1180. Try every clock around it.
            clocks = [*range(100, 1160, 60), *range(1160, 1220), *range(1220, 1300, 10), 1500]
            list(pool.map(check_ps2_collision, clocks))
            print(f"PASS PS/2 command during a byte, {len(clocks)} start times")


if __name__ == "__main__":
    test_protocols(sys.argv[1:])
