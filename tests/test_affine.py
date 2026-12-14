"""Exercise the assembled demo on the functional model and check SPI diagnostics."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model.affine import reply_program
from model.chip import ProtocolChip
from model.host_spi import CMD_AFFINE_READ
from model.isa import AFF_TRAIN, AFF_CHECK, AFF_RESPOND, assemble_to_words
from test_scenarios import _spi_xfer_bytes


def line_level(byte, tick, encoding, malformed=False):
    if byte is None or tick < 0 or tick >= 80:
        return 1
    word = (byte << 1) | (0 if malformed else 0x200) | int(encoding == "manchester")
    bit = (word >> (tick // 8)) & 1
    if encoding == "manchester":
        return bit ^ int(tick % 8 < 4)
    if encoding == "pwm":
        return int(tick % 8 >= (6 if bit else 2))
    return bit


def transfer(chip, x, y=None, offset=96, framing_error=False, encoding="nrz"):
    drive = []
    for tick in range(232):
        p8 = line_level(x, tick, encoding, framing_error)
        p9 = line_level(y, tick - offset, encoding)
        data, oe = chip.step(0x7FCFF | (p8 << 8) | (p9 << 9))
        if oe & 1:
            drive.append((tick, data & 1))
    return drive


def boot(stages):
    chip = ProtocolChip()
    chip.reset()
    words = assemble_to_words(reply_program(stages))
    assert len(words) <= 512
    chip.fsm.load_words(words)
    for _ in range(80):
        chip.step(0x7FFFF)
    assert not chip.fsm.halted
    return chip


def test_demo():
    chip = boot([(AFF_TRAIN, 3, 96), (AFF_CHECK, 1, 96), (AFF_RESPOND, 2, 11)])
    for x, y in [(0, 0x4E), (1, 0x49), (2, 0x40), (3, 0x47)]:
        assert not transfer(chip, x, y)
    waveform = transfer(chip, 3)
    assert len(waveform) == 80, waveform
    reply = 0x200 | (0x47 << 1)
    assert waveform == [(waveform[0][0] + k, (reply >> (k // 8)) & 1) for k in range(80)]
    assert not transfer(chip, 4)
    assert chip.fsm.halted
    assert _spi_xfer_bytes(chip, [CMD_AFFINE_READ, 0, 0, 0, 0])[1:] == [0x3C, 0x47, 3, 1]


def test_recoding():
    stages = [(AFF_TRAIN, 3, 96)]
    for fmt in ("manchester", "pwm", "nrz"):
        stages += [(AFF_CHECK, 1, 96, fmt), (AFF_RESPOND, 1, 11, fmt)]
    chip = boot(stages)
    for x, y in [(0, 0x4E), (1, 0x49), (2, 0x40)]:
        assert not transfer(chip, x, y)
    for fmt in ("manchester", "pwm", "nrz"):
        assert not transfer(chip, 2, 0x40, encoding=fmt)
        drive = transfer(chip, 3, encoding=fmt)
        assert len(drive) == 80, (fmt, drive, chip.affine.reason)
        assert drive == [(drive[0][0] + k, line_level(0x47, k, fmt)) for k in range(80)]
    assert chip.fsm.halted
    assert chip.affine.pairs == 3
    for fmt, period in [("unknown", 8), ("manchester", 4), ("pwm", 10)]:
        try:
            reply_program([(AFF_TRAIN, 1, 96, fmt)], period)
        except ValueError:
            continue
        raise AssertionError((fmt, period))


def test_negative():
    for x, y, offset, bad, reason in [
        (7, None, 96, False, 3), (None, 9, 96, False, 2),
        (3, 9, 0, False, 4), (4, None, 0, True, 1),
    ]:
        chip = boot([(AFF_TRAIN, 1, 95)])
        assert not transfer(chip, x, y, offset, bad)
        assert chip.affine.pairs == 0 and chip.affine.reason == reason
    for mode in [AFF_CHECK, AFF_TRAIN]:
        chip = boot([(AFF_TRAIN, 1, 96), (mode, 1, 96), (AFF_RESPOND, 1, 11)])
        assert not transfer(chip, 0, 0x51)
        assert not transfer(chip, 0, 0x50)
        assert not transfer(chip, 0)
        assert chip.affine.reason == 11
        assert chip.affine.conflict == (mode == AFF_TRAIN)
        assert chip.affine.poisoned == (mode == AFF_CHECK)
        chip.soft_reset_subsystems()
        assert chip.affine.status == 0


if __name__ == "__main__":
    test_demo()
    test_negative()
    test_recoding()
    print("PASS affine firmware, coverage, conflicts, pairing and status")
