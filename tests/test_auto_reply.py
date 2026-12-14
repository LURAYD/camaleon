"""Drive the same assembled autonomous image with unlabeled traffic."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model.auto_reply import auto_reply_program
from model.chip import ProtocolChip
from model.isa import AFF_RESPOND, assemble_to_words

IMAGE = assemble_to_words(auto_reply_program())
BASIS = [0, 1, 1, 2, 4, 8, 16, 32, 64, 128]  # deliberately dependent third pair


def wave(x, slots, q):
    bits = [int(slots == 2)] + [(x >> i) & 1 for i in range(8)] + [1]
    codes = {1: ("0", "1"), 2: ("10", "01"), 4: ("0111", "0001")}
    return [int(c) for b in bits for c in codes[slots][b] for _ in range(q)]


def f(x):
    return 0x65 ^ ((x << 1) & 255) ^ (x >> 7)


def drive(chip, req=(), ans=(), clocks=100):
    enabled = []
    for t in range(clocks):
        a = req[t] if t < len(req) else 1
        b = ans[t] if t < len(ans) else 1
        data, oe = chip.step(0x7FCFF | (a << 8) | (b << 9))
        if oe & 1:
            enabled.append((t, data & 1))
    return enabled


def boot(words=IMAGE):
    chip = ProtocolChip()
    chip.reset()
    chip.fsm.load_words(words)
    assert not drive(chip)
    return chip


def acquire(slots, q, words=IMAGE):
    chip = boot(words)
    for x in (0x55, 0x23, 0xA5):
        assert not drive(chip, wave(x, slots, q), clocks=56*q+128)
    assert chip.learn.t_min == q, (slots, q, chip.learn.t_min)
    return chip


def pair(chip, x, slots, q, corrupt=False):
    period = slots * q
    reply = [1] * (12 * period) + wave(f(x) ^ int(corrupt), slots, q)
    assert not drive(chip, wave(x, slots, q), reply, 24 * period + 64)


def test_slot_classifier():
    """Compare actual microcode against an enumerated waveform dictionary.

    Inject completed WC words here. The separate pin-level tests include
    calibration, triggering, sampling, autonomous training and reply timing.
    """
    from model.auto_reply import _classify
    from model.chip import EV_WC0_DONE
    from model.isa import OP_CALL, OP_HALT, OP_LDI

    valid = {}
    for units in (1, 2, 4):
        for x in range(256):
            bits = wave(x, units, 1) + [1] * (44 - 10 * units)
            key = sum(bit << i for i, bit in enumerate(bits))
            assert key not in valid
            valid[key] = units

    chip = ProtocolChip()
    chip.reset()
    fsm = chip.fsm
    fsm.load_words(assemble_to_words([
        (OP_CALL, "@probe"), (OP_HALT,), "reject:", (OP_LDI, "R0", 0), (OP_HALT,)
    ] + _classify(256)))
    for key in valid:
        for i in range(-1, 44):
            candidate = key if i < 0 else key ^ (1 << i)
            fsm.reset()
            for _ in range(12):
                fsm.step(chip, 0, 0x7FFFF)
                if fsm.waiting_ev:
                    break
            assert fsm.waiting_ev
            for lane, wc in enumerate(chip.wcs):
                wc.active = wc.armed = False
                wc.rx_raw = sum(((candidate >> (4*j+lane)) & 1) << j for j in range(11))
            for _ in range(64):
                fsm.step(chip, EV_WC0_DONE, 0x7FFFF)
                if fsm.halted:
                    break
            assert fsm.halted and fsm.regs[0] == valid.get(candidate, 0), (hex(key), i)


def test_variable_traffic():
    """Vary traffic and gaps independently of the selected period."""
    import random
    rng = random.Random(2703)
    for units in (1, 2, 4):
        for q in (4, 7, 11, 16):
            chip = boot()
            period = units * q
            # The first byte has enough edges for a calibration in one frame.
            for x in (rng.choice([0x55, 0xAB, 0x35]), *(rng.randrange(256) for _ in range(3))):
                assert not drive(chip, wave(x, units, q), clocks=56*q+rng.randrange(100, 220))
            for _ in range(34):
                x = rng.randrange(256)
                delay = 10*period + rng.randrange(12, 60)
                answer = [1]*delay + wave(f(x), units, q)
                assert not drive(chip, wave(x, units, q), answer, len(answer)+rng.randrange(70, 180))
                if chip.host_rx_fifo:
                    break
            assert chip.host_rx_fifo == [units, period], (units, q, chip.fsm.pc, chip.learn.t_min)
            assert 9 <= chip.affine.pairs <= 32
            x = rng.randrange(256)
            result = drive(chip, wave(x, units, q), clocks=24*period+64)
            assert [b for _, b in result] == wave(f(x), units, q)


def test_transfer():
    for slots in (1, 2, 4):
        for q in (4, 5, 8, 13):
            chip = acquire(slots, q)
            assert not drive(chip, wave(0x1C, slots, q), clocks=56*q+128)
            for x in BASIS + [3, 0xE6]:
                pair(chip, x, slots, q)
            assert chip.affine.mode == AFF_RESPOND, (slots, q, chip.fsm.pc, chip.affine.status)
            assert chip.host_rx_fifo == [slots, slots*q]
            assert chip.affine.pairs == len(BASIS)
            for x in (0x81, 0xAA, 0xFF):
                samples = drive(chip, wave(x, slots, q), clocks=24*slots*q+64)
                assert samples and samples == [(samples[0][0]+i, bit)
                                               for i, bit in enumerate(wave(f(x), slots, q))]
            assert chip.affine.replies == 3 and not chip.rx_overrun


def rejected(chip):
    assert chip.fsm.halted and chip.host_rx_fifo == [0]
    assert not chip.affine.replies and chip.affine.mode != AFF_RESPOND


def test_harmonic():
    # At T=8, 0x66 repeats a 16-clock run. Two all-zero probes can look
    # like valid compressed NRZ. Consistent echoes alone must not enable TX.
    chip = boot(assemble_to_words(auto_reply_program(max_pairs=12)))
    for x in (0x66, 0x23, 0, 0):
        assert not drive(chip, wave(x, 1, 8), clocks=1152)
    assert chip.learn.t_min == 16
    for x in range(0, 24, 2):
        assert not drive(chip, wave(x, 1, 8), [1]*192 + wave(x, 1, 8), 512)
    assert chip.affine.pairs == 12 and chip.affine.status >> 28 == 3
    rejected(chip)


def test_reject():
    chip = boot(assemble_to_words(auto_reply_program(timeout=256)))
    assert not drive(chip, clocks=300)
    rejected(chip)
    chip = acquire(1, 8)
    assert not drive(chip, wave(0x33, 2, 8), clocks=640)
    rejected(chip)
    for slots, index in ((1, 9), (2, 8), (4, 38), (4, 42)):
        chip = acquire(slots, 8)
        bad = wave(0x55, slots, 8) + [1]*32
        bad[index*8:(index+1)*8] = [1-bad[index*8]] * 8
        assert not drive(chip, bad, clocks=640)
        rejected(chip)
    chip = acquire(4, 5, assemble_to_words(auto_reply_program(max_pairs=9)))
    assert not drive(chip, wave(0, 4, 5), clocks=512)
    for x in BASIS[:9]:
        pair(chip, x, 4, 5)
    rejected(chip)
    # Eleven distinct valid pairs can still span only seven variable bits.
    chip = acquire(1, 8)
    assert not drive(chip, wave(0x6F, 1, 8), clocks=640)
    for x in (0, 1, 2, 4, 8, 16, 32, 64, 3, 5, 6):
        pair(chip, x, 1, 8)
    assert chip.affine.status >> 28 == 8 and not chip.host_rx_fifo
    assert not drive(chip, wave(0x81, 1, 8), clocks=512)
    assert not chip.affine.replies
    chip = acquire(2, 6)
    assert not drive(chip, wave(0xF0, 2, 6), clocks=512)
    for x in BASIS + [3]:
        pair(chip, x, 2, 6)
    pair(chip, 0xE6, 2, 6, corrupt=True)
    rejected(chip)
    assert chip.affine.poisoned


if __name__ == "__main__":
    test_slot_classifier()
    test_transfer()
    test_variable_traffic()
    test_harmonic()
    test_reject()
    print("PASS autonomous discovery, rank, validation and rejection", len(IMAGE), "words")
