"""The takeover firmware must replace a device it understands and stay silent otherwise.

Board.step() already fails if P0 drives while the original is present.
"""
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from examples.takeover import Board, SafetyChip, TI_TABLE, program, run, ti_answer
from model.chip import ProtocolChip
from model.isa import assemble_to_words

IMAGE = assemble_to_words(program())


def play(board, slots, spikes=(), skip=0):
    """Run the board. Spikes are (first clock, clocks, pin) seen only by the chip."""
    chip = ProtocolChip()
    chip.reset()
    chip.fsm.load_words(IMAGE)
    out = oe = drove = 0
    for t in range(slots * SafetyChip.SLOT * board.safety.bit):
        p8, p9 = board.step(out & 1, oe & 1)
        for start, length, pin in spikes:
            if start <= t < start + length:
                p8, p9 = p8 ^ (pin == 8), p9 ^ (pin == 9)
        if t >= skip:
            out, oe = chip.step(0x7FCFF | p8 << 8 | p9 << 9)
            drove |= oe & 1
    return chip, bool(drove)


def test_published_table_is_affine():
    assert len(TI_TABLE) == 16 and all(len(row) == 4 for row in TI_TABLE)
    assert all(ti_answer(a) ^ ti_answer(b) ^ ti_answer(0) == ti_answer(a ^ b)
               for a in range(64) for b in range(64))


def test_story():
    for bit in (4, 8, 50):
        board = Board(bit)
        chip, _ = play(board, 9 * 4 + 2 + 16 * 4)
        assert board.verdict() == {
            "heard": 36, "missed": 2, "wrong": 0, "right": 64, "distinct": 64,
            "never_heard": 28, "fails": 0, "reset": False}, bit
        assert chip.host_rx_fifo == [1, bit, 7]


def test_board_resets_without_camaleon():
    board = Board(4)
    run(board, 60, with_chip=False)
    assert board.safety.reset


def test_never_wrong():
    """Any question order, removal time and connection phase: right answers or silence.

    Eleven questions were always enough in 400 random boards. Below that it may stay silent.
    """
    for seed in range(24):
        rng = random.Random(seed)
        bit, questions = rng.choice([4, 5, 8]), rng.randrange(3, 20)
        board = Board(bit, remove_after=questions, fail_limit=10**9,
                      order=[rng.randrange(16) for _ in range(64)])
        _, drove = play(board, (questions + 6) * 4, skip=rng.randrange(200 * bit))
        assert not board.verdict()["wrong"], seed
        assert drove or questions < 11, (seed, questions)


def test_silent_when_it_should_be():
    def silent(board, **kwargs):
        chip, drove = play(board, 60, **kwargs)
        assert not drove
        return chip

    silent(Board(4, remove_after=10**9))                       # the original never leaves
    absent = Board(4, fail_limit=10**9)
    absent.mcu.present = False
    silent(absent)                                             # nothing to learn from
    table = random.Random(7).choices(range(256), k=64)
    chip = silent(Board(4, answer=table.__getitem__, fail_limit=10**9))
    assert chip.affine.conflict                                # not affine
    # One exception among the 64 answers, heard while the original was present.
    chip = silent(Board(4, answer=lambda r: ti_answer(r) ^ (r == 0x2B), fail_limit=10**9))
    assert chip.affine.conflict


def test_spike_is_not_a_missing_answer():
    """A one-bit spike on the idle request line decodes as a valid, unanswered 0xFF."""
    for slot in (30, 33, 35):
        board = Board(8, remove_after=20)
        chip, drove = play(board, 60, spikes=[(slot * 64 * 8 + 40 * 8, 8, 8)])
        assert not drove and chip.affine.pairs > 20, slot


if __name__ == "__main__":
    test_published_table_is_affine()
    test_story()
    test_board_resets_without_camaleon()
    test_never_wrong()
    test_silent_when_it_should_be()
    test_spike_is_not_a_missing_answer()
    print("PASS takeover: learned, replaced, never wrong, silent when unsure", len(IMAGE), "words")
