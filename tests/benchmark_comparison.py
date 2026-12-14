"""Quantitative comparison and robustness benchmark:
Camaleon (GF(2) affine + time-interleaved discovery) vs. conventional 256x8 table baseline.

Measures:
1. Training sample efficiency & coverage across affine and non-affine functions.
2. Clock drift tolerance (-5% .. +5%) across NRZ, Manchester (hardware CDR), and PWM.
3. EMI / line glitch immunity (1, 2, 3-cycle glitches during LEARN, probe, and service).
4. Ambiguous / adversarial protocols (harmonic aliasing, format switches, non-affine maps).
"""
from pathlib import Path
import random
import sys
from typing import Callable, Dict, List, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from model.auto_reply import auto_reply_program
from model.chip import ProtocolChip
from model.isa import AFF_RESPOND, assemble_to_words


IMAGE = assemble_to_words(auto_reply_program())
BASIS_9 = [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80]


def fn_crc8_affine(x: int) -> int:
    c = x ^ 0xA5
    for _ in range(8):
        c = ((c << 1) & 0xFF) ^ (0x07 if c & 0x80 else 0)
    return c ^ 0x3C


def fn_quad(x: int) -> int:
    # Degree-2 Boolean function over GF(2) (non-affine)
    return fn_crc8_affine(x) ^ (0x1B if ((x & 0x03) == 0x03) else 0)


def fn_cubic(x: int) -> int:
    # Degree-3 Boolean function over GF(2) (non-affine, escapes 2-bit checks)
    return fn_crc8_affine(x) ^ (0x42 if ((x & 0x07) == 0x07) else 0)


def fn_sbox(x: int) -> int:
    # Strongly non-linear permutation
    return ((x * 29 + 17) ^ ((x >> 3) * 13)) & 0xFF


def wave_drifted(x: int, slots: int, q: int, drift: float = 0.0) -> List[int]:
    """Generate a single-byte frame with continuous-time clock drift `drift` (e.g. +0.02 = +2%)."""
    bits = [int(slots == 2)] + [(x >> i) & 1 for i in range(8)] + [1]
    codes = {1: ("0", "1"), 2: ("10", "01"), 4: ("0111", "0001")}
    slot_seq = [int(c) for b in bits for c in codes[slots][b]]
    slot_dur = q * (1.0 + drift)
    total_cycles = max(1, int(round(len(slot_seq) * slot_dur)))
    out = []
    for t in range(total_cycles):
        idx = min(len(slot_seq) - 1, int((t + 0.5) / slot_dur))
        out.append(slot_seq[idx])
    return out


def inject_glitches(wave: List[int], width: int, positions: List[int]) -> List[int]:
    res = list(wave)
    for pos in positions:
        for d in range(width):
            if 0 <= pos + d < len(res):
                res[pos + d] ^= 1
    return res


def drive_chip(chip: ProtocolChip, req=(), ans=(), clocks: int = 100) -> List[Tuple[int, int]]:
    enabled = []
    for t in range(clocks):
        a = req[t] if t < len(req) else 1
        b = ans[t] if t < len(ans) else 1
        data, oe = chip.step(0x7FCFF | (a << 8) | (b << 9))
        if oe & 1:
            enabled.append((t, data & 1))
    return enabled


def decode_p0_reply(samples: List[Tuple[int, int]], slots: int, q: int) -> int:
    """Decode P0 output waveform against nominal 50 MHz timing."""
    if not samples:
        return -1
    bits = [v for _, v in samples]
    expected_len = 10 * slots * q
    if len(bits) != expected_len:
        return -2
    decoded = 0
    for b_idx in range(10):
        chunk = bits[b_idx * slots * q : (b_idx + 1) * slots * q]
        if slots == 1:
            val = chunk[q // 2]
        elif slots == 2:
            # Manchester IEEE 802.3: 10 => bit 0, 01 => bit 1
            first = chunk[q // 2]
            second = chunk[q + q // 2]
            if first == second:
                return -3
            val = 1 if (first == 0 and second == 1) else 0
        else:
            # PWM low-first: 0111 => bit 0 (1*q low), 0001 => bit 1 (3*q low)
            low_cnt = sum(1 for v in chunk if v == 0)
            val = 1 if low_cnt > 2 * q else 0
        if b_idx == 0:
            exp_start = 1 if slots == 2 else 0
            if val != exp_start:
                return -4
        elif b_idx == 9:
            if val != 1:
                return -5
        else:
            decoded |= val << (b_idx - 1)
    return decoded


def run_autonomous_campaign(
    slots: int,
    q: int,
    fn: Callable[[int], int],
    drift: float = 0.0,
    glitch_width: int = 0,
    glitch_phase: str = "none",
    train_inputs: List[int] = None,
    query_inputs: List[int] = None,
    seed: int = 42,
) -> Dict:
    rng = random.Random(seed)
    chip = ProtocolChip()
    chip.reset()
    chip.fsm.load_words(IMAGE)
    drive_chip(chip, clocks=12)

    period = slots * q
    # Frames 0..1 finish LEARN; frames 2..3 are the two isolated _classify probes.
    acq_bytes = [0x55, 0x23, 0xA5, 0x1C]
    for idx, x in enumerate(acq_bytes):
        w = wave_drifted(x, slots, q, drift)
        if glitch_width and glitch_phase == "learn" and idx == 0:
            w = inject_glitches(w, glitch_width, [len(w) // 3])
        if glitch_width and glitch_phase == "probe" and idx == 2:
            w = inject_glitches(w, glitch_width, [max(1, int(2.5 * q))])
        drive_chip(chip, w, clocks=56 * q + 128)

    if train_inputs is None:
        train_inputs = BASIS_9 + [0x03, 0xE6, 0x77]
    for tidx, x in enumerate(train_inputs):
        if chip.fsm.halted or chip.affine.mode == AFF_RESPOND:
            break
        rw = wave_drifted(x, slots, q, drift)
        aw = wave_drifted(fn(x), slots, q, drift)
        if glitch_width and glitch_phase == "train" and tidx == 2:
            rw = inject_glitches(rw, glitch_width, [len(rw) // 2])
        delay = int(round(12 * period * (1.0 + drift)))
        ans_wave = [1] * delay + aw
        drive_chip(chip, rw, ans_wave, clocks=max(len(ans_wave), len(rw)) + 10 * period + 64)

    identified = chip.affine.mode == AFF_RESPOND and not chip.fsm.halted
    detected_info = list(chip.host_rx_fifo)

    if query_inputs is None:
        query_inputs = [rng.randrange(256) for _ in range(32)]

    correct = 0
    wrong = 0
    silent = 0
    for qidx, x in enumerate(query_inputs):
        rw = wave_drifted(x, slots, q, drift)
        if glitch_width and glitch_phase == "query" and qidx < 4:
            rw = inject_glitches(rw, glitch_width, [len(rw) // 2])
        samples = drive_chip(chip, rw, clocks=len(rw) + 14 * period + 64)
        if not samples:
            silent += 1
        else:
            got = decode_p0_reply(samples, slots, q)
            if got == fn(x):
                correct += 1
            else:
                wrong += 1

    return {
        "identified": identified,
        "halted": chip.fsm.halted,
        "detected": detected_info,
        "poisoned": chip.affine.poisoned,
        "conflict": chip.affine.conflict,
        "rank": chip.affine.status >> 28,
        "correct": correct,
        "wrong": wrong,
        "silent": silent,
        "total_queries": len(query_inputs),
    }


def bench_sample_efficiency() -> None:
    print("=== 1. SAMPLE EFFICIENCY & MODEL COVERAGE (256-INPUT CAMPAIGN) ===")
    from model.affine import AffineUnit
    from model.isa import AFF_TRAIN

    rng = random.Random(2701)
    all_inputs = list(range(256))
    for name, fn in [
        ("CRC8-Affine", fn_crc8_affine),
        ("Degree-2 (Quad)", fn_quad),
        ("Degree-3 (Cubic)", fn_cubic),
        ("Non-Linear S-Box", fn_sbox),
    ]:
        for k in (9, 16, 32, 64):
            aff = AffineUnit()
            aff.mode = AFF_TRAIN
            order = list(BASIS_9) + [x for x in rng.sample(all_inputs, 256) if x not in BASIS_9]
            seen = {}
            for x in order[:k]:
                y = fn(x)
                seen[x] = y
                aff.x = x
                aff.y = y
                aff._complete()
            aff_ok = 0
            aff_err = 0
            aff_abs = 0
            tbl_ok = 0
            tbl_abs = 0
            for x in all_inputs:
                if x in seen:
                    tbl_ok += 1
                else:
                    tbl_abs += 1
                val = aff.span.get(256 | x)
                if aff.conflict or val is None:
                    aff_abs += 1
                elif val == fn(x):
                    aff_ok += 1
                else:
                    aff_err += 1
            print(f"  {name:18s} | k={k:2d} | Camaleon: ok={aff_ok:3d} err={aff_err:3d} abstain={aff_abs:3d} conflict={int(aff.conflict)} | Table256: ok={tbl_ok:3d} abstain={tbl_abs:3d}")


def bench_clock_drift() -> None:
    print("\n=== 2. CLOCK DRIFT SWEEP (AUTONOMOUS DISCOVERY + TRAIN + 20 QUERIES, q=10) ===")
    drifts = [0.0, 0.01, -0.01, 0.02, -0.02, 0.03, -0.03, 0.04, -0.04, 0.05, -0.05]
    queries = list(range(0, 256, 13))  # 20 queries
    for slots, fmt in [(1, "NRZ"), (2, "Manchester(CDR)"), (4, "PWM")]:
        print(f"  -- Format: {fmt} (q=10, period={slots*10}) --")
        for d in drifts:
            r = run_autonomous_campaign(slots, 10, fn_crc8_affine, drift=d, query_inputs=queries)
            print(f"    drift={d*100:+5.1f}% | identified={str(r['identified']):5s} | ok={r['correct']:2d}/{r['total_queries']} wrong={r['wrong']:2d} silent={r['silent']:2d} (fifo={r['detected']})")


def bench_noise_glitches() -> None:
    print("\n=== 3. EMI / LINE GLITCH ROBUSTNESS (q=10, 20 QUERIES) ===")
    queries = list(range(0, 256, 13))
    for slots, fmt in [(1, "NRZ"), (2, "Manchester"), (4, "PWM")]:
        for phase in ("learn", "probe", "train", "query"):
            for width in (1, 2, 3):
                r = run_autonomous_campaign(
                    slots, 10, fn_crc8_affine, glitch_width=width, glitch_phase=phase, query_inputs=queries
                )
                print(f"  {fmt:10s} | phase={phase:5s} w={width}cyc | id={str(r['identified']):5s} | ok={r['correct']:2d} wrong={r['wrong']:2d} silent={r['silent']:2d}")


def bench_ambiguous_protocols() -> None:
    print("\n=== 4. AMBIGUOUS & ADVERSARIAL PROTOCOLS ===")
    queries = list(range(0, 256, 13))
    # 4a. Non-affine device under autonomous discovery (2 checks)
    for name, fn in [("CRC8-Affine", fn_crc8_affine), ("Degree-2 Quad", fn_quad), ("Degree-3 Cubic", fn_cubic), ("S-Box", fn_sbox)]:
        r = run_autonomous_campaign(1, 8, fn, query_inputs=queries)
        print(f"  Non-affine check ({name:14s}): identified={str(r['identified']):5s} conflict={str(r['conflict']):5s} poisoned={str(r['poisoned']):5s} | ok={r['correct']:2d} wrong={r['wrong']:2d} silent={r['silent']:2d}")

    # 4b. Harmonic aliasing (0x66 at q=8 -> T_min=16) with non-zero traffic
    for start_byte in (0x66, 0xAA, 0x55):
        chip = ProtocolChip()
        chip.reset()
        chip.fsm.load_words(assemble_to_words(auto_reply_program(max_pairs=12)))
        drive_chip(chip, clocks=12)
        for x in (start_byte, 0x23, 0, 0):
            drive_chip(chip, wave_drifted(x, 1, 8), clocks=1152)
        for x in range(0, 24, 2):
            drive_chip(chip, wave_drifted(x, 1, 8), [1]*192 + wave_drifted(x, 1, 8), clocks=512)
        print(f"  Harmonic start=0x{start_byte:02X}: t_min={chip.learn.t_min:2d} rank={chip.affine.status >> 28} halted={chip.fsm.halted} replies={chip.affine.replies} fifo={chip.host_rx_fifo}")


def bench_cdr_vs_fixed_drift() -> None:
    """Measure service-phase drift tolerance: Manchester with HW CDR vs NRZ fixed sampling (period=16)."""
    from model.affine import reply_program
    from model.isa import AFF_TRAIN

    print("\n=== 5. SERVICE-PHASE CLOCK DRIFT: MANCHESTER (HW CDR) vs NRZ (period=16) ===")
    queries = list(range(0, 256, 13))
    for fmt, slots, q in [("nrz", 1, 16), ("manchester", 2, 8)]:
        words = assemble_to_words(reply_program([(AFF_TRAIN, 9, 256, fmt), (AFF_RESPOND, 20, 11, fmt)], period=16))
        print(f"  -- {fmt.upper()} (programmed period=16) --")
        for d in [0.0, 0.02, -0.02, 0.04, -0.04, 0.06, -0.06, 0.08, -0.08]:
            chip = ProtocolChip()
            chip.reset()
            chip.fsm.load_words(words)
            drive_chip(chip, clocks=80)
            for x in BASIS_9:
                rw = wave_drifted(x, slots, q, d)
                aw = wave_drifted(fn_crc8_affine(x), slots, q, d)
                ans = [1] * (12 * 16) + aw
                drive_chip(chip, rw, ans, clocks=len(ans) + 64)
            ok = wrong = silent = 0
            for x in queries:
                rw = wave_drifted(x, slots, q, d)
                samples = drive_chip(chip, rw, clocks=len(rw) + 14 * 16 + 64)
                if not samples:
                    silent += 1
                elif decode_p0_reply(samples, slots, q) == fn_crc8_affine(x):
                    ok += 1
                else:
                    wrong += 1
            print(f"    drift={d*100:+5.1f}% | ok={ok:2d}/{len(queries)} wrong={wrong:2d} silent={silent:2d}")


if __name__ == "__main__":
    bench_sample_efficiency()
    bench_clock_drift()
    bench_noise_glitches()
    bench_ambiguous_protocols()
    bench_cdr_vs_fixed_drift()
