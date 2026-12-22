"""Autonomous byte responder. The program never receives a period or a line code."""
from .isa import (
    AFF_TRAIN, AFF_CHECK, AFF_RESPOND, OP_ALU, OP_CALL, OP_CFG_WC, OP_DJNZ,
    OP_FIFO_PUSH, OP_HALT, OP_JMP, OP_LDI, OP_OBSERVE, OP_RET, OP_SLEEP, OP_START_LEARN,
    OP_START_WC, OP_STOP_WC, OP_WAIT_EV, OP_WC_READ,
)
from .wire_cell import (
    LUT_MANCHESTER_8023, LUT_PWM_LOW_FIRST, PIN_NONE, RX_ENC_MANCHESTER,
    RX_START_FALLING, WC_RX, WC_RX_MATCH, WC_TX_MIMIC,
)


def _classify(timeout):
    """Read 44 slots from four 11-bit lanes. Return slots per bit in R0.

    Lane j bit i samples slot 4*i+j. Q is the shortest repeated interval.
    All formats require a high idle tail. R2 and R3 survive this subroutine.
    """
    from .chip import EV_WC0_DONE

    def read(wc, reg="R0"):
        return (OP_WC_READ, wc, reg, "raw")

    def expect(value):
        return [(OP_ALU, "CMP", "R0", value), (OP_JMP, "NZ", "@reject")]

    # PWM is low at slot 20. Of the other formats only Manchester is
    # low at slot 18 (the first half of the stop symbol).
    p = ["probe:", (OP_START_WC, 15), (OP_WAIT_EV, EV_WC0_DONE, timeout, "@reject"),
         read(0), (OP_ALU, "AND", "R0", 1 << 5), (OP_JMP, "Z", "@pulse"),
         read(2), (OP_ALU, "AND", "R0", 1 << 4), (OP_JMP, "Z", "@biphase")]
    # NRZ: slot 0 low, slots 9..43 high.
    for lane in range(4):
        p += [read(lane), (OP_ALU, "AND", "R0", 0x7F9 if lane == 0 else 0x7FC)]
        p += expect(0x7F8 if lane == 0 else 0x7FC)
    p += [(OP_LDI, "R0", 1), (OP_RET,), "biphase:"]
    # Manchester: all ten pairs complementary, start and stop rising.
    for lane, start_stop in ((0, 1), (2, 16)):
        p += [read(lane), read(lane + 1, "R1"), (OP_ALU, "XOR", "R0", "R1")]
        p += expect(0x1F)
        p += [read(lane), (OP_ALU, "AND", "R0", 0x7E0 | start_stop)]
        p += expect(0x7E0)
    p += [(OP_LDI, "R0", 2), (OP_RET,), "pulse:"]
    # PWM: every symbol is 0111 or 0001 in time order. Check both
    # middle slots, start short, stop long and slots 40..43 high.
    p += [read(0)] + expect(0x400) + [read(3)] + expect(0x7FF)
    p += [read(1), read(2, "R1")] + expect("R1")
    p += [(OP_ALU, "AND", "R0", 0x601)] + expect(0x401)
    return p + [(OP_LDI, "R0", 4), (OP_RET,)]


def _discover(timeout, cal_edges):
    """Find the line code and period of P8. Leave slots/bit in R2 and the period in R1.

    WC0 then receives P8, WC2 receives P9 and WC1 transmits on P0. Jumps to
    "reject" when the traffic does not fit one of the three line codes.
    """
    from .chip import EV_LEARN_DONE
    p = [
        (OP_CFG_WC, "REFLEX", "ctrl", 0),
        (OP_CFG_WC, "LEARN", "cal_edges_target", cal_edges),
        (OP_CFG_WC, "LEARN", "eop_mult", 15),
        (OP_START_LEARN, 8, PIN_NONE, 1),
        (OP_WAIT_EV, EV_LEARN_DONE, timeout, "@reject"),
        (OP_OBSERVE,), (OP_ALU, "SHR", "R3", 16),
        (OP_ALU, "CMP", "R3", 1), (OP_JMP, "NZ", "@reject"),
        (OP_OBSERVE,), (OP_ALU, "AND", "R3", 0xFFFF),
        (OP_ALU, "CMP", "R3", 4), (OP_JMP, "LT", "@reject"),
        (OP_ALU, "CMP", "R3", 1024), (OP_JMP, "GE", "@reject"),
        (OP_LDI, "R0", 0), (OP_ALU, "ADD", "R0", "R3"), (OP_ALU, "SHL", "R0", 2),
        (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R3"), (OP_ALU, "SHR", "R1", 1),
        # Timer zero is the clock following the triggering edge.
        (OP_ALU, "SUB", "R1", 1),
    ]
    for lane in range(4):
        p += [(OP_CFG_WC, lane, "mode", WC_RX), (OP_CFG_WC, lane, "rx_pin", 8),
              (OP_CFG_WC, lane, "rx_start_edge", RX_START_FALLING),
              (OP_CFG_WC, lane, "period", "R0"), (OP_CFG_WC, lane, "frame_len", 11),
              (OP_CFG_WC, lane, "sample_offset", "R1"), (OP_ALU, "ADD", "R1", "R3")]
    p += [
        # LEARN can complete at slot 32 of a 40-slot PWM frame. Do not
        # mistake a trailing pulse from that capture for a new request.
        (OP_ALU, "SHL", "R0", 2), (OP_SLEEP, "R0"),
        (OP_CALL, "@probe"), (OP_LDI, "R2", 0), (OP_ALU, "ADD", "R2", "R0"),
        (OP_CALL, "@probe"), (OP_ALU, "CMP", "R2", "R0"), (OP_JMP, "NZ", "@reject"),
    ]
    # R3 = q. Convert it into a period and sampling phase using shifts.
    for wc in (0, 2, 1):
        p += [(OP_CFG_WC, wc, "mode", WC_TX_MIMIC if wc == 1 else WC_RX_MATCH),
              (OP_CFG_WC, wc, "data_pin" if wc == 1 else "rx_pin", {0: 8, 2: 9, 1: 0}[wc]),
              (OP_CFG_WC, wc, "frame_len", 10), (OP_CFG_WC, wc, "static_mask", 0x201),
              (OP_CFG_WC, wc, "static_val", 0x200)]
    p += [
        (OP_ALU, "CMP", "R2", 2), (OP_JMP, "Z", "@manchester"),
        (OP_JMP, "LT", "@half"),
        (OP_CFG_WC, 0, "rx_pwm_mode", 1), (OP_CFG_WC, 2, "rx_pwm_mode", 1),
        (OP_CFG_WC, 1, "lut4", LUT_PWM_LOW_FIRST), (OP_CFG_WC, 1, "t_split0", "R3"),
        (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R3"), (OP_ALU, "SHL", "R1", 1),
        (OP_ALU, "ADD", "R1", "R3"), (OP_CFG_WC, 1, "t_split1", "R1"),
        (OP_ALU, "SHL", "R3", 2),
        "half:", (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R3"),
        (OP_ALU, "SHR", "R1", 1), (OP_JMP, "ALWAYS", "@configure"),
        "manchester:",
    ]
    for wc in (0, 2, 1):
        p += [(OP_CFG_WC, wc, "static_val", 0x201), (OP_CFG_WC, wc, "t_split0", "R3")]
    p += [
        (OP_CFG_WC, 1, "t_split1", "R3"), (OP_CFG_WC, 1, "lut4", LUT_MANCHESTER_8023),
        (OP_CFG_WC, 0, "rx_enc", RX_ENC_MANCHESTER), (OP_CFG_WC, 2, "rx_enc", RX_ENC_MANCHESTER),
        (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R3"), (OP_ALU, "SHR", "R1", 1),
        (OP_ALU, "ADD", "R1", "R3"), (OP_ALU, "SHL", "R3", 1),
        "configure:",
        (OP_CFG_WC, 0, "sample_offset", "R1"), (OP_CFG_WC, 2, "sample_offset", "R1"),
        (OP_CFG_WC, 0, "period", "R3"), (OP_CFG_WC, 1, "period", "R3"),
        (OP_CFG_WC, 2, "period", "R3"),
        (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R3"),
    ]
    return p


def auto_reply_program(checks=2, max_pairs=32, timeout=262143, deadline=11):
    """Run after reset on idle-high P8/P9. One image covers all three formats.

    Observe calibration traffic, one LEARN capture, then two isolated requests.
    Learn until full rank, validate fresh pairs, then answer continuously on P0.
    FIFO1 reports the detected slots/bit and bit period, or zero on rejection.
    """
    from .chip import EV_AFF_RESULT, EV_AFF_ERROR
    if not 1 <= checks <= 65535 or not 9 <= max_pairs <= 255:
        raise ValueError("Invalid validation or training budget")
    if not 1 <= timeout <= 0xFFFFF or not 11 <= deadline <= 0xFFFF:
        raise ValueError("Invalid timeout or response deadline")

    p = _discover(timeout, 6)
    p += [
        (OP_CFG_WC, "AFFINE", "cycles", 65535),
        (OP_CFG_WC, "AFFINE", "mode", AFF_TRAIN), (OP_LDI, "R0", max_pairs),
        "train:", (OP_CALL, "@pair"), (OP_ALU, "CMP", "R3", 9),
        (OP_JMP, "Z", "@validate"), (OP_DJNZ, "R0", "@train"), (OP_JMP, "ALWAYS", "@reject"),
        "validate:", (OP_CFG_WC, "AFFINE", "mode", AFF_CHECK), (OP_LDI, "R0", checks),
        "check:", (OP_CALL, "@pair"), (OP_DJNZ, "R0", "@check"),
        (OP_FIFO_PUSH, "R2", 1), (OP_FIFO_PUSH, "R1", 1),
        (OP_CFG_WC, "AFFINE", "cycles", deadline), (OP_CFG_WC, "AFFINE", "mode", AFF_RESPOND),
        "serve:", (OP_CFG_WC, "AFFINE", "ack", 3), (OP_START_WC, 1),
        (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, 0), (OP_JMP, "ALWAYS", "@serve"),
        "pair:", (OP_CFG_WC, "AFFINE", "ack", 3), (OP_START_WC, 5),
        (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, timeout, "@reject"),
        (OP_OBSERVE,), (OP_ALU, "SHR", "R3", 17),
        (OP_ALU, "CMP", "R3", 16), (OP_JMP, "GE", "@reject"), (OP_RET,),
        "reject:", (OP_STOP_WC, 15), (OP_FIFO_PUSH, 0, 1), (OP_HALT,),
    ]
    return p + _classify(timeout)


def takeover_program(checks=8, deadline=11, timeout=0xFFFFF):
    """Learn from a working device and replace it when it stops answering.

    P8 listens to the requests and P9 to the answers. P0 can share the P9 wire:
    it stays high impedance until the device leaves two valid requests in a row
    unanswered for 16 bit times each, counted with the period measured on the wire.
    One is not enough: a spike on an idle line can look like a 0xFF request. The
    chip then takes over only if the last `checks` redundant pairs all agreed with what it
    had learned. Requests outside the observed span, or a device that contradicts
    the model, never get an answer.
    FIFO1 reports slots/bit and period when the link is identified, and the
    learned rank at the takeover.
    """
    from .chip import EV_AFF_RESULT, EV_AFF_ERROR, EV_WC0_DONE
    if not 1 <= checks <= 0xFFFF or not 11 <= deadline <= 0xFFFF:
        raise ValueError("Invalid check count or response deadline")
    if not 1 <= timeout <= 0xFFFFF:
        raise ValueError("Invalid timeout")
    return ["start:"] + _discover(timeout, 32) + [
        (OP_FIFO_PUSH, "R2", 1), (OP_FIFO_PUSH, "R1", 1),
        (OP_CFG_WC, "AFFINE", "cycles", 65535), (OP_CFG_WC, "AFFINE", "mode", AFF_TRAIN),
        (OP_ALU, "SHL", "R1", 4),               # R1 = longest wait for an answer
        (OP_LDI, "R2", 0),                      # R2 = rank so far
        "restart:", (OP_LDI, "R0", 0),          # R0 = agreeing pairs since the last error
        "learn:", (OP_CFG_WC, "AFFINE", "ack", 3), (OP_START_WC, 5),
        # The result and error events are sticky, so they can be read after the wait.
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_SLEEP, "R1"),
        (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, 4, "@silent"),
        "answered:", (OP_OBSERVE,), (OP_ALU, "SHR", "R3", 17),
        (OP_ALU, "CMP", "R3", 16), (OP_JMP, "GE", "@restart"),
        (OP_ALU, "CMP", "R3", "R2"), (OP_JMP, "NZ", "@grew"),
        (OP_ALU, "ADD", "R0", 1), (OP_JMP, "ALWAYS", "@learn"),
        "grew:", (OP_LDI, "R2", 0), (OP_ALU, "ADD", "R2", "R3"), (OP_JMP, "ALWAYS", "@learn"),
        # A mode write drops the unanswered request without poisoning the basis.
        "silent:", (OP_CFG_WC, "AFFINE", "mode", AFF_TRAIN),
        (OP_CFG_WC, "AFFINE", "ack", 3), (OP_START_WC, 5),
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_SLEEP, "R1"),
        (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, 4, "@gone"), (OP_JMP, "ALWAYS", "@answered"),
        "gone:", (OP_CFG_WC, "AFFINE", "mode", AFF_TRAIN),
        (OP_ALU, "CMP", "R0", checks), (OP_JMP, "LT", "@learn"),
        (OP_STOP_WC, 4), (OP_CFG_WC, "AFFINE", "cycles", deadline),
        (OP_CFG_WC, "AFFINE", "mode", AFF_RESPOND), (OP_FIFO_PUSH, "R2", 1),
        "serve:", (OP_CFG_WC, "AFFINE", "ack", 3), (OP_START_WC, 1),
        (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, 0), (OP_JMP, "ALWAYS", "@serve"),
        "reject:", (OP_STOP_WC, 15), (OP_JMP, "ALWAYS", "@start"),
    ] + _classify(timeout)
