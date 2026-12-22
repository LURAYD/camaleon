"""SENT (SAE J2716) sensor. P0 = signal.

Host side: push status << 24 | six data nibbles, first nibble in bits 23..20.
SENT sends each nibble as the time between two falling edges: 12 + value ticks. The program adds
the 56-tick calibration pulse, the CRC-4 and the final pulse. FIFO2 returns 1 per frame.
The micro-FSM times the pulses alone, because each of its instructions takes a fixed time.
"""

from model.isa import (
    OP_ALU, OP_CALL, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_DJNZ, OP_FIFO_PULL,
    OP_FIFO_PUSH, OP_JMP, OP_LDI, OP_PIN_SET, OP_RET, OP_SLEEP,
)

OVERHEAD = 10  # clocks per pulse outside the waits


def program(tick: int = 150):
    """tick = clocks per tick (150 = 3 us)."""
    return [
        (OP_PIN_SET, 1, 1, 1), (OP_CRC_CFG, 4, 0xD, 3),
        "loop:",
        (OP_FIFO_PULL, "R1", 0), (OP_CFG_WC, "CRC", "init", 3), (OP_CRC_FEED, "R1", 24), (OP_CRC_READ, "R0"),
        (OP_ALU, "SHL", "R1", 4), (OP_ALU, "OR", "R1", "R0"),
        (OP_LDI, "R3", 10),              # calibration, eight nibbles, final pulse (a zero nibble)
        (OP_LDI, "R2", 56 - 6),
        "next:", (OP_CALL, "@pulse"),
        (OP_ALU, "ADD", "R2", "R1"), (OP_ALU, "SHR", "R2", 28), (OP_ALU, "ADD", "R2", 12 - 6),  # R2 was 0
        (OP_ALU, "SHL", "R1", 4), (OP_DJNZ, "R3", "@next"),
        (OP_FIFO_PUSH, 1, 2), (OP_JMP, "ALWAYS", "@loop"),
        # Five ticks low, one tick less the overhead, then R2 ticks
        "pulse:", (OP_PIN_SET, 1, 0, 1), (OP_SLEEP, 5 * tick - 1), (OP_PIN_SET, 1, 1, 1),
        (OP_SLEEP, tick - OVERHEAD), "tick:", (OP_SLEEP, tick - 2), (OP_DJNZ, "R2", "@tick"), (OP_RET,),
    ]
