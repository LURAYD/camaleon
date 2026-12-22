"""I2S controller, 16-bit stereo in both directions. P0 = BCLK, P1 = WS, P2 = SD out, P3 = SD in.

Host side: push one word per stereo sample (left << 16 | right) to FIFO0 and read one per sample
from FIFO1. If FIFO0 is empty the program sends silence, so the clocks never stop.
WC0 moves the data and BCLK. WC1 runs in lockstep and drives WS one bit early, as I2S requires.
"""

from examples import cell
from model.chip import EV_FIFO0_READY, EV_WC0_DONE
from model.isa import (
    OP_FIFO_PULL, OP_JMP, OP_LDI, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import WC_DUPLEX, WC_TX


def program(period: int = 32):
    """period = clocks per BCLK period (32 = 48.8 kHz sample rate)."""
    half = period // 2
    common = dict(period=period, t_split0=half, t_split1=half, frame_len=32, bit_order=1,
                  idle_out=0, drive_when_idle=True)
    return [
        *cell(0, data_pin=2, rx_pin=3, clk_pin=0, mode=WC_DUPLEX, sample_offset=half, **common),
        *cell(1, data_pin=1, mode=WC_TX, **common),
        (OP_LDI, "R0", 0x0001FFFE),  # WS: low = left, changes one clock before the first bit
        (OP_LDI, "R1", 0), (OP_WC_LOAD, 0, "R1"), (OP_WC_LOAD, 1, "R0"), (OP_START_WC, 0b11),
        "loop:",
        (OP_LDI, "R1", 0), (OP_WAIT_EV, EV_FIFO0_READY, 2, "@load"), (OP_FIFO_PULL, "R1", 0),
        "load:",
        (OP_WC_LOAD, 0, "R1"), (OP_WC_LOAD, 1, "R0"),
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_JMP, "ALWAYS", "@loop"),
    ]
