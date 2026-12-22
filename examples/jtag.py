"""JTAG (IEEE 1149.1) shift engine. P0 = TCK, P1 = TMS, P2 = TDI, P3 = TDO.

Host side: for each shift push the number of bits (1 to 32), the TMS bits and the TDI
bits, first bit in bit 0. FIFO1 returns the TDO bits. Any scan is a list of such shifts.
WC0 moves TDI, TDO and TCK. WC1 starts in the same clock and drives TMS.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_CFG_WC, OP_FIFO_PULL, OP_JMP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import WC_DUPLEX, WC_TX


def program(period: int = 20):
    """period = clocks per TCK period (20 = 2.5 MHz)."""
    half = period // 2
    common = dict(period=period, t_split0=half, t_split1=half, drive_when_idle=True)
    return [
        *cell(0, data_pin=2, rx_pin=3, clk_pin=0, mode=WC_DUPLEX, sample_offset=half, **common),
        *cell(1, data_pin=1, mode=WC_TX, **common),
        "loop:",
        (OP_FIFO_PULL, "R0", 0),
        (OP_CFG_WC, 0, "frame_len", "R0"), (OP_CFG_WC, 1, "frame_len", "R0"),
        (OP_WC_LOAD, 1, "FIFO0"), (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b11), (OP_WAIT_EV, EV_WC0_DONE, 0),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_JMP, "ALWAYS", "@loop"),
    ]
