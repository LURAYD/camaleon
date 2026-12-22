"""HDLC framing transmitter (ISO 13239, used by X.25, AX.25 and PPP). P0 = TXD, P1 = TXC.

Host side: push the number of bytes, then the bytes (address, control, data).
The firmware sends the opening flag, the bytes, the FCS-16 and the closing flag with no gap.
FIFO2 returns 1 when the frame is out. The host must keep FIFO0 fed during a frame.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_DJNZ, OP_FIFO_PULL, OP_FIFO_PUSH,
    OP_JMP, OP_LDI, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD,
)
from model.wire_cell import WC_TX

STUFF_HDLC = 0b1101  # a 0 after five 1s


def program(period: int = 50):
    """period = clocks per bit (50 = 1 Mbit/s)."""
    return [
        *cell(0, data_pin=0, clk_pin=1, drive_when_idle=True, mode=WC_TX, frame_len=8, period=period,
              t_split0=period // 2, t_split1=period // 2),
        (OP_CRC_CFG, 16, 0x1021, 0xFFFF, True, True, 0xFFFF), (OP_LDI, "R2", 0x7E),
        "loop:",
        (OP_CFG_WC, "CRC", "init", 0xFFFF),
        (OP_FIFO_PULL, "R0", 0), (OP_FIFO_PULL, "R1", 0),
        # Flags are not stuffed. Turn stuffing on near the end of the opening flag, when too
        # few ones are left to trigger it.
        (OP_WC_LOAD, 0, "R2"), (OP_START_WC, 1), (OP_SLEEP, period * 11 // 2), (OP_CFG_WC, 0, "stuff", STUFF_HDLC),
        (OP_JMP, "ALWAYS", "@first"),
        "byte:", (OP_FIFO_PULL, "R1", 0),
        "first:", (OP_CRC_FEED, "R1", 8), (OP_WC_LOAD, 0, "R1"), (OP_DJNZ, "R0", "@byte"),
        (OP_CRC_READ, "R1"), (OP_WC_LOAD, 0, "R1"), (OP_ALU, "SHR", "R1", 8), (OP_WC_LOAD, 0, "R1"),
        (OP_WC_LOAD, 0, "R2"), (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_CFG_WC, 0, "stuff", 0),
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_FIFO_PUSH, 1, 2), (OP_JMP, "ALWAYS", "@loop"),
    ]
