"""MDIO, the Ethernet PHY management bus (IEEE 802.3 clause 22). P0 = MDC, P1 = MDIO.

Host side: push one 32-bit frame per access (see read() and write()). The program adds the
32-bit preamble. FIFO1 returns 18 bits per read: the turnaround and the register. Bit 16 is 0
if the PHY answered. Writes return nothing.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CFG_WC, OP_FIFO_PULL, OP_JMP, OP_LDI, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD,
    OP_WC_READ,
)
from model.wire_cell import WC_RX, WC_TX


def read(phy, reg):
    return 0b0110 << 28 | phy << 23 | reg << 18


def write(phy, reg, value):
    return 0b0101 << 28 | phy << 23 | reg << 18 | 0b10 << 16 | value


def program(period: int = 20):
    """period = clocks per MDC period (20 = 2.5 MHz, the limit of the standard)."""
    half = period // 2
    done = (OP_WAIT_EV, EV_WC0_DONE, 0)
    return [
        # The PHY may take 300 ns after the rising edge, so sample just before the next one.
        *cell(0, data_pin=1, rx_pin=1, clk_pin=0, drive_when_idle=True, bit_order=1, period=period,
              t_split0=half, t_split1=half, sample_offset=half),
        "loop:",
        (OP_FIFO_PULL, "R0", 0), (OP_LDI, "R1", 0xFFFFFFFF),
        (OP_CFG_WC, 0, "mode", WC_TX), (OP_CFG_WC, 0, "frame_len", 32),
        (OP_WC_LOAD, 0, "R1"), (OP_START_WC, 1),
        (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R0"), (OP_ALU, "SHR", "R1", 28),
        (OP_ALU, "CMP", "R1", 0b0110), (OP_JMP, "Z", "@read"),
        (OP_WC_LOAD, 0, "R0"), done, done, (OP_JMP, "ALWAYS", "@loop"),
        "read:",
        done, (OP_CFG_WC, 0, "frame_len", 14), (OP_ALU, "SHR", "R0", 18), (OP_WC_LOAD, 0, "R0"),
        (OP_START_WC, 1), done,
        (OP_CFG_WC, 0, "mode", WC_RX), (OP_CFG_WC, 0, "frame_len", 18), (OP_START_WC, 1), done,
        (OP_WC_READ, 0, "FIFO1", "raw"),
        (OP_SLEEP, period),  # let the PHY release the line
        (OP_JMP, "ALWAYS", "@loop"),
    ]
