"""CAN 2.0A data frame transmitter with eight data bytes. P0 = TXD, P8 = RXD (0 = dominant).

Host side: push the 19 header bits (see header()) and the data as two big-endian words.
FIFO2 returns the level of the ACK slot: 0 = another node acknowledged the frame.
The CRC unit computes the CRC-15 and the cell inserts the stuff bits.
Not covered: arbitration loss, error frames and retransmission.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_FIFO_PULL, OP_FIFO_PUSH, OP_JMP,
    OP_LDI, OP_PIN_GET, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD,
)
from model.wire_cell import WC_TX

STUFF_CAN = 0b0101  # the opposite bit after five equal bits


def header(identifier, length=8):
    """SOF, 11-bit identifier, RTR, IDE and r0 (all 0), data length."""
    return identifier << 7 | length


def program(period: int = 100):
    """period = clocks per bit (100 = 500 kbit/s, 50 = 1 Mbit/s)."""
    def move(dst, src):
        return [(OP_LDI, dst, 0), (OP_ALU, "ADD", dst, src)]

    return [
        *cell(0, data_pin=0, drive_when_idle=True, mode=WC_TX, bit_order=1, period=period, stuff=STUFF_CAN),
        (OP_CRC_CFG, 15, 0x4599, 0),
        "loop:",
        (OP_CFG_WC, 0, "frame_len", 32), (OP_CFG_WC, "CRC", "init", 0),
        (OP_FIFO_PULL, "R0", 0), (OP_FIFO_PULL, "R1", 0), (OP_FIFO_PULL, "R2", 0),
        (OP_CRC_FEED, "R0", 19), (OP_CRC_FEED, "R1", 32), (OP_CRC_FEED, "R2", 32),
        # 19 + 64 + 15 = 98 bits: three chained 32-bit frames and one of two bits
        *move("R3", "R1"), (OP_ALU, "SHR", "R3", 19), (OP_ALU, "SHL", "R0", 13), (OP_ALU, "OR", "R0", "R3"),
        (OP_WC_LOAD, 0, "R0"), (OP_START_WC, 1),
        *move("R3", "R2"), (OP_ALU, "SHR", "R3", 19), (OP_ALU, "SHL", "R1", 13), (OP_ALU, "OR", "R1", "R3"),
        (OP_WC_LOAD, 0, "R1"),
        (OP_CRC_READ, "R0"),
        *move("R3", "R0"), (OP_ALU, "SHR", "R3", 2), (OP_ALU, "SHL", "R2", 13),
        (OP_ALU, "OR", "R2", "R3"), (OP_WC_LOAD, 0, "R2"),
        # The last two bits are stored at both ends of the word. Their first bit then has the
        # same value before and after the frame length changes.
        *move("R3", "R0"), (OP_ALU, "SHL", "R3", 30), (OP_ALU, "OR", "R0", "R3"),
        (OP_WC_LOAD, 0, "R0"),
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_CFG_WC, 0, "frame_len", 2), (OP_WAIT_EV, EV_WC0_DONE, 0),
        # The line is recessive from here on. Skip the CRC delimiter and read the ACK slot.
        (OP_SLEEP, period * 8 // 5), (OP_PIN_GET, "R0", 8), (OP_FIFO_PUSH, "R0", 2),
        (OP_SLEEP, 12 * period),  # ACK delimiter, end of frame, intermission
        (OP_JMP, "ALWAYS", "@loop"),
    ]
