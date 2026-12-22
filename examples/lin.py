"""LIN 2.x commander reading a responder. P0 = TXD, P8 = RXD (through a LIN transceiver).

Host side: push identifier | data length << 8. FIFO1 returns the data bytes and the checksum.
FIFO2 returns the folded sum of the frame: 0xFF = the enhanced checksum is right,
0 = the response did not arrive or stopped early.
The firmware sends the break, the sync byte and the identifier with its two parity bits.
"""

from examples import cell
from model.chip import EV_WC0_DONE, EV_WC1_DONE
from model.isa import (
    OP_ALU, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_DJNZ, OP_FIFO_PULL, OP_FIFO_PUSH,
    OP_JMP, OP_LDI, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import RX_START_FALLING, WC_RX_MATCH, WC_TX, WC_TX_MIMIC


def program(period: int = 2604):
    """period = clocks per bit (2604 = 19200 bit/s)."""
    def parity(reg, mask, init):
        return [(OP_LDI, reg, mask), (OP_ALU, "AND", reg, "R2"), (OP_CFG_WC, "CRC", "init", init),
                (OP_CRC_FEED, reg, 6), (OP_CRC_READ, reg)]

    # A right frame adds up to a multiple of 255. Adding the carries once then gives 0xFF.
    fold = [(OP_LDI, "R0", 0), (OP_ALU, "ADD", "R0", "R1"), (OP_ALU, "SHR", "R0", 8),
            (OP_ALU, "AND", "R1", 0xFF), (OP_ALU, "ADD", "R1", "R0")]
    done = (OP_WAIT_EV, EV_WC0_DONE, 0)
    return [
        *cell(0, data_pin=0, drive_when_idle=True, period=period, static_mask=0x201, static_val=0x200),
        # Start bit and data only: the stop bit is left as margin for a faster responder.
        *cell(1, rx_pin=8, mode=WC_RX_MATCH, period=period, sample_offset=period // 2,
              rx_start_edge=RX_START_FALLING, frame_len=9, static_mask=1, static_val=0),
        (OP_CRC_CFG, 1, 1, 0),  # a one-bit CRC is the parity
        "loop:",
        (OP_FIFO_PULL, "R2", 0),
        *parity("R1", 0x17, 0), (OP_ALU, "SHL", "R1", 6),  # P0 = ID0 ^ ID1 ^ ID2 ^ ID4
        *parity("R0", 0x3A, 1), (OP_ALU, "SHL", "R0", 7),  # P1 = not (ID1 ^ ID3 ^ ID4 ^ ID5)
        (OP_ALU, "OR", "R1", "R0"), (OP_LDI, "R0", 0x3F), (OP_ALU, "AND", "R0", "R2"), (OP_ALU, "OR", "R1", "R0"),
        (OP_ALU, "SHR", "R2", 8), (OP_ALU, "ADD", "R2", 1),
        # Break: 13 bits low and one high. Then sync and protected identifier.
        (OP_CFG_WC, 0, "mode", WC_TX), (OP_CFG_WC, 0, "frame_len", 14),
        (OP_LDI, "R0", 0x2000), (OP_WC_LOAD, 0, "R0"), (OP_START_WC, 1), done,
        (OP_CFG_WC, 0, "mode", WC_TX_MIMIC), (OP_CFG_WC, 0, "frame_len", 10),
        (OP_LDI, "R0", 0x55), (OP_WC_LOAD, 0, "R0"), (OP_START_WC, 1), (OP_WC_LOAD, 0, "R1"), done, done,
        # Response. R1 adds up the identifier, the data and the checksum.
        "byte:",
        (OP_START_WC, 2), (OP_WAIT_EV, EV_WC1_DONE, 30 * period, "@silent"),
        (OP_WC_READ, 1, "R0", "payload"), (OP_FIFO_PUSH, "R0", 1), (OP_ALU, "ADD", "R1", "R0"),
        (OP_DJNZ, "R2", "@byte"),
        *fold, "end:", (OP_FIFO_PUSH, "R1", 2),
        (OP_SLEEP, 2 * period), (OP_JMP, "ALWAYS", "@loop"),  # let the last stop bit finish
        "silent:", (OP_LDI, "R1", 0), (OP_JMP, "ALWAYS", "@end"),
    ]
