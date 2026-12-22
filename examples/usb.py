"""USB 1.1 low-speed host: one SETUP transaction. P0 = D+, P1 = D-.

Host side: push the address word (address | endpoint << 7) and the eight setup
bytes as two little-endian words. FIFO1 returns the handshake packet as received,
sync included (0xD280 = ACK), or 0 if the device did not answer.
The firmware adds sync, PIDs, CRC-5, CRC-16 and the end of packet. The cells do the
NRZI coding and bit stuffing: WC0 drives D+ and WC1 the same bits on D-.
"""

from examples import cell
from model.chip import EV_WC0_DONE, EV_WC2_DONE
from model.isa import (
    OP_ALU, OP_CALL, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_FIFO_PULL, OP_FIFO_PUSH, OP_JMP,
    OP_LDI, OP_PIN_SET, OP_RET, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import LUT_NRZI, RX_ENC_NRZI, RX_START_RISING, WC_RX, WC_TX

SE0, J, RELEASE = (OP_PIN_SET, 3, 0, 3), (OP_PIN_SET, 3, 2, 3), (OP_PIN_SET, 3, 0, 0)
STUFF_USB = 0b1110  # a 0 after six 1s


def program(period: int = 33):
    """period = clocks per bit (33 = 1.515 Mbit/s, 1 % above nominal; the limit is 1.5 %)."""
    tx = dict(mode=WC_TX, lut4=LUT_NRZI, stuff=STUFF_USB, period=period, frame_len=32)
    return [
        *cell(0, data_pin=0, idle_out=0, **tx),
        *cell(1, data_pin=1, idle_out=1, **tx),
        *cell(2, rx_pin=0, idle_out=0, mode=WC_RX, rx_enc=RX_ENC_NRZI, period=period,
              sample_offset=period // 2, rx_start_edge=RX_START_RISING, frame_len=16),
        "loop:",
        # Token: sync 80, PID 2D, address and endpoint, CRC-5
        (OP_CRC_CFG, 5, 0x05, 0x1F, True, True, 0x1F),
        (OP_FIFO_PULL, "R0", 0), (OP_CRC_FEED, "R0", 11), (OP_CRC_READ, "R3"),
        (OP_ALU, "SHL", "R3", 11), (OP_ALU, "ADD", "R0", "R3"),
        (OP_ALU, "SHL", "R0", 16), (OP_ALU, "ADD", "R0", 0x2D80),
        (OP_FIFO_PULL, "R1", 0), (OP_FIFO_PULL, "R2", 0),
        (OP_WC_LOAD, 0, "R0"), (OP_WC_LOAD, 1, "R0"), (OP_START_WC, 0b11),
        SE0,  # hidden while the cells drive, so it appears exactly when they finish
        (OP_CRC_CFG, 16, 0x8005, 0xFFFF, True, True, 0xFFFF),
        (OP_CRC_FEED, "R1", 32), (OP_CRC_FEED, "R2", 32), (OP_CRC_READ, "R0"),
        (OP_CALL, "@end"), (OP_SLEEP, 2 * period),
        # Data: sync 80, PID C3, eight bytes, CRC-16, as three chained 32-bit frames
        (OP_LDI, "R3", 0), (OP_ALU, "ADD", "R3", "R1"),
        (OP_ALU, "SHL", "R3", 16), (OP_ALU, "ADD", "R3", 0xC380),
        (OP_WC_LOAD, 0, "R3"), (OP_WC_LOAD, 1, "R3"), (OP_START_WC, 0b11), SE0,
        (OP_ALU, "SHR", "R1", 16), (OP_LDI, "R3", 0), (OP_ALU, "ADD", "R3", "R2"),
        (OP_ALU, "SHL", "R3", 16), (OP_ALU, "OR", "R1", "R3"),
        (OP_WC_LOAD, 0, "R1"), (OP_WC_LOAD, 1, "R1"),
        (OP_ALU, "SHR", "R2", 16), (OP_ALU, "SHL", "R0", 16), (OP_ALU, "OR", "R2", "R0"),
        (OP_WC_LOAD, 0, "R2"), (OP_WC_LOAD, 1, "R2"),  # waits for the second frame to start
        (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_CALL, "@end"),
        # Handshake from the device
        (OP_START_WC, 0b100), (OP_WAIT_EV, EV_WC2_DONE, 40 * period, "@silent"),
        (OP_WC_READ, 2, "FIFO1", "raw"),
        (OP_SLEEP, 7 * period),  # its end of packet and the gap before the next token
        (OP_JMP, "ALWAYS", "@loop"),
        "silent:", (OP_FIFO_PUSH, 0, 1), (OP_JMP, "ALWAYS", "@loop"),
        # End of packet: two bit times of SE0, one of J, then release the bus
        "end:", (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_SLEEP, 2 * period - 2),
        J, (OP_SLEEP, period - 1), RELEASE, (OP_RET,),
    ]
