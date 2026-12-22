"""Quad SPI flash reader, command 0x6B (Fast Read Quad Output).
P0..P3 = IO0..IO3, P4 = CLK, P5 = CS#.

Host side: push a 24-bit address. FIFO1 returns eight bytes as four 16-bit words, one per data
line from IO0 to IO3. join() puts the bytes together.
All four wire cells start in the same clock and each one receives a line.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CALL, OP_CFG_WC, OP_FIFO_PULL, OP_JMP, OP_LDI, OP_PIN_SET, OP_RET, OP_START_WC,
    OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import WC_RX, WC_TX


def join(lanes):
    """Eight bytes from the four line words. The first nibble on the wires is the high one."""
    nibbles = [sum((lane >> i & 1) << line for line, lane in enumerate(lanes)) for i in range(15, -1, -1)]
    return bytes(a << 4 | b for a, b in zip(nibbles[::2], nibbles[1::2]))


def program(period: int = 8):
    """period = clocks per CLK period (8 = 6.25 MHz, 3.1 Mbyte/s while reading)."""
    common = dict(clk_pin=4, bit_order=1, period=period, t_split0=period // 2, t_split1=period // 2,
                  sample_offset=period - 1)
    lanes = [cell(i, rx_pin=i, mode=WC_RX, frame_len=16, **{**common, "clk_pin": 31}) for i in (1, 2, 3)]
    return [
        (OP_PIN_SET, 0b101100, 0b101100, 0b101100),  # CS#, HOLD# and WP# high
        *cell(0, data_pin=0, rx_pin=0, drive_when_idle=True, **common), *lanes[0], *lanes[1], *lanes[2],
        "loop:",
        (OP_CFG_WC, 0, "mode", WC_TX), (OP_CFG_WC, 0, "frame_len", 32),
        (OP_FIFO_PULL, "R0", 0), (OP_LDI, "R1", 0x6B000000), (OP_ALU, "OR", "R0", "R1"),
        (OP_PIN_SET, 0b100000, 0, 0b100000),
        (OP_WC_LOAD, 0, "R0"), (OP_CALL, "@run"),
        # Eight dummy clocks with the four lines released
        (OP_PIN_SET, 0b001100, 0, 0), (OP_CFG_WC, 0, "mode", WC_RX), (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CALL, "@run"),
        (OP_CFG_WC, 0, "frame_len", 16), (OP_START_WC, 0b1111), (OP_WAIT_EV, EV_WC0_DONE, 0),
        (OP_PIN_SET, 0b100000, 0b100000, 0b100000),
        *[(OP_WC_READ, i, "FIFO1", "raw") for i in range(4)],
        (OP_PIN_SET, 0b001100, 0b001100, 0b001100),
        (OP_JMP, "ALWAYS", "@loop"),
        "run:", (OP_START_WC, 1), (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_RET,),
    ]
