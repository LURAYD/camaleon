"""PS/2 host for a keyboard or mouse. P0 = CLK, P1 = DATA, both open drain.

Host side: FIFO1 returns each byte from the device, plus 0x100 if its parity or framing was
wrong. Push a byte to FIFO0 to send it. FIFO2 then returns the device's ACK bit (0 = ACK).
The device always makes the clock. Both cells follow it: WC1 receives and WC0 sends.
"""

from examples import cell
from model.chip import EV_FIFO0_READY, EV_WC0_DONE, EV_WC1_DONE
from model.isa import (
    OP_ALU, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_FIFO_PULL, OP_FIFO_PUSH, OP_JMP,
    OP_PIN_GET, OP_PIN_SET, OP_SLEEP, OP_START_WC, OP_STOP_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import CLK_EXT_FALLING, CLK_EXT_RISING, WC_RX_MATCH, WC_TX_MIMIC


def program(inhibit: int = 5000, timeout: int = 1000000):
    """inhibit = clocks that CLK is held low before sending (5000 = 100 us, the minimum)."""
    frame = dict(clk_pin=0, frame_len=11, static_mask=0b100_0000_0001, static_val=0b100_0000_0000)
    return [
        *cell(0, data_pin=1, open_drain=True, mode=WC_TX_MIMIC, clk_src=CLK_EXT_RISING, **frame),
        *cell(1, rx_pin=1, mode=WC_RX_MATCH, clk_src=CLK_EXT_FALLING, **frame),
        (OP_CRC_CFG, 1, 1, 0),  # a one-bit CRC is the parity
        "loop:",
        (OP_START_WC, 0b10), (OP_WAIT_EV, EV_FIFO0_READY | EV_WC1_DONE, 0),
        # Let the device finish the current clock. A byte that is complete by then goes first.
        "busy:", (OP_PIN_GET, "R0", 0), (OP_JMP, "Z", "@busy"),
        (OP_WC_READ, 1, "R0", "raw"), (OP_ALU, "AND", "R0", 0x400), (OP_JMP, "NZ", "@byte"),
        (OP_WAIT_EV, EV_FIFO0_READY, 2, "@byte"),
        # Send: hold CLK low, pull DATA low with the start bit, release CLK
        (OP_STOP_WC, 0b10), (OP_PIN_SET, 1, 0, 1),
        (OP_FIFO_PULL, "R0", 0), (OP_CFG_WC, "CRC", "init", 1), (OP_CRC_FEED, "R0", 8),
        (OP_CRC_READ, "R1"), (OP_ALU, "SHL", "R1", 8), (OP_ALU, "OR", "R0", "R1"),
        (OP_WC_LOAD, 0, "R0"), (OP_SLEEP, inhibit),
        (OP_START_WC, 0b01), (OP_SLEEP, 50), (OP_PIN_SET, 1, 0, 0),
        (OP_WAIT_EV, EV_WC0_DONE, timeout, "@lost"),
        (OP_PIN_GET, "R0", 1), (OP_FIFO_PUSH, "R0", 2),
        # The device answers every command. Take that byte before sending another one.
        (OP_START_WC, 0b10), (OP_WAIT_EV, EV_WC1_DONE, timeout, "@loop"), (OP_JMP, "ALWAYS", "@byte"),
        "lost:", (OP_STOP_WC, 0b01), (OP_FIFO_PUSH, 1, 2), (OP_JMP, "ALWAYS", "@loop"),
        # Received: nine payload bits with odd parity
        "byte:",
        (OP_CFG_WC, "CRC", "init", 0), (OP_WC_READ, 1, "R0", "payload"), (OP_CRC_FEED, "R0", 9),
        (OP_CRC_READ, "R1"), (OP_WC_READ, 1, "R2", "match"), (OP_ALU, "AND", "R1", "R2"),
        (OP_ALU, "XOR", "R1", 1), (OP_ALU, "SHL", "R1", 8), (OP_ALU, "AND", "R0", 0xFF),
        (OP_ALU, "OR", "R0", "R1"), (OP_FIFO_PUSH, "R0", 1), (OP_JMP, "ALWAYS", "@loop"),
    ]
