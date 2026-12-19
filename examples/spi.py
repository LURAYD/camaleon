"""SPI mode 0, MSB first. Pins: P0 = SCLK, P1 = MOSI, P2 = MISO, P3 = CS#.

controller_program(): drives SCLK and CS#, sends FIFO0 words, returns MISO bytes in FIFO1.
target_program(): follows the external SCLK, answers with FIFO0 words, returns MOSI bytes.
Verified against each other by tests/test_scenarios.py::test_spi_master_and_target.
"""

from model.chip import EV_WC0_DONE
from model.isa import (
    OP_CFG_WC, OP_DJNZ, OP_HALT, OP_JMP, OP_LDI, OP_PIN_GET, OP_PIN_SET, OP_SLEEP,
    OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import CLK_EXT_RISING, WC_DUPLEX


def controller_program(period: int = 20, n_bytes: int = 3):
    """period = clock cycles per SCLK period (20 = 2.5 MHz at 50 MHz)."""
    return [
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1 (idle)
        (OP_CFG_WC, 0, "data_pin", 1),         # MOSI
        (OP_CFG_WC, 0, "rx_pin", 2),           # MISO
        (OP_CFG_WC, 0, "clk_pin", 0),          # SCLK
        (OP_CFG_WC, 0, "clk_idle", 0),         # CPOL = 0
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),        # MSB first
        (OP_CFG_WC, 0, "period", period),
        (OP_CFG_WC, 0, "t_split0", period // 2),
        (OP_CFG_WC, 0, "t_split1", period // 2),
        (OP_CFG_WC, 0, "sample_offset", period // 2 + 4),  # allow for pad round trip
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_SLEEP, 40),                        # give the target time to arm
        (OP_PIN_SET, 0b1000, 0b0000, 0b1000),  # CS# = 0
        (OP_SLEEP, 10),
        (OP_LDI, "R0", n_bytes),
        "txrx:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@end"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_SLEEP, 12),
        (OP_DJNZ, "R0", "@txrx"),
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1
        "end:",
        (OP_HALT,),
    ]


def target_program(n_bytes: int = 3):
    return [
        (OP_CFG_WC, 0, "data_pin", 2),         # MISO out
        (OP_CFG_WC, 0, "rx_pin", 1),           # MOSI in
        (OP_CFG_WC, 0, "clk_pin", 0),          # SCLK in
        (OP_CFG_WC, 0, "clk_src", CLK_EXT_RISING),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),        # MSB first
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_LDI, "R0", n_bytes),
        "wait_cs:",
        (OP_PIN_GET, "R1", 3),                 # poll CS# until it goes low
        (OP_JMP, "NZ", "@wait_cs"),
        "tloop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@tend"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_DJNZ, "R0", "@tloop"),
        "tend:",
        (OP_HALT,),
    ]
