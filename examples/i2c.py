"""I2C controller write with open-drain pins and clock stretching. P0 = SCL, P1 = SDA.

Sends START, the FIFO0 bytes (address byte first), reads the ACK after each byte
into FIFO2 (0 = ACK, 1 = NACK), then STOP. SCL waits while a target holds it low.
Verified by tests/test_scenarios.py::test_i2c_master_with_clock_stretching.
"""

from model.chip import EV_WC0_DONE
from model.isa import (
    OP_CFG_WC, OP_DJNZ, OP_HALT, OP_LDI, OP_PIN_SET, OP_SLEEP, OP_START_WC, OP_WAIT_EV,
    OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import CLK_INTERNAL_STRETCH, WC_RX, WC_TX


def write_program(period: int = 120, n_bytes: int = 2):
    """period = clock cycles per SCL period (120 = ~416 kHz at 50 MHz)."""
    return [
        (OP_CFG_WC, 0, "data_pin", 1),        # SDA
        (OP_CFG_WC, 0, "rx_pin", 1),
        (OP_CFG_WC, 0, "clk_pin", 0),         # SCL
        (OP_CFG_WC, 0, "open_drain", True),
        (OP_CFG_WC, 0, "clk_open_drain", True),
        (OP_CFG_WC, 0, "clk_idle", 0),        # SCL low first half, released second half
        (OP_CFG_WC, 0, "clk_src", CLK_INTERNAL_STRETCH),
        (OP_CFG_WC, 0, "bit_order", 1),       # MSB first
        (OP_CFG_WC, 0, "period", period),
        (OP_CFG_WC, 0, "t_split0", period // 2),
        (OP_CFG_WC, 0, "t_split1", period // 2),
        (OP_CFG_WC, 0, "sample_offset", (period * 3) // 4),
        # Bus idle: release SCL and SDA (pulled high)
        (OP_PIN_SET, 0b11, 0b00, 0b00),
        (OP_SLEEP, 20),
        # START: SDA low while SCL is high, then SCL low
        (OP_PIN_SET, 0b11, 0b00, 0b10),
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 20),
        (OP_LDI, "R0", n_bytes),
        "byte_loop:",
        (OP_PIN_SET, 0b11, 0b00, 0b01),       # hold SCL low between wire-cell bursts
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        # Ninth clock: read the ACK bit
        (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_CFG_WC, 0, "frame_len", 1),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        (OP_WC_READ, 0, "FIFO2", "payload"),
        (OP_DJNZ, "R0", "@byte_loop"),
        "stop:",
        # STOP: SDA low, release SCL, then release SDA
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 30),
        (OP_PIN_SET, 0b11, 0b00, 0b10),
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b00),
        (OP_SLEEP, 10),
        (OP_HALT,),
    ]
