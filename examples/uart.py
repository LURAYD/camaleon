"""UART 8N1 full duplex: WC0 transmits on P0 while WC1 receives on P8.

Host side: push one byte per word to FIFO0; read received bytes from FIFO1
and one framing flag per byte from FIFO2 (1 = start/stop bits correct).
Verified by tests/test_scenarios.py::test_uart_full_duplex_and_drift.
"""

from model.chip import EV_WC0_DONE, EV_WC1_DONE
from model.isa import (
    OP_CFG_WC, OP_DJNZ, OP_HALT, OP_LDI, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import LUT_NRZ, PIN_NONE, RX_START_FALLING, WC_RX_MATCH, WC_TX_MIMIC


def program(period: int = 434, n_bytes: int = 4):
    """period = clock cycles per bit (434 = 115200 baud at 50 MHz)."""
    frame = 0b10_0000_0001  # bit 0 = start (0), bit 9 = stop (1); payload is free
    return [
        # WC0: transmitter on P0; start/stop bits are inserted from static_mask/static_val
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX_MIMIC),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", period),
        (OP_CFG_WC, 0, "t_split0", period // 2),
        (OP_CFG_WC, 0, "t_split1", period // 2),
        (OP_CFG_WC, 0, "lut4", LUT_NRZ),
        (OP_CFG_WC, 0, "frame_len", 10),
        (OP_CFG_WC, 0, "static_mask", frame),
        (OP_CFG_WC, 0, "static_val", 0b10_0000_0000),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        # WC1: receiver on P8, armed on the falling start edge, samples mid-bit
        (OP_CFG_WC, 1, "data_pin", PIN_NONE),
        (OP_CFG_WC, 1, "rx_pin", 8),
        (OP_CFG_WC, 1, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 1, "mode", WC_RX_MATCH),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", period),
        (OP_CFG_WC, 1, "sample_offset", period // 2),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 10),
        (OP_CFG_WC, 1, "static_mask", frame),
        (OP_CFG_WC, 1, "static_val", 0b10_0000_0000),
        (OP_CFG_WC, 1, "err_tol", 0),
        (OP_LDI, "R0", n_bytes),
        "loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),  # start TX and RX in the same cycle
        (OP_WAIT_EV, EV_WC0_DONE, 20000, "@done"),
        (OP_WAIT_EV, EV_WC1_DONE, 20000, "@done"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "match"),
        (OP_DJNZ, "R0", "@loop"),
        "done:",
        (OP_HALT,),
    ]
