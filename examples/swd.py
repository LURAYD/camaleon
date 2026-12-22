"""ARM Serial Wire Debug host. P0 = SWCLK, P1 = SWDIO.

The program first sends the line reset and the JTAG-to-SWD switch sequence. It sends them again
if a request gets no answer. The target then expects a read of DPIDR.
Host side: push the request byte (0xA5 reads DPIDR), then the data word if it is a write.
FIFO1 returns the word of each read. FIFO2 returns ACK (1 = OK, 2 = WAIT, 4 = FAULT,
7 = no answer) and adds 8 if the parity of a read was wrong.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CALL, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_FIFO_PULL, OP_FIFO_PUSH,
    OP_JMP, OP_LDI, OP_RET, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD, OP_WC_READ,
)
from model.wire_cell import WC_RX, WC_TX


def program(period: int = 20):
    """period = clocks per SWCLK period (20 = 2.5 MHz)."""
    half = period // 2

    def send(bits, reg):
        return [(OP_CFG_WC, 0, "frame_len", bits), (OP_WC_LOAD, 0, reg), (OP_CALL, "@run")]

    def receive(bits, reg):
        return [(OP_CFG_WC, 0, "frame_len", bits), (OP_CALL, "@run"), (OP_WC_READ, 0, reg, "raw")]

    return [
        # The target changes SWDIO after the rising edge, so sample just before it.
        *cell(0, data_pin=1, rx_pin=1, clk_pin=0, mode=WC_TX, idle_out=0, drive_when_idle=True,
              period=period, t_split0=half, t_split1=half, sample_offset=half),
        (OP_CRC_CFG, 1, 1, 0),  # a one-bit CRC is the parity
        "connect:", (OP_LDI, "R0", 0xFFFFFFFF), (OP_LDI, "R1", 0xE79E), (OP_LDI, "R2", 0),
        *send(32, "R0"), *send(32, "R0"), *send(16, "R1"), *send(32, "R0"), *send(32, "R0"), *send(8, "R2"),
        "loop:",
        (OP_FIFO_PULL, "R0", 0), (OP_CFG_WC, "CRC", "init", 0),
        *send(8, "R0"), (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_ALU, "AND", "R0", 4), (OP_JMP, "Z", "@write"),
        *receive(4, "R1"), (OP_ALU, "SHR", "R1", 1),   # turnaround, ACK
        (OP_ALU, "CMP", "R1", 1), (OP_JMP, "NZ", "@refused"),
        *receive(32, "R2"), (OP_FIFO_PUSH, "R2", 1), (OP_CRC_FEED, "R2", 32),
        *receive(2, "R3"),                             # parity, turnaround
        (OP_CRC_READ, "R2"), (OP_ALU, "XOR", "R2", "R3"), (OP_ALU, "AND", "R2", 1),
        (OP_ALU, "SHL", "R2", 3), (OP_ALU, "OR", "R1", "R2"),
        "done:", (OP_FIFO_PUSH, "R1", 2), (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_ALU, "CMP", "R1", 7), (OP_JMP, "Z", "@connect"), (OP_JMP, "ALWAYS", "@loop"),
        "refused:", (OP_CFG_WC, 0, "frame_len", 1), (OP_CALL, "@run"), (OP_JMP, "ALWAYS", "@done"),
        "write:",
        *receive(5, "R1"), (OP_ALU, "SHR", "R1", 1), (OP_ALU, "AND", "R1", 7),  # turnaround, ACK, turnaround
        (OP_FIFO_PULL, "R2", 0), (OP_ALU, "CMP", "R1", 1), (OP_JMP, "NZ", "@done"),
        (OP_CRC_FEED, "R2", 32), (OP_CRC_READ, "R3"), (OP_CFG_WC, 0, "mode", WC_TX),
        *send(32, "R2"), *send(1, "R3"), (OP_JMP, "ALWAYS", "@done"),
        "run:", (OP_START_WC, 1), (OP_WAIT_EV, EV_WC0_DONE, 0), (OP_RET,),
    ]
