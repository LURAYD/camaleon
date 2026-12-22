"""MIL-STD-1553B bus controller, 1 Mbit/s: sends a receive command with its data words and
checks the status word of the remote terminal. P0 / P1 = transmitter (+ / -), P8 = receiver (+).

Host side: push the command word, then as many data words as its count field says.
FIFO1 returns the status word (0 if there was no answer). FIFO2 returns 0 if its sync,
Manchester code and parity were right.
WC0 and WC1 send the word on the two lines in opposite phase. The firmware times the syncs.
"""

from examples import cell
from model.chip import EV_WC0_DONE
from model.isa import (
    OP_ALU, OP_CALL, OP_CFG_WC, OP_CRC_CFG, OP_CRC_FEED, OP_CRC_READ, OP_DJNZ, OP_FIFO_PULL,
    OP_FIFO_PUSH, OP_JMP, OP_LDI, OP_PIN_SET, OP_RET, OP_SLEEP, OP_START_WC, OP_WAIT_EV, OP_WC_LOAD,
    OP_WC_READ,
)
from model.wire_cell import LUT_MANCHESTER_8023, RX_ENC_MANCHESTER, RX_START_RISING, WC_RX, WC_TX

HIGH, LOW, OFF = (OP_PIN_SET, 3, 1, 3), (OP_PIN_SET, 3, 2, 3), (OP_PIN_SET, 3, 0, 3)


def command(terminal, subaddress, words):
    """Command word: the terminal receives this many data words (1 to 31)."""
    return terminal << 11 | subaddress << 5 | words


def program(period: int = 50):
    """period = clocks per bit (50 = 1 Mbit/s, the only rate of the standard)."""
    half_sync = period * 3 // 2
    wave = dict(bit_order=1, period=period, t_split0=period // 2, t_split1=period // 2)
    word = [(OP_WC_LOAD, 0, "R1"), (OP_WC_LOAD, 1, "R1")]
    return [
        # In 1553 a one goes from high to low, the opposite of IEEE 802.3.
        *cell(0, data_pin=0, lut4=LUT_MANCHESTER_8023 ^ 0xFFFF, rx_pin=8, rx_enc=RX_ENC_MANCHESTER,
              rx_start_edge=RX_START_RISING, sample_offset=period * 3 // 4, **wave),
        *cell(1, data_pin=1, mode=WC_TX, lut4=LUT_MANCHESTER_8023, frame_len=17, **wave),
        (OP_CRC_CFG, 1, 1, 0),  # a one-bit CRC is the parity
        OFF,
        "loop:",
        (OP_CFG_WC, 0, "mode", WC_TX), (OP_CFG_WC, 0, "frame_len", 17),
        (OP_FIFO_PULL, "R1", 0), (OP_LDI, "R2", 31), (OP_ALU, "AND", "R2", "R1"), (OP_CALL, "@parity"), *word,
        # Command sync: high, then low
        HIGH, (OP_SLEEP, half_sync - 1), LOW, (OP_SLEEP, half_sync - 1), (OP_START_WC, 3),
        "data:",
        LOW,  # first half of the data sync, visible as soon as the cells finish
        (OP_FIFO_PULL, "R1", 0), (OP_CALL, "@parity"), (OP_WAIT_EV, EV_WC0_DONE, 0), *word,
        (OP_SLEEP, half_sync - 4), HIGH, (OP_SLEEP, half_sync - 1), (OP_START_WC, 3),
        (OP_DJNZ, "R2", "@data"),
        OFF, (OP_WAIT_EV, EV_WC0_DONE, 0),
        # Status word: three bit times of sync, 16 bits and parity. The sync breaks the Manchester
        # rule in exactly two of its three bit times.
        (OP_CFG_WC, 0, "mode", WC_RX), (OP_CFG_WC, 0, "frame_len", 20), (OP_START_WC, 1),
        (OP_WAIT_EV, EV_WC0_DONE, 34 * period, "@silent"),
        (OP_WC_READ, 0, "R0", "raw"), (OP_WC_READ, 0, "R2", "errors"), (OP_ALU, "XOR", "R2", 2),
        (OP_CFG_WC, "CRC", "init", 0), (OP_CRC_FEED, "R0", 17), (OP_CRC_READ, "R1"), (OP_ALU, "OR", "R2", "R1"),
        (OP_ALU, "SHR", "R0", 1), (OP_LDI, "R1", 0), (OP_ALU, "ADD", "R1", "R0"), (OP_ALU, "SHR", "R1", 16),
        (OP_ALU, "XOR", "R1", 0b100), (OP_ALU, "OR", "R2", "R1"),
        (OP_LDI, "R1", 0xFFFF), (OP_ALU, "AND", "R0", "R1"), (OP_ALU, "XOR", "R0", "R1"),
        (OP_FIFO_PUSH, "R0", 1), (OP_FIFO_PUSH, "R2", 2), (OP_SLEEP, 4 * period), (OP_JMP, "ALWAYS", "@loop"),
        "silent:", (OP_FIFO_PUSH, 0, 1), (OP_FIFO_PUSH, 1, 2), (OP_JMP, "ALWAYS", "@loop"),
        "parity:",  # append the odd parity bit to R1
        (OP_CFG_WC, "CRC", "init", 1), (OP_CRC_FEED, "R1", 16), (OP_CRC_READ, "R0"),
        (OP_ALU, "SHL", "R1", 1), (OP_ALU, "OR", "R1", "R0"), (OP_RET,),
    ]
