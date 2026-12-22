"""End-to-end cocotb RTL verification for tt_um_lurayd_camaleon (50 MHz).

Loads compiled 32-bit firmware into the IHP 512x32 SRAM via the Host SPI Slave
(ui_in[2:0], uo_out[0]) and verifies all protocol suites against the Verilog RTL.
"""

import os
import random
import sys
import zlib
from typing import List

# GATES=yes runs the tests on the gate-level netlist (see the Makefile).
GL = os.environ.get("GATES") == "yes"

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from model.chip import EV_LEARN_DONE, EV_WC0_DONE, EV_WC1_DONE
from model.affine import reply_program
from model.auto_reply import auto_reply_program
from model.host_spi import (
    CMD_AFFINE_READ,
    CMD_CTRL_WRITE,
    CMD_STATUS_READ,
    CMD_FIFO0_PUSH,
    CMD_FIFO3_PUSH,
    CMD_FIFO1_POP,
    CMD_FIFO2_POP,
    CMD_SRAM_READ,
    CMD_SRAM_WRITE,
)
from model.isa import (
    AFF_TRAIN, AFF_CHECK, AFF_RESPOND,
    OP_ALU,
    OP_APPLY_LEARN,
    OP_CFG_WC,
    OP_CRC_CFG,
    OP_CRC_FEED,
    OP_CRC_READ,
    OP_DJNZ,
    OP_FIFO_PULL,
    OP_FIFO_PUSH,
    OP_HALT,
    OP_LDI,
    OP_PIN_SET,
    OP_SLEEP,
    OP_START_LEARN,
    OP_START_WC,
    OP_WAIT_EV,
    OP_WC_LOAD,
    OP_WC_READ,
    assemble_to_words,
)
from model.wire_cell import (
    CLK_EXT_RISING,
    CLK_INTERNAL_STRETCH,
    LUT_MANCHESTER_8023,
    LUT_NRZ,
    LUT_NRZI,
    LUT_PWM_HIGH_FIRST,
    PIN_NONE,
    RX_ENC_MANCHESTER,
    RX_ENC_NRZI,
    RX_START_FALLING,
    RX_START_RISING,
    WC_DUPLEX,
    WC_RX,
    WC_RX_MATCH,
    WC_TX,
    WC_TX_MIMIC,
)


class DutHarness:
    """Drives Tiny Tapeout pads, Host SPI, and wired-AND bus resolution."""

    def __init__(self, dut, pull_levels: int = 0x7FFFF) -> None:
        self.dut = dut
        self.pull_levels = pull_levels
        self.spi_sck = 0
        self.spi_mosi = 0
        self.spi_cs_n = 1
        self.ext_out = 0
        self.ext_oe = 0

    def _apply_inputs(self) -> None:
        # Resolve P0..P7 (uio) wired-AND
        c_out = int(self.dut.uio_out.value) if self.dut.uio_out.value.is_resolvable else 0
        c_oe = int(self.dut.uio_oe.value) if self.dut.uio_oe.value.is_resolvable else 0
        uio_bus = 0
        for p in range(8):
            cd = (c_oe >> p) & 1
            ed = (self.ext_oe >> p) & 1
            cv = (c_out >> p) & 1
            ev = (self.ext_out >> p) & 1
            if cd and ed:
                v = cv & ev
            elif cd:
                v = cv
            elif ed:
                v = ev
            else:
                v = (self.pull_levels >> p) & 1
            if v:
                uio_bus |= 1 << p

        # P8..P12 on ui_in[7:3]
        p8_12 = 0
        for p in range(8, 13):
            if (self.ext_oe >> p) & 1:
                v = (self.ext_out >> p) & 1
            else:
                v = (self.pull_levels >> p) & 1
            if v:
                p8_12 |= 1 << (p - 8)

        spi_bits = ((self.spi_cs_n & 1) << 2) | ((self.spi_mosi & 1) << 1) | (self.spi_sck & 1)
        self.dut.ui_in.value = ((p8_12 & 0x1F) << 3) | spi_bits
        self.dut.uio_in.value = uio_bus

    async def reset(self, pull_levels: int = 0x7FFFF) -> None:
        self.pull_levels = pull_levels
        self.spi_sck = 0
        self.spi_mosi = 0
        self.spi_cs_n = 1
        self.ext_out = 0
        self.ext_oe = 0
        self.dut.ena.value = 1
        self.dut.rst_n.value = 0
        self.dut.ui_in.value = (((pull_levels >> 8) & 0x1F) << 3) | 0b100
        self.dut.uio_in.value = pull_levels & 0xFF
        for _ in range(6):
            await RisingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        for _ in range(10):
            self._apply_inputs()
            await RisingEdge(self.dut.clk)

    async def step(self, cycles: int = 1) -> int:
        bus = 0
        for _ in range(cycles):
            self._apply_inputs()
            await RisingEdge(self.dut.clk)
            uio_in_v = int(self.dut.uio_in.value)
            ui_in_v = int(self.dut.ui_in.value)
            uo_out_v = int(self.dut.uo_out.value)
            bus = uio_in_v | (((ui_in_v >> 3) & 0x1F) << 8) | (((uo_out_v >> 2) & 0x3F) << 13)
        return bus

    async def spi_xfer(self, tx_bytes: List[int]) -> List[int]:
        rx_bytes: List[int] = []
        self.spi_cs_n = 0
        self.spi_sck = 0
        self.spi_mosi = 0
        await self.step(4)
        for b in tx_bytes:
            rx_b = 0
            for bit_i in range(7, -1, -1):
                self.spi_mosi = (b >> bit_i) & 1
                self.spi_sck = 0
                await self.step(4)
                miso = int(self.dut.uo_out.value) & 1
                rx_b = (rx_b << 1) | miso
                self.spi_sck = 1
                await self.step(4)
            rx_bytes.append(rx_b)
        self.spi_sck = 0
        await self.step(4)
        self.spi_cs_n = 1
        await self.step(4)
        return rx_bytes

    async def load_program(self, program) -> List[int]:
        words = assemble_to_words(program)
        payload = [CMD_SRAM_WRITE, 0x00, 0x00]
        for w in words:
            payload.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
        await self.spi_xfer(payload)
        return words

    async def push_fifo0(self, val: int) -> None:
        w = val & 0xFFFFFFFF
        await self.spi_xfer([CMD_FIFO0_PUSH, (w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])

    async def pop_fifo1(self) -> int:
        r = await self.spi_xfer([CMD_FIFO1_POP, 0, 0, 0, 0])
        return (r[1] << 24) | (r[2] << 16) | (r[3] << 8) | r[4]

    async def pop_fifo2(self) -> int:
        r = await self.spi_xfer([CMD_FIFO2_POP, 0, 0, 0, 0])
        return (r[1] << 24) | (r[2] << 16) | (r[3] << 8) | r[4]

    async def start_fsm(self) -> None:
        await self.spi_xfer([CMD_CTRL_WRITE, 0x05])  # fsm_run=1, irq_en=1

    def halted(self) -> bool:
        return bool(int(self.dut.probe_halted.value))

    def irq(self) -> int:
        return (int(self.dut.uo_out.value) >> 1) & 1


@cocotb.test()
async def test_1_host_spi_and_alu(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    await h.reset()

    prog = [
        (OP_FIFO_PULL, "R0", 0),
        (OP_ALU, "XOR", "R0", 0xA5A5),
        (OP_FIFO_PUSH, "R0", 1),
        (OP_HALT,),
    ]
    words = await h.load_program(prog)
    rb = await h.spi_xfer([CMD_SRAM_READ, 0, 0, 0, 0, 0, 0])
    rb0 = (rb[3] << 24) | (rb[4] << 16) | (rb[5] << 8) | rb[6]
    assert rb0 == words[0], f"SRAM readback {hex(rb0)} != {hex(words[0])}"

    await h.push_fifo0(0x12345678)
    await h.start_fsm()
    for _ in range(100):
        await h.step(1)
        if h.halted():
            break
    assert h.halted() and h.irq() == 1
    res = await h.pop_fifo1()
    assert res == (0x12345678 ^ 0xA5A5), f"Result {hex(res)} != 0x1234f3dd"


@cocotb.test()
async def test_2_uart_full_duplex_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    period = 100  # 500 kbaud @ 50 MHz for fast RTL sim
    prog = [
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX_MIMIC),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", period),
        (OP_CFG_WC, 0, "t_split0", period // 2),
        (OP_CFG_WC, 0, "t_split1", period // 2),
        (OP_CFG_WC, 0, "lut4", LUT_NRZ),
        (OP_CFG_WC, 0, "frame_len", 10),
        (OP_CFG_WC, 0, "static_mask", 0b10_0000_0001),
        (OP_CFG_WC, 0, "static_val",  0b10_0000_0000),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 1, "data_pin", PIN_NONE),
        (OP_CFG_WC, 1, "rx_pin", 8),
        (OP_CFG_WC, 1, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 1, "mode", WC_RX_MATCH),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", period),
        (OP_CFG_WC, 1, "sample_offset", period // 2),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 10),
        (OP_CFG_WC, 1, "static_mask", 0b10_0000_0001),
        (OP_CFG_WC, 1, "static_val",  0b10_0000_0000),
        (OP_CFG_WC, 1, "err_tol", 0),
        (OP_LDI, "R0", 2),
        "loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@done"),
        (OP_WAIT_EV, EV_WC1_DONE, 5000, "@done"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "match"),
        (OP_DJNZ, "R0", "@loop"),
        "done:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    tx_bytes = [0x55, 0xA3]
    rx_bytes = [0x4A, 0x53]
    for b in tx_bytes:
        await h.push_fifo0(b)
    await h.start_fsm()

    ext_bit_clks = int(round(period * 1.02))  # +2% baud drift
    rx_wave = [1] * 80
    for b in rx_bytes:
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            rx_wave.extend([bit] * ext_bit_clks)
        rx_wave.extend([1] * (ext_bit_clks * 2))

    tx_trace = []
    for cyc in range(4500):
        v8 = rx_wave[cyc] if cyc < len(rx_wave) else 1
        h.ext_out = v8 << 8
        h.ext_oe = 1 << 8
        bus = await h.step(1)
        tx_trace.append(bus & 1)
        if h.halted():
            break

    assert h.halted()
    assert [await h.pop_fifo1(), await h.pop_fifo1()] == rx_bytes
    assert [await h.pop_fifo2(), await h.pop_fifo2()] == [1, 1]

    decoded_tx = []
    idx = 1
    while idx < len(tx_trace) - 10 * period:
        if tx_trace[idx - 1] == 1 and tx_trace[idx] == 0:
            val = 0
            for bi in range(8):
                if tx_trace[idx + period // 2 + (bi + 1) * period]:
                    val |= 1 << bi
            decoded_tx.append(val)
            idx += 9 * period + period // 2
        else:
            idx += 1
    assert decoded_tx == tx_bytes, f"UART TX {decoded_tx} != {tx_bytes}"


@cocotb.test()
async def test_3_spi_master_and_i2c_clock_stretch_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    # I2C Master with 250-cycle clock stretching (P0=SCL, P1=SDA)
    i2c_period = 120
    prog = [
        (OP_CFG_WC, 0, "data_pin", 1),
        (OP_CFG_WC, 0, "rx_pin", 1),
        (OP_CFG_WC, 0, "clk_pin", 0),
        (OP_CFG_WC, 0, "open_drain", True),
        (OP_CFG_WC, 0, "clk_open_drain", True),
        (OP_CFG_WC, 0, "clk_idle", 0),
        (OP_CFG_WC, 0, "clk_src", CLK_INTERNAL_STRETCH),
        (OP_CFG_WC, 0, "bit_order", 1),
        (OP_CFG_WC, 0, "period", i2c_period),
        (OP_CFG_WC, 0, "t_split0", i2c_period // 2),
        (OP_CFG_WC, 0, "t_split1", i2c_period // 2),
        (OP_CFG_WC, 0, "sample_offset", (i2c_period * 3) // 4),
        (OP_PIN_SET, 0b11, 0b00, 0b00),
        (OP_SLEEP, 20),
        (OP_PIN_SET, 0b11, 0b00, 0b10),
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 20),
        (OP_LDI, "R0", 2),
        "byte_loop:",
        (OP_PIN_SET, 0b11, 0b00, 0b01),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_CFG_WC, 0, "frame_len", 1),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        (OP_WC_READ, 0, "FIFO2", "payload"),
        (OP_DJNZ, "R0", "@byte_loop"),
        "stop:",
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 30),
        (OP_PIN_SET, 0b11, 0b00, 0b10),
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b00),
        (OP_SLEEP, 10),
        (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.push_fifo0(0xA0)
    await h.push_fifo0(0x5C)
    await h.start_fsm()

    prev_scl, prev_sda = 1, 1
    in_txn = False
    slave_bit = 0
    slave_byte = 0
    slave_bytes = []
    stretch_cnt = 0
    stretched_once = False
    ack_drive_sda = False
    seen_start = False
    seen_stop = False

    scl_log = []
    for cyc in range(6000):
        bus = await h.step(1)
        scl = bus & 1
        sda = (bus >> 1) & 1

        if prev_scl == 1 and scl == 1:
            if prev_sda == 1 and sda == 0:
                in_txn = True
                seen_start = True
                slave_bit = 0
                slave_byte = 0
            elif prev_sda == 0 and sda == 1:
                in_txn = False
                seen_stop = True

        if in_txn and prev_scl == 0 and scl == 1:
            scl_log.append((cyc, sda, slave_bit, stretch_cnt))
            if len(slave_bytes) == 1 and slave_bit == 3 and not stretched_once:
                stretch_cnt = 250
                stretched_once = True
            elif stretch_cnt == 0:
                if slave_bit < 8:
                    slave_byte = (slave_byte << 1) | sda
                    slave_bit += 1
                else:
                    slave_bytes.append(slave_byte)
                    slave_bit = 0
                    slave_byte = 0

        if in_txn and prev_scl == 1 and scl == 0:
            ack_drive_sda = (slave_bit == 8)

        ext_oe = 0
        if stretch_cnt > 0:
            ext_oe |= 0b01
            stretch_cnt -= 1
        if ack_drive_sda:
            ext_oe |= 0b10
        h.ext_out = 0
        h.ext_oe = ext_oe
        prev_scl, prev_sda = scl, sda
        if h.halted():
            break

    assert h.halted()
    assert seen_start and seen_stop and stretched_once
    assert slave_bytes == [0xA0, 0x5C], f"I2C bytes {slave_bytes}"
    assert [await h.pop_fifo2(), await h.pop_fifo2()] == [0, 0]


@cocotb.test()
async def test_4_ws2812_loopback_and_crc32_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0)
    await h.reset(pull_levels=0)

    rgb = 0x5A3CC3
    payload_bytes = [0xDE, 0xAD, 0xBE, 0xEF]
    prog = [
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 1),
        (OP_CFG_WC, 0, "period", 63),
        (OP_CFG_WC, 0, "t_split0", 20),
        (OP_CFG_WC, 0, "t_split1", 40),
        (OP_CFG_WC, 0, "lut4", LUT_PWM_HIGH_FIRST),
        (OP_CFG_WC, 0, "frame_len", 24),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 1, "rx_pin", 0),
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "bit_order", 1),
        (OP_CFG_WC, 1, "period", 63),
        (OP_CFG_WC, 1, "sample_offset", 30),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_RISING),
        (OP_CFG_WC, 1, "frame_len", 24),
        (OP_CFG_WC, 1, "idle_out", 0),
        (OP_CFG_WC, 1, "rx_pwm_mode", True),
        (OP_CFG_WC, 1, "rx_pwm_inv", False),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WAIT_EV, EV_WC1_DONE, 4000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        # CRC-32 over 4 bytes from FIFO0
        (OP_CRC_CFG, 32, 0x04C11DB7, 0xFFFFFFFF, True, True, 0xFFFFFFFF),
        (OP_LDI, "R0", 4),
        "cloop:",
        (OP_FIFO_PULL, "R1", 0),
        (OP_CRC_FEED, "R1", 8),
        (OP_DJNZ, "R0", "@cloop"),
        (OP_CRC_READ, "R2"),
        (OP_FIFO_PUSH, "R2", 2),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.push_fifo0(rgb)
    for b in payload_bytes:
        await h.push_fifo0(b)
    await h.start_fsm()

    for _ in range(3000):
        await h.step(1)
        if h.halted():
            break

    assert h.halted()
    assert await h.pop_fifo1() == rgb
    exp_crc = zlib.crc32(bytes(payload_bytes)) & 0xFFFFFFFF
    assert await h.pop_fifo2() == exp_crc


@cocotb.test()
async def test_5_learn_apply_mimic_fuzz_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0)
    await h.reset(pull_levels=0)

    mystery_t_bit = 48
    mystery_preamble = 0xB
    mystery_trailer = 0xD
    mystery_payloads = [0x00, 0xFF, 0x5A, 0xA5, 0x33, 0xCC, 0x0F, 0xF0]

    def enc(pl: int) -> int:
        return mystery_preamble | ((pl & 0xFF) << 4) | (mystery_trailer << 12)

    p8_wave = [0] * 40
    p9_wave = [0] * 40
    for f_idx, pl in enumerate(mystery_payloads):
        w = enc(pl)
        for bi in range(16):
            b = (w >> bi) & 1
            p8_wave.extend([b] * mystery_t_bit)
            p9_wave.extend([0] * mystery_t_bit)
        gap8 = [0] * (6 * mystery_t_bit)
        if f_idx in (0, 2):
            gap8[20] = 1
            gap8[21] = 1
        gap9 = [0] * (6 * mystery_t_bit)
        for k in range(10):
            gap9[120 + k] = 1
        p8_wave.extend(gap8)
        p9_wave.extend(gap9)

    prog = [
        (OP_CFG_WC, "LEARN", "trailing_idle_bits", 0),
        (OP_START_LEARN, 8, 9, 4),
        (OP_WAIT_EV, EV_LEARN_DONE, 20000, "@fail"),
        (OP_APPLY_LEARN, 0, 0, WC_TX_MIMIC),
        (OP_FIFO_PUSH, "R3", 2),
        (OP_LDI, "R0", 3),
        "mimic_loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@fail"),
        (OP_SLEEP, 120),
        (OP_DJNZ, "R0", "@mimic_loop"),
        (OP_CFG_WC, 0, "fuzz_en", True),
        (OP_CFG_WC, 0, "fuzz_bit", 15),
        (OP_CFG_WC, 0, "fuzz_invert", True),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@fail"),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    for pl in [0x3C, 0xA7, 0x91, 0x42]:
        await h.push_fifo0(pl)
    await h.start_fsm()

    p0_trace = []
    for cyc in range(18000):
        v8 = p8_wave[cyc] if cyc < len(p8_wave) else 0
        v9 = p9_wave[cyc] if cyc < len(p9_wave) else 0
        h.ext_out = (v8 << 8) | (v9 << 9)
        h.ext_oe = (1 << 8) | (1 << 9)
        bus = await h.step(1)
        p0_trace.append(bus & 1)
        if h.halted():
            break

    assert h.halted()
    assert await h.pop_fifo2() == 120  # Captured RESP_DELAY

    decoded = []
    idx = 1
    while idx < len(p0_trace) - 16 * mystery_t_bit:
        if p0_trace[idx - 1] == 0 and p0_trace[idx] == 1:
            w = 0
            for bi in range(16):
                if p0_trace[idx + mystery_t_bit // 2 + bi * mystery_t_bit]:
                    w |= 1 << bi
            decoded.append(w)
            idx += 16 * mystery_t_bit + 20
        else:
            idx += 1

    expected = [enc(0x3C), enc(0xA7), enc(0x91), enc(0x42) ^ (1 << 15)]
    assert decoded == expected, f"RTL Mimic/Fuzz {decoded} != {expected}"


@cocotb.test()
async def test_6_blind_uart_auto_learn_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    unknown_period = 217
    cal_and_learn = [0x55, 0xAA, 0x00, 0xFF, 0x3C, 0xC3, 0x0F, 0xF0]
    live_bytes = [0x4A, 0x53, 0x27]
    wave = [1] * 80
    for b in cal_and_learn + live_bytes:
        for bit in [0] + [(b >> i) & 1 for i in range(8)] + [1]:
            wave.extend([bit] * unknown_period)
        wave.extend([1] * (unknown_period * 5))

    prog = [
        (OP_CFG_WC, "LEARN", "trailing_idle_bits", 1),
        (OP_START_LEARN, 8, PIN_NONE, 4),
        (OP_WAIT_EV, EV_LEARN_DONE, 40000, "@fail"),
        (OP_APPLY_LEARN, 0, 8, WC_RX_MATCH),
        (OP_LDI, "R0", 3),
        "rx_loop:",
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 20000, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_DJNZ, "R0", "@rx_loop"),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.start_fsm()

    for cyc in range(len(wave) + 2000):
        v8 = wave[cyc] if cyc < len(wave) else 1
        h.ext_out = v8 << 8
        h.ext_oe = 1 << 8
        await h.step(1)
        if h.halted():
            break

    assert h.halted()
    rx_got = [await h.pop_fifo1(), await h.pop_fifo1(), await h.pop_fifo1()]
    stream = cal_and_learn + live_bytes
    assert any(stream[i : i + 3] == rx_got for i in range(len(stream) - 2)), f"Blind UART {rx_got}"


@cocotb.test()
async def test_7_majority_noise_and_link_score_rtl(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    prog = [
        (OP_CFG_WC, 0, "rx_pin", 8),
        (OP_CFG_WC, 0, "mode", WC_RX_MATCH),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", 40),
        (OP_CFG_WC, 0, "sample_offset", 20),
        (OP_CFG_WC, 0, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 0, "frame_len", 10),
        (OP_CFG_WC, 0, "static_mask", 0b11_0000_0011),
        (OP_CFG_WC, 0, "static_val",  0b11_0000_0000),
        (OP_CFG_WC, 0, "err_tol", 1),
        (OP_CFG_WC, 0, "rx_maj_en", True),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_WC_READ, 0, "FIFO2", "errors"),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.start_fsm()

    bits_n = [0, 1, 1, 0, 1, 1, 0, 1, 1, 1]
    wave_n = [1] * 40
    for b in bits_n:
        wave_n.extend([b] * 40)
    wave_n[40 + 2 * 40 + 21] = 0  # 1-cycle EMI spike on exact sample point of bit 2
    wave_n.extend([1] * 100)

    for cyc in range(len(wave_n)):
        h.ext_out = wave_n[cyc] << 8
        h.ext_oe = 1 << 8
        await h.step(1)
        if h.halted():
            break

    if not h.halted():
        assert not GL, "Not halted (gate level: internal state is not visible)"
        fsm = dut.user_project.u_fsm
        wc0 = dut.user_project.gen_wc[0].u_wc
        raise AssertionError(
            f"Not halted! pc={int(fsm.pc.value)} waiting_ev={int(fsm.waiting_ev.value)} "
            f"wait_to={int(fsm.wait_timeout.value)} wc0_mode={int(wc0.mode.value)} "
            f"wc0_active={int(wc0.active.value)} wc0_armed={int(wc0.armed.value)} "
            f"wc0_bit={int(wc0.bit_idx.value)} wc0_timer={int(wc0.timer.value)}"
        )
    assert await h.pop_fifo1() == 0x2D
    assert await h.pop_fifo2() == 1


@cocotb.test()
async def test_8_gapless_manchester_nrzi_and_crc_race_rtl(dut):
    """Verify gapless tx_shadow Manchester/NRZI TX->RX on P13/P14 + back-to-back CRC_FEED->CRC_READ."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    # Part A: 3 gapless Manchester bytes via tx_shadow on P13 loopback + back-to-back CRC-32 race check
    tx_bytes = [0xA5, 0x3C, 0x96]
    prog_man = [
        (OP_CFG_WC, 0, "data_pin", 13),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", 20),
        (OP_CFG_WC, 0, "t_split0", 10),
        (OP_CFG_WC, 0, "t_split1", 10),
        (OP_CFG_WC, 0, "lut4", LUT_MANCHESTER_8023),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 1, "data_pin", PIN_NONE),
        (OP_CFG_WC, 1, "rx_pin", 13),
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "rx_enc", RX_ENC_MANCHESTER),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", 20),
        (OP_CFG_WC, 1, "t_split0", 10),
        (OP_CFG_WC, 1, "sample_offset", 15),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 24),
        (OP_SLEEP, 10),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_WAIT_EV, EV_WC1_DONE, 2000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "errors"),
        # Back-to-back CRC_FEED -> CRC_READ (tests crc_busy_eff hazard fix!)
        (OP_CRC_CFG, 32, 0x04C11DB7, 0xFFFFFFFF, True, True, 0xFFFFFFFF),
        (OP_LDI, "R0", 0x4A),
        (OP_CRC_FEED, "R0", 8),
        (OP_CRC_READ, "R1"),
        (OP_FIFO_PUSH, "R1", 1),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog_man)
    for b in tx_bytes:
        await h.push_fifo0(b)
    await h.start_fsm()
    for _ in range(2500):
        await h.step(1)
        if h.halted():
            break
    assert h.halted(), "Manchester RTL test did not halt"
    expected_man = tx_bytes[0] | (tx_bytes[1] << 8) | (tx_bytes[2] << 16)
    got_man = await h.pop_fifo1()
    got_crc = await h.pop_fifo1()
    got_err = await h.pop_fifo2()
    assert got_man == expected_man, f"RTL Manchester {hex(got_man)} != {hex(expected_man)}"
    assert got_err == 0, f"RTL Manchester phase errors {got_err}"
    exp_crc = zlib.crc32(bytes([0x4A])) & 0xFFFFFFFF
    assert got_crc == exp_crc, f"RTL back-to-back CRC {hex(got_crc)} != {hex(exp_crc)}"

    # Part B: soft_rst via SPI CTRL_WRITE 0x02 + 3 gapless USB Low-Speed NRZI bytes on P14
    await h.spi_xfer([CMD_CTRL_WRITE, 0x02])
    nrzi_bytes = [0x80, 0xA5, 0x5A]
    prog_nrzi = [
        (OP_CFG_WC, 0, "data_pin", 14),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", 16),
        (OP_CFG_WC, 0, "t_split0", 8),
        (OP_CFG_WC, 0, "t_split1", 8),
        (OP_CFG_WC, 0, "lut4", LUT_NRZI),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 1, "data_pin", PIN_NONE),
        (OP_CFG_WC, 1, "rx_pin", 14),
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "rx_enc", RX_ENC_NRZI),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", 16),
        (OP_CFG_WC, 1, "sample_offset", 8),
        (OP_CFG_WC, 1, "idle_out", 1),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 24),
        (OP_SLEEP, 10),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_WAIT_EV, EV_WC1_DONE, 2000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        "fail:",
        (OP_HALT,),
    ]
    await h.load_program(prog_nrzi)
    for b in nrzi_bytes:
        await h.push_fifo0(b)
    await h.start_fsm()
    for _ in range(2500):
        await h.step(1)
        if h.halted():
            break
    assert h.halted(), "NRZI RTL test did not halt"
    expected_nrzi = nrzi_bytes[0] | (nrzi_bytes[1] << 8) | (nrzi_bytes[2] << 16)
    got_nrzi = await h.pop_fifo1()
    assert got_nrzi == expected_nrzi, f"RTL NRZI {hex(got_nrzi)} != {hex(expected_nrzi)}"


@cocotb.test()
async def test_9_zero_jitter_reflex_and_spi_burst_rtl(dut):
    """Verify 0.0 ns jitter hardware REFLEX transponder (WC0->WC1) + soft_rst + SPI multi-word burst."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)

    period = 20
    prog = [
        (OP_CFG_WC, 0, "rx_pin", 8),
        (OP_CFG_WC, 0, "mode", WC_RX_MATCH),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", period),
        (OP_CFG_WC, 0, "sample_offset", period // 2),
        (OP_CFG_WC, 0, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 0, "frame_len", 10),
        (OP_CFG_WC, 0, "static_mask", 0b10_0000_0001),
        (OP_CFG_WC, 0, "static_val",  0b10_0000_0000),
        (OP_CFG_WC, 1, "data_pin", 0),
        (OP_CFG_WC, 1, "mode", WC_TX_MIMIC),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", period),
        (OP_CFG_WC, 1, "t_split0", period // 2),
        (OP_CFG_WC, 1, "t_split1", period // 2),
        (OP_CFG_WC, 1, "lut4", LUT_NRZ),
        (OP_CFG_WC, 1, "frame_len", 10),
        (OP_CFG_WC, 1, "static_mask", 0b10_0000_0001),
        (OP_CFG_WC, 1, "static_val",  0b10_0000_0000),
        (OP_CFG_WC, 1, "idle_out", 1),
        (OP_CFG_WC, 1, "drive_when_idle", True),
        (OP_CFG_WC, "REFLEX", "delay", 12),
        (OP_CFG_WC, "REFLEX", "ctrl", 0b111),
        (OP_LDI, "R0", 4),
        "loop:",
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 4000, "@done"),
        (OP_LDI, "R1", 0xABCD),
        (OP_CRC_FEED, "R1", 16),
        (OP_CRC_READ, "R2"),
        (OP_WAIT_EV, EV_WC1_DONE, 4000, "@done"),
        (OP_DJNZ, "R0", "@loop"),
        "done:",
        (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.start_fsm()

    frames = [0x11, 0x22, 0x33, 0x44]
    gaps = [310, 347, 323, 389]
    rx_wave: List[int] = [1] * 80
    rx_starts: List[int] = []
    for b, gap in zip(frames, gaps):
        rx_starts.append(len(rx_wave))
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
        for bit in bits:
            rx_wave.extend([bit] * period)
        rx_wave.extend([1] * gap)

    tx_trace: List[int] = []
    for cyc in range(len(rx_wave) + 200):
        p8 = rx_wave[cyc] if cyc < len(rx_wave) else 1
        h.ext_out = p8 << 8
        h.ext_oe = 1 << 8
        bus = await h.step(1)
        tx_trace.append(bus & 1)
        if h.halted():
            break
    assert h.halted(), "REFLEX RTL test did not halt"

    tx_starts: List[int] = []
    tx_vals: List[int] = []
    idx = 1
    while idx < len(tx_trace) - 10 * period:
        if tx_trace[idx - 1] == 1 and tx_trace[idx] == 0:
            tx_starts.append(idx)
            val = 0
            for bi in range(8):
                if tx_trace[idx + period // 2 + (bi + 1) * period]:
                    val |= 1 << bi
            tx_vals.append(val)
            idx += 9 * period + period // 2
        else:
            idx += 1

    assert tx_vals == frames, f"RTL REFLEX echoed {list(map(hex, tx_vals))} != {list(map(hex, frames))}"
    turnarounds = [t_tx - t_rx for t_rx, t_tx in zip(rx_starts, tx_starts)]
    assert max(turnarounds) - min(turnarounds) == 0, f"RTL REFLEX jitter != 0: {turnarounds}"

    # Verify soft_rst_all releases P0 output enable
    await h.spi_xfer([CMD_CTRL_WRITE, 0x02])
    await h.step(4)
    assert (int(dut.uio_oe.value) & 1) == 0, "soft_rst_all did not release P0 uio_oe!"

    # Verify multi-word SPI FIFO0 push + multi-word FIFO1 pop
    prog_burst = [
        (OP_FIFO_PULL, "R0", 0),
        (OP_FIFO_PULL, "R1", 0),
        (OP_FIFO_PUSH, "R0", 1),
        (OP_FIFO_PUSH, "R1", 1),
        (OP_HALT,),
    ]
    await h.load_program(prog_burst)
    await h.spi_xfer([CMD_FIFO0_PUSH, 0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0xBA, 0xBE])
    await h.start_fsm()
    for _ in range(100):
        await h.step(1)
        if h.halted():
            break
    assert h.halted()
    pop2 = await h.spi_xfer([CMD_FIFO1_POP] + [0] * 8)
    w0 = (pop2[1] << 24) | (pop2[2] << 16) | (pop2[3] << 8) | pop2[4]
    w1 = (pop2[5] << 24) | (pop2[6] << 16) | (pop2[7] << 8) | pop2[8]
    assert (w0, w1) == (0xDEADBEEF, 0xCAFEBABE), f"RTL SPI burst {(hex(w0), hex(w1))} mismatch"


@cocotb.test()
async def test_10_fifo_reservations(dut):
    """Issue writes 8 and 9 on consecutive clocks, in both opcode orders."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)
    # The reset WC payload supplies a distinct zero marker.
    prog = [(OP_FIFO_PUSH, n, 1) for n in range(1, 8)]
    prog += [(OP_WC_READ, 0, "FIFO1", "payload"), (OP_FIFO_PUSH, 9, 1)]
    prog += [(OP_FIFO_PUSH, n, 2) for n in range(11, 19)]
    prog += [(OP_WC_READ, 0, "FIFO2", "payload"), (OP_HALT,)]
    await h.load_program(prog)
    await h.start_fsm()
    await h.step(60)
    assert not h.halted(), "ninth write passed a full FIFO"
    first1 = await h.pop_fifo1()
    await h.step(40)
    assert not h.halted(), "ninth FIFO2 write did not stall"
    first2 = await h.pop_fifo2()
    await h.step(40)
    assert h.halted(), "producer did not resume after pop"
    assert [first1] + [await h.pop_fifo1() for _ in range(8)] == list(range(1, 8)) + [0, 9]
    assert [first2] + [await h.pop_fifo2() for _ in range(8)] == list(range(11, 19)) + [0]


@cocotb.test()
async def test_11_duplex_shadow(dut):
    """A last-clock sample must survive automatic reload of the next frame."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut, pull_levels=0x7FFFF)
    await h.reset(pull_levels=0x7FFFF)
    prog = [
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "data_pin", 1),
        (OP_CFG_WC, 0, "rx_pin", 0),
        (OP_CFG_WC, 0, "period", 8),
        (OP_CFG_WC, 0, "sample_offset", 7),
        (OP_CFG_WC, 0, "frame_len", 1),
        (OP_WC_LOAD, 0, "R0"),
        (OP_START_WC, 1),
        (OP_WC_LOAD, 0, "R0"),
        (OP_WAIT_EV, EV_WC0_DONE, 100, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_WAIT_EV, EV_WC0_DONE, 100, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_HALT,),
        "fail:", (OP_FIFO_PUSH, 0xFF, 1), (OP_HALT,),
    ]
    await h.load_program(prog)
    await h.start_fsm()
    await h.step(250)
    assert h.halted()
    assert [await h.pop_fifo1(), await h.pop_fifo1()] == [1, 1]
    assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 2 == 0


def _reflex_program(delay):
    return [
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "data_pin", 1),
        (OP_CFG_WC, 0, "rx_pin", 8),
        (OP_CFG_WC, 0, "period", 8),
        (OP_CFG_WC, 0, "sample_offset", 7),
        (OP_CFG_WC, 0, "frame_len", 1),
        (OP_CFG_WC, 1, "mode", WC_TX),
        (OP_CFG_WC, 1, "data_pin", 0),
        (OP_CFG_WC, 1, "period", 32),
        (OP_CFG_WC, 1, "frame_len", 1),
        (OP_CFG_WC, "REFLEX", "delay", delay),
        (OP_CFG_WC, "REFLEX", "ctrl", 5),
    ]


async def _reflex_trace(dut, prog, fifo=False):
    h = DutHarness(dut)
    await h.reset()
    await h.load_program(prog + [(OP_HALT,)])
    if fifo:
        await h.push_fifo0(0xB0)
        await h.push_fifo0(0xAD)
    await h.start_fsm()
    done, drive, pops = [], [], []
    for t in range(140):
        await h.step()
        if int(dut.probe_ev_done0.value):
            done.append(t)
            # The second request has a different payload after the input synchronizer.
            h.ext_oe = 1 << 8
            h.ext_out = 0
        if int(dut.uio_oe.value) & 1:
            drive.append((t, int(dut.uio_out.value) & 1))
        if int(dut.probe_pop0.value):
            pops.append(t)
    assert h.halted(), "WC1 was never released"
    status = (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1]
    return h, done, drive, pops, status


@cocotb.test()
async def test_12_reflex_deadline(dut):
    """Second completion before, on or after the deadline must not preempt WC1."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    for delay in (8, 13, 0):
        prog = _reflex_program(delay) + [(OP_START_WC, 1), (OP_WC_LOAD, 0, "R0")]
        h, done, drive, _, status = await _reflex_trace(dut, prog)
        assert len(done) == 2 and done[1] - done[0] == 8
        # WC0 event -> WC1 command -> registered pads.
        start = done[0] + delay + 2
        assert drive == [(t, 1) for t in range(start, start + 32)], (delay, done, drive)
        assert status & 7 == 1, hex(status)
        await h.spi_xfer([CMD_CTRL_WRITE, 2])
        assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 7 == 0


@cocotb.test()
async def test_13_reflex_busy(dut):
    """An already active WC1 must complete its original zero without restarting."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    _, done, drive, _, status = await _reflex_trace(dut, _reflex_program(0) + [(OP_START_WC, 3)])
    assert len(done) == 1
    assert len(drive) == 32 and all(v == 0 for _, v in drive), drive
    assert status & 1


@cocotb.test()
async def test_14_reflex_fifo_lock(dut):
    """A delayed response owns WC1 until its last bit. FIFO0 is popped once on retry."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    prog = _reflex_program(12) + [
        (OP_START_WC, 1),
        (OP_WAIT_EV, EV_WC0_DONE, 100, "@fail"),
        (OP_CFG_WC, "REFLEX", "delay", 1),
        (OP_WC_LOAD, 1, "FIFO0"),
        (OP_START_WC, 2),
        (OP_FIFO_PULL, "R2", 0),
        (OP_FIFO_PUSH, "R2", 1),
        (OP_HALT,),
        "fail:", (OP_FIFO_PUSH, 0xFF, 1),
    ]
    h, done, drive, pops, status = await _reflex_trace(dut, prog, fifo=True)
    assert len(done) == 1
    first = done[0] + 14
    assert drive[:32] == [(t, 1) for t in range(first, first + 32)], drive
    assert len(pops) == 2 and pops[0] >= first + 32, pops
    assert len(drive) == 64 and all(v == 0 for _, v in drive[32:])
    assert await h.pop_fifo1() == 0xAD
    assert status & 7 == 0, hex(status)


@cocotb.test()
async def test_15_duplex_overrun(dut):
    """Overwriting an unread RX result is visible even with the FSM halted."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    prog = _reflex_program(0)[:-2] + [(OP_START_WC, 1), (OP_WC_LOAD, 0, "R0")]
    h, done, drive, _, status = await _reflex_trace(dut, prog)
    assert len(done) == 2 and not drive
    assert status & 7 == 2, hex(status)
    assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 2
    await h.spi_xfer([CMD_CTRL_WRITE, 2])
    assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 7 == 0


@cocotb.test()
async def test_16_reflex_command_priority(dut):
    """Move a WC1 command one instruction across the acceptance edge."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    for offset in (8, 9):
        prog = _reflex_program(0) + [(OP_START_WC, 1), (OP_SLEEP, offset), (OP_START_WC, 2)]
        _, done, drive, _, status = await _reflex_trace(dut, prog)
        assert len(done) == 1
        start = done[0] + 2
        if offset == 8:
            # Registered command already arriving: only the firmware word.
            assert drive == [(t, 0) for t in range(start, start + 32)], drive
            assert status & 7 == 1
        else:
            # Decode collides with acceptance: retry firmware after reply.
            assert drive[:32] == [(t, 1) for t in range(start, start + 32)], drive
            assert len(drive) == 64 and all(v == 1 for _, v in drive[32:])
            assert status & 7 == 0

    # CTRL cancels even at expiry. Updating DELAY must never duplicate a fire.
    for field in ("ctrl", "delay"):
        prog = _reflex_program(8) + [
            (OP_START_WC, 1), (OP_SLEEP, 16), (OP_CFG_WC, "REFLEX", field, 0)
        ]
        _, done, drive, _, status = await _reflex_trace(dut, prog)
        assert len(done) == 1
        if field == "ctrl":
            assert not drive and status & 7 == 1
        else:
            start = done[0] + 10
            assert drive == [(t, 1) for t in range(start, start + 32)], drive
            assert status & 7 == 0


@cocotb.test()
async def test_17_reflex_reset(dut):
    """Host reset releases both a pending reply and a TX with no clock edges."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    for delay in (0xFFFF, 0):
        h = DutHarness(dut)
        await h.reset()
        prog = _reflex_program(delay)
        if not delay:
            prog += [(OP_CFG_WC, 1, "clk_pin", 9), (OP_CFG_WC, 1, "clk_src", CLK_EXT_RISING)]
        await h.load_program(prog + [(OP_START_WC, 1), (OP_HALT,)])
        await h.start_fsm()
        await h.step(80)
        assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 7 == 4
        assert (int(dut.uio_oe.value) & 1) == int(not delay)
        await h.spi_xfer([CMD_CTRL_WRITE, 2])
        assert (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1] & 7 == 0
        assert int(dut.uio_oe.value) & 1 == 0


async def _start_affine(dut, stages, crc_load=False):
    h = DutHarness(dut)
    await h.reset()
    await h.load_program(reply_program(stages, crc_load=crc_load))
    await h.start_fsm()
    await h.step(65)
    assert not h.halted()
    return h


async def _aff_status(h):
    return (await h.spi_xfer([CMD_AFFINE_READ, 0, 0, 0, 0]))[1:]


def _crc8(x):
    c = x ^ 0xA5
    for _ in range(8):
        c = ((c << 1) & 255) ^ (7 if c & 128 else 0)
    return c ^ 0x3C


def _line_samples(byte, encoding, stop=1):
    """Independent pad oracle at eight clocks per symbol, idle high."""
    if byte is None:
        return [1] * 80
    bits = [int(encoding == "manchester")] + [(byte >> i) & 1 for i in range(8)] + [stop]
    samples = []
    for bit in bits:
        if encoding == "manchester":
            samples.extend([1 - bit] * 4 + [bit] * 4)
        elif encoding == "pwm":
            samples.extend([0] * (2 + 4 * bit) + [1] * (6 - 4 * bit))
        else:
            assert encoding == "nrz"
            samples.extend([bit] * 8)
    return samples


async def _aff_transfer(h, x, y=None, expected=None, delay=11, offset=96, stop=1,
                        encoding="nrz", bad_symbol=False):
    """Drive only dedicated inputs. Compare every registered P0 enable and bit."""
    h.ext_oe = (1 << 8) | (1 << 9)
    req = _line_samples(x, encoding, stop)
    ans = _line_samples(y, encoding)
    if bad_symbol:
        req[32:40] = [1] * 8
    events, drive = [], []
    for t in range(232):
        a = req[t] if t < 80 else 1
        b = ans[t - offset] if offset <= t < offset + 80 else 1
        h.ext_out = (a << 8) | (b << 9)
        await h.step()
        if int(h.dut.probe_ev_match0.value):
            events.append(t)
        if int(h.dut.uio_oe.value) & 1:
            drive.append((t, int(h.dut.uio_out.value) & 1))
    if x is not None and stop and not bad_symbol:
        assert len(events) == 1, (x, events)
    if expected is None:
        assert not drive, (x, y, drive[:3])
        return
    # RisingEdge samples the pre-NBA event. Its acceptance is at that
    # edge and the updated pad register is visible on the following sample.
    first = events[0] + delay + 1
    samples = _line_samples(expected, encoding)
    assert len(drive) == 80, (x, events, drive[:3], len(drive))
    assert drive == [(first + k, samples[k]) for k in range(80)], (x, expected, events, drive[:3])
    return first


@cocotb.test()
async def test_18_affine_unseen(dut):
    """Nine examples in, all remaining inputs out. No host commands during the campaign."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    basis = [0] + [1 << k for k in range(8)]
    unseen = [x for x in range(256) if x not in basis]
    random.Random(2701).shuffle(unseen)
    # Same firmware and wire framing, two different hidden functions.
    def second_map(x):
        return 0x93 ^ x ^ ((x << 3) & 0xFF) ^ (x >> 5) ^ (0x5A if x & 0x80 else 0)

    for transform in (_crc8, second_map):
        h = await _start_affine(dut, [(AFF_TRAIN, 9, 96), (AFF_RESPOND, 247, 11)], crc_load=True)
        for x in basis:
            await _aff_transfer(h, x, transform(x))
        times = set()
        for x in unseen:
            times.add(await _aff_transfer(h, x, expected=transform(x)))
        assert len(times) == 1
        assert h.halted()
        assert await _aff_status(h) == [0x9C, 0x80, 9, 247]
        dut._log.info("%s: 247 held-out replies, first P0 sample at %s", transform.__name__, times)


@cocotb.test()
async def test_19_affine_partial(dut):
    """Three independent samples imply 03, leave 04 uncovered and keep the basis frozen."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = await _start_affine(dut, [(AFF_TRAIN, 3, 120), (AFF_CHECK, 1, 120),
                                  (AFF_RESPOND, 1, 27), (AFF_RESPOND, 1, 11)])
    def f(x):
        return (((x << 1) & 255) | (x >> 7)) ^ 0x65
    for x in (0, 1, 2, 3):
        await _aff_transfer(h, x, f(x))
    await _aff_transfer(h, 3, expected=f(3), delay=27)
    await _aff_transfer(h, 4)
    assert h.halted()
    assert await _aff_status(h) == [0x3C, 0x47, 3, 1]


@cocotb.test()
async def test_20_affine_fail_closed(dut):
    """Contradiction and validation failure survive ACK and mode changes."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    for mode in (AFF_TRAIN, AFF_CHECK):
        h = await _start_affine(dut, [(AFF_TRAIN, 3, 128), (mode, 1, 128), (AFF_RESPOND, 1, 11)])
        for x in (0, 1, 2):
            await _aff_transfer(h, x, _crc8(x))
        await _aff_transfer(h, 3, _crc8(3) ^ 1)
        await _aff_transfer(h, 1)
        assert h.halted()
        assert await _aff_status(h) == [0x3E, 0x6B if mode == AFF_TRAIN else 0x5B, 3, 0]
        await h.spi_xfer([CMD_CTRL_WRITE, 2])
        assert await _aff_status(h) == [0, 0, 0, 0]


@cocotb.test()
async def test_21_affine_pairing(dut):
    """No insertion on timeout, orphan, overlapping frames or bad framing."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = await _start_affine(dut, [(AFF_TRAIN, 4, 95), (AFF_RESPOND, 1, 10)])
    for x, y, offset, stop in ((1, None, 96, 1), (None, 9, 96, 1), (3, 9, 0, 1), (4, None, 0, 0)):
        await _aff_transfer(h, x, y, offset=offset, stop=stop)
    await _aff_transfer(h, 5)
    assert h.halted()
    assert await _aff_status(h) == [0x0C, 0x46, 0, 0]


@cocotb.test()
async def test_22_affine_recoding(dut):
    """One NRZ training run, two new encodings, no SPI during the campaign."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    basis = [0] + [1 << i for i in range(8)]
    unseen = [x for x in range(256) if x not in basis]
    random.Random(2702).shuffle(unseen)
    stages = [(AFF_TRAIN, 9, 96)]
    for fmt in ("manchester", "pwm"):
        stages += [(AFF_CHECK, 1, 96, fmt), (AFF_RESPOND, len(unseen) + int(fmt == "manchester"), 11, fmt)]
    h = await _start_affine(dut, stages, crc_load=True)
    for x in basis:
        await _aff_transfer(h, x, _crc8(x))
    for fmt in ("manchester", "pwm"):
        await _aff_transfer(h, 128, _crc8(128), encoding=fmt)
        if fmt == "manchester":
            await _aff_transfer(h, 0xA5, encoding=fmt, bad_symbol=True)
        times = {await _aff_transfer(h, x, expected=_crc8(x), encoding=fmt) for x in unseen}
        assert len(times) == 1
        dut._log.info("recoding %s verified %d replies, first sample %s", fmt, len(unseen), times)
    assert h.halted()
    assert await _aff_status(h) == [0x9C, 0x80, 9, 255]


@cocotb.test()
async def test_23_shared_writeback(dut):
    """Check WC0 writeback on P0 alongside both narrow RX paths."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    await h.reset()
    prog = [
        (OP_FIFO_PULL, "R0", 3), (OP_FIFO_PULL, "R1", 3),
        (OP_CFG_WC, 0, "static_mask", "R0"), (OP_WC_LOAD, 0, "R1"),
        (OP_FIFO_PUSH, "R0", 1), (OP_FIFO_PUSH, "R1", 2),
        (OP_CFG_WC, 0, "static_val", 0xCAFEBABE),
        (OP_FIFO_PUSH, 0x3456, 1), (OP_FIFO_PUSH, 0x0123, 2),
        (OP_CFG_WC, 0, "data_pin", 0), (OP_CFG_WC, 0, "mode", WC_TX_MIMIC),
        (OP_CFG_WC, 0, "frame_len", 32), (OP_CFG_WC, 0, "period", 4),
    ]
    for wc in (2, 3):
        prog += [
            (OP_CFG_WC, wc, "mode", WC_RX if wc == 2 else WC_RX_MATCH),
            (OP_CFG_WC, wc, "rx_pin", 8), (OP_CFG_WC, wc, "frame_len", 32),
            (OP_CFG_WC, wc, "period", 4), (OP_CFG_WC, wc, "sample_offset", 3),
            (OP_CFG_WC, wc, "bit_order", wc == 3),
        ]
    prog += [(OP_START_WC, 0b1101), (OP_SLEEP, 150),
             (OP_WC_READ, 2, "FIFO1", "raw"), (OP_WC_READ, 3, "FIFO2", "raw"),
             (OP_WC_READ, 2, "FIFO1", "payload"), (OP_WC_READ, 3, "FIFO2", "payload"),
             (OP_HALT,)]
    await h.load_program(prog)
    await h.spi_xfer([CMD_FIFO3_PUSH, 0x89, 0xAB, 0xCD, 0xEF, 0x13, 0x57, 0x9B, 0xDF])
    await h.start_fsm()
    # Masked positions use static_val. Other positions consume successive TX bits.
    data = iter((0x13579BDF >> i) & 1 for i in range(32))
    expected = [(0xCAFEBABE >> i) & 1 if (0x89ABCDEF >> i) & 1 else next(data)
                for i in range(32)]
    driven = []
    for tick in range(300):
        await h.step()
        if int(dut.uio_oe.value) & 1:
            driven.append((tick, int(dut.uio_out.value) & 1))
    assert h.halted()
    assert len(driven) == 32 * 4, f"P0 driven for {len(driven)} cycles"
    start = driven[0][0]
    assert driven == [(start + t, expected[t // 4]) for t in range(32 * 4)]
    if not GL:
        wc0 = dut.user_project.gen_wc[0].u_wc
        assert int(wc0.static_mask.value) == 0x89ABCDEF
        assert int(wc0.tx_data.value) == 0x13579BDF
        assert int(wc0.static_val.value) == 0xCAFEBABE
    assert [await h.pop_fifo1() for _ in range(4)] == [0x89ABCDEF, 0x3456, 0xFFFF, 0xFFFF]
    assert [await h.pop_fifo2() for _ in range(4)] == [0x13579BDF, 0x0123, 0xFFFF, 0xFFFF]


def _auto_line(x, fmt, period):
    # Scale the independent eight-sample pad oracle by whole sub-symbols.
    units = {"nrz": 1, "manchester": 2, "pwm": 4}[fmt]
    assert period % units == 0
    samples = _line_samples(x, fmt)
    return [level for level in samples[::8 // units] for _ in range(period // units)]


async def _auto_frame(h, request, clocks, answer=(), expected=None):
    events, driven = [], []
    h.ext_oe = 3 << 8
    for t in range(clocks):
        a = request[t] if t < len(request) else 1
        b = answer[t] if t < len(answer) else 1
        h.ext_out = (a << 8) | (b << 9)
        await h.step()
        if int(h.dut.probe_ev_match0.value):
            events.append(t)
        if int(h.dut.uio_oe.value) & 1:
            driven.append((t, int(h.dut.uio_out.value) & 1))
    if expected is None:
        assert not driven, driven[:4]
    else:
        assert len(events) == 1, events
        # Sampled at RisingEdge before NBA. Eleven clocks to pad registration.
        assert driven == [(events[0] + 12 + k, b) for k, b in enumerate(expected)], driven[:4]


async def _auto_begin(h):
    h.ext_oe = 0
    await h.spi_xfer([CMD_CTRL_WRITE, 2])
    await h.start_fsm()
    await h.step(96)
    assert not h.halted()


async def _auto_pair(h, x, fmt, period, bad=False):
    answer = [1] * (12 * period) + _auto_line(_crc8(x) ^ int(bad), fmt, period)
    await _auto_frame(h, _auto_line(x, fmt, period), 24 * period + 64, answer)


@cocotb.test()
async def test_24_autonomous_reply(dut):
    """One SPI program load. Detect the format and period from the pins on each boot."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    await h.reset()
    words = await h.load_program(auto_reply_program())
    assert len(words) <= 512
    for fmt, units, period in (("nrz", 1, 8), ("manchester", 2, 12),
                               ("pwm", 4, 16), ("pwm", 4, 52)):
        await _auto_begin(h)
        for x in (0x55, 0x23, 0xA5, 0x1C):
            await _auto_frame(h, _auto_line(x, fmt, period), 56 * period + 128)
            assert not h.halted(), (fmt, period, x)
        # One duplicate must not trigger early validation.
        for x in (0, 1, 1, 2, 4, 8, 16, 32, 64, 128, 3, 0xE6):
            await _auto_pair(h, x, fmt, period)
            assert not h.halted(), (fmt, period, x)
        for x in (0x81, 0xAA, 0xFF):
            await _auto_frame(h, _auto_line(x, fmt, period), 24 * period + 64,
                              expected=_auto_line(_crc8(x), fmt, period))
        assert await h.pop_fifo1() == units
        assert await h.pop_fifo1() == period
        assert await _aff_status(h) == [0x9C, 0, 10, 3]
        assert not int(dut.probe_overrun.value)
        dut._log.info("autonomous %s period %d passed", fmt, period)


@cocotb.test()
async def test_25_autonomous_reject(dut):
    """Reject inconsistent probes, a corrupted PWM stop, timeout and a wrong teacher."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    await h.reset()
    await h.load_program(auto_reply_program(timeout=2048))
    for fault in ("timeout", "format", "stop", "teacher"):
        await _auto_begin(h)
        if fault == "timeout":
            await _auto_frame(h, [], 2100)
        else:
            for x in (0x55, 0x23, 0xA5):
                await _auto_frame(h, _auto_line(x, "pwm", 16), 512)
            req = _auto_line(0x1C, "pwm", 16)
            if fault == "format":
                req = _auto_line(0x1C, "manchester", 8)
            if fault == "stop":
                req[152:156] = [1] * 4  # slot 38 is beyond a single 32-bit RX capture
            await _auto_frame(h, req, 512)
            if fault == "teacher":
                for x in (0, 1, 2, 4, 8, 16, 32, 64, 128, 3):
                    await _auto_pair(h, x, "pwm", 16)
                await _auto_pair(h, 0xE6, "pwm", 16, bad=True)
        assert h.halted(), fault
        await _auto_frame(h, _auto_line(0xAA, "pwm", 16), 512)
        assert await h.pop_fifo1() == 0
        status = await _aff_status(h)
        assert status[-1] == 0
        if fault == "teacher":
            assert status[1] & 0x10


@cocotb.test()
async def test_26_bit_stuffing(dut):
    """USB NRZI and CAN bit stuffing on the pads, against the reference stuffer of the model tests."""
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tests")))
    from test_bit_stuffing import (
        FINAL_SLOTS, PIN, cases, check_case, external_rx_pins, external_rx_program, stuff_program,
    )

    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    for bits, expected in FINAL_SLOTS:
        await h.reset()
        h.ext_oe = (1 << 8) | (1 << 9)
        await h.load_program(external_rx_program())
        await h.start_fsm()
        await h.step(64)
        for pins in external_rx_pins(bits):
            h.ext_out = pins
            await h.step(6)
        h.ext_out = 0
        await h.step(32)
        assert h.halted(), f"RX did not finish after {bits}"
        status = (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1]
        assert status & 0x30 == 0x30, "expected both RX results"
        raw, payload = await h.pop_fifo1(), await h.pop_fifo2()
        assert raw == payload == expected, f"{bits}: raw={raw:#x}, payload={payload:#x}, expected={expected:#x}"

    for case in cases():
        name, words, width, frames, lut, enc, ts, rs, rx_len, _wire = case
        await h.reset()
        await h.load_program(stuff_program(width, frames, lut, enc, ts, rs, rx_len))
        for w in words:
            await h.push_fifo0(w)
        await h.start_fsm()
        line = []
        for _ in range(4000):
            line.append((await h.step()) >> PIN & 1)
            if h.halted():
                break
        assert h.halted(), f"{name}: program did not halt"
        t0 = next(i for i in range(1, len(line)) if line[i - 1] == 1 and line[i] == 0)
        rx = [await h.pop_fifo1()]
        st = [await h.pop_fifo2()]
        check_case(case, line, t0, rx, st)
        dut._log.info("bit stuffing %s passed", name)


@cocotb.test()
async def test_27_takeover(dut):
    """Learn a watchdog answerer from the wire and replace it with no host.

    The board model in examples/takeover.py judges every reply with the answer
    table that TI publishes. It fails if P0 drives while the original is present.
    """
    from examples.takeover import Board, SafetyChip, program

    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    h = DutHarness(dut)
    await h.reset()
    await h.load_program(program())
    await h.start_fsm()
    board = Board(bit=8)
    h.ext_oe = 3 << 8
    data = enable = 0
    for _ in range((9 * 4 + 2 + 16 * 4) * SafetyChip.SLOT * 8):
        request, reply = board.step(data, enable)
        h.ext_out = request << 8 | reply << 9
        await h.step()
        data, enable = int(dut.uio_out.value) & 1, int(dut.uio_oe.value) & 1
    verdict = board.verdict()
    assert verdict == {"heard": 36, "missed": 2, "wrong": 0, "right": 64, "distinct": 64,
                       "never_heard": 28, "fails": 0, "reset": False}, verdict
    # One slot per bit (NRZ), eight clocks per bit, seven independent examples.
    # The board starts mid-frame, so the first measurement is rejected and retried.
    assert [await h.pop_fifo1() for _ in range(3)] == [1, 8, 7]


# The protocol examples, one test each, against the same simulated parts as the Python model.
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tests")))
from test_protocols import cases, verify


class PartHarness(DutHarness):
    """Host SPI and a simulated part running at the same time."""

    part = None

    async def step(self, cycles: int = 1) -> int:
        for _ in range(cycles):
            bus = await super().step()
            if self.part:
                out, oe = self.part.step(bus)
                chip_out, chip_oe = int(self.dut.uio_out.value), int(self.dut.uio_oe.value)
                assert not chip_oe & oe & (chip_out ^ out), "both sides drive the same pin"
                self.ext_out, self.ext_oe = out, oe
        return bus


def _protocol_test(name):
    async def run(dut):
        case = cases(fast=True)[name]
        cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
        h = PartHarness(dut)
        await h.reset(pull_levels=case.device.pull)
        await h.load_program(case.program)
        h.part = case.device
        send, fifo1, fifo2 = list(case.send), [], []
        while send and len(send) > len(case.send) - 8:
            await h.push_fifo0(send.pop(0))
        await h.start_fsm()
        for _ in range(500):
            if len(fifo1) >= len(case.fifo1) and len(fifo2) >= len(case.fifo2) and not send:
                break
            status = (await h.spi_xfer([CMD_STATUS_READ, 0, 0]))[1]
            if status & 0x20:
                fifo1.append(await h.pop_fifo1())
            if status & 0x10:
                fifo2.append(await h.pop_fifo2())
            if send and not status & 0x08:
                await h.push_fifo0(send.pop(0))
        await h.step(1500)  # let the part finish the last message
        verify(case, fifo1, fifo2)

    run.__name__ = run.__qualname__ = f"test_protocol_{name}"
    return cocotb.test()(run)


for _case in cases():
    globals()[f"test_protocol_{_case}"] = _protocol_test(_case)
