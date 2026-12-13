"""End-to-end cocotb RTL verification for tt_um_lurayd_camaleon (50 MHz).

Loads compiled 32-bit firmware into the IHP 512x32 SRAM via the Host SPI Slave
(ui_in[2:0], uo_out[0]) and verifies all protocol suites against the Verilog RTL.
"""

import os
import sys
import zlib
from typing import List

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from model.chip import EV_LEARN_DONE, EV_WC0_DONE, EV_WC1_DONE
from model.host_spi import (
    CMD_CTRL_WRITE,
    CMD_FIFO0_PUSH,
    CMD_FIFO1_POP,
    CMD_FIFO2_POP,
    CMD_SRAM_READ,
    CMD_SRAM_WRITE,
)
from model.isa import (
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
        return bool(int(self.dut.user_project.fsm_halted.value))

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


