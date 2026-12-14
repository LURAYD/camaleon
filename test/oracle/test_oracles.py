"""Third-party protocol oracle verification for tt_um_lurayd_camaleon RTL.

Connects unmodified external protocol endpoints directly to Camaleon's physical
Tiny Tapeout pads at 50 MHz (no hand-rolled protocol decoders):
  1. cocotbext-uart (UartSource + UartSink): full-duplex 500 kbaud 8N1
  2. cocotbext-spi  (SpiBus + SpiSlaveBase): full-duplex SPI modes 0 and 1
  3. cocotbext-i2c  (I2cMemory):             open-drain I2C Master -> 0x50 EEPROM write
"""

import os
import sys
from typing import List

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from cocotbext.i2c import I2cMemory
from cocotbext.spi import SpiBus, SpiConfig, SpiSlaveBase
from cocotbext.uart import UartSink, UartSource

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))

from model.chip import EV_WC0_DONE, EV_WC1_DONE
from model.host_spi import (
    CMD_CTRL_WRITE,
    CMD_FIFO0_PUSH,
    CMD_FIFO1_POP,
    CMD_FIFO2_POP,
    CMD_SRAM_WRITE,
)
from model.isa import (
    OP_CFG_WC,
    OP_DJNZ,
    OP_HALT,
    OP_LDI,
    OP_PIN_SET,
    OP_SLEEP,
    OP_START_WC,
    OP_WAIT_EV,
    OP_WC_LOAD,
    OP_WC_READ,
    assemble_to_words,
)
from model.wire_cell import (
    CLK_INTERNAL_STRETCH,
    LUT_NRZ,
    PIN_NONE,
    RX_START_FALLING,
    WC_DUPLEX,
    WC_RX,
    WC_RX_MATCH,
    WC_TX,
    WC_TX_MIMIC,
)


class OracleHost:
    """Minimal Host SPI loader for tb_oracle."""

    def __init__(self, dut):
        self.dut = dut

    async def reset(self, proto_mode: int) -> None:
        self.dut.ena.value = 1
        self.dut.rst_n.value = 0
        self.dut.host_sck.value = 0
        self.dut.host_mosi.value = 0
        self.dut.host_cs_n.value = 1
        self.dut.proto_mode.value = proto_mode
        self.dut.uart_rx.value = 1
        self.dut.spi_miso.value = 1
        self.dut.i2c_scl_ext_o.value = 1
        self.dut.i2c_sda_ext_o.value = 1
        for _ in range(10):
            await RisingEdge(self.dut.clk)
        self.dut.rst_n.value = 1
        for _ in range(6):
            await RisingEdge(self.dut.clk)

    async def spi_xfer(self, tx_bytes: List[int]) -> List[int]:
        rx_bytes: List[int] = []
        self.dut.host_cs_n.value = 0
        self.dut.host_sck.value = 0
        for _ in range(4):
            await RisingEdge(self.dut.clk)
        for b in tx_bytes:
            rx_b = 0
            for bit_i in range(7, -1, -1):
                self.dut.host_mosi.value = (b >> bit_i) & 1
                self.dut.host_sck.value = 0
                for _ in range(4):
                    await RisingEdge(self.dut.clk)
                rx_b = (rx_b << 1) | int(self.dut.host_miso.value)
                self.dut.host_sck.value = 1
                for _ in range(4):
                    await RisingEdge(self.dut.clk)
            rx_bytes.append(rx_b)
        self.dut.host_sck.value = 0
        for _ in range(4):
            await RisingEdge(self.dut.clk)
        self.dut.host_cs_n.value = 1
        for _ in range(4):
            await RisingEdge(self.dut.clk)
        return rx_bytes

    async def load_program(self, prog) -> None:
        words = assemble_to_words(prog)
        await self.spi_xfer([CMD_CTRL_WRITE, 0x02])
        payload = [CMD_SRAM_WRITE, 0x00, 0x00]
        for w in words:
            payload.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
        await self.spi_xfer(payload)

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
        await self.spi_xfer([CMD_CTRL_WRITE, 0x05])

    def halted(self) -> bool:
        return bool(int(self.dut.user_project.fsm_halted.value))


class OracleSpiTarget(SpiSlaveBase):
    """Use the installed SpiSlaveBase shifter for both CPHA settings."""

    def __init__(self, bus: SpiBus, tx_bytes: List[int], cpha: bool = False):
        self._config = SpiConfig(
            word_width=8,
            cpol=False,
            cpha=cpha,
            msb_first=True,
            cs_active_low=True,
            data_output_idle=1,
        )
        self.tx_bytes = list(tx_bytes)
        self.rx_bytes: List[int] = []
        super().__init__(bus)

    async def _transaction(self, frame_start, frame_end):
        await frame_start
        self.idle.clear()
        words = self.tx_bytes
        if not self._config.cpha:
            # CPHA=0 samples on the first edge. _shift drives the next
            # bit on the second edge, including across byte boundaries.
            self._miso.value = words[0] >> 7
            stream = int.from_bytes(bytes(words), "big") << 1
            words = stream.to_bytes(len(words) + 1, "big")[1:]
        for tx_b in words:
            rx_b = await self._shift(8, tx_word=tx_b)
            self.rx_bytes.append(rx_b)
        await frame_end


@cocotb.test()
async def test_oracle_1_uart_cocotbext(dut):
    """Verify full-duplex UART 8N1 against unmodified cocotbext-uart UartSource & UartSink."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    host = OracleHost(dut)
    await host.reset(proto_mode=0)

    uart_src = UartSource(dut.uart_rx, baud=500000, bits=8, stop_bits=1)
    uart_sink = UartSink(dut.uart_tx, baud=500000, bits=8, stop_bits=1)

    period = 100  # 50 MHz / 500 kbaud = 100 cycles exact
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
        (OP_CFG_WC, 1, "mode", WC_RX_MATCH),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", period),
        (OP_CFG_WC, 1, "sample_offset", period // 2),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 10),
        (OP_CFG_WC, 1, "static_mask", 0b10_0000_0001),
        (OP_CFG_WC, 1, "static_val",  0b10_0000_0000),
        (OP_LDI, "R0", 3),
        "loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WAIT_EV, EV_WC0_DONE, 4000, "@done"),
        (OP_WAIT_EV, EV_WC1_DONE, 4000, "@done"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "match"),
        (OP_DJNZ, "R0", "@loop"),
        "done:",
        (OP_HALT,),
    ]
    await host.load_program(prog)
    tx_expected = [0x55, 0xA3, 0x4A]
    rx_expected = [0x4A, 0x53, 0x21]
    for b in tx_expected:
        await host.push_fifo0(b)
    await host.start_fsm()

    async def drive_uart_rx():
        for b in rx_expected:
            for _ in range(180):
                await RisingEdge(dut.clk)
            await uart_src.write(bytes([b]))
            await uart_src.wait()

    cocotb.start_soon(drive_uart_rx())

    for _ in range(12000):
        await RisingEdge(dut.clk)
        if host.halted():
            break
    assert host.halted(), "UART oracle test did not halt"

    # Let final stop bit finish arriving at UartSink
    for _ in range(200):
        await RisingEdge(dut.clk)

    got_tx = list(await uart_sink.read(count=3))
    assert got_tx == tx_expected, f"cocotbext UartSink got {got_tx} != {tx_expected}"

    got_rx = [await host.pop_fifo1() for _ in range(3)]
    got_ok = [await host.pop_fifo2() for _ in range(3)]
    assert got_rx == rx_expected, f"DUT UART RX got {got_rx} != {rx_expected}"
    assert got_ok == [1, 1, 1], f"DUT UART framing match {got_ok} != [1, 1, 1]"


@cocotb.test()
async def test_oracle_2_spi_cocotbext(dut):
    """Verify full-duplex SPI Mode 0 Master against unmodified cocotbext-spi SpiSlaveBase."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    host = OracleHost(dut)
    await host.reset(proto_mode=1)

    spi_bus = SpiBus(dut, sclk_name="spi_sclk", mosi_name="spi_mosi", miso_name="spi_miso", cs_name="spi_cs_n")
    miso_expected = [0x5A, 0xE1, 0x18]
    mosi_expected = [0x9F, 0x3C, 0xA5]
    oracle_target = OracleSpiTarget(spi_bus, tx_bytes=miso_expected)

    prog = [
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1
        (OP_CFG_WC, 0, "data_pin", 1),         # MOSI
        (OP_CFG_WC, 0, "rx_pin", 2),           # MISO
        (OP_CFG_WC, 0, "clk_pin", 0),          # SCLK
        (OP_CFG_WC, 0, "clk_idle", 0),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),
        (OP_CFG_WC, 0, "period", 24),
        (OP_CFG_WC, 0, "t_split0", 12),
        (OP_CFG_WC, 0, "t_split1", 12),
        (OP_CFG_WC, 0, "sample_offset", 18),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_SLEEP, 20),
        (OP_PIN_SET, 0b1000, 0b0000, 0b1000),  # CS# = 0
        (OP_SLEEP, 8),
        (OP_LDI, "R0", 3),
        "loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@done"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_SLEEP, 8),
        (OP_DJNZ, "R0", "@loop"),
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1
        (OP_SLEEP, 8),
        "done:",
        (OP_HALT,),
    ]
    await host.load_program(prog)
    for b in mosi_expected:
        await host.push_fifo0(b)
    await host.start_fsm()

    for _ in range(4000):
        await RisingEdge(dut.clk)
        if host.halted():
            break
    assert host.halted(), "SPI oracle test did not halt"
    for _ in range(20):
        await RisingEdge(dut.clk)

    got_miso = [await host.pop_fifo1() for _ in range(3)]
    assert oracle_target.rx_bytes == mosi_expected, (
        f"cocotbext SpiSlaveBase received {oracle_target.rx_bytes} != {mosi_expected}"
    )
    assert got_miso == miso_expected, f"DUT SPI MISO got {got_miso} != {miso_expected}"
    assert oracle_target.idle.is_set()


@cocotb.test()
async def test_oracle_spi_mode1(dut):
    """CPOL=0, CPHA=1. Launch MOSI on rising edges and hold across falling edges."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    host = OracleHost(dut)
    await host.reset(proto_mode=1)
    bus = SpiBus(dut, sclk_name="spi_sclk", mosi_name="spi_mosi", miso_name="spi_miso", cs_name="spi_cs_n")
    mosi = bytes([0x9F, 0x3C, 0xA5])
    miso = bytes([0x5A, 0xE1, 0x18])
    target = OracleSpiTarget(bus, list(miso), cpha=True)
    # One continuous 24-bit word. At the last falling edge the pad returns
    # to idle, so keep the last MOSI value through that edge.
    await host.load_program([
        (OP_PIN_SET, 8, 8, 8),
        (OP_CFG_WC, 0, "data_pin", 1),
        (OP_CFG_WC, 0, "rx_pin", 2),
        (OP_CFG_WC, 0, "clk_pin", 0),
        (OP_CFG_WC, 0, "clk_idle", 0),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 0, "idle_out", mosi[-1] & 1),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),
        (OP_CFG_WC, 0, "period", 24),
        (OP_CFG_WC, 0, "t_split0", 12),
        (OP_CFG_WC, 0, "t_split1", 12),
        (OP_CFG_WC, 0, "lut4", 0xFC30),  # phase ? raw : prev
        (OP_CFG_WC, 0, "sample_offset", 20),
        (OP_CFG_WC, 0, "frame_len", 24),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_PIN_SET, 8, 0, 8),
        (OP_SLEEP, 8),
        (OP_START_WC, 1),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_PIN_SET, 8, 8, 8),
        (OP_SLEEP, 8),
        (OP_HALT,),
        "fail:", (OP_HALT,),
    ])
    await host.push_fifo0(int.from_bytes(mosi, "big"))
    await host.start_fsm()
    for _ in range(3000):
        await RisingEdge(dut.clk)
        if host.halted():
            break
    assert host.halted() and target.idle.is_set()
    assert bytes(target.rx_bytes) == mosi
    assert await host.pop_fifo1() == int.from_bytes(miso, "big")


@cocotb.test()
async def test_oracle_3_i2c_cocotbext(dut):
    """Verify open-drain I2C Master write + ACK against unmodified cocotbext-i2c I2cMemory."""
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())
    host = OracleHost(dut)
    await host.reset(proto_mode=2)

    i2c_mem = I2cMemory(
        sda=dut.i2c_sda_i,
        sda_o=dut.i2c_sda_ext_o,
        scl=dut.i2c_scl_i,
        scl_o=dut.i2c_scl_ext_o,
        addr=0x50,
        size=256,
    )

    i2c_period = 120
    # Write 0xA0 (addr 0x50, W), mem_addr=0x04, data=0x5C, data=0xA3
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
        (OP_SLEEP, 30),
        # START
        (OP_PIN_SET, 0b11, 0b00, 0b10),
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 20),
        (OP_LDI, "R0", 4),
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
        (OP_SLEEP, 30),
        (OP_HALT,),
    ]
    await host.load_program(prog)
    for b in [0xA0, 0x04, 0x5C, 0xA3]:
        await host.push_fifo0(b)
    await host.start_fsm()

    for _ in range(10000):
        await RisingEdge(dut.clk)
        if host.halted():
            break
    assert host.halted(), "I2C oracle test did not halt"

    acks = [await host.pop_fifo2() for _ in range(4)]
    assert acks == [0, 0, 0, 0], f"I2C ACK bits from cocotbext I2cMemory: {acks} != [0,0,0,0]"
    assert list(i2c_mem.mem[0x04:0x06]) == [0x5C, 0xA3], (
        f"cocotbext I2cMemory[0x04:0x06] = {list(i2c_mem.mem[0x04:0x06])} != [0x5C, 0xA3]"
    )
