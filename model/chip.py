"""Top-level cycle-accurate ASIC model + realistic open-drain / push-pull bus harness.

Models physical Tiny Tapeout IHP 130nm CMOS5L timing boundaries:
- 19 protocol pins (P0..P7 bidi, P8..P12 in, P13..P18 out with internal readback loopback)
- 2-FF input synchronizers on every input pin (2 cycles input latency)
- 1-cycle registered outputs on every output pin (1 cycle output latency)
- 0.0 ns jitter hardware AUTO_REPLY reflex controller (WC0 -> WC1)
- Host SPI Mode 0 slave on ui_in[2:0] -> uo_out[0] (MISO), uo_out[1] (HOST_IRQ)
- Wired-AND open-drain pull-up/pull-down bus + push-pull contention detection!
"""

from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from .crc_unit import CrcUnit
from .host_spi import HostSpiSlave
from .learn_unit import LearnUnit
from .micro_fsm import MicroFSM
from .wire_cell import WireCell

# Event bit masks delivered to Micro-FSM WAIT_EV
EV_WC0_DONE = 1 << 0
EV_WC1_DONE = 1 << 1
EV_WC2_DONE = 1 << 2
EV_WC3_DONE = 1 << 3
EV_WC0_MATCH = 1 << 4
EV_WC1_MATCH = 1 << 5
EV_WC0_EDGE = 1 << 6
EV_WC1_EDGE = 1 << 7
EV_LEARN_DONE = 1 << 8
EV_FIFO0_READY = 1 << 9


@dataclass
class ProtocolChip:
    wcs: List[WireCell] = field(default_factory=lambda: [WireCell(i) for i in range(4)])
    learn: LearnUnit = field(default_factory=LearnUnit)
    crc: CrcUnit = field(default_factory=CrcUnit)
    fsm: MicroFSM = field(default_factory=MicroFSM)
    spi: HostSpiSlave = field(default_factory=HostSpiSlave)

    # Host FIFOs (modeled over SPI in RTL)
    host_tx_fifo: List[int] = field(default_factory=list)
    host_rx_fifo: List[int] = field(default_factory=list)
    host_status_fifo: List[int] = field(default_factory=list)
    host_aux_fifo: List[int] = field(default_factory=list)

    # 0.0 ns jitter Hardware Reflex Controller (WC0 -> WC1)
    reflex_en: bool = False
    reflex_on_match: bool = True
    reflex_fwd_payload: bool = False
    reflex_delay: int = 0
    reflex_pending: bool = False
    reflex_timer: int = 0
    reflex_latched_pay: int = 0

    # Physical pad registers (2-FF input sync + 1-FF output reg)
    sync1: int = 0x7FFFF
    sync2: int = 0x7FFFF
    pad_out: int = 0
    pad_oe: int = 0
    host_irq: int = 0
    cycle: int = 0

    def soft_reset_subsystems(self) -> None:
        for wc in self.wcs:
            wc.full_reset()
        self.learn.full_reset()
        self.crc.full_reset()
        self.host_tx_fifo.clear()
        self.host_rx_fifo.clear()
        self.host_status_fifo.clear()
        self.host_aux_fifo.clear()
        self.reflex_en = False
        self.reflex_on_match = True
        self.reflex_fwd_payload = False
        self.reflex_delay = 0
        self.reflex_pending = False
        self.reflex_timer = 0
        self.reflex_latched_pay = 0
        self.fsm.pin_out_ovr = 0
        self.fsm.pin_oe_ovr = 0

    def reset(self, pull_levels: int = 0x7FFFF) -> None:
        self.soft_reset_subsystems()
        self.fsm.reset()
        self.spi.reset()
        self.sync1 = pull_levels & 0x7FFFF
        self.sync2 = pull_levels & 0x7FFFF
        self.pad_out = 0
        self.pad_oe = 0
        self.host_irq = 0
        self.cycle = 0

    def _fire_reflex_wc1(self, payload: int, pins_in_sync: int) -> None:
        wc1 = self.wcs[1]
        tx_w = payload if self.reflex_fwd_payload else wc1.tx_data
        pin_v = (pins_in_sync >> wc1.rx_pin) & 1 if wc1.rx_pin < 19 else 1
        clk_v = (pins_in_sync >> wc1.clk_pin) & 1 if wc1.clk_pin < 19 else 0
        wc1.start(tx_word=tx_w, pin_in=pin_v, clk_in=clk_v)

    def step(
        self,
        ext_pins_in: int,
        spi_sck: int = 0,
        spi_mosi: int = 0,
        spi_cs_n: int = 1,
    ) -> Tuple[int, int]:
        pins_in_sync = self.sync2

        # 1. Step Host SPI Slave
        self.spi.step(self, spi_sck, spi_mosi, spi_cs_n)

        # 2. Step all 4 spatial Wire Cells in parallel
        next_out = self.fsm.pin_out_ovr
        next_oe = self.fsm.pin_oe_ovr

        for wc in self.wcs:
            drives = wc.step(pins_in_sync)
            for p, (v, oe) in drives.items():
                if v:
                    next_out |= 1 << p
                else:
                    next_out &= ~(1 << p)
                if oe:
                    next_oe |= 1 << p
                else:
                    next_oe &= ~(1 << p)

        # Enforce Tiny Tapeout physical pin directions:
        next_oe &= ~(((1 << 5) - 1) << 8)
        next_oe |= (((1 << 6) - 1) << 13)

        # 3. Step hardware LEARN engine in parallel
        self.learn.step(pins_in_sync)

        # 4. Step nibble-serial CRC engine
        self.crc.step()

        # 5. Collect event vector for Micro-FSM
        ev_bits = 0
        if self.wcs[0].ev_done:
            ev_bits |= EV_WC0_DONE
        if self.wcs[1].ev_done:
            ev_bits |= EV_WC1_DONE
        if self.wcs[2].ev_done:
            ev_bits |= EV_WC2_DONE
        if self.wcs[3].ev_done:
            ev_bits |= EV_WC3_DONE
        if self.wcs[0].ev_match:
            ev_bits |= EV_WC0_MATCH
        if self.wcs[1].ev_match:
            ev_bits |= EV_WC1_MATCH
        if self.wcs[0].ev_edge:
            ev_bits |= EV_WC0_EDGE
        if self.wcs[1].ev_edge:
            ev_bits |= EV_WC1_EDGE
        if self.learn.ev_learn_done:
            ev_bits |= EV_LEARN_DONE
        if len(self.host_tx_fifo) > 0:
            ev_bits |= EV_FIFO0_READY

        # 6. Step 0.0 ns Jitter Hardware Reflex Controller (WC0 -> WC1)
        reflex_trig = self.reflex_en and (
            self.wcs[0].ev_match if self.reflex_on_match else self.wcs[0].ev_done
        )
        if reflex_trig:
            if self.reflex_delay == 0:
                self._fire_reflex_wc1(self.wcs[0].rx_payload, pins_in_sync)
            else:
                self.reflex_pending = True
                self.reflex_timer = self.reflex_delay
                self.reflex_latched_pay = self.wcs[0].rx_payload
        elif self.reflex_pending:
            if self.reflex_timer <= 1:
                self.reflex_pending = False
                self._fire_reflex_wc1(self.reflex_latched_pay, pins_in_sync)
            else:
                self.reflex_timer -= 1

        # 7. Step Micro-FSM transaction orchestrator
        self.fsm.step(self, ev_bits, pins_in_sync)

        # 8. Update 2-FF input synchronizers (with P13..P18 loopback), pad outputs, and HOST_IRQ
        pins_sample = (ext_pins_in & 0x1FFF) | (self.pad_out & 0x7E000)
        self.sync2 = self.sync1
        self.sync1 = pins_sample & 0x7FFFF
        self.pad_out = next_out & 0x7FFFF
        self.pad_oe = next_oe & 0x7FFFF
        self.host_irq = (
            1
            if self.spi.irq_en
            and (
                self.fsm.halted
                or len(self.host_rx_fifo) > 0
                or len(self.host_status_fifo) > 0
                or self.learn.state == 3
            )
            else 0
        )
        self.cycle += 1
        return self.pad_out, self.pad_oe

    def estimated_budget(self) -> Dict[str, int]:
        """Itemised flip-flop and cell budget for IHP 130nm CMOS5L (8x4 tiles)."""
        wc01_flops = 2 * 204
        wc23_flops = 2 * 116
        learn_flops = 210
        fsm_flops = 148
        crc_flops = 96
        reflex_flops = 52
        host_io_flops = 310
        total_flops = (
            wc01_flops + wc23_flops + learn_flops + fsm_flops + crc_flops + reflex_flops + host_io_flops
        )
        return {
            "wc0_wc1_flops": wc01_flops,
            "wc2_wc3_flops": wc23_flops,
            "learn_flops": learn_flops,
            "fsm_flops": fsm_flops,
            "crc_flops": crc_flops,
            "reflex_flops": reflex_flops,
            "host_io_flops": host_io_flops,
            "total_flops": total_flops,
            "sram_macros": 1,
            "est_comb_cells": 3600,
            "tile_budget_cells": 32000,
        }


class BusBench:
    """Wired-AND + push-pull contention bus resolver between chip and external devices."""

    def __init__(self, pull_levels: int = 0x7FFFF) -> None:
        self.pull_levels = pull_levels & 0x7FFFF
        self.contention_events: List[Tuple[int, int]] = []

    def resolve(
        self,
        cycle: int,
        chip_out: int,
        chip_oe: int,
        ext_out: int,
        ext_oe: int,
    ) -> int:
        bus = 0
        for p in range(19):
            c_drv = (chip_oe >> p) & 1
            e_drv = (ext_oe >> p) & 1
            c_val = (chip_out >> p) & 1
            e_val = (ext_out >> p) & 1
            if c_drv and e_drv:
                if c_val != e_val:
                    self.contention_events.append((cycle, p))
                val = c_val & e_val
            elif c_drv:
                val = c_val
            elif e_drv:
                val = e_val
            else:
                val = (self.pull_levels >> p) & 1
            if val:
                bus |= 1 << p
        return bus
