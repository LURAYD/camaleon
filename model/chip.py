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

from .affine import AffineUnit
from .crc_unit import CrcUnit
from .host_spi import HostSpiSlave
from .learn_unit import LearnUnit
from .micro_fsm import MicroFSM
from .wire_cell import WC_DUPLEX, WC_TX, WC_TX_MIMIC, WireCell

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
EV_AFF_RESULT = 1 << 10
EV_AFF_ERROR = 1 << 11


@dataclass
class ProtocolChip:
    wcs: List[WireCell] = field(default_factory=lambda: [WireCell(i) for i in range(4)])
    learn: LearnUnit = field(default_factory=LearnUnit)
    crc: CrcUnit = field(default_factory=CrcUnit)
    fsm: MicroFSM = field(default_factory=MicroFSM)
    spi: HostSpiSlave = field(default_factory=HostSpiSlave)
    affine: AffineUnit = field(default_factory=AffineUnit)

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
    reflex_tx: bool = False
    reflex_rejected: bool = False
    rx_overrun: bool = False

    @property
    def wc1_reserved(self) -> bool:
        return self.reflex_pending or self.reflex_tx or self.affine.reserved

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
        self.affine = AffineUnit()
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
        self.reflex_tx = False
        self.reflex_rejected = False
        self.rx_overrun = False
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
        self.reflex_tx = True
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

        if self.affine.mode:
            wc1 = self.wcs[1]
            next_out = (next_out & ~1) | wc1.out_data
            next_oe = (next_oe & ~1) | (wc1.oe_data if self.affine.state == "tx" else 0)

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
        self.affine.step(self.wcs)
        if self.affine.result:
            ev_bits |= EV_AFF_RESULT
        if self.affine.reason:
            ev_bits |= EV_AFF_ERROR
        reflex_trig = not self.affine.mode and self.reflex_en and (
            self.wcs[0].ev_match if self.reflex_on_match else self.wcs[0].ev_done
        )
        wc0, wc1 = self.wcs[:2]
        if wc1.ev_done:
            self.reflex_tx = False
        ready = not (wc1.active or wc1.armed) and wc1.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC)
        accept = reflex_trig and ready and not self.wc1_reserved
        if reflex_trig and not accept:
            self.reflex_rejected = True
        if self.reflex_pending:
            self.reflex_timer -= 1
            if self.reflex_timer == 0:
                self.reflex_pending = False
                self._fire_reflex_wc1(self.reflex_latched_pay, pins_in_sync)
        elif accept:
            if self.reflex_fwd_payload:
                wc0.rx_unread = False
            if self.reflex_delay:
                self.reflex_pending = True
                self.reflex_timer = self.reflex_delay
                self.reflex_latched_pay = wc0.rx_payload
            else:
                self._fire_reflex_wc1(wc0.rx_payload, pins_in_sync)

        # 7. Step Micro-FSM transaction orchestrator
        self.fsm.step(self, ev_bits, pins_in_sync)
        self.rx_overrun |= any(wc.rx_lost for wc in self.wcs)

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
        """Autonomous responder snapshot of generic Yosys 0.71 synth -noabc, excluding SRAM bits.

        Per-block totals retain hierarchy. See docs/DESIGN_NOTES.md for reproduction.
        """
        counts = {
            "wc0_wc1_flops": 2 * 383,
            "wc2_wc3_flops": 2 * 255,
            "learn_flops": 316,
            "fsm_flops": 354,
            "crc_flops": 175,
            "affine_flops": 215,
            "reflex_flops": 71,  # includes sticky RX status
            "host_io_flops": 108 + 3 * 269 + 137 + 60,
        }
        return {
            **counts,
            "total_flops": sum(counts.values()),
            "flattened_flops": 3506,
            "sram_macros": 1,
            "generic_comb_primitives": 29395,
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
