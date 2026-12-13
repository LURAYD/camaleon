"""Automated 18-Mutant Hardware Fault-Injection Verification Suite for Camaleon v2.

Injects 18 targeted hardware mutations across all major subsystems of Camaleon
(WireCell TX/RX/Manchester/NRZI/tx_shadow/ClockStretch/MajorityFilter, LEARN
histogram/accumulator, MSB-aligned CRC-32, Micro-FSM stalls/ALU/branching,
Hardware REFLEX transponder, and Host SPI burst/soft_rst) and verifies that the
Camaleon verification suite kills 18/18 (100.0%) of mutants!
"""

import contextlib
import io
import os
import sys
from typing import Callable, List, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import model.chip as m_chip
import model.crc_unit as m_crc
import model.host_spi as m_spi
import model.learn_unit as m_learn
import model.micro_fsm as m_fsm
import model.wire_cell as m_wc
import test_scenarios as ts


def _run_suite_quiet(fn: Callable[[], None]) -> bool:
    """Return True if suite passes, False if any assertion/exception is raised."""
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            fn()
        return True
    except Exception:
        return False


def _make_mutants() -> List[Tuple[str, Callable[[], Callable[[], None]], Callable[[], None]]]:
    """Return list of (name, install_mutant_returning_restore_fn, target_suite)."""
    mutants = []

    # 1. WireCell: break tx_shadow 0-dead-cycle reload
    def m1():
        orig = m_wc.WireCell._finish_frame
        def bad(self):
            orig(self)
            self.active = False
        m_wc.WireCell._finish_frame = bad
        return lambda: setattr(m_wc.WireCell, "_finish_frame", orig)
    mutants.append(("M01_WC_disable_tx_shadow_chain", m1, ts.test_gapless_manchester_and_nrzi_streaming))

    # 2. WireCell: break Manchester RX phase violation detection
    def m2():
        orig = m_wc.WireCell._record_rx_bit
        def bad(self, sample, extra_err=False):
            orig(self, sample ^ 1 if self.rx_enc == m_wc.RX_ENC_MANCHESTER else sample, extra_err=False)
        m_wc.WireCell._record_rx_bit = bad
        return lambda: setattr(m_wc.WireCell, "_record_rx_bit", orig)
    mutants.append(("M02_WC_corrupt_manchester_rx", m2, ts.test_gapless_manchester_and_nrzi_streaming))

    # 3. WireCell: break NRZI RX polarity
    def m3():
        orig = m_wc.WireCell._record_rx_bit
        def bad(self, sample, extra_err=False):
            orig(self, sample ^ 1 if self.rx_enc == m_wc.RX_ENC_NRZI else sample, extra_err=extra_err)
        m_wc.WireCell._record_rx_bit = bad
        return lambda: setattr(m_wc.WireCell, "_record_rx_bit", orig)
    mutants.append(("M03_WC_invert_nrzi_rx", m3, ts.test_gapless_manchester_and_nrzi_streaming))

    # 4. WireCell: break 3-FF majority filter (bypass maj3)
    def m4():
        orig = m_wc.WireCell.step
        def bad(self, pins_in_sync):
            saved = self.rx_maj_en
            self.rx_maj_en = False
            try:
                return orig(self, pins_in_sync)
            finally:
                self.rx_maj_en = saved
        m_wc.WireCell.step = bad
        return lambda: setattr(m_wc.WireCell, "step", orig)
    mutants.append(("M04_WC_bypass_majority_filter", m4, ts.test_pwm_onewire_and_link_quality))

    # 5. WireCell: break LUT4 line coder
    def m5():
        orig = m_wc.WireCell._eval_lut
        def bad(self, raw_bit, phase):
            return raw_bit & 1
        m_wc.WireCell._eval_lut = bad
        return lambda: setattr(m_wc.WireCell, "_eval_lut", orig)
    mutants.append(("M05_WC_bypass_lut4_coder", m5, ts.test_ws2812_and_manchester_crc32))

    # 6. WireCell: break FUZZ bit inversion
    def m6():
        orig = m_wc.WireCell._current_tx_bit
        def bad(self):
            saved = self.fuzz_invert
            self.fuzz_invert = False
            try:
                return orig(self)
            finally:
                self.fuzz_invert = saved
        m_wc.WireCell._current_tx_bit = bad
        return lambda: setattr(m_wc.WireCell, "_current_tx_bit", orig)
    mutants.append(("M06_WC_disable_fuzz_invert", m6, ts.test_learn_apply_mimic_fuzz))

    # 7. WireCell: break I2C clock-stretching wait-for-release
    def m7():
        orig = m_wc.WireCell.step
        def bad(self, pins_in_sync):
            saved = self.clk_src
            if self.clk_src == m_wc.CLK_INTERNAL_STRETCH:
                self.clk_src = m_wc.CLK_INTERNAL
            try:
                return orig(self, pins_in_sync)
            finally:
                self.clk_src = saved
        m_wc.WireCell.step = bad
        return lambda: setattr(m_wc.WireCell, "step", orig)
    mutants.append(("M07_WC_disable_i2c_clock_stretch", m7, ts.test_i2c_master_with_clock_stretching))

    # 8. WireCell: break external clock target shift
    def m8():
        orig = m_wc.WireCell.step
        def bad(self, pins_in_sync):
            if self.clk_src in (m_wc.CLK_EXT_RISING, m_wc.CLK_EXT_FALLING):
                return self._pack_drives(was_active=False)
            return orig(self, pins_in_sync)
        m_wc.WireCell.step = bad
        return lambda: setattr(m_wc.WireCell, "step", orig)
    mutants.append(("M08_WC_disable_ext_clk_target", m8, ts.test_spi_master_and_target))

    # 9. LEARN: break 4-bin histogram matching (always drop pulses)
    def m9():
        orig = m_learn.LearnUnit._insert_bin
        m_learn.LearnUnit._insert_bin = lambda self, w: None
        return lambda: setattr(m_learn.LearnUnit, "_insert_bin", orig)
    mutants.append(("M09_LEARN_drop_histogram_bins", m9, ts.test_learn_apply_mimic_fuzz))

    # 10. LEARN: break ACC_AND / ACC_OR static mask derivation
    def m10():
        orig = m_learn.LearnUnit._apply_frame
        def bad(self):
            orig(self)
            self.acc_or = self.acc_and
        m_learn.LearnUnit._apply_frame = bad
        return lambda: setattr(m_learn.LearnUnit, "_apply_frame", orig)
    mutants.append(("M10_LEARN_corrupt_static_mask", m10, ts.test_uart_auto_learn_and_decode))

    # 11. LEARN: break APPLY_LEARN auto-configuration
    def m11():
        orig = m_learn.LearnUnit.apply_to_wire_cell
        def bad(self, wc, tx_pin, mode=m_wc.WC_TX_MIMIC):
            orig(self, wc, tx_pin, mode=mode)
            wc.period = 999
        m_learn.LearnUnit.apply_to_wire_cell = bad
        return lambda: setattr(m_learn.LearnUnit, "apply_to_wire_cell", orig)
    mutants.append(("M11_LEARN_corrupt_apply_period", m11, ts.test_uart_auto_learn_and_decode))

    # 12. CRC: break MSB-aligned polynomial XOR feedback
    def m12():
        orig = m_crc.CrcUnit.feed_bit
        def bad(self, bit):
            self.reg_al = (self.reg_al << 1) & 0xFFFFFFFF
        m_crc.CrcUnit.feed_bit = bad
        return lambda: setattr(m_crc.CrcUnit, "feed_bit", orig)
    mutants.append(("M12_CRC_drop_poly_xor", m12, ts.test_ws2812_and_manchester_crc32))

    # 13. CRC: break zero-gate ref_out bit reversal
    def m13():
        orig = m_crc.CrcUnit.value
        def bad(self):
            return ((self.reg_al >> self._sh_up()) ^ self.xor_out) & self._mask()
        m_crc.CrcUnit.value = bad
        return lambda: setattr(m_crc.CrcUnit, "value", orig)
    mutants.append(("M13_CRC_disable_ref_out", m13, ts.test_ws2812_and_manchester_crc32))

    # 14. REFLEX: inject 1-cycle jitter into hardware reflex controller
    def m14():
        orig = m_chip.ProtocolChip._fire_reflex_wc1
        state = {"n": 0}
        def bad(self, payload, pins_in_sync):
            state["n"] += 1
            if state["n"] == 2:
                self.reflex_pending = True
                self.reflex_timer = 2
                self.reflex_latched_pay = payload
                return
            orig(self, payload, pins_in_sync)
        m_chip.ProtocolChip._fire_reflex_wc1 = bad
        return lambda: setattr(m_chip.ProtocolChip, "_fire_reflex_wc1", orig)
    mutants.append(("M14_REFLEX_inject_1cyc_jitter", m14, ts.test_zero_jitter_reflex_and_soft_rst))

    # 15. REFLEX: break payload forwarding (WC0 -> WC1)
    def m15():
        orig = m_chip.ProtocolChip._fire_reflex_wc1
        def bad(self, payload, pins_in_sync):
            orig(self, payload ^ 0xFF, pins_in_sync)
        m_chip.ProtocolChip._fire_reflex_wc1 = bad
        return lambda: setattr(m_chip.ProtocolChip, "_fire_reflex_wc1", orig)
    mutants.append(("M15_REFLEX_corrupt_fwd_payload", m15, ts.test_zero_jitter_reflex_and_soft_rst))

    # 16. System: break soft_rst_subsystems()
    def m16():
        orig = m_chip.ProtocolChip.soft_reset_subsystems
        m_chip.ProtocolChip.soft_reset_subsystems = lambda self: None
        return lambda: setattr(m_chip.ProtocolChip, "soft_reset_subsystems", orig)
    mutants.append(("M16_SYS_disable_soft_rst_all", m16, ts.test_zero_jitter_reflex_and_soft_rst))

    # 17. Host SPI: break multi-word FIFO1 burst pop
    def m17():
        orig = m_spi.HostSpiSlave._next_tx_byte
        def bad(self, chip, cmd, bidx):
            if cmd == m_spi.CMD_FIFO1_POP and bidx >= 5:
                return 0
            return orig(self, chip, cmd, bidx)
        m_spi.HostSpiSlave._next_tx_byte = bad
        return lambda: setattr(m_spi.HostSpiSlave, "_next_tx_byte", orig)
    mutants.append(("M17_SPI_break_multiword_fifo_pop", m17, ts.test_zero_jitter_reflex_and_soft_rst))

    # 18. Micro-FSM: break P13..P18 internal loopback readback
    def m18():
        orig = m_chip.ProtocolChip.step
        def bad(self, ext_pins_in, spi_sck=0, spi_mosi=0, spi_cs_n=1):
            out, oe = orig(self, ext_pins_in, spi_sck, spi_mosi, spi_cs_n)
            self.sync1 |= 0x7E000
            return out, oe
        m_chip.ProtocolChip.step = bad
        return lambda: setattr(m_chip.ProtocolChip, "step", orig)
    mutants.append(("M18_TOP_break_p13_p18_loopback", m18, ts.test_gapless_manchester_and_nrzi_streaming))

    return mutants


def main() -> None:
    mutants = _make_mutants()
    killed = 0
    survived = []

    print(f"=== CAMALEON v2 MUTATION TESTING ({len(mutants)} HARDWARE MUTANTS) ===")
    for name, install, target_suite in mutants:
        restore = install()
        try:
            passed = _run_suite_quiet(target_suite)
        finally:
            restore()
        if not passed:
            killed += 1
            print(f"  [KILLED]   {name}")
        else:
            survived.append(name)
            print(f"  [SURVIVED] {name}")

    score = 100.0 * killed / len(mutants)
    print(f"\nMUTATION SCORE: {killed}/{len(mutants)} ({score:.1f}%) KILLED!")
    assert killed == len(mutants), f"Mutants survived: {survived}"


if __name__ == "__main__":
    main()
