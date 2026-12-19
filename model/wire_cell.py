"""Cycle-accurate model of a Structured Spatial Wire Cell (WC0-WC3).

100% single-clock posedge synchronous hardware model.
Supports:
- TX, RX, DUPLEX, TX_MIMIC (with STATIC_VAL/STATIC_MASK + FUZZ), RX_MATCH (with error tolerance)
- Zero-dead-cycle double-buffered packet streaming via tx_shadow (WC0/WC1)
- Hardware Manchester IEEE 802.3 RX (+ mid-bit CDR phase lock) & USB NRZI RX (rx_enc)
- On-the-fly bitwise payload extraction & mismatch_cnt accumulation
- Optional 3-FF RX majority vote filter (rx_maj_en)
- PWM / 1-Wire RX pulse-width decoder (rx_pwm_mode, rx_pwm_inv)
- Dual-split waveform generator (T_SPLIT0, T_SPLIT1) + 16-bit LUT4 line coder
- Open-drain pin control + generic wait-for-release clock stretching (CLK_SRC=3)
- External clock edge triggering (CLK_SRC=1 rising / CLK_SRC=2 falling) for SPI/PS2 targets
- Bit stuffing (CSR stuff): after N counted bits TX inserts, and RX removes and checks, a complement bit
"""

from dataclasses import dataclass
from typing import Dict, Tuple

# WireCell modes
WC_IDLE = 0
WC_TX = 1
WC_RX = 2
WC_DUPLEX = 3
WC_TX_MIMIC = 4
WC_RX_MATCH = 5

# Clock sources
CLK_INTERNAL = 0
CLK_EXT_RISING = 1
CLK_EXT_FALLING = 2
CLK_INTERNAL_STRETCH = 3  # Open-drain clock with wait-for-release pause

# RX start trigger
RX_START_IMMEDIATE = 0
RX_START_FALLING = 1
RX_START_RISING = 2

# RX line decoding modes
RX_ENC_NRZ = 0
RX_ENC_MANCHESTER = 1
RX_ENC_NRZI = 2

# Generic LUT4 line-coding constants (index = {raw_bit, prev_bit, phase, state_ff})
LUT_NRZ = 0xFF00
LUT_NRZ_INV = 0x00FF
LUT_NRZI = 0xF00F
LUT_MANCHESTER_8023 = 0xCC33  # bit 1: 0->1, bit 0: 1->0
LUT_PWM_HIGH_FIRST = 0x3333   # WS2812: high while phase==0, low while phase==1
LUT_PWM_LOW_FIRST = 0xCCCC    # 1-Wire write slot: low while phase==0, release while phase==1

PIN_NONE = 0x1F


@dataclass
class WireCell:
    cell_id: int

    # Configuration registers (loaded via CSR writes or APPLY_LEARN)
    data_pin: int = 0
    rx_pin: int = 0
    clk_pin: int = PIN_NONE
    open_drain: bool = False
    clk_open_drain: bool = False
    clk_idle: int = 0
    cpha: int = 0
    mode: int = WC_IDLE
    bit_order: int = 0      # 0 = LSB first, 1 = MSB first
    period: int = 20
    t_split0: int = 10
    t_split1: int = 10
    sample_offset: int = 10
    clk_src: int = CLK_INTERNAL
    rx_start_edge: int = RX_START_IMMEDIATE
    lut4: int = LUT_NRZ
    frame_len: int = 8
    idle_out: int = 1
    drive_when_idle: bool = False

    # Static mask & fuzz registers
    static_val: int = 0
    static_mask: int = 0
    err_tol: int = 0
    fuzz_en: bool = False
    fuzz_bit: int = 0
    fuzz_invert: bool = False
    fuzz_delta: int = 0
    rx_maj_en: bool = False
    rx_pwm_mode: bool = False
    rx_pwm_inv: bool = False
    rx_enc: int = RX_ENC_NRZ
    stuff_len: int = 0      # 0 = off, else run length N (1..7) that triggers a stuff bit
    stuff_ones: int = 0     # 1 = count consecutive ones (USB, HDLC), 0 = consecutive equal bits (CAN)

    # Runtime datapath registers
    active: bool = False
    armed: bool = False
    tx_data: int = 0
    tx_shadow: int = 0
    tx_shadow_valid: bool = False
    rx_raw: int = 0
    rx_payload: int = 0
    rx_unread: bool = False
    rx_lost: bool = False
    mismatch_cnt: int = 0
    match_ok: bool = False

    # Internal counters / state
    bit_idx: int = 0
    payload_idx: int = 0
    rx_pay_idx: int = 0
    timer: int = 0
    prev_bit: int = 1
    state_ff: int = 0
    rx_hist: int = 0x3
    prev_rx_in: int = 1
    prev_clk_in: int = 0
    first_half_rx: int = 0
    sampled_this_bit: bool = False
    resynced_this_bit: bool = False
    in_pulse: bool = False
    stretch_wait_cnt: int = 0
    run_cnt: int = 0        # length of the current counted run
    run_bit: int = 0        # value of the current run (equal-bits mode)
    stuff_slot: bool = False  # current bit slot carries a stuff bit
    slot_rx_bit: int = 0    # last decoded RX bit, counted at the end of the slot
    last_tx_bit: int = 0    # logical TX bit of the current slot

    # Combinational drive outputs for current cycle
    out_data: int = 1
    oe_data: int = 0
    out_clk: int = 0
    oe_clk: int = 0

    # 1-cycle event flags emitted to Micro-FSM
    ev_done: bool = False
    ev_match: bool = False
    ev_err: bool = False
    ev_edge: bool = False

    @property
    def max_bits(self) -> int:
        return 32 if self.cell_id < 2 else 16

    @property
    def data_mask(self) -> int:
        return 0xFFFFFFFF if self.cell_id < 2 else 0xFFFF

    @property
    def has_fuzz(self) -> bool:
        return self.cell_id < 2

    @property
    def has_shadow(self) -> bool:
        return self.cell_id < 2

    def full_reset(self) -> None:
        self.data_pin = 0
        self.rx_pin = 0
        self.clk_pin = PIN_NONE
        self.open_drain = False
        self.clk_open_drain = False
        self.clk_idle = 0
        self.cpha = 0
        self.mode = WC_IDLE
        self.bit_order = 0
        self.period = 20
        self.t_split0 = 10
        self.t_split1 = 10
        self.sample_offset = 10
        self.clk_src = CLK_INTERNAL
        self.rx_start_edge = RX_START_IMMEDIATE
        self.lut4 = LUT_NRZ
        self.frame_len = 8
        self.idle_out = 1
        self.drive_when_idle = False
        self.static_val = 0
        self.static_mask = 0
        self.err_tol = 0
        self.fuzz_en = False
        self.fuzz_bit = 0
        self.fuzz_invert = False
        self.fuzz_delta = 0
        self.rx_maj_en = False
        self.rx_pwm_mode = False
        self.rx_pwm_inv = False
        self.rx_enc = RX_ENC_NRZ
        self.stuff_len = 0
        self.stuff_ones = 0
        self.tx_data = 0
        self.tx_shadow = 0
        self.tx_shadow_valid = False
        self.reset()

    def reset(self) -> None:
        self.active = False
        self.armed = False
        self.tx_shadow_valid = False
        self.bit_idx = 0
        self.payload_idx = 0
        self.rx_pay_idx = 0
        self.timer = 0
        self.prev_bit = self.idle_out & 1
        self.state_ff = 0
        self.first_half_rx = 0
        self.sampled_this_bit = False
        self.resynced_this_bit = False
        self.in_pulse = False
        self.stretch_wait_cnt = 0
        self._clear_stuff_state()
        self.ev_done = False
        self.ev_match = False
        self.ev_err = False
        self.ev_edge = False
        self.rx_raw = 0
        self.rx_payload = 0
        self.mismatch_cnt = 0
        self.match_ok = False
        self.rx_unread = False
        self.rx_lost = False
        self._drive_idle()

    def load_tx_word(self, val: int) -> None:
        v = val & self.data_mask
        if self.has_shadow and self.active:
            self.tx_shadow = v
            self.tx_shadow_valid = True
        else:
            self.tx_data = v
            self.tx_shadow_valid = False

    def _drive_idle(self) -> None:
        if self.drive_when_idle and self.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC):
            if self.open_drain:
                self.out_data = 0
                self.oe_data = 0 if self.idle_out else 1
            else:
                self.out_data = self.idle_out & 1
                self.oe_data = 1
        else:
            self.out_data = 0
            self.oe_data = 0

        if (
            self.drive_when_idle
            and self.clk_pin != PIN_NONE
            and self.clk_src in (CLK_INTERNAL, CLK_INTERNAL_STRETCH)
        ):
            if self.clk_open_drain:
                self.out_clk = 0
                self.oe_clk = 0 if self.clk_idle else 1
            else:
                self.out_clk = self.clk_idle & 1
                self.oe_clk = 1
        else:
            self.out_clk = 0
            self.oe_clk = 0

    def start(self, tx_word: int = 0, pin_in: int = 1, clk_in: int = 0) -> None:
        self.rx_lost |= self.rx_unread
        self.rx_unread = False
        self.tx_data = tx_word & self.data_mask
        self.tx_shadow_valid = False
        self.rx_raw = 0
        self.rx_payload = 0
        self.mismatch_cnt = 0
        self.match_ok = False
        self.bit_idx = 0
        self.payload_idx = 0
        self.rx_pay_idx = 0
        self.timer = 0
        self.first_half_rx = pin_in & 1
        self.sampled_this_bit = False
        self.resynced_this_bit = False
        self.in_pulse = False
        self.stretch_wait_cnt = 0
        self.rx_hist = 0x3 if (pin_in & 1) else 0x0
        self.prev_rx_in = pin_in & 1
        self.prev_clk_in = clk_in & 1
        self.prev_bit = self.idle_out & 1
        self._clear_stuff_state()
        self.ev_done = False
        self.ev_match = False
        self.ev_err = False
        self.ev_edge = False

        if self.mode in (WC_RX, WC_RX_MATCH) and self.rx_start_edge != RX_START_IMMEDIATE:
            self.armed = True
            self.active = False
        else:
            self.armed = False
            self.active = True

    def stop(self) -> None:
        self.active = False
        self.armed = False
        self.tx_shadow_valid = False
        self._drive_idle()

    def _clear_stuff_state(self) -> None:
        self.run_cnt = 0
        self.run_bit = 0
        self.stuff_slot = False
        self.slot_rx_bit = 0
        self.last_tx_bit = 0

    def _stuff_val(self) -> int:
        return 0 if self.stuff_ones else (self.run_bit ^ 1)

    def _current_tx_bit(self) -> Tuple[int, int]:
        if self.stuff_slot:
            self.last_tx_bit = self._stuff_val()
            return self.last_tx_bit, self.period
        if self.bit_order == 0:
            logical_idx = self.bit_idx
        else:
            logical_idx = (self.frame_len - 1) - self.bit_idx

        if self.mode == WC_TX_MIMIC:
            if (self.static_mask >> logical_idx) & 1:
                raw_bit = (self.static_val >> logical_idx) & 1
            else:
                raw_bit = (self.tx_data >> self.payload_idx) & 1
        else:
            raw_bit = (self.tx_data >> logical_idx) & 1

        eff_period = self.period
        if self.has_fuzz and self.fuzz_en and logical_idx == self.fuzz_bit:
            if self.fuzz_invert:
                raw_bit ^= 1
            eff_period = min(0xFFFF, max(2, self.period + self.fuzz_delta))

        self.last_tx_bit = raw_bit & 1
        return raw_bit & 1, eff_period

    def _eval_lut(self, raw_bit: int, phase: int) -> int:
        idx = ((raw_bit & 1) << 3) | ((self.prev_bit & 1) << 2) | ((phase & 1) << 1) | (self.state_ff & 1)
        return (self.lut4 >> idx) & 1

    def _set_data_drive(self, val: int) -> None:
        val &= 1
        if self.open_drain:
            self.out_data = 0
            self.oe_data = 0 if val else 1
        else:
            self.out_data = val
            self.oe_data = 1

    def _set_clk_drive(self, val: int) -> None:
        val &= 1
        if self.clk_open_drain:
            self.out_clk = 0
            self.oe_clk = 0 if val else 1
        else:
            self.out_clk = val
            self.oe_clk = 1

    def _finish_frame(self) -> None:
        self.rx_lost |= self.rx_unread
        self.rx_unread = self.mode in (WC_RX, WC_RX_MATCH, WC_DUPLEX)
        self.ev_done = True
        if self.mode == WC_RX_MATCH:
            self.match_ok = self.mismatch_cnt <= self.err_tol
            self.ev_match = self.match_ok
            self.ev_err = not self.match_ok
        else:
            self.rx_payload = self.rx_raw

        # Zero-dead-cycle double-buffered frame chaining!
        if self.has_shadow and self.tx_shadow_valid and self.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC):
            self.tx_data = self.tx_shadow
            self.tx_shadow_valid = False
            self.rx_raw = 0  # rx_payload holds the completed frame
            self.mismatch_cnt = 0
            self.match_ok = False
            self.bit_idx = 0
            self.payload_idx = 0
            self.rx_pay_idx = 0
            self.timer = 0
            self.sampled_this_bit = False
            self.resynced_this_bit = False
            self.stretch_wait_cnt = 0
            self.active = True
        else:
            self.active = False

    def _record_rx_bit(self, sample: int, extra_err: bool = False) -> None:
        sample &= 1
        self.slot_rx_bit = sample
        if self.stuff_slot:
            # Stuff bits are not data: only check that the line carried the complement.
            if extra_err or sample != self._stuff_val():
                self.mismatch_cnt = min(63, self.mismatch_cnt + 1)
            return
        if self.bit_order == 0:
            logical_idx = self.bit_idx
        else:
            logical_idx = (self.frame_len - 1) - self.bit_idx
        if sample:
            self.rx_raw = (self.rx_raw | (1 << logical_idx)) & self.data_mask

        if extra_err:
            self.mismatch_cnt = min(63, self.mismatch_cnt + 1)

        if self.mode == WC_RX_MATCH:
            is_stat = (self.static_mask >> logical_idx) & 1
            exp_val = (self.static_val >> logical_idx) & 1
            if is_stat:
                if sample != exp_val and not extra_err:
                    self.mismatch_cnt = min(63, self.mismatch_cnt + 1)
            else:
                if self.bit_order == 0:
                    if sample:
                        self.rx_payload = (self.rx_payload | (1 << self.rx_pay_idx)) & self.data_mask
                    self.rx_pay_idx = min(31, self.rx_pay_idx + 1)
                else:
                    self.rx_payload = ((self.rx_payload << 1) | sample) & self.data_mask

    def _advance_bit_index(self, last_line_val: int) -> None:
        if self.stuff_len:
            if self.stuff_slot:
                # The stuff bit starts the next run (equal-bits) or breaks the run of ones.
                self.stuff_slot = False
                self.run_bit = self._stuff_val()
                self.run_cnt = 0 if self.stuff_ones else 1
                if not (self.mode in (WC_RX, WC_RX_MATCH) and self.rx_enc == RX_ENC_NRZI):
                    self.prev_bit = last_line_val & 1
                self.timer = 0
                self.sampled_this_bit = False
                self.resynced_this_bit = False
                self.stretch_wait_cnt = 0
                if self.bit_idx >= self.frame_len:
                    self._finish_frame()
                return
            bit = self.slot_rx_bit if self.mode in (WC_RX, WC_RX_MATCH) else self.last_tx_bit
            same = bit if self.stuff_ones else (bit == self.run_bit)
            cnt = (self.run_cnt + 1) & 7 if same else (0 if self.stuff_ones else 1)
            self.run_bit = bit
            self.run_cnt = cnt
            trig = cnt == self.stuff_len
            self.stuff_slot = trig
        else:
            trig = False
        if self.mode == WC_TX_MIMIC:
            logical_idx = self.bit_idx if self.bit_order == 0 else (self.frame_len - 1) - self.bit_idx
            if not ((self.static_mask >> logical_idx) & 1):
                self.payload_idx += 1
        if not (self.mode in (WC_RX, WC_RX_MATCH) and self.rx_enc == RX_ENC_NRZI):
            self.prev_bit = last_line_val & 1
        self.bit_idx += 1
        self.timer = 0
        self.sampled_this_bit = False
        self.resynced_this_bit = False
        self.stretch_wait_cnt = 0
        if self.bit_idx >= self.frame_len and not trig:
            self._finish_frame()

    def step(self, pins_in_sync: int) -> Dict[int, Tuple[int, int]]:
        self.ev_done = False
        self.ev_match = False
        self.ev_err = False
        self.ev_edge = False

        raw_rx_in = (pins_in_sync >> self.rx_pin) & 1 if self.rx_pin < 19 else 1
        h0 = self.rx_hist & 1
        h1 = (self.rx_hist >> 1) & 1
        maj3 = 1 if (raw_rx_in + h0 + h1) >= 2 else 0
        rx_in = maj3 if self.rx_maj_en else raw_rx_in
        self.rx_hist = ((self.rx_hist << 1) | raw_rx_in) & 0x3

        clk_in = (pins_in_sync >> self.clk_pin) & 1 if self.clk_pin < 19 else 0

        rx_rising = (self.prev_rx_in == 0 and rx_in == 1)
        rx_falling = (self.prev_rx_in == 1 and rx_in == 0)
        clk_rising = (self.prev_clk_in == 0 and clk_in == 1)
        clk_falling = (self.prev_clk_in == 1 and clk_in == 0)

        if rx_rising or rx_falling:
            self.ev_edge = True

        if self.armed:
            self._drive_idle()
            triggered = (
                (self.rx_start_edge == RX_START_FALLING and rx_falling)
                or (self.rx_start_edge == RX_START_RISING and rx_rising)
            )
            self.prev_rx_in = rx_in
            self.prev_clk_in = clk_in
            if triggered:
                self.armed = False
                self.active = True
                self.bit_idx = 0
                self.sampled_this_bit = False
                self.resynced_this_bit = False
                self.first_half_rx = rx_in
                if self.rx_pwm_mode:
                    self.in_pulse = True
                    self.timer = 1
                else:
                    self.timer = 0
            return self._pack_drives(was_active=False)

        if not self.active:
            self._drive_idle()
            self.prev_rx_in = rx_in
            self.prev_clk_in = clk_in
            return self._pack_drives(was_active=False)

        # Active during this cycle -> drive pins combinationally from current bit before advancing!
        if self.mode in (WC_RX, WC_RX_MATCH) and self.rx_pwm_mode:
            self.out_data = 0
            self.oe_data = 0
            self.oe_clk = 0
            drives = self._pack_drives(was_active=True)
            idle_lvl = self.idle_out & 1
            if not self.in_pulse:
                if rx_in != idle_lvl and self.prev_rx_in == idle_lvl:
                    self.in_pulse = True
                    self.timer = 1
            else:
                if rx_in == idle_lvl or self.timer >= self.period:
                    long_pulse = self.timer >= self.sample_offset
                    decoded = (1 if long_pulse else 0) ^ (1 if self.rx_pwm_inv else 0)
                    self._record_rx_bit(decoded)
                    self.in_pulse = False
                    self._advance_bit_index(0)
                else:
                    self.timer += 1

            self.prev_rx_in = rx_in
            self.prev_clk_in = clk_in
            return drives

        if self.clk_src in (CLK_EXT_RISING, CLK_EXT_FALLING):
            sample_edge = clk_rising if self.clk_src == CLK_EXT_RISING else clk_falling
            shift_edge = clk_falling if self.clk_src == CLK_EXT_RISING else clk_rising

            raw_bit, _ = self._current_tx_bit()
            line_val = self._eval_lut(raw_bit, 0)
            if self.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC):
                self._set_data_drive(line_val)
            else:
                self.oe_data = 0
            self.oe_clk = 0
            drives = self._pack_drives(was_active=True)

            if self.cpha == 0:
                if sample_edge:
                    if self.mode in (WC_RX, WC_DUPLEX, WC_RX_MATCH):
                        self._record_rx_bit(rx_in)
                    self.sampled_this_bit = True
                elif shift_edge and self.sampled_this_bit:
                    self._advance_bit_index(line_val)
                if self.sampled_this_bit and self.bit_idx == self.frame_len - 1 and self.mode in (WC_RX, WC_RX_MATCH):
                    self._advance_bit_index(line_val)
            else:
                if sample_edge:
                    if self.mode in (WC_RX, WC_DUPLEX, WC_RX_MATCH):
                        self._record_rx_bit(rx_in)
                    self._advance_bit_index(line_val)

            self.prev_rx_in = rx_in
            self.prev_clk_in = clk_in
            return drives

        # --- INTERNAL TIMER MODES ---
        raw_bit, eff_period = self._current_tx_bit()
        split = self.t_split1 if raw_bit else self.t_split0
        phase = 1 if self.timer >= split else 0
        line_val = self._eval_lut(raw_bit, phase)

        if self.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC):
            self._set_data_drive(line_val)
        else:
            self.out_data = 0
            self.oe_data = 0

        clk_want = (self.clk_idle ^ phase) & 1
        if self.clk_pin != PIN_NONE:
            self._set_clk_drive(clk_want)
        else:
            self.oe_clk = 0

        drives = self._pack_drives(was_active=True)

        stalled = False
        if self.clk_src == CLK_INTERNAL_STRETCH and self.clk_pin != PIN_NONE and self.clk_open_drain:
            if clk_want == 1:
                if self.stretch_wait_cnt < 3:
                    self.stretch_wait_cnt += 1
                elif clk_in == 0:
                    stalled = True
            else:
                self.stretch_wait_cnt = 0

        if not stalled:
            if self.timer == (self.t_split0 >> 1):
                self.first_half_rx = rx_in

            if self.mode in (WC_RX, WC_DUPLEX, WC_RX_MATCH):
                if not self.sampled_this_bit and self.timer >= self.sample_offset:
                    if self.rx_enc == RX_ENC_MANCHESTER:
                        viol = (self.first_half_rx == rx_in)
                        self._record_rx_bit(rx_in, extra_err=viol)
                    elif self.rx_enc == RX_ENC_NRZI:
                        dec = 1 if (rx_in == self.prev_bit) else 0
                        self.prev_bit = rx_in
                        self._record_rx_bit(dec)
                    else:
                        self._record_rx_bit(rx_in)
                    self.sampled_this_bit = True

            # Mid-bit Manchester CDR phase re-centering (±1 tick tolerance around t_split0)
            if (
                self.rx_enc == RX_ENC_MANCHESTER
                and self.mode in (WC_RX, WC_RX_MATCH)
                and (rx_rising or rx_falling)
                and not self.resynced_this_bit
                and self.t_split0 >= 2
                and abs(self.timer - self.t_split0) <= 1
            ):
                self.timer = self.t_split0 + 1
                self.resynced_this_bit = True
            else:
                self.timer += 1

            if self.timer >= eff_period:
                self._advance_bit_index(line_val)

        self.prev_rx_in = rx_in
        self.prev_clk_in = clk_in
        return drives

    def _pack_drives(self, was_active: bool = False) -> Dict[int, Tuple[int, int]]:
        drives: Dict[int, Tuple[int, int]] = {}
        act = was_active or self.active
        owns_data = (
            self.data_pin != PIN_NONE
            and (act or self.drive_when_idle)
            and self.mode in (WC_TX, WC_DUPLEX, WC_TX_MIMIC)
        )
        owns_clk = (
            self.clk_pin != PIN_NONE
            and (act or self.drive_when_idle)
            and self.clk_src in (CLK_INTERNAL, CLK_INTERNAL_STRETCH)
        )
        if owns_data:
            drives[self.data_pin] = (self.out_data, self.oe_data)
        if owns_clk:
            drives[self.clk_pin] = (self.out_clk, self.oe_clk)
        return drives
