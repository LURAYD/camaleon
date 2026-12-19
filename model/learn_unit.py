"""Cycle-accurate hardware LEARN unit (Self-Configuring Protocol Inference).

Observes an unknown serial wire in pure hardware (100% posedge, zero dividers):
1. Glitch rejection (< glitch_min cycles) + 4-bin pulse-width histogram (±12.5% via >> 3)
   to infer bit period T_MIN confirmed >= 2 times.
2. End-of-Packet (EOP) gap detection + idle level identification.
3. Multi-frame center-bit sampling with 3-sample majority vote and bitwise accumulators:
      ACC_AND &= CUR_FRAME
      ACC_OR  |= CUR_FRAME
      STATIC_MASK = ~(ACC_AND ^ ACC_OR)   (1 = fixed header/preamble/start/stop, 0 = variable payload)
      STATIC_VAL  = ACC_AND
4. Optional secondary-pin response latency capture (RESP_DELAY = t_resp - t_frame_end).
5. Direct 1-cycle APPLY_LEARN transfer into a WireCell!
"""

from dataclasses import dataclass, field
from typing import List, Tuple
from .wire_cell import WireCell, WC_TX_MIMIC, CLK_INTERNAL, LUT_NRZ, PIN_NONE

LEARN_IDLE = 0
LEARN_CAL = 1      # Calibrating T_MIN and IDLE_LVL
LEARN_CAPTURE = 2  # Sampling N frames for ACC_AND / ACC_OR + RESP_DELAY
LEARN_DONE = 3


@dataclass
class PulseBin:
    width: int = 0
    count: int = 0


@dataclass
class LearnUnit:
    # Configuration
    pin_primary: int = 8
    pin_secondary: int = PIN_NONE
    glitch_min: int = 3
    cal_edges_target: int = 16    # Minimum valid pulses before locking T_MIN
    cal_gap_threshold: int = 0    # If 0, auto-detects via 4 * t_min_candidate
    eop_mult: int = 4             # Idle gap >= eop_mult * t_min ends a frame
    target_frames: int = 4        # Number of frames to accumulate ACC_AND / ACC_OR
    trailing_idle_bits: int = 1   # Keep 1 trailing stop/return bit if frame ended at idle_lvl

    # State
    state: int = LEARN_IDLE
    bins: List[PulseBin] = field(default_factory=lambda: [PulseBin() for _ in range(4)])

    # Inferred outputs (hardware registers)
    t_min: int = 0
    idle_lvl: int = 1
    learned_len: int = 0
    acc_and: int = 0xFFFFFFFF
    acc_or: int = 0x00000000
    resp_delay: int = 0
    frames_captured: int = 0

    # Internal counters
    deglitch_sr: int = 0x7   # 3-FF hysteresis deglitcher before primary edge detector!
    clean_sig: int = 1
    deglitch_sr2: int = 0x7  # Symmetric 3-FF deglitcher on secondary response pin!
    clean_sig2: int = 1
    prev_in: int = 1
    prev_in2: int = 1
    pulse_timer: int = 0
    valid_pulses: int = 0
    high_time: int = 0
    low_time: int = 0

    # Frame sampler state
    in_frame: bool = False
    sample_timer: int = 0
    since_edge: int = 0
    bit_idx: int = 0
    last_active_bit: int = 0
    cur_frame: int = 0
    maj_buf: int = 0       # 3-sample majority shift register
    waiting_resp: bool = False
    resp_timer: int = 0

    # 1-cycle event flag
    ev_learn_done: bool = False

    def _eop_shift(self) -> int:
        if self.eop_mult <= 2:
            return 1
        elif self.eop_mult <= 4:
            return 2
        elif self.eop_mult <= 8:
            return 3
        return 4

    def full_reset(self) -> None:
        self.pin_primary = 8
        self.pin_secondary = PIN_NONE
        self.glitch_min = 3
        self.cal_edges_target = 16
        self.cal_gap_threshold = 0
        self.eop_mult = 4
        self.target_frames = 4
        self.trailing_idle_bits = 1
        self.state = LEARN_IDLE
        self.bins = [PulseBin() for _ in range(4)]
        self.t_min = 0
        self.idle_lvl = 1
        self.learned_len = 0
        self.acc_and = 0xFFFFFFFF
        self.acc_or = 0x00000000
        self.resp_delay = 0
        self.frames_captured = 0
        self.ev_learn_done = False

    @property
    def static_mask(self) -> int:
        if self.learned_len == 0:
            return 0
        fmask = (1 << self.learned_len) - 1
        return (~(self.acc_and ^ self.acc_or)) & fmask

    @property
    def static_val(self) -> int:
        if self.learned_len == 0:
            return 0
        fmask = (1 << self.learned_len) - 1
        return self.acc_and & fmask

    def start(self, pins_in_sync: int) -> None:
        self.state = LEARN_CAL
        self.bins = [PulseBin() for _ in range(4)]
        self.t_min = 0
        init_bit = (pins_in_sync >> self.pin_primary) & 1
        init_bit2 = (pins_in_sync >> self.pin_secondary) & 1 if self.pin_secondary < 19 else 1
        self.idle_lvl = init_bit
        self.deglitch_sr = 0x7 if init_bit else 0x0
        self.clean_sig = init_bit
        self.deglitch_sr2 = 0x7 if init_bit2 else 0x0
        self.clean_sig2 = init_bit2
        self.learned_len = 0
        self.acc_and = 0xFFFFFFFF
        self.acc_or = 0x00000000
        self.resp_delay = 0
        self.frames_captured = 0
        self.prev_in = init_bit
        self.prev_in2 = init_bit2
        self.pulse_timer = 0
        self.valid_pulses = 0
        self.high_time = 0
        self.low_time = 0
        self.in_frame = False
        self.sample_timer = 0
        self.since_edge = 0
        self.bit_idx = 0
        self.last_active_bit = 0
        self.cur_frame = 0
        self.maj_buf = 0
        self.waiting_resp = False
        self.resp_timer = 0
        self.ev_learn_done = False

    def _insert_bin(self, w: int) -> None:
        # Match within ±12.5% (no divider: tol = max(1, b.width >> 3))
        for b in self.bins:
            if b.count > 0:
                tol = max(1, b.width >> 3)
                if abs(w - b.width) <= tol:
                    # Simple running average toward observed width (hardware: (w + b.width)>>1)
                    b.width = (b.width + w) >> 1
                    b.count = min(15, b.count + 1)
                    return
        # Empty slot?
        for b in self.bins:
            if b.count == 0:
                b.width = w
                b.count = 1
                return
        # Replace largest-width bin with count == 1 if new pulse is shorter
        candidates = [(i, b.width) for i, b in enumerate(self.bins) if b.count == 1 and b.width > w]
        if candidates:
            worst_i = max(candidates, key=lambda x: x[1])[0]
            self.bins[worst_i] = PulseBin(width=w, count=1)

    def _best_t_min(self) -> int:
        confirmed = [b.width for b in self.bins if b.count >= 2]
        if not confirmed:
            return 0
        return min(confirmed)

    def _apply_frame(self) -> None:
        # Frame ends after eop_mult idle bit-times; trim trailing idle bits
        effective_len = min(32, self.last_active_bit + 1 + self.trailing_idle_bits)
        if effective_len > self.bit_idx:
            effective_len = self.bit_idx
        if effective_len == 0:
            return
        if effective_len > self.learned_len:
            self.learned_len = effective_len
        self.acc_and &= self.cur_frame
        self.acc_or |= self.cur_frame
        self.frames_captured += 1
        if self.pin_secondary != PIN_NONE and self.resp_delay == 0:
            self.waiting_resp = True
            self.resp_timer = 0
        if self.frames_captured >= self.target_frames:
            self.state = LEARN_DONE
            self.ev_learn_done = True

    def step(self, pins_in_sync: int) -> None:
        self.ev_learn_done = False
        if self.state in (LEARN_IDLE, LEARN_DONE):
            return

        raw_sig = (pins_in_sync >> self.pin_primary) & 1
        # 3-FF hysteresis deglitcher: suppresses 1- and 2-cycle EMI spikes BEFORE edge detection!
        self.deglitch_sr = ((self.deglitch_sr << 1) | raw_sig) & 0x7
        if self.deglitch_sr == 0x7:
            self.clean_sig = 1
        elif self.deglitch_sr == 0x0:
            self.clean_sig = 0
        sig = self.clean_sig
        raw_sig2 = (pins_in_sync >> self.pin_secondary) & 1 if self.pin_secondary < 19 else 1
        self.deglitch_sr2 = ((self.deglitch_sr2 << 1) | raw_sig2) & 0x7
        if self.deglitch_sr2 == 0x7:
            self.clean_sig2 = 1
        elif self.deglitch_sr2 == 0x0:
            self.clean_sig2 = 0
        sig2 = self.clean_sig2
        edge = (sig != self.prev_in)
        edge2 = (sig2 != self.prev_in2)

        # Track secondary pin response latency from last edge of primary frame!
        if self.state == LEARN_CAPTURE and self.pin_secondary != PIN_NONE and self.resp_delay == 0:
            if edge2 and self.in_frame and sig == self.idle_lvl and self.since_edge > 0:
                self.resp_delay = min(0xFFFF, self.since_edge + 1)

        if self.state == LEARN_CAL:
            if sig:
                self.high_time += 1
            else:
                self.low_time += 1
            self.pulse_timer = min(0xFFFFF, self.pulse_timer + 1)

            if edge:
                w = self.pulse_timer
                self.pulse_timer = 0
                if self.glitch_min <= w <= 0xFFFF:
                    self._insert_bin(w)
                    self.valid_pulses += 1
            else:
                # Check if we have enough pulses AND we are currently in an inter-frame idle gap
                cand = self._best_t_min()
                if cand > 0 and self.valid_pulses >= self.cal_edges_target:
                    gap = self.cal_gap_threshold if self.cal_gap_threshold > 0 else (cand << self._eop_shift())
                    if self.pulse_timer >= gap:
                        self.t_min = cand
                        self.idle_lvl = sig  # Line is resting at idle_lvl right now!
                        self.state = LEARN_CAPTURE
                        self.in_frame = False
                        self.since_edge = 0

        elif self.state == LEARN_CAPTURE:
            # Update 3-sample majority buffer
            self.maj_buf = ((self.maj_buf << 1) | sig) & 0x7

            if not self.in_frame:
                # Wait for start edge away from idle_lvl
                if edge and sig != self.idle_lvl:
                    self.in_frame = True
                    self.sample_timer = 0
                    self.since_edge = 0
                    self.bit_idx = 0
                    self.last_active_bit = 0
                    # Pre-fill unsampled tail bits with idle_lvl (handles early-idle frames like UART 0xFF!)
                    self.cur_frame = 0xFFFFFFFF if self.idle_lvl else 0x00000000
            else:
                if edge:
                    self.since_edge = 0
                else:
                    self.since_edge = min(0xFFFFF, self.since_edge + 1)

                # Sample near center of bit cell (t_min // 2) using 3-sample majority vote
                half = max(1, self.t_min >> 1)
                if self.sample_timer == half and self.bit_idx < 32:
                    maj = 1 if bin(self.maj_buf).count("1") >= 2 else 0
                    if maj:
                        self.cur_frame |= 1 << self.bit_idx
                    else:
                        self.cur_frame &= ~(1 << self.bit_idx)
                    if maj != self.idle_lvl:
                        self.last_active_bit = self.bit_idx
                    self.bit_idx += 1

                self.sample_timer += 1
                if self.sample_timer >= self.t_min:
                    self.sample_timer = 0

                # End of frame if quiet for eop_mult * t_min (and back at idle_lvl) or 32 bits reached
                if (sig == self.idle_lvl and self.since_edge >= (self.t_min << self._eop_shift())) or self.bit_idx >= 32:
                    self.in_frame = False
                    self._apply_frame()

        self.prev_in = sig
        self.prev_in2 = sig2

    def apply_to_wire_cell(self, wc: WireCell, tx_pin: int, mode: int = WC_TX_MIMIC) -> None:
        """1-cycle hardware APPLY_LEARN: directly self-configures a WireCell from learned regs."""
        from .wire_cell import RX_START_FALLING, RX_START_RISING
        wc.data_pin = tx_pin
        wc.rx_pin = tx_pin
        wc.clk_pin = PIN_NONE
        wc.clk_src = CLK_INTERNAL
        wc.mode = mode
        wc.bit_order = 0  # LSB-first matches bit_idx capture order
        wc.period = self.t_min
        wc.t_split0 = self.t_min >> 1
        wc.t_split1 = self.t_min >> 1
        wc.sample_offset = self.t_min >> 1
        wc.rx_start_edge = RX_START_FALLING if self.idle_lvl == 1 else RX_START_RISING
        wc.lut4 = LUT_NRZ
        wc.frame_len = self.learned_len
        wc.idle_out = self.idle_lvl
        wc.drive_when_idle = (mode == WC_TX_MIMIC)
        wc.static_val = self.static_val
        wc.static_mask = self.static_mask
        wc.err_tol = 0
        wc.rx_pwm_mode = False
        wc.rx_enc = 0
        wc.stuff_len = 0
        wc.reset()
