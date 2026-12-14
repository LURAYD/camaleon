"""Byte-wide affine responder and demonstration firmware for CSR unit 7."""
from .isa import (
    AFF_OFF, AFF_TRAIN, AFF_CHECK, AFF_RESPOND,
    OP_CFG_WC, OP_CRC_FEED, OP_CRC_READ, OP_DJNZ, OP_HALT, OP_LDI,
    OP_START_WC, OP_WAIT_EV,
)
from .wire_cell import (
    CLK_INTERNAL, PIN_NONE, RX_START_FALLING, WC_RX_MATCH, WC_TX, WC_TX_MIMIC,
    LUT_MANCHESTER_8023, LUT_NRZ, LUT_PWM_LOW_FIRST, RX_ENC_MANCHESTER, RX_ENC_NRZ,
)


def reply_program(stages, period=8, crc_load=False):
    """Each stage is (mode, number of transactions, window or pad deadline).

    Optional fourth field selects "nrz" (default), "manchester" or "pwm".
    Send start + 8 LSB-first data bits + 1 on P8, then the example on P9
    (start is 1 for Manchester and 0 otherwise)
    for training or checking. No coefficients or examples enter via SPI.
    """
    from .chip import EV_AFF_RESULT, EV_AFF_ERROR, EV_WC0_DONE
    if not 4 <= period <= 65535:
        raise ValueError("Invalid clocks per bit")
    program = [(OP_CFG_WC, "REFLEX", "ctrl", 0)]
    for wc, pin in ((0, 8), (2, 9), (1, 0)):
        program.extend([
            (OP_CFG_WC, wc, "mode", WC_TX_MIMIC if wc == 1 else WC_RX_MATCH),
            (OP_CFG_WC, wc, "data_pin" if wc == 1 else "rx_pin", pin),
            (OP_CFG_WC, wc, "period", period),
            (OP_CFG_WC, wc, "frame_len", 10),
            (OP_CFG_WC, wc, "static_mask", 0x201),
            (OP_CFG_WC, wc, "static_val", 0x200),
        ])
        if wc != 1:
            program.extend([
                (OP_CFG_WC, wc, "sample_offset", period // 2),
                (OP_CFG_WC, wc, "rx_start_edge", RX_START_FALLING),
            ])
    current = "nrz"
    for i, stage in enumerate(stages):
        mode, count, cycles, encoding = (*stage, "nrz") if len(stage) == 3 else stage
        if encoding not in ("nrz", "manchester", "pwm"):
            raise ValueError("Invalid line encoding")
        if encoding != "nrz" and (period < 8 or period % 4):
            raise ValueError("Manchester and PWM require a multiple of four clocks, at least eight")
        if encoding != current:
            # Stage boundaries follow the final result (including TX completion).
            # Keep the learned basis intact while changing the idle wire cells.
            man = encoding == "manchester"
            pwm = encoding == "pwm"
            for wc in (0, 2, 1):
                program.append((OP_CFG_WC, wc, "static_val", 0x201 if man else 0x200))
            for wc in (0, 2):
                program.extend([
                    (OP_CFG_WC, wc, "rx_pwm_mode", pwm),
                    (OP_CFG_WC, wc, "rx_enc", RX_ENC_MANCHESTER if man else RX_ENC_NRZ),
                    (OP_CFG_WC, wc, "sample_offset", 3 * period // 4 if man else period // 2),
                    (OP_CFG_WC, wc, "t_split0", period // 2),
                ])
            lut = LUT_MANCHESTER_8023 if man else LUT_PWM_LOW_FIRST if pwm else LUT_NRZ
            program.extend([
                (OP_CFG_WC, 1, "lut4", lut),
                (OP_CFG_WC, 1, "t_split0", period // 4 if pwm else period // 2),
                (OP_CFG_WC, 1, "t_split1", 3 * period // 4 if pwm else period // 2),
            ])
            current = encoding
        if mode not in (AFF_TRAIN, AFF_CHECK, AFF_RESPOND) or not 1 <= count <= 65535:
            raise ValueError("Invalid affine stage")
        if not 1 <= cycles <= 65535:
            raise ValueError("Invalid pairing window or deadline")
        label = f"stage{i}"
        program.extend([
            (OP_CFG_WC, "AFFINE", "cycles", cycles),
            (OP_CFG_WC, "AFFINE", "mode", mode),
            (OP_LDI, "R0", count),
            label + ":",
            (OP_CFG_WC, "AFFINE", "ack", 3),
            (OP_START_WC, 1 if mode == AFF_RESPOND else 5),
        ])
        if crc_load and mode == AFF_RESPOND:
            program.extend([
                (OP_WAIT_EV, EV_WC0_DONE, 0),
                (OP_CRC_FEED, "R0", 32),
                (OP_CRC_READ, "R1"),
            ])
        program.extend([
            (OP_WAIT_EV, EV_AFF_RESULT | EV_AFF_ERROR, 0),
            (OP_DJNZ, "R0", "@" + label),
        ])
    return program + [(OP_HALT,)]


class AffineUnit:
    """Functional oracle. Enumerate the span of augmented observations.

    Firmware executes directly in this model. The extra RTL register stage
    between decode and a WC command is checked separately in cocotb.
    """

    def __init__(self):
        self.mode = AFF_OFF
        self.cycles = 256
        self.span = {0: 0}
        self.state = "idle"
        self.result = self.conflict = self.poisoned = False
        self.reason = self.pairs = self.replies = 0
        self.timer = self.calc = self.x = self.y = 0

    @property
    def reserved(self):
        return self.mode == AFF_RESPOND and self.state != "idle"

    @property
    def status(self):
        rank = len(self.span).bit_length() - 1
        head = ((rank << 4) | (self.mode << 2) | ((self.conflict or self.poisoned) << 1)
                | int(self.state != "idle" or self.calc > 0))
        flags = ((self.result << 7) | ((self.reason != 0) << 6) | (self.conflict << 5)
                 | (self.poisoned << 4) | self.reason)
        return (head << 24) | (flags << 16) | (self.pairs << 8) | self.replies

    def write(self, addr, value, direct_busy):
        if addr == 0:
            if self.state != "idle" or self.calc or direct_busy:
                self.reason = 10
                if self.state != "tx":
                    self.poisoned |= self.mode == AFF_CHECK or (self.mode == AFF_TRAIN and self.state == "calc")
                    self.state = "idle"
            else:
                self.mode = value & 3
        elif addr == 1:
            self.cycles = value & 0xFFFF
        elif addr == 2:
            if value & 1:
                self.result = False
            if value & 2:
                self.reason = 0

    def _complete(self):
        key = 256 | self.x
        predicted = self.span.get(key)
        self.state = "idle"
        if self.mode == AFF_TRAIN:
            if predicted is None:
                self.span.update({k ^ key: v ^ self.y for k, v in self.span.items()})
            elif predicted != self.y:
                self.conflict = True
                self.reason = 8
                return
            self.pairs = min(255, self.pairs + 1)
            self.result = True
        elif self.mode == AFF_CHECK:
            if predicted != self.y:
                self.poisoned = True
                self.reason = 7 if predicted is None else 9
            else:
                self.result = True
        elif predicted is None:
            self.reason = 7
        else:
            self.y = predicted
            self.state = "hold"

    def step(self, wcs):
        if self.calc:
            self.calc -= 1
        if not self.mode:
            return
        a, tx, b = wcs[:3]
        req, ans = a.ev_done, b.ev_done
        if req:
            a.rx_unread = False
        if ans:
            b.rx_unread = False
        checking = self.mode == AFF_CHECK
        if self.state == "tx":
            if req or ans:
                self.reason = 4
            if tx.ev_done:
                self.result = True
                self.state = "idle"
            return
        if self.state == "idle":
            if not (req or ans):
                return
            if self.calc or (req and ans):
                self.reason = 4
            elif self.conflict or self.poisoned:
                self.reason = 11
            elif ans:
                self.reason = 2
            elif not a.ev_match or a.bit_order or a.rx_pay_idx != 8:
                self.reason = 1
            elif self.mode != AFF_RESPOND:
                if self.cycles:
                    self.x, self.timer, self.state = a.rx_payload & 255, self.cycles, "pair"
                    return
                self.reason = 3
            elif self.cycles < 11:
                self.reason = 6
            elif (tx.active or tx.armed or tx.data_pin != 0 or tx.clk_pin != PIN_NONE
                  or tx.clk_src != CLK_INTERNAL or tx.period < 2
                  or not (tx.mode == WC_TX_MIMIC or (tx.mode == WC_TX and tx.frame_len == 8))):
                self.reason = 5
            else:
                self.x = a.rx_payload & 255
                self.timer, self.calc, self.state = self.cycles - 1, 10, "calc"
                return
            self.poisoned |= checking
            return

        if req or (ans and self.state != "pair"):
            self.reason = 4
            self.poisoned |= checking or (self.mode == AFF_TRAIN and self.state == "calc")
            self.state = "idle"
            return
        self.timer -= 1
        if self.state == "pair":
            if ans and b.ev_match and not b.bit_order and b.rx_pay_idx == 8:
                self.y, self.calc, self.state = b.rx_payload & 255, 10, "calc"
            elif ans or not self.timer:
                self.reason = 1 if ans else 3
                self.poisoned |= checking
                self.state = "idle"
            return
        if self.state == "calc" and not self.calc:
            self._complete()
        if self.state == "hold" and self.timer == 0:
            tx.start(tx_word=self.y)
            self.replies = min(255, self.replies + 1)
            self.state = "tx"
