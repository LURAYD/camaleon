"""Generic programmable 1-to-32-bit nibble-serial (4 bits/cycle) MSB-aligned CRC / LFSR engine.

Uses MSB-aligned internal representation (aligned to bit 31):
- Zero variable bit-select muxes inside the 4-bit nibble step (`msb = reg_aligned[31]`).
- Zero-gate wire permutation (`rev32`) for `ref_out == True`.
"""

from dataclasses import dataclass


def _rev32(x: int) -> int:
    r = 0
    for i in range(32):
        if (x >> i) & 1:
            r |= 1 << (31 - i)
    return r


@dataclass
class CrcUnit:
    width: int = 16
    poly: int = 0x1021
    init: int = 0xFFFF
    ref_in: bool = False
    ref_out: bool = False
    xor_out: int = 0x0000
    reg_al: int = 0xFFFF0000  # MSB-aligned to bit 31

    # Nibble-serial feeder state (4 bits/cycle)
    busy: bool = False
    bits_left: int = 0
    feed_buf: int = 0

    def _mask(self) -> int:
        return (1 << self.width) - 1

    def _sh_up(self) -> int:
        return 32 - self.width

    def full_reset(self) -> None:
        self.width = 16
        self.poly = 0x1021
        self.init = 0xFFFF
        self.ref_in = False
        self.ref_out = False
        self.xor_out = 0x0000
        self.reset()

    def configure(
        self,
        width: int,
        poly: int,
        init: int,
        ref_in: bool = False,
        ref_out: bool = False,
        xor_out: int = 0,
    ) -> None:
        self.width = max(1, min(32, width))
        self.poly = poly & self._mask()
        self.init = init & self._mask()
        self.ref_in = ref_in
        self.ref_out = ref_out
        self.xor_out = xor_out & self._mask()
        self.reset()

    def reset(self) -> None:
        self.reg_al = ((self.init & self._mask()) << self._sh_up()) & 0xFFFFFFFF
        self.busy = False
        self.bits_left = 0
        self.feed_buf = 0

    def feed_bit(self, bit: int) -> None:
        bit &= 1
        msb = (self.reg_al >> 31) & 1
        poly_al = ((self.poly & self._mask()) << self._sh_up()) & 0xFFFFFFFF
        self.reg_al = (self.reg_al << 1) & 0xFFFFFFFF
        if msb ^ bit:
            self.reg_al ^= poly_al

    def start_feed(self, data: int, nbits: int = 8) -> None:
        data &= 0xFFFFFFFF
        nbits = max(0, min(32, nbits))
        if nbits == 0:
            self.busy = False
            self.bits_left = 0
            return
        self.busy = True
        self.bits_left = nbits
        if self.ref_in:
            self.feed_buf = data
        else:
            self.feed_buf = (data << (32 - nbits)) & 0xFFFFFFFF

    def step(self) -> None:
        """Process up to 4 bits per clock cycle."""
        if not self.busy:
            return
        n = min(4, self.bits_left)
        for _ in range(n):
            if self.ref_in:
                bit = self.feed_buf & 1
                self.feed_buf >>= 1
            else:
                bit = (self.feed_buf >> 31) & 1
                self.feed_buf = (self.feed_buf << 1) & 0xFFFFFFFF
            self.feed_bit(bit)
        self.bits_left -= n
        if self.bits_left == 0:
            self.busy = False

    def feed_word(self, data: int, nbits: int = 8) -> None:
        """Blocking helper; runs start_feed + step until done."""
        self.start_feed(data, nbits)
        while self.busy:
            self.step()

    def value(self) -> int:
        if self.ref_out:
            v = _rev32(self.reg_al)
        else:
            v = (self.reg_al >> self._sh_up()) & self._mask()
        return (v ^ self.xor_out) & self._mask()
