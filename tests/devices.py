"""Simulated parts for the protocol examples, written from each protocol's own rules.

Every part only sees pin levels, one call of step() per 50 MHz clock. It keeps its own time,
checks what it receives and raises AssertionError on a violation. Nothing here uses the chip
model or its CRC unit. Used by tests/test_protocols.py (Python model) and test/test.py (RTL).
"""


def lsb_bits(value, count):
    return [value >> i & 1 for i in range(count)]


def msb_bits(value, count):
    return lsb_bits(value, count)[::-1]


def number(bits, lsb_first=True):
    return sum(b << i for i, b in enumerate(bits if lsb_first else bits[::-1]))


def remainder(bits, width, poly, init=0):
    """CRC shift register after the given bits, first bit first."""
    reg = init
    for b in bits:
        top = reg >> width - 1 & 1
        reg = reg << 1 & (1 << width) - 1
        if top ^ b:
            reg ^= poly
    return reg


class Device:
    """Subclasses write run() as a generator that yields once per clock."""

    pull = 0x7FFFF  # level of each pin when nobody drives it

    def __init__(self):
        self.out = self.oe = self.t = 0
        self.bus = self.before = self.pull
        self.process = self.run()

    def run(self):
        while True:
            yield

    def step(self, bus):
        self.before, self.bus = self.bus, bus
        self.t += 1
        next(self.process)
        return self.out, self.oe

    def pin(self, p):
        return self.bus >> p & 1

    def rose(self, p):
        return bool(~self.before & self.bus & 1 << p)

    def fell(self, p):
        return bool(self.before & ~self.bus & 1 << p)

    def drive(self, p, level=None):
        """Drive a pin, or release it with level=None."""
        self.out = self.out & ~(1 << p) | (level or 0) << p
        self.oe = self.oe & ~(1 << p) | (level is not None) << p

    def wait(self, clocks):
        for _ in range(clocks):
            yield

    def until(self, condition):
        while not condition():
            yield


class UsbDevice(Device):
    """Low-speed device at address 5. Its bit clock is 1 % slow, inside the 1.5 % limit."""

    pull = 0x7FFFF & ~1  # idle J: D+ low, D- high
    BIT = 50 / 1.5 * 1.01

    def __init__(self, address=5):
        self.address, self.packets, self.setups = address, [], []
        super().__init__()

    def receive(self):
        """One packet as a list of bits after NRZI decoding and removal of the stuff bits."""
        idle = self.t
        yield from self.until(lambda: self.bus & 3 == 1)  # J to K
        assert not self.packets or self.t - idle >= 2 * self.BIT, "packets need two bit times between them"
        phase, bits, last, ones, low = 0.0, [], 2, 0, 0
        while True:
            if (self.before ^ self.bus) & 3 and self.bus & 3:
                phase = 0.0                               # every edge realigns the bit clock
            assert self.bus & 3 != 3, "D+ and D- both high"
            if self.bus & 3 == 0:
                low += 1
            elif low:
                break
            elif phase <= self.BIT / 2 < phase + 1:
                bit, last = int(self.bus & 3 == last), self.bus & 3
                if ones == 6:
                    assert not bit, "missing stuff bit"
                    ones = 0
                else:
                    bits.append(bit)
                    ones = ones + 1 if bit else 0
            phase = phase + 1 if phase + 1 < self.BIT else phase + 1 - self.BIT
            yield
        assert 62.5 <= low <= 75, f"SE0 lasted {low} clocks"  # 1.25 to 1.5 us
        assert self.bus & 3 == 2, "end of packet must return to J"
        return bits

    def send(self, bits):
        level, t = 0, 0.0
        for b in bits:
            level ^= 1 - b
            yield from self.levels(level, 1 - level)
            t += self.BIT
            yield from self.wait(int(t) - int(t - self.BIT) - 1)
        yield from self.levels(0, 0)
        yield from self.wait(66)
        yield from self.levels(0, 1)
        yield from self.wait(33)
        yield from self.levels(None, None)

    def levels(self, plus, minus):
        self.drive(0, plus)
        self.drive(1, minus)
        yield

    def run(self):
        addressed = False
        while True:
            bits = yield from self.receive()
            assert len(bits) % 8 == 0 and number(bits[:8]) == 0x80, "bad sync"
            packet = bytes(number(bits[i:i + 8]) for i in range(8, len(bits), 8))
            assert packet[0] & 15 == packet[0] >> 4 ^ 15, "PID check failed"
            self.packets.append(packet)
            if packet[0] == 0x2D:
                # The USB specification gives the residues of both CRCs.
                assert remainder(bits[16:], 5, 0x05, 0x1F) == 0b01100, "CRC-5"
                addressed = number(bits[16:23]) == self.address and not any(bits[23:27])
            elif packet[0] == 0xC3:
                assert remainder(bits[16:], 16, 0x8005, 0xFFFF) == 0x800D, "CRC-16"
                if addressed:
                    self.setups.append(packet[1:-2])
                    yield from self.wait(int(3 * self.BIT))
                    yield from self.send(lsb_bits(0xD280, 16))


class CanNode(Device):
    """Receiver on the bus. P8 always shows the bus level: chip AND node."""

    def __init__(self, bit=100, acknowledge=True, skew=1.004):
        self.bit, self.acknowledge = bit * skew, acknowledge
        self.frames, self.ack = [], 1
        super().__init__()

    def step(self, bus):
        level = bus & 1 & self.ack
        super().step(bus & ~1 | level)
        return level << 8, 1 << 8

    def reach(self, part):
        """Advance to this part of the bit. A falling edge realigns the bit clock."""
        while True:
            yield
            if (self.before ^ self.bus) & 1:
                assert self.t - self.edge > 0.9 * self.bit, "pulse shorter than a bit"
                self.edge = self.t
            before = self.phase
            self.phase = 0.0 if self.fell(0) else (self.phase + 1) % self.bit
            if self.phase < before and part == 0 or before < part * self.bit <= self.phase:
                return self.pin(0)

    def sample(self):
        return self.reach(0.75)

    def run(self):
        while True:
            yield from self.until(lambda: self.fell(0))
            self.edge = self.t
            self.phase, bits, run, need = 0.0, [], 0, 19
            while len(bits) < need or run == 5:
                b = yield from self.sample()
                if run == 5:
                    assert b != last, "missing stuff bit"
                    last, run = b, 1
                    continue
                run = run + 1 if bits and b == last else 1
                last = b
                bits.append(b)
                if len(bits) == 19:
                    need = 19 + 8 * min(8, number(bits[15:19], False)) + 15
            assert bits[0] == 0 and remainder(bits, 15, 0x4599) == 0, "CRC-15"
            assert (yield from self.sample()) == 1, "CRC delimiter"
            yield from self.reach(0)
            self.ack = 0 if self.acknowledge else 1
            slot = yield from self.sample()
            yield from self.reach(0)
            self.ack = 1
            assert slot == 1 - self.acknowledge
            for _ in range(8):
                assert (yield from self.sample()) == 1, "end of frame must be recessive"
            data = bits[19:-15]
            self.frames.append((number(bits[1:12], False), bits[12:15],
                                bytes(number(data[i:i + 8], False) for i in range(0, len(data), 8))))


class JtagTap(Device):
    """IEEE 1149.1 TAP controller: IDCODE, BYPASS and one 32-bit data register."""

    IDCODE = 0x4BA00477
    NEXT = {  # state: (next with TMS = 0, next with TMS = 1)
        "reset": ("idle", "reset"), "idle": ("idle", "select-dr"),
        "select-dr": ("capture-dr", "select-ir"), "capture-dr": ("shift-dr", "exit1-dr"),
        "shift-dr": ("shift-dr", "exit1-dr"), "exit1-dr": ("pause-dr", "update-dr"),
        "pause-dr": ("pause-dr", "exit2-dr"), "exit2-dr": ("shift-dr", "update-dr"),
        "update-dr": ("idle", "select-dr"),
        "select-ir": ("capture-ir", "reset"), "capture-ir": ("shift-ir", "exit1-ir"),
        "shift-ir": ("shift-ir", "exit1-ir"), "exit1-ir": ("pause-ir", "update-ir"),
        "pause-ir": ("pause-ir", "exit2-ir"), "exit2-ir": ("shift-ir", "update-ir"),
        "update-ir": ("idle", "select-dr")}

    def __init__(self):
        self.state, self.ir, self.user = "pause-dr", 0xE, 0  # powers up in an arbitrary state
        self.chain = [0]
        super().__init__()

    def run(self):
        while True:
            if self.rose(0):
                tms, tdi = self.pin(1), self.pin(2)
                kind = self.state[-2:]
                if self.state == "capture-ir":
                    self.chain = [1, 0, 0, 0]
                elif self.state == "capture-dr":
                    self.chain = {0xE: lsb_bits(self.IDCODE, 32), 0x8: lsb_bits(self.user, 32)}.get(self.ir, [0])
                elif self.state in ("shift-ir", "shift-dr"):
                    self.chain = self.chain[1:] + [tdi]
                self.state = self.NEXT[self.state][tms]
                if self.state == "reset":
                    self.ir = 0xE
                elif self.state == "update-ir" and kind == "ir":
                    self.ir = number(self.chain)
                elif self.state == "update-dr" and self.ir == 0x8:
                    self.user = number(self.chain)
            if self.fell(0):
                self.drive(3, self.chain[0] if self.state in ("shift-ir", "shift-dr") else None)
            yield


class SwdTarget(Device):
    """SW-DP of a Cortex-M0+. Starts in JTAG mode, as a combined SWJ-DP does."""

    DPIDR = 0x0BC12477

    def __init__(self, bad_parity=False):
        self.bad_parity, self.ctrl, self.aborts, self.history = bad_parity, 0, [], ""
        self.swd = self.reset = self.ready = self.identified = False
        self.idle = 0
        super().__init__()

    def rising(self):
        yield
        yield from self.until(lambda: self.rose(0))
        self.history = (self.history + str(self.pin(1)))[-80:]
        return self.pin(1)

    def drive_bits(self, bits):
        """Change SWDIO just after each rising edge."""
        for b in bits:
            self.drive(1, b)
            yield from self.rising()
        self.drive(1)

    def request(self):
        """Wait for a start bit. Follow line resets and the switch from JTAG to SWD."""
        while True:
            b = yield from self.rising()
            if self.history.endswith("1" * 50 + "0111100111100111"):
                self.swd, self.reset = True, False        # a line reset must follow
            elif self.history.endswith("1" * 50):
                self.ready = self.identified = False
                self.reset, self.idle = True, 0
            elif not b:
                self.idle += 1
                self.ready |= self.swd and self.reset and self.idle >= 2
            elif self.ready:
                return
            else:
                self.idle = 0

    def run(self):
        yield
        while True:
            yield from self.request()
            head = [1]
            for _ in range(7):
                head.append((yield from self.rising()))
            start, ap, read, a2, a3, parity, stop, park = head
            if stop or not park or (ap + read + a2 + a3 + parity) % 2:
                self.ready = self.reset = False           # protocol error: deaf until a line reset
                continue
            address = a2 << 2 | a3 << 3
            assert self.identified or read and not ap and not address, "DPIDR must be read first"
            self.identified = True
            yield from self.rising()                      # turnaround
            fault = ap and self.ctrl >> 28 != 0xF
            yield from self.drive_bits([0, 0, 1] if fault else [1, 0, 0])
            if fault:
                yield from self.rising()
            elif read:
                value = {0: self.DPIDR, 4: self.ctrl}.get(address, 0)
                yield from self.drive_bits(lsb_bits(value, 32) + [value.bit_count() + self.bad_parity & 1])
                yield from self.rising()
            else:
                yield from self.rising()
                data = []
                for _ in range(33):
                    data.append((yield from self.rising()))
                assert sum(data) % 2 == 0, "write parity"
                if address == 4:
                    want = number(data[:32])
                    self.ctrl = want | (want & 0x50000000) << 1  # power-up acknowledged
                elif address == 0:
                    self.aborts.append(number(data[:32]))


class EthernetPhy(Device):
    """Clause 22 registers at address 1. Drives MDIO 300 ns after MDC rises, the slowest allowed."""

    DELAY = 15

    def __init__(self):
        self.registers = {0: 0x3100, 2: 0x0007, 3: 0xC0F1}  # LAN8720A identifiers
        self.rises, self.writes = [], []
        super().__init__()

    def rising(self):
        yield
        yield from self.until(lambda: self.rose(0))
        self.rises.append(self.t)
        return self.pin(1)

    def run(self):
        while True:
            ones = 0
            while (yield from self.rising()):
                ones += 1
            assert ones >= 32, f"preamble of {ones} bits"
            head = [0]
            for _ in range(13):
                head.append((yield from self.rising()))
            assert head[1] == 1, "start of frame"
            op, phy, reg = number(head[2:4], False), number(head[4:9], False), number(head[9:14], False)
            if op == 0b10:
                yield from self.rising()                  # first turnaround bit: nobody drives
                bits = [0] + msb_bits(self.registers.get(reg, 0xFFFF), 16)
                for b in bits + [None]:
                    yield from self.wait(self.DELAY)
                    if phy == 1:
                        self.drive(1, b)
                    if b is not None:
                        yield from self.rising()
            else:
                assert op == 0b01, "operation"
                data = []
                for _ in range(18):
                    data.append((yield from self.rising()))
                assert data[:2] == [1, 0], "turnaround"
                if phy == 1:
                    self.registers[reg] = number(data[2:], False)
                    self.writes.append((reg, self.registers[reg]))


class Ps2Keyboard(Device):
    """Keyboard that makes the clock. Acknowledges each command and sends queued scan codes."""

    def __init__(self, half=2000, scans=(), inhibit=5000, bad_parity=(), bad_stop=()):
        self.half, self.queue, self.inhibit = half, list(scans), inhibit
        self.bad_parity, self.bad_stop, self.data_low = bad_parity, bad_stop, 0
        self.commands, self.held, self.low = [], 0, 0
        super().__init__()

    def step(self, bus):
        if not bus & 1 and not self.oe & 1:               # only the host holds CLK low
            self.low += 1
            self.data_low = 0 if bus & 2 else self.data_low + 1
        elif self.low:
            self.held, self.low = self.low, 0
        return super().step(bus)

    def pull_low(self, p, low):
        self.drive(p, 0 if low else None)

    def clock(self):
        self.pull_low(0, True)
        yield from self.wait(self.half)
        self.pull_low(0, False)
        yield from self.wait(self.half)

    def send(self, byte):
        bits = lsb_bits(byte, 8)
        parity = sum(bits) + 1 & 1 ^ (byte in self.bad_parity)
        for b in [0, *bits, parity, byte not in self.bad_stop]:
            self.pull_low(1, not b)
            yield from self.wait(self.half // 2)          # data settles while CLK is high
            if self.pin(0):
                self.pull_low(0, True)
                yield from self.wait(self.half)
                self.pull_low(0, False)
                yield from self.wait(4)
            if not self.pin(0):                           # the host holds CLK: send it again later
                self.pull_low(1, False)
                yield from self.until(lambda: self.pin(0))
                return False
            yield from self.wait(self.half - 4)
        self.pull_low(1, False)
        return True

    def run(self):
        yield from self.wait(self.half * 4)
        while True:
            if self.pin(0) and not self.pin(1):           # the host wants to send
                assert self.held >= self.inhibit, "CLK was not held long enough"
                assert self.data_low >= 40, "DATA must be low before CLK is released"
                yield from self.wait(self.half)
                bits = []
                for _ in range(10):
                    self.pull_low(0, True)
                    yield from self.wait(self.half)
                    self.pull_low(0, False)
                    yield from self.wait(4)
                    bits.append(self.pin(1))              # the device samples as CLK rises
                    yield from self.wait(self.half - 4)
                assert sum(bits[:9]) % 2 == 1 and bits[9] == 1, "parity or stop bit"
                self.commands.append(number(bits[:8]))
                self.pull_low(1, True)                    # ACK
                yield from self.wait(self.half // 2)
                yield from self.clock()
                self.pull_low(1, False)
                yield from self.wait(self.half * 4)
                yield from self.send(0xFA)
                yield from self.wait(self.half * 4)
            elif self.queue and self.pin(0):
                if (yield from self.send(self.queue[0])):
                    self.queue.pop(0)
                    yield from self.wait(self.half * 4)
            else:
                yield


class HdlcReceiver(Device):
    """Finds the flags, removes the stuffed zeros and checks the FCS with the RFC 1662 constant."""

    def __init__(self):
        self.frames, self.line = [], []
        super().__init__()

    def run(self):
        bits, ones, inside = [], 0, False
        while True:
            if self.rose(1):
                b = self.pin(0)
                self.line.append(b)
                if b:
                    ones += 1
                    assert not inside or ones < 7, "abort"
                    bits.append(1)
                else:
                    if ones == 6:                         # flag: the last seven bits belong to it
                        if inside and len(bits) > 7:
                            self.finish(bits[:-7])
                        bits, inside = [], not (inside and len(bits) > 7)
                    elif ones != 5:
                        bits.append(0)
                    ones = 0
            yield

    def finish(self, bits):
        assert len(bits) % 8 == 0, f"{len(bits)} bits between flags"
        fcs = 0xFFFF
        for b in bits:
            fcs = fcs >> 1 ^ (0x8408 if (fcs ^ b) & 1 else 0)
        assert fcs == 0xF0B8, "FCS-16"
        self.frames.append(bytes(number(bits[i:i + 8]) for i in range(0, len(bits) - 16, 8)))


class I2sCodec(Device):
    """Samples WS and SD as BCLK rises, changes its own SD as BCLK falls."""

    def __init__(self, record):
        self.record, self.played, self.widths = list(record), [], []
        super().__init__()

    def run(self):
        ws, word, left, count, sending = None, [], None, 0, []
        while True:
            if self.rose(0):
                count += 1
                level = self.pin(1)
                word.append(self.pin(2))
                if ws is not None and level != ws:        # the bit sampled now ends the word
                    if left is None:
                        left = [] if ws else word[-16:]   # start counting from a left word
                    elif ws and left:
                        self.played.append(number(left, False) << 16 | number(word, False))
                    else:
                        left = word
                    if self.widths or len(word) == 16:
                        self.widths.append(len(word))
                    word = []
                    if not level:
                        sending = msb_bits(self.record.pop(0) if self.record else 0, 32)
                ws = level
            if self.fell(0):
                self.drive(3, sending.pop(0) if sending else 0)
            yield


class QuadFlash(Device):
    """SPI flash with the 0x6B command. IO0..IO3 = P0..P3, CLK = P4, CS# = P5."""

    pull = 0x7FFFF & ~0b1100  # the controller must hold WP# and HOLD# high itself

    def __init__(self, memory):
        self.memory, self.reads = memory, []
        super().__init__()

    def edge(self, rising):
        yield
        yield from self.until(lambda: self.pin(5) or (self.rose(4) if rising else self.fell(4)))
        return not self.pin(5)

    def run(self):
        yield from self.until(lambda: self.pin(5))
        while True:
            yield from self.until(lambda: self.fell(5))
            assert not self.pin(4), "mode 0 needs CLK low"
            head = []
            while len(head) < 32 and (yield from self.edge(True)):
                assert self.pin(2) and self.pin(3), "WP# and HOLD# must stay high"
                head.append(self.pin(0))
            assert number(head[:8], False) == 0x6B, "command"
            address = number(head[8:], False)
            for _ in range(8):
                assert (yield from self.edge(True))
            count = 0
            while (yield from self.edge(False)):
                byte = self.memory[(address + count // 2) % len(self.memory)]
                nibble = byte >> 4 if count % 2 == 0 else byte & 15
                for p in range(4):
                    self.drive(p, nibble >> p & 1)
                count += 1
            for p in range(4):
                self.drive(p)
            self.reads.append(address)


class LinResponder(Device):
    """Measures the sync byte to set its bit time, checks the parity and answers some identifiers."""

    def __init__(self, answers, bit=2604, bad_sum=()):
        self.answers, self.nominal, self.bad_sum, self.skew = answers, bit, bad_sum, 1.015
        self.headers = []
        super().__init__()

    def step(self, bus):
        out, oe = super().step(bus)
        return (bus & 1 & (out if oe else 1)) << 8, 1 << 8  # RXD shows the wired-AND bus

    def receive(self, bit):
        yield from self.until(lambda: self.fell(0))
        yield from self.wait(int(bit * 1.5))
        bits, start = [], self.t
        for i in range(9):
            yield from self.until(lambda: self.t >= start + i * bit)
            bits.append(self.pin(0))
        assert bits[8], "stop bit"
        return number(bits[:8])

    def run(self):
        while True:
            yield from self.until(lambda: self.fell(0))
            start = self.t
            yield from self.until(lambda: self.rose(0))
            assert self.t - start >= 13 * self.nominal, "break shorter than 13 bits"
            edges = []
            for _ in range(5):                            # the sync byte has five falling edges
                yield
                yield from self.until(lambda: self.fell(0))
                edges.append(self.t)
            bit = (edges[-1] - edges[0]) / 8
            assert edges[0] - start >= 14 * self.nominal, "break delimiter shorter than one bit"
            assert abs(bit / self.nominal - 1) < 0.005, "bit rate"
            yield from self.wait(int(bit * 1.2))
            pid = yield from self.receive(bit)
            i = lsb_bits(pid, 8)
            assert i[6] == i[0] ^ i[1] ^ i[2] ^ i[4] and i[7] == 1 ^ i[1] ^ i[3] ^ i[4] ^ i[5], "parity"
            self.headers.append(pid)
            data = self.answers.get(pid & 0x3F)
            if data is None:
                continue
            total = pid
            for b in data:
                total += b
                total -= 255 * (total > 255)
            yield from self.wait(int(bit * 2))
            t = float(self.t)
            for byte in [*data, 255 - total ^ (pid & 0x3F in self.bad_sum)]:
                for b in [0, *lsb_bits(byte, 8), 1]:
                    self.drive(0, 0 if not b else None)
                    t += bit * self.skew                  # its clock is 1.5 % slow, then 1.5 % fast
                    yield from self.until(lambda: self.t >= t)
            self.skew = 2 - self.skew


class SentReceiver(Device):
    """Decodes the time between falling edges with the tick measured in the calibration pulse."""

    CRC = (0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5)  # table of SAE J2716

    def __init__(self, tick=150):
        self.tick, self.frames, self.errors = tick, [], []
        super().__init__()

    def interval(self):
        start = self.t
        yield from self.until(lambda: self.rose(0))
        assert self.t - start >= 4 * self.tick, "low time under four ticks"
        yield from self.until(lambda: self.fell(0))
        return self.t - start

    def run(self):
        yield from self.until(lambda: self.fell(0))
        while True:
            sync = yield from self.interval()
            tick = sync / 56
            if not 0.8 < tick / self.tick < 1.2:
                continue                                  # idle time after the final pulse
            values = []
            for _ in range(8):
                ticks = (yield from self.interval()) / tick - 12
                self.errors.append(abs(ticks - round(ticks)) * tick)
                values.append(round(ticks))
            assert all(0 <= v <= 15 for v in values), f"nibbles {values}"
            check = 5
            for v in values[1:7]:
                check = self.CRC[check] ^ v
            assert self.CRC[check] == values[7], "CRC-4"
            self.frames.append((values[0], tuple(values[1:7])))


class Terminal1553(Device):
    """Remote terminal. Checks every half bit of each word, then sends its status word."""

    pull = 0x7FFFF & ~0x103  # transmitter and receiver idle low

    def __init__(self, address=9, bit=50, skew=1.001, corrupt=None):
        self.address, self.bit, self.skew, self.corrupt = address, bit, skew, corrupt
        self.messages = []
        super().__init__()
        self.drive(8, 0)

    def line(self):
        """1 = high, -1 = low, 0 = nobody transmits."""
        plus, minus = self.pin(0), self.pin(1)
        assert not (plus and minus), "both lines high"
        return plus - minus

    def word(self, start):
        """Read 40 half bits from the clock `start`. Return (sync, value)."""
        half = []
        for i in range(40):
            yield from self.until(lambda: self.t >= start + (i + 0.5) * self.bit / 2)
            half.append(self.line())
        sync = {(1, 1, 1, -1, -1, -1): "command", (-1, -1, -1, 1, 1, 1): "data"}[tuple(half[:6])]
        assert all(a == -b != 0 for a, b in zip(half[6::2], half[7::2])), "Manchester code"
        bits = [int(a > 0) for a in half[6::2]]
        assert sum(bits) % 2 == 1, "parity"
        return sync, number(bits[:16], False)

    def run(self):
        end = -10**9
        while True:
            yield from self.until(lambda: self.line() != 0)
            start = self.t
            assert start - end >= 4 * self.bit, "messages need 4 us between them"
            sync, command = yield from self.word(start)
            assert sync == "command"
            data = []
            for i in range(command & 31):
                sync, value = yield from self.word(start + 20 * self.bit * (i + 1))
                assert sync == "data"
                data.append(value)
            yield from self.until(lambda: self.line() == 0)
            assert abs(self.t - start - 20 * self.bit * (len(data) + 1)) <= 8, "message length"
            if command >> 11 != self.address:
                continue
            self.messages.append((command, data))
            yield from self.wait(self.bit * 7)            # response time: 4 to 12 us
            bits = msb_bits(self.address << 11, 16)
            bits.append(1 ^ sum(bits) & 1 ^ (self.corrupt == "parity"))
            sync = [1, 0, 1, 1, 0, 0] if self.corrupt == "sync" else [1, 1, 1, 0, 0, 0]
            half = sync + [level for b in bits for level in (b, 1 - b)]
            t = float(self.t)
            for level in half + [0]:
                self.drive(8, level)
                t += self.bit / 2 * self.skew
                yield from self.until(lambda: self.t >= t)
            end = self.t
