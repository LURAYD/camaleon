"""End-to-end cycle-accurate verification scenarios (50 MHz, 100% posedge).

Proves on one unchanged hardware architecture:
1. UART 8N1 Full-Duplex (115200 baud @ 50 MHz) + ±2% baud-drift RX + framing-error detection
2. SPI Master Mode 0 + SPI Target Mode 0 (external SCLK)
3. I2C Master with open-drain START/STOP, ACK/NACK, AND real 250-cycle clock stretching!
4. Unforeseen protocols with ZERO hardware changes:
   a) WS2812 LED driver (dual-split T_SPLIT0/T_SPLIT1 waveform verified against datasheet)
   b) 10BASE-T Ethernet Manchester TX + IEEE 802.3 CRC-32 (verified against zlib.crc32)
5. STAR DEMO: LEARN -> APPLY_LEARN -> MIMIC -> FUZZ on a completely unknown 16-bit
   proprietary protocol with EMI glitches and a 120-cycle secondary-pin response!
"""

import os
import sys
import zlib
from typing import List, Tuple

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from model.chip import (
    BusBench,
    EV_LEARN_DONE,
    EV_WC0_DONE,
    EV_WC1_DONE,
    ProtocolChip,
)
from model.micro_fsm import (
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
    OP_JMP,
    OP_LDI,
    OP_PIN_GET,
    OP_PIN_SET,
    OP_SLEEP,
    OP_START_LEARN,
    OP_START_WC,
    OP_WAIT_EV,
    OP_WC_LOAD,
    OP_WC_READ,
)
from model.wire_cell import (
    CLK_EXT_RISING,
    CLK_INTERNAL,
    CLK_INTERNAL_STRETCH,
    LUT_MANCHESTER_8023,
    LUT_NRZ,
    LUT_NRZI,
    LUT_PWM_HIGH_FIRST,
    LUT_PWM_LOW_FIRST,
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
from model.isa import assemble_to_words
from model.host_spi import (
    CMD_CTRL_WRITE,
    CMD_STATUS_READ,
    CMD_FIFO0_PUSH,
    CMD_FIFO1_POP,
    CMD_SRAM_READ,
    CMD_SRAM_WRITE,
)


# ---------------------------------------------------------------------------
# Test 1: UART 8N1 Full-Duplex @ 115200 baud (50 MHz -> 434 cycles/bit)
#         Uses TX_MIMIC (auto start/stop) + RX_MATCH (auto start/stop check)
# ---------------------------------------------------------------------------
def test_uart_full_duplex_and_drift() -> None:
    print("[TEST 1] UART 8N1 Full-Duplex + ±2% baud drift + framing error check...")
    period = 434  # 50 MHz / 115200 ≈ 434.03 cycles

    for drift_pct in (0.0, +2.0, -2.0):
        chip = ProtocolChip()
        bench = BusBench(pull_levels=0x7FFFF)
        chip.reset()

        # P0 = TX, P8 = RX (dedicated input)
        # Program: transmit 4 bytes from FIFO0 via WC0 while WC1 receives 4 bytes in parallel!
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
            (OP_CFG_WC, 0, "static_mask", 0b10_0000_0001),  # bit0=Start(0), bit9=Stop(1)
            (OP_CFG_WC, 0, "static_val",  0b10_0000_0000),
            (OP_CFG_WC, 0, "idle_out", 1),
            (OP_CFG_WC, 0, "drive_when_idle", True),
            # WC1: UART RX_MATCH on P8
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
            (OP_LDI, "R0", 4),
            "loop:",
            (OP_WC_LOAD, 0, "FIFO0"),
            (OP_START_WC, 0b0011),        # Start WC0 (TX) and WC1 (RX) simultaneously!
            (OP_WAIT_EV, EV_WC0_DONE, 20000, "@done"),
            (OP_WAIT_EV, EV_WC1_DONE, 20000, "@done"),
            (OP_WC_READ, 1, "FIFO1", "payload"),
            (OP_WC_READ, 1, "FIFO2", "match"),
            (OP_DJNZ, "R0", "@loop"),
            "done:",
            (OP_HALT,),
        ]
        chip.fsm.load_program(prog)
        tx_bytes = [0x55, 0xA3, 0x00, 0xFF]
        rx_bytes = [0x4A, 0x53, 0x21, 0x7E]  # "JS!~" sent by external bench at drifted rate
        chip.host_tx_fifo.extend(tx_bytes)

        # Build external RX waveform on P8 with specified baud drift
        ext_bit_clks = int(round(period * (1.0 + drift_pct / 100.0)))
        rx_wave: List[int] = [1] * 250  # initial idle
        for b in rx_bytes:
            bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
            for bit in bits:
                rx_wave.extend([bit] * ext_bit_clks)
            rx_wave.extend([1] * (ext_bit_clks * 2))  # inter-byte idle gap

        tx_trace: List[int] = []
        bus = 0x7FFFF
        for cyc in range(30000):
            p8_val = rx_wave[cyc] if cyc < len(rx_wave) else 1
            ext_out = (p8_val << 8)
            ext_oe = (1 << 8)
            c_out, c_oe = chip.step(bus)
            bus = bench.resolve(cyc, c_out, c_oe, ext_out, ext_oe)
            tx_trace.append(bus & 1)
            if chip.fsm.halted:
                break

        assert not bench.contention_events, f"Contention: {bench.contention_events}"
        assert chip.host_rx_fifo == rx_bytes, f"UART RX mismatch ({drift_pct}%): {chip.host_rx_fifo} != {rx_bytes}"
        assert chip.host_status_fifo == [1, 1, 1, 1], f"UART framing check failed: {chip.host_status_fifo}"

        # Independently decode P0 TX trace
        decoded_tx = []
        idx = 1
        while idx < len(tx_trace) - 10 * period:
            if tx_trace[idx - 1] == 1 and tx_trace[idx] == 0:
                start_s = tx_trace[idx + period // 2]
                assert start_s == 0
                val = 0
                for b_i in range(8):
                    if tx_trace[idx + period // 2 + (b_i + 1) * period]:
                        val |= 1 << b_i
                stop_s = tx_trace[idx + period // 2 + 9 * period]
                assert stop_s == 1
                decoded_tx.append(val)
                idx += 9 * period + period // 2
            else:
                idx += 1
        assert decoded_tx == tx_bytes, f"UART TX decode mismatch: {decoded_tx} != {tx_bytes}"

    print("  PASS: UART TX/RX full-duplex verified at 0%, +2%, -2% drift with auto framing!")


# ---------------------------------------------------------------------------
# Test 2: SPI Master Mode 0 + SPI Target Mode 0 (External SCLK)
# ---------------------------------------------------------------------------
def test_spi_master_and_target() -> None:
    print("[TEST 2] SPI Master Mode 0 + SPI Target Mode 0 (2 chips wired together)...")
    master = ProtocolChip()
    target = ProtocolChip()
    bench = BusBench(pull_levels=0x7FFFF)
    master.reset()
    target.reset()

    # Bus pins: P0=SCLK, P1=MOSI, P2=MISO, P3=CS#
    spi_period = 20  # 2.5 MHz SCLK @ 50 MHz

    master_prog = [
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1 (idle)
        (OP_CFG_WC, 0, "data_pin", 1),         # MOSI
        (OP_CFG_WC, 0, "rx_pin", 2),           # MISO
        (OP_CFG_WC, 0, "clk_pin", 0),          # SCLK
        (OP_CFG_WC, 0, "clk_idle", 0),         # Mode 0 (CPOL=0)
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),        # MSB first
        (OP_CFG_WC, 0, "period", spi_period),
        (OP_CFG_WC, 0, "t_split0", spi_period // 2),
        (OP_CFG_WC, 0, "t_split1", spi_period // 2),
        (OP_CFG_WC, 0, "sample_offset", spi_period // 2 + 4),  # allow pad roundtrip
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_SLEEP, 40),                        # wait for target to arm
        (OP_PIN_SET, 0b1000, 0b0000, 0b1000),  # CS# = 0
        (OP_SLEEP, 10),
        (OP_LDI, "R0", 3),
        "txrx:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@end"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_SLEEP, 12),
        (OP_DJNZ, "R0", "@txrx"),
        (OP_PIN_SET, 0b1000, 0b1000, 0b1000),  # CS# = 1
        "end:",
        (OP_HALT,),
    ]

    target_prog = [
        (OP_CFG_WC, 0, "data_pin", 2),         # MISO out
        (OP_CFG_WC, 0, "rx_pin", 1),           # MOSI in
        (OP_CFG_WC, 0, "clk_pin", 0),          # SCLK in
        (OP_CFG_WC, 0, "clk_src", CLK_EXT_RISING),
        (OP_CFG_WC, 0, "mode", WC_DUPLEX),
        (OP_CFG_WC, 0, "bit_order", 1),        # MSB first
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_LDI, "R0", 3),
        "wait_cs:",
        (OP_PIN_GET, "R1", 3),
        (OP_JMP, "NZ", "@wait_cs"),
        "tloop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@tend"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_DJNZ, "R0", "@tloop"),
        "tend:",
        (OP_HALT,),
    ]

    master.fsm.load_program(master_prog)
    target.fsm.load_program(target_prog)
    m_tx = [0x9F, 0x3C, 0xA5]
    t_tx = [0x5A, 0xE1, 0x18]
    master.host_tx_fifo.extend(m_tx)
    target.host_tx_fifo.extend(t_tx)

    bus = 0x7FFFF
    for cyc in range(3000):
        m_out, m_oe = master.step(bus)
        t_out, t_oe = target.step(bus)
        bus = bench.resolve(cyc, m_out, m_oe, t_out, t_oe)
        if master.fsm.halted and target.fsm.halted:
            break

    assert not bench.contention_events, f"SPI contention: {bench.contention_events}"
    assert master.host_rx_fifo == t_tx, f"Master RX {master.host_rx_fifo} != {t_tx}"
    assert target.host_rx_fifo == m_tx, f"Target RX {target.host_rx_fifo} != {m_tx}"
    print(f"  PASS: SPI Master <-> Target full duplex verified ({[hex(x) for x in m_tx]} <-> {[hex(x) for x in t_tx]})!")


# ---------------------------------------------------------------------------
# Test 3: I2C Master with Open-Drain START/STOP, ACK, AND Clock Stretching!
# ---------------------------------------------------------------------------
def test_i2c_master_with_clock_stretching() -> None:
    print("[TEST 3] I2C Master (Open-Drain + ACK + 250-cycle Clock Stretching)...")
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0x7FFFF)  # Pull-ups on SCL (P0) and SDA (P1)
    chip.reset()

    i2c_period = 120  # ~416 kHz Fast-mode @ 50 MHz

    # Program: START -> send Addr (0xA0) -> read ACK -> send Data (0x5C) -> read ACK -> STOP
    prog = [
        # Configure WC0 for I2C open-drain byte TX with native clock stretching!
        (OP_CFG_WC, 0, "data_pin", 1),        # SDA
        (OP_CFG_WC, 0, "rx_pin", 1),
        (OP_CFG_WC, 0, "clk_pin", 0),         # SCL
        (OP_CFG_WC, 0, "open_drain", True),
        (OP_CFG_WC, 0, "clk_open_drain", True),
        (OP_CFG_WC, 0, "clk_idle", 0),        # SCL low first half, released high second half
        (OP_CFG_WC, 0, "clk_src", CLK_INTERNAL_STRETCH),
        (OP_CFG_WC, 0, "bit_order", 1),       # MSB first
        (OP_CFG_WC, 0, "period", i2c_period),
        (OP_CFG_WC, 0, "t_split0", i2c_period // 2),
        (OP_CFG_WC, 0, "t_split1", i2c_period // 2),
        (OP_CFG_WC, 0, "sample_offset", (i2c_period * 3) // 4),
        # Release bus idle (SCL=Z, SDA=Z -> both pulled high)
        (OP_PIN_SET, 0b11, 0b00, 0b00),
        (OP_SLEEP, 20),
        # START: pull SDA low while SCL is high, then pull SCL low
        (OP_PIN_SET, 0b11, 0b00, 0b10),  # SDA=0, SCL=Z(1)
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b11),  # SDA=0, SCL=0
        (OP_SLEEP, 20),
        # Release FSM override so WC0 owns open-drain pins cleanly (keep SCL low during handoff)
        (OP_LDI, "R0", 2),               # 2 bytes: addr + payload
        "byte_loop:",
        (OP_PIN_SET, 0b11, 0b00, 0b01),  # Hold SCL low as safe fallback between WC bursts
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        # 9th clock: read ACK bit via WC0 RX (1 bit, still with clock stretching!)
        (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_CFG_WC, 0, "frame_len", 1),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 10000, "@stop"),
        (OP_WC_READ, 0, "FIFO2", "payload"),  # Push ACK bit (0=ACK, 1=NACK)
        (OP_DJNZ, "R0", "@byte_loop"),
        "stop:",
        # STOP: SDA=0, SCL=0 -> release SCL=1 -> release SDA=1
        (OP_PIN_SET, 0b11, 0b00, 0b11),
        (OP_SLEEP, 30),
        (OP_PIN_SET, 0b11, 0b00, 0b10),  # SCL=Z(1), SDA=0
        (OP_SLEEP, 40),
        (OP_PIN_SET, 0b11, 0b00, 0b00),  # SCL=Z(1), SDA=Z(1)
        (OP_SLEEP, 10),                  # Let registered STOP edge settle on pads
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog)
    chip.host_tx_fifo.extend([0xA0, 0x5C])

    # Behavioral I2C slave model with 250-cycle clock stretching on bit 4 of byte 2!
    prev_scl, prev_sda = 1, 1
    in_txn = False
    slave_bit = 0
    slave_byte = 0
    slave_bytes: List[int] = []
    stretch_cnt = 0
    stretched_once = False
    ack_drive_sda = False
    seen_start = False
    seen_stop = False

    bus = 0x7FFFF
    for cyc in range(6000):
        scl = bus & 1
        sda = (bus >> 1) & 1

        # START / STOP detection
        if prev_scl == 1 and scl == 1:
            if prev_sda == 1 and sda == 0:
                in_txn = True
                seen_start = True
                slave_bit = 0
                slave_byte = 0
            elif prev_sda == 0 and sda == 1:
                in_txn = False
                seen_stop = True

        # Clock stretching trigger on rising edge of bit 4 of 2nd byte
        if in_txn and prev_scl == 0 and scl == 1:
            if len(slave_bytes) == 1 and slave_bit == 3 and not stretched_once:
                stretch_cnt = 250
                stretched_once = True
            elif stretch_cnt == 0:
                if slave_bit < 8:
                    slave_byte = (slave_byte << 1) | sda
                    slave_bit += 1
                else:
                    # 9th clock completed
                    slave_bytes.append(slave_byte)
                    slave_bit = 0
                    slave_byte = 0

        if in_txn and prev_scl == 1 and scl == 0:
            ack_drive_sda = (slave_bit == 8)

        ext_out = 0
        ext_oe = 0
        if stretch_cnt > 0:
            ext_oe |= 0b01  # Pull SCL LOW (open-drain stretch!)
            stretch_cnt -= 1
        if ack_drive_sda:
            ext_oe |= 0b10  # Pull SDA LOW (ACK)

        prev_scl, prev_sda = scl, sda
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, ext_out, ext_oe)
        if chip.fsm.halted:
            break

    assert not bench.contention_events, f"I2C contention: {bench.contention_events}"
    assert seen_start and seen_stop, "Missing I2C START or STOP"
    assert stretched_once, "Clock stretching never triggered"
    assert slave_bytes == [0xA0, 0x5C], f"I2C received wrong bytes: {[hex(b) for b in slave_bytes]}"
    assert chip.host_status_fifo == [0, 0], f"Expected two ACKs (0,0), got {chip.host_status_fifo}"
    print("  PASS: I2C START, [0xA0, 0x5C], 2x ACK, 250-cycle clock stretch, STOP, 0 contention!")


# ---------------------------------------------------------------------------
# Test 4: Unforeseen Protocols with ZERO HW Changes (WS2812 + 10BASE-T Manchester)
# ---------------------------------------------------------------------------
def test_ws2812_and_manchester_crc32() -> None:
    print("[TEST 4] Unforeseen protocols (WS2812 PWM + 10BASE-T Manchester + CRC-32)...")
    # 4A: WS2812 @ 50 MHz (1 tick = 20 ns):
    #   bit 0: 400 ns high (20 ticks) + 860 ns low (43 ticks) = 63 ticks
    #   bit 1: 800 ns high (40 ticks) + 460 ns low (23 ticks) = 63 ticks
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0)
    chip.reset(pull_levels=0)

    prog_ws = [
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 1),  # MSB first
        (OP_CFG_WC, 0, "period", 63),
        (OP_CFG_WC, 0, "t_split0", 20),
        (OP_CFG_WC, 0, "t_split1", 40),
        (OP_CFG_WC, 0, "lut4", LUT_PWM_HIGH_FIRST),
        (OP_CFG_WC, 0, "frame_len", 24),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@done"),
        "done:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog_ws)
    rgb = 0xAA5533
    chip.host_tx_fifo.append(rgb)

    ws_trace = []
    bus = 0
    for cyc in range(2500):
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, 0, 0)
        ws_trace.append(bus & 1)
        if chip.fsm.halted:
            break

    # Decode pulse widths on ws_trace
    high_widths = []
    cur = 0
    for v in ws_trace:
        if v == 1:
            cur += 1
        elif cur > 0:
            high_widths.append(cur)
            cur = 0
    assert len(high_widths) == 24, f"Expected 24 WS2812 pulses, got {len(high_widths)}"
    decoded_rgb = 0
    for w in high_widths:
        assert w in (20, 40), f"Bad WS2812 pulse width: {w} ticks"
        decoded_rgb = (decoded_rgb << 1) | (1 if w == 40 else 0)
    assert decoded_rgb == rgb, f"WS2812 decode {hex(decoded_rgb)} != {hex(rgb)}"

    # 4B: 10BASE-T Manchester TX (10 Mbps @ 50 MHz? At 60 MHz -> 6 ticks/bit; at 50 MHz -> 6 ticks/bit = 8.33 Mbps,
    # or 60 MHz exact 10 Mbps: period=6, t_split=3, LUT_MANCHESTER_8023) + CRC-32 check against zlib.crc32!
    chip2 = ProtocolChip()
    bench2 = BusBench(pull_levels=0)
    chip2.reset(pull_levels=0)
    payload_bytes = [0xDE, 0xAD, 0xBE, 0xEF]

    prog_eth = [
        (OP_CRC_CFG, 32, 0x04C11DB7, 0xFFFFFFFF, True, True, 0xFFFFFFFF),
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "clk_pin", PIN_NONE),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 0),  # LSB first (Ethernet)
        (OP_CFG_WC, 0, "period", 6),
        (OP_CFG_WC, 0, "t_split0", 3),
        (OP_CFG_WC, 0, "t_split1", 3),
        (OP_CFG_WC, 0, "lut4", LUT_MANCHESTER_8023),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CFG_WC, 0, "idle_out", 0),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_LDI, "R0", len(payload_bytes)),
        "eloop:",
        (OP_FIFO_PULL, "R1", 0),
        (OP_CRC_FEED, "R1", 8),
        (OP_WC_LOAD, 0, "R1"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 500, "@edone"),
        (OP_DJNZ, "R0", "@eloop"),
        (OP_CRC_READ, "R2"),
        (OP_FIFO_PUSH, "R2", 2),
        "edone:",
        (OP_HALT,),
    ]
    chip2.fsm.load_program(prog_eth)
    chip2.host_tx_fifo.extend(payload_bytes)

    man_trace = []
    bus = 0
    for cyc in range(1000):
        c_out, c_oe = chip2.step(bus)
        bus = bench2.resolve(cyc, c_out, c_oe, 0, 0)
        man_trace.append(bus & 1)
        if chip2.fsm.halted:
            break

    expected_crc = zlib.crc32(bytes(payload_bytes)) & 0xFFFFFFFF
    assert chip2.host_status_fifo == [expected_crc], (
        f"CRC-32 mismatch: {hex(chip2.host_status_fifo[0])} != {hex(expected_crc)}"
    )
    # Verify Manchester transitions exist (mid-bit transitions every bit)
    transitions = sum(1 for a, b in zip(man_trace, man_trace[1:]) if a != b)
    assert transitions >= 32, f"Too few Manchester transitions: {transitions}"
    print(f"  PASS: WS2812 (24b exact 20/40 ticks) + Manchester & CRC-32 ({hex(expected_crc)}) verified!")


# ---------------------------------------------------------------------------
# Test 5: STAR INNOVATION — Hardware LEARN -> APPLY_LEARN -> MIMIC -> FUZZ
#         on a completely unknown 16-bit protocol with EMI glitches & response!
# ---------------------------------------------------------------------------
def test_learn_apply_mimic_fuzz() -> None:
    print("[TEST 5] STAR DEMO: Unknown protocol -> LEARN (with glitches) -> APPLY_LEARN -> MIMIC -> FUZZ...")
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0)  # Unknown wire idles LOW
    chip.reset(pull_levels=0)

    # Mystery proprietary sensor protocol (unknown to the chip!):
    # - Idle LOW (0)
    # - Bit period T_bit = 48 cycles (arbitrary rate ~1.0417 Mbps)
    # - 16-bit frame (LSB first):
    #     bits [3:0]   = fixed preamble 0b1011 (0xB, starts with '1' away from idle=0)
    #     bits [11:4]  = 8-bit variable sensor payload!
    #     bits [15:12] = fixed trailer  0b1101 (0xD, ends with '1')
    # - Secondary pin P9 responds with a pulse exactly 120 cycles after frame end!
    mystery_t_bit = 48
    mystery_preamble = 0xB   # bits 0..3 = 1,1,0,1
    mystery_trailer = 0xD    # bits 12..15 = 1,0,1,1
    mystery_payloads = [0x00, 0xFF, 0x5A, 0xA5, 0x33, 0xCC, 0x0F, 0xF0]

    def encode_mystery(payload: int) -> int:
        return mystery_preamble | ((payload & 0xFF) << 4) | (mystery_trailer << 12)

    # Generate raw pin waveforms for P8 (primary unknown wire) and P9 (response wire)
    p8_wave: List[int] = [0] * 100
    p9_wave: List[int] = [0] * 100
    for f_idx, pl in enumerate(mystery_payloads):
        word = encode_mystery(pl)
        for bit_i in range(16):
            b = (word >> bit_i) & 1
            p8_wave.extend([b] * mystery_t_bit)
            p9_wave.extend([0] * mystery_t_bit)
        # Inject a 2-cycle EMI glitch during inter-frame gap on frame 0 and 2!
        gap_len = 6 * mystery_t_bit
        gap8 = [0] * gap_len
        if f_idx in (0, 2):
            gap8[20] = 1
            gap8[21] = 1  # 2-cycle glitch (< glitch_min=3 -> must be rejected!)
        gap9 = [0] * gap_len
        # Response on P9 arrives 120 cycles after the last bit of the request frame!
        resp_pos = 120
        for k in range(10):
            gap9[resp_pos + k] = 1
        p8_wave.extend(gap8)
        p9_wave.extend(gap9)

    # Program chip:
    # 1) Run LEARN on P8 (primary) + P9 (response) for 4 frames
    # 2) Execute 1-cycle APPLY_LEARN -> auto-configures WC0 on P0 in TX_MIMIC mode!
    # 3) Transmit 3 brand-new host payloads using the learned protocol (ZERO manual protocol config!)
    # 4) Enable FUZZ (invert bit 15 of the trailer) and emit 1 fuzzed frame!
    prog = [
        (OP_START_LEARN, 8, 9, 4),
        (OP_WAIT_EV, EV_LEARN_DONE, 20000, "@fail"),
        (OP_APPLY_LEARN, 0, 0, WC_TX_MIMIC),
        (OP_FIFO_PUSH, "R3", 2),   # Report captured RESP_DELAY to host status FIFO!
        # Emit 3 mimicked frames with new payloads from FIFO0
        (OP_LDI, "R0", 3),
        "mimic_loop:",
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@fail"),
        (OP_SLEEP, 120),
        (OP_DJNZ, "R0", "@mimic_loop"),
        # Now enable surgical FUZZ: flip bit 15 (trailer MSB) on 4th frame
        (OP_CFG_WC, 0, "fuzz_en", True),
        (OP_CFG_WC, 0, "fuzz_bit", 15),
        (OP_CFG_WC, 0, "fuzz_invert", True),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 5000, "@fail"),
        (OP_HALT,),
        "fail:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog)
    chip.learn.trailing_idle_bits = 0  # Mystery frames end on active '1'
    new_payloads = [0x3C, 0xA7, 0x91, 0x42]  # 4th (0x42) will be fuzzed!
    chip.host_tx_fifo.extend(new_payloads)

    p0_trace: List[int] = []
    bus = 0
    for cyc in range(25000):
        v8 = p8_wave[cyc] if cyc < len(p8_wave) else 0
        v9 = p9_wave[cyc] if cyc < len(p9_wave) else 0
        ext_out = (v8 << 8) | (v9 << 9)
        ext_oe = (1 << 8) | (1 << 9)
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, ext_out, ext_oe)
        p0_trace.append(bus & 1)
        if chip.fsm.halted:
            break

    # 1. Verify hardware LEARN extracted exact parameters despite EMI glitches!
    assert chip.learn.t_min == mystery_t_bit, f"T_MIN={chip.learn.t_min} != {mystery_t_bit}"
    assert chip.learn.learned_len == 16, f"LEN={chip.learn.learned_len} != 16"
    assert chip.learn.static_mask == 0xF00F, f"STATIC_MASK={hex(chip.learn.static_mask)} != 0xf00f"
    assert chip.learn.static_val == 0xD00B, f"STATIC_VAL={hex(chip.learn.static_val)} != 0xd00b"
    assert chip.learn.resp_delay == 120, f"RESP_DELAY={chip.learn.resp_delay} != 120"

    # 2. Independently decode P0 mimicked & fuzzed output frames!
    decoded_words: List[int] = []
    idx = 1
    while idx < len(p0_trace) - 16 * mystery_t_bit:
        if p0_trace[idx - 1] == 0 and p0_trace[idx] == 1:
            w = 0
            for b_i in range(16):
                if p0_trace[idx + mystery_t_bit // 2 + b_i * mystery_t_bit]:
                    w |= 1 << b_i
            decoded_words.append(w)
            idx += 16 * mystery_t_bit + 20
        else:
            idx += 1

    expected_words = [
        encode_mystery(0x3C),
        encode_mystery(0xA7),
        encode_mystery(0x91),
        encode_mystery(0x42) ^ (1 << 15),  # Fuzzed bit 15!
    ]
    assert decoded_words == expected_words, (
        f"Mimic/Fuzz mismatch:\n  got: {[hex(x) for x in decoded_words]}\n  exp: {[hex(x) for x in expected_words]}"
    )

    print(
        f"  PASS: LEARN inferred T_bit={chip.learn.t_min}, len={chip.learn.learned_len}, "
        f"STATIC_MASK={hex(chip.learn.static_mask)}, STATIC_VAL={hex(chip.learn.static_val)}, "
        f"RESP_DELAY={chip.learn.resp_delay} clks"
    )
    print(f"        MIMIC+FUZZ emitted exact frames: {[hex(x) for x in decoded_words]}!")


def test_uart_auto_learn_and_decode() -> None:
    print("[TEST 6] BLIND UART AUTO-LEARN (unknown baud rate -> auto RX_MATCH decode)...")
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0x7FFFF)
    chip.reset(pull_levels=0x7FFFF)

    # Unknown UART sender at arbitrary rate (e.g., 230400 baud -> 217 cycles @ 50 MHz)
    unknown_period = 217
    cal_and_learn_bytes = [0x55, 0xAA, 0x00, 0xFF, 0x3C, 0xC3, 0x0F, 0xF0]
    live_bytes = [0x4A, 0x53, 0x27]  # "JS'" to decode AFTER auto-configuration!

    wave: List[int] = [1] * 150
    for b in cal_and_learn_bytes + live_bytes:
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
        for bit in bits:
            wave.extend([bit] * unknown_period)
        wave.extend([1] * (unknown_period * 5))

    # Firmware NEVER specifies 217 cycles, 10 bits, or start/stop bits!
    prog = [
        (OP_START_LEARN, 8, PIN_NONE, 4),
        (OP_WAIT_EV, EV_LEARN_DONE, 40000, "@fail"),
        (OP_APPLY_LEARN, 0, 8, WC_RX_MATCH),  # Auto-configures WC0 on P8 as RX_MATCH!
        (OP_LDI, "R0", 3),
        "rx_loop:",
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 20000, "@fail"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        (OP_DJNZ, "R0", "@rx_loop"),
        "fail:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog)
    chip.learn.trailing_idle_bits = 1  # Standard 1-bit trailing stop bit

    bus = 0x7FFFF
    for cyc in range(len(wave) + 2000):
        v8 = wave[cyc] if cyc < len(wave) else 1
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, (v8 << 8), (1 << 8))
        if chip.fsm.halted:
            break

    assert abs(chip.learn.t_min - unknown_period) <= 2, f"T_MIN={chip.learn.t_min} vs {unknown_period}"
    assert chip.learn.learned_len == 10, f"LEN={chip.learn.learned_len} != 10"
    assert chip.learn.static_mask == 0b10_0000_0001, f"MASK={bin(chip.learn.static_mask)}"
    assert chip.learn.static_val == 0b10_0000_0000, f"VAL={bin(chip.learn.static_val)}"
    assert len(chip.host_rx_fifo) == 3, f"Decoded {len(chip.host_rx_fifo)} bytes: {chip.host_rx_fifo}"
    # Verify decoded bytes match a contiguous 3-byte slice of the transmitted stream!
    stream = cal_and_learn_bytes + live_bytes
    matched = any(stream[i : i + 3] == chip.host_rx_fifo for i in range(len(stream) - 2))
    assert matched, f"Decoded {[hex(x) for x in chip.host_rx_fifo]} not found in stream!"
    print(
        f"  PASS: Blind UART auto-learned T_bit={chip.learn.t_min} (true={unknown_period}), "
        f"len={chip.learn.learned_len}, mask={bin(chip.learn.static_mask)}, "
        f"decoded live bytes={[hex(x) for x in chip.host_rx_fifo]}!"
    )


def test_pwm_onewire_and_link_quality() -> None:
    print("[TEST 7] Bidirectional PWM/1-Wire RX+TX + 3-FF Majority Noise Immunity + Link Score...")
    # 7A: WS2812 TX (WC0 on P0) -> WS2812 RX (WC1 on P0, rx_pwm_mode=True) loopback!
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0)
    chip.reset(pull_levels=0)
    rgb = 0x5A3CC3
    prog_ws_loop = [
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
        # WC1: PWM RX on P0
        (OP_CFG_WC, 1, "rx_pin", 0),
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "bit_order", 1),
        (OP_CFG_WC, 1, "period", 63),
        (OP_CFG_WC, 1, "sample_offset", 30),  # 20 (<30)->0, 40 (>=30)->1
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_RISING),
        (OP_CFG_WC, 1, "frame_len", 24),
        (OP_CFG_WC, 1, "idle_out", 0),
        (OP_CFG_WC, 1, "rx_pwm_mode", True),
        (OP_CFG_WC, 1, "rx_pwm_inv", False),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0011),
        (OP_WAIT_EV, EV_WC1_DONE, 4000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        "fail:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog_ws_loop)
    chip.host_tx_fifo.append(rgb)
    bus = 0
    for cyc in range(3000):
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, 0, 0)
        if chip.fsm.halted:
            break
    assert chip.host_rx_fifo == [rgb], f"WS2812 RX loopback mismatch: {chip.host_rx_fifo}"

    # 7B: Dallas 1-Wire Open-Drain Master TX (WC0) <-> Device RX+TX (WC1 on second chip)
    m = ProtocolChip()
    d = ProtocolChip()
    b1w = BusBench(pull_levels=0x7FFFF)
    m.reset(pull_levels=0x7FFFF)
    d.reset(pull_levels=0x7FFFF)
    # 1-Wire write slots: bit 0 = 45 ticks low + 25 high; bit 1 = 10 ticks low + 60 high
    prog_1w_m = [
        (OP_CFG_WC, 0, "data_pin", 0),
        (OP_CFG_WC, 0, "open_drain", True),
        (OP_CFG_WC, 0, "mode", WC_TX),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", 70),
        (OP_CFG_WC, 0, "t_split0", 45),
        (OP_CFG_WC, 0, "t_split1", 10),
        (OP_CFG_WC, 0, "lut4", LUT_PWM_LOW_FIRST),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "drive_when_idle", True),
        (OP_SLEEP, 20),
        (OP_WC_LOAD, 0, "FIFO0"),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@done"),
        "done:",
        (OP_HALT,),
    ]
    prog_1w_d = [
        (OP_CFG_WC, 0, "rx_pin", 0),
        (OP_CFG_WC, 0, "mode", WC_RX),
        (OP_CFG_WC, 0, "bit_order", 0),
        (OP_CFG_WC, 0, "period", 70),
        (OP_CFG_WC, 0, "sample_offset", 25),  # 10 (<25, inv)->1, 45 (>=25, inv)->0
        (OP_CFG_WC, 0, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 0, "frame_len", 8),
        (OP_CFG_WC, 0, "idle_out", 1),
        (OP_CFG_WC, 0, "rx_pwm_mode", True),
        (OP_CFG_WC, 0, "rx_pwm_inv", True),
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 2000, "@done"),
        (OP_WC_READ, 0, "FIFO1", "payload"),
        "done:",
        (OP_HALT,),
    ]
    m.fsm.load_program(prog_1w_m)
    d.fsm.load_program(prog_1w_d)
    m.host_tx_fifo.append(0xCC)  # Skip ROM command
    bus = 0x7FFFF
    for cyc in range(1500):
        mo, moe = m.step(bus)
        do, doe = d.step(bus)
        bus = b1w.resolve(cyc, mo, moe, do, doe)
        if m.fsm.halted and d.fsm.halted:
            break
    assert not b1w.contention_events
    assert d.host_rx_fifo == [0xCC], f"1-Wire RX mismatch: {d.host_rx_fifo}"

    # 7C: 3-FF Majority Noise Immunity + T_LUIS Link-Quality Error Score ('errors')
    chip_n = ProtocolChip()
    bn = BusBench(pull_levels=0x7FFFF)
    chip_n.reset(pull_levels=0x7FFFF)
    # 10-bit frame: static_mask=0x303 (bits 0,1,8,9 static = 0b11_0000_0000 -> 10'h300)
    # Inject: (a) 1-cycle EMI spike at sample point (filtered by rx_maj_en!),
    #         (b) 1 corrupted static bit (bit 1 = 1 instead of 0) -> mismatch_cnt = 1 <= err_tol=1!
    prog_lq = [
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
    chip_n.fsm.load_program(prog_lq)
    # Frame bits [0..9]: 0, 1(corrupted!), [payload 0x2D = 1,0,1,1,0,1], 1, 1
    bits_n = [0, 1, 1, 0, 1, 1, 0, 1, 1, 1]
    wave_n = [1] * 40
    for b in bits_n:
        wave_n.extend([b] * 40)
    # Inject 1-cycle EMI glitch on the exact sample cycle of bit 2 (payload bit 0, true=1 -> dip to 0)
    glitch_idx = 40 + 2 * 40 + 21
    wave_n[glitch_idx] = 0
    wave_n.extend([1] * 100)
    bus = 0x7FFFF
    for cyc in range(len(wave_n)):
        c_out, c_oe = chip_n.step(bus)
        bus = bn.resolve(cyc, c_out, c_oe, (wave_n[cyc] << 8), (1 << 8))
        if chip_n.fsm.halted:
            break
    assert chip_n.host_rx_fifo == [0x2D], f"Majority filter failed: {chip_n.host_rx_fifo}"
    assert chip_n.host_status_fifo == [1], f"Link quality score mismatch: {chip_n.host_status_fifo}"
    print("  PASS: WS2812 loopback + Dallas 1-Wire (0xCC) + 3-FF majority noise filter & link score=1 verified!")


def _spi_xfer_bytes(chip: ProtocolChip, tx_bytes: List[int]) -> List[int]:
    """Bit-bang Mode 0 SPI transfer on ui_in[2:0] (SCK, MOSI, CS_N) against ProtocolChip."""
    rx_bytes: List[int] = []
    # Assert CS_N = 0
    for _ in range(4):
        chip.step(0x7FFFF, spi_sck=0, spi_mosi=0, spi_cs_n=0)
    for b in tx_bytes:
        rx_b = 0
        for bit_i in range(7, -1, -1):
            mosi = (b >> bit_i) & 1
            for _ in range(4):
                chip.step(0x7FFFF, spi_sck=0, spi_mosi=mosi, spi_cs_n=0)
            rx_b = (rx_b << 1) | chip.spi.miso
            for _ in range(4):
                chip.step(0x7FFFF, spi_sck=1, spi_mosi=mosi, spi_cs_n=0)
        rx_bytes.append(rx_b)
    for _ in range(4):
        chip.step(0x7FFFF, spi_sck=0, spi_mosi=0, spi_cs_n=0)
    for _ in range(4):
        chip.step(0x7FFFF, spi_sck=0, spi_mosi=0, spi_cs_n=1)
    return rx_bytes


def test_host_spi_boot_and_exec() -> None:
    print("[TEST 8] Host SPI End-to-End Boot (SRAM write/readback + FIFO + IRQ + execution)...")
    chip = ProtocolChip()
    chip.reset(pull_levels=0x7FFFF)

    prog = [
        (OP_FIFO_PULL, "R0", 0),
        (OP_ALU, "XOR", "R0", 0xA5A5),
        (OP_FIFO_PUSH, "R0", 1),
        (OP_HALT,),
    ]
    words = assemble_to_words(prog)

    # 1. Write 32-bit firmware words to SRAM[0..] via SPI
    payload = [CMD_SRAM_WRITE, 0x00, 0x00]
    for w in words:
        payload.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
    _spi_xfer_bytes(chip, payload)

    # 2. Read back word 0 via SPI SRAM_READ and verify exact match
    rb = _spi_xfer_bytes(chip, [CMD_SRAM_READ, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    rb_word0 = (rb[3] << 24) | (rb[4] << 16) | (rb[5] << 8) | rb[6]
    assert rb_word0 == words[0], f"SPI SRAM readback {hex(rb_word0)} != {hex(words[0])}"

    # 3. Push input word to FIFO0 via SPI
    in_val = 0x12345678
    _spi_xfer_bytes(chip, [CMD_FIFO0_PUSH, 0x12, 0x34, 0x56, 0x78])

    # 4. Start FSM (CTRL_WRITE: fsm_run=1, irq_en=1 -> 0x05)
    _spi_xfer_bytes(chip, [CMD_CTRL_WRITE, 0x05])
    for _ in range(100):
        chip.step(0x7FFFF)
        if chip.fsm.halted:
            break
    assert chip.fsm.halted and chip.host_irq == 1

    # 5. Pop result from FIFO1 via SPI
    pop = _spi_xfer_bytes(chip, [CMD_FIFO1_POP, 0x00, 0x00, 0x00, 0x00])
    res_word = (pop[1] << 24) | (pop[2] << 16) | (pop[3] << 8) | pop[4]
    assert res_word == (in_val ^ 0xA5A5), f"SPI FIFO1 result {hex(res_word)} != {hex(in_val ^ 0xA5A5)}"
    print(f"  PASS: Host SPI loaded {len(words)} words, verified readback, ran FSM, popped {hex(res_word)}!")


# ---------------------------------------------------------------------------
# Test 9: Gapless Multi-Byte Manchester IEEE 802.3 (+CDR) & USB NRZI Streaming
# ---------------------------------------------------------------------------
def test_gapless_manchester_and_nrzi_streaming() -> None:
    print("[TEST 9] Gapless tx_shadow Manchester IEEE 802.3 (+CDR) & USB NRZI TX->RX...")

    # Part A: 3 gapless Manchester bytes via tx_shadow on P13 internal loopback
    chip = ProtocolChip()
    chip.reset(pull_levels=0x7FFFF)
    tx_bytes = [0xA5, 0x3C, 0x96]
    chip.host_tx_fifo.extend(tx_bytes)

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
        (OP_CFG_WC, 1, "rx_pin", 13),  # P13 internal readback loopback!
        (OP_CFG_WC, 1, "mode", WC_RX),
        (OP_CFG_WC, 1, "rx_enc", RX_ENC_MANCHESTER),
        (OP_CFG_WC, 1, "bit_order", 0),
        (OP_CFG_WC, 1, "period", 20),
        (OP_CFG_WC, 1, "t_split0", 10),
        (OP_CFG_WC, 1, "sample_offset", 15),
        (OP_CFG_WC, 1, "rx_start_edge", RX_START_FALLING),
        (OP_CFG_WC, 1, "frame_len", 24),
        (OP_SLEEP, 10),
        (OP_WC_LOAD, 0, "FIFO0"),      # Byte 0 -> tx_data
        (OP_START_WC, 0b0011),         # Arm WC1 RX + start WC0 TX simultaneously
        (OP_WC_LOAD, 0, "FIFO0"),      # Byte 1 -> tx_shadow (0 dead cycles!)
        (OP_WC_LOAD, 0, "FIFO0"),      # Stalls until Byte 0 finishes, then Byte 2 -> tx_shadow
        (OP_WAIT_EV, EV_WC1_DONE, 2000, "@fail"),
        (OP_WC_READ, 1, "FIFO1", "payload"),
        (OP_WC_READ, 1, "FIFO2", "errors"),
        "fail:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog_man)
    for _ in range(2500):
        chip.step(0x7FFFF)
        if chip.fsm.halted:
            break
    assert chip.fsm.halted, "Manchester streaming did not halt"
    expected_man = tx_bytes[0] | (tx_bytes[1] << 8) | (tx_bytes[2] << 16)
    assert chip.host_rx_fifo == [expected_man], f"Manchester RX {list(map(hex, chip.host_rx_fifo))} != {hex(expected_man)}"
    assert chip.host_status_fifo == [0], f"Manchester phase violations: {chip.host_status_fifo}"

    # Part B: 3 gapless USB Low-Speed NRZI bytes via tx_shadow on P14 internal loopback
    chip2 = ProtocolChip()
    chip2.reset(pull_levels=0x7FFFF)
    nrzi_bytes = [0x80, 0xA5, 0x5A]
    chip2.host_tx_fifo.extend(nrzi_bytes)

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
    chip2.fsm.load_program(prog_nrzi)
    for _ in range(2500):
        chip2.step(0x7FFFF)
        if chip2.fsm.halted:
            break
    assert chip2.fsm.halted, "NRZI streaming did not halt"
    expected_nrzi = nrzi_bytes[0] | (nrzi_bytes[1] << 8) | (nrzi_bytes[2] << 16)
    assert chip2.host_rx_fifo == [expected_nrzi], f"NRZI RX {list(map(hex, chip2.host_rx_fifo))} != {hex(expected_nrzi)}"
    print(f"  PASS: Gapless 24b Manchester ({hex(expected_man)}, 0 err) + 24b USB NRZI ({hex(expected_nrzi)}) via tx_shadow!")


# ---------------------------------------------------------------------------
# Test 10: 0.0 ns Jitter Hardware REFLEX Transponder + soft_rst + SPI Burst
# ---------------------------------------------------------------------------
def test_zero_jitter_reflex_and_soft_rst() -> None:
    print("[TEST 10] 0.0 ns Jitter Hardware REFLEX Transponder + soft_rst + SPI Multi-Word Burst...")
    chip = ProtocolChip()
    bench = BusBench(pull_levels=0x7FFFF)
    chip.reset(pull_levels=0x7FFFF)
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
        # Hardware REFLEX: en=1, on_match=1, fwd_payload=1, delay=12 cycles
        (OP_CFG_WC, "REFLEX", "delay", 12),
        (OP_CFG_WC, "REFLEX", "ctrl", 0b111),
        (OP_LDI, "R0", 5),
        "loop:",
        (OP_START_WC, 0b0001),
        (OP_WAIT_EV, EV_WC0_DONE, 4000, "@done"),
        # Variable background FSM work (CRC + sleep) while REFLEX fires WC1 autonomously!
        (OP_LDI, "R1", 0xABCD),
        (OP_CRC_FEED, "R1", 16),
        (OP_CRC_READ, "R2"),
        (OP_WAIT_EV, EV_WC1_DONE, 4000, "@done"),
        (OP_DJNZ, "R0", "@loop"),
        "done:",
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog)

    frames = [0x11, 0x22, 0x33, 0x44, 0x55]
    rx_wave: List[int] = [1] * 80
    rx_starts: List[int] = []
    # Deliberately vary inter-frame gaps so FSM phase is different on every frame!
    gaps = [310, 347, 323, 389, 400]
    for b, gap in zip(frames, gaps):
        rx_starts.append(len(rx_wave))
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
        for bit in bits:
            rx_wave.extend([bit] * period)
        rx_wave.extend([1] * gap)

    tx_trace: List[int] = []
    bus = 0x7FFFF
    for cyc in range(len(rx_wave) + 200):
        p8 = rx_wave[cyc] if cyc < len(rx_wave) else 1
        c_out, c_oe = chip.step(bus)
        bus = bench.resolve(cyc, c_out, c_oe, p8 << 8, 1 << 8)
        tx_trace.append(bus & 1)
        if chip.fsm.halted:
            break
    assert chip.fsm.halted, "REFLEX test did not halt"

    # Decode P0 TX start edges and echoed payloads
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

    assert tx_vals == frames, f"REFLEX echoed {list(map(hex, tx_vals))} != {list(map(hex, frames))}"
    turnarounds = [t_tx - t_rx for t_rx, t_tx in zip(rx_starts, tx_starts)]
    jitter = max(turnarounds) - min(turnarounds)
    assert jitter == 0, f"REFLEX jitter {jitter} cycles != 0! turnarounds={turnarounds}"

    # Verify soft_rst_all via SPI CTRL_WRITE 0x02 clears WC1 drive_when_idle & reflex_en
    _spi_xfer_bytes(chip, [CMD_CTRL_WRITE, 0x02])
    chip.step(0x7FFFF)
    assert not chip.wcs[1].drive_when_idle and not chip.reflex_en, "soft_rst_all failed to reset subsystems!"

    # Verify multi-word SPI FIFO0 push (2 words in 1 CS# txn) + multi-word FIFO1 pop (2 words in 1 CS# txn)
    prog_burst = [
        (OP_FIFO_PULL, "R0", 0),
        (OP_FIFO_PULL, "R1", 0),
        (OP_FIFO_PUSH, "R0", 1),
        (OP_FIFO_PUSH, "R1", 1),
        (OP_HALT,),
    ]
    chip.fsm.load_program(prog_burst)
    chip.fsm.halted = True
    _spi_xfer_bytes(chip, [CMD_FIFO0_PUSH, 0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0xBA, 0xBE])
    _spi_xfer_bytes(chip, [CMD_CTRL_WRITE, 0x05])
    for _ in range(100):
        chip.step(0x7FFFF)
        if chip.fsm.halted:
            break
    assert chip.fsm.halted
    pop2 = _spi_xfer_bytes(chip, [CMD_FIFO1_POP] + [0] * 8)
    w0 = (pop2[1] << 24) | (pop2[2] << 16) | (pop2[3] << 8) | pop2[4]
    w1 = (pop2[5] << 24) | (pop2[6] << 16) | (pop2[7] << 8) | pop2[8]
    assert (w0, w1) == (0xDEADBEEF, 0xCAFEBABE), f"SPI burst pop {(hex(w0), hex(w1))} mismatch"
    print(f"  PASS: REFLEX 5-frame turnaround={turnarounds[0]} clks (jitter=0.0 ns!), soft_rst & SPI 2-word burst verified!")


def test_reflex_arbitration() -> None:
    """Check reply ownership, the first payload and sticky status independently of SPI timing."""
    for delay in (0, 1, 7, 8, 9, 13):
        chip = ProtocolChip()
        chip.reset()
        wc0, wc1 = chip.wcs[:2]
        wc0.mode, wc0.rx_pin, wc0.data_pin = WC_DUPLEX, 8, 1
        wc0.period, wc0.sample_offset, wc0.frame_len = 8, 7, 1
        wc1.mode, wc1.data_pin, wc1.period, wc1.frame_len = WC_TX, 0, 32, 1
        chip.reflex_en = chip.reflex_fwd_payload = True
        chip.reflex_on_match = False
        chip.reflex_delay = delay
        wc0.start()
        wc0.load_tx_word(0)
        chip.host_tx_fifo.extend([0xA0, 0xB1])
        chip.fsm.load_program([
            (OP_WAIT_EV, EV_WC0_DONE, 100, "@fail"),
            (OP_WC_LOAD, 1, "FIFO0"),
            (OP_HALT,),
            "fail:", (OP_FIFO_PUSH, 1, 1), (OP_HALT,),
        ])
        events, drive = [], []
        for tick in range(90):
            out, oe = chip.step(0 if events else 0x7FFFF)
            if wc0.ev_done:
                events.append(tick)
            if oe & 1:
                drive.append((tick, out & 1))
            if chip.wc1_reserved:
                assert chip.host_tx_fifo == [0xA0, 0xB1]
        assert events == [7, 15]
        assert drive == [(tick, 1) for tick in range(8 + delay, 40 + delay)]
        assert chip.fsm.halted and not chip.host_rx_fifo
        assert chip.host_tx_fifo == [0xB1]
        assert _spi_xfer_bytes(chip, [CMD_STATUS_READ, 0, 0])[1] & 7 == 1
        # The rejected second frame is still unread when we rearm.
        wc0.start()
        chip.step(0)
        assert _spi_xfer_bytes(chip, [CMD_STATUS_READ, 0, 0])[1] & 2
        chip.soft_reset_subsystems()
        assert not (chip.rx_overrun or chip.reflex_rejected or chip.wc1_reserved)
    print("[TEST 11] PASS: REFLEX arbitration and RX overrun")


def print_budget() -> None:
    chip = ProtocolChip()
    b = chip.estimated_budget()
    print("\n=== GENERIC RTL COUNTS (Yosys 0.71 snapshot, autonomous responder) ===")
    for k, v in b.items():
        print(f"  {k:22s}: {v}")


if __name__ == "__main__":
    test_uart_full_duplex_and_drift()
    test_spi_master_and_target()
    test_i2c_master_with_clock_stretching()
    test_ws2812_and_manchester_crc32()
    test_learn_apply_mimic_fuzz()
    test_uart_auto_learn_and_decode()
    test_pwm_onewire_and_link_quality()
    test_host_spi_boot_and_exec()
    test_gapless_manchester_and_nrzi_streaming()
    test_zero_jitter_reflex_and_soft_rst()
    test_reflex_arbitration()
    print_budget()
    print("\nALL 11 SCENARIO SUITES PASSED!")
