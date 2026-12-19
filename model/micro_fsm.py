"""Cycle-accurate 32-bit binary Micro-FSM Transaction Orchestrator (512x32 SRAM).

Executes compiled 32-bit machine words from SRAM[0..511], matching the Verilog
RTL pipeline:
- 1-cycle synchronous SRAM prefetch (`fetch_stall`)
- Nibble-serial CRC stall (`chip.crc.busy`)
- FIFO empty/full backpressure stalls
- Event wait with 20-bit hardware timeout
- Direct CSR writes to WC0..WC3, LEARN, and CRC
"""

from dataclasses import dataclass, field
from typing import Any, List

from .isa import (
    BIN_ALU,
    BIN_APPLY_LEARN,
    BIN_OBSERVE,
    BIN_CALL,
    BIN_CFG_REG,
    BIN_CRC_FEED,
    BIN_CRC_READ,
    BIN_DJNZ,
    BIN_FIFO_PULL,
    BIN_FIFO_PUSH,
    BIN_HALT,
    BIN_JMP,
    BIN_LDI,
    BIN_NOP,
    BIN_PIN_GET,
    BIN_PIN_SET,
    BIN_RET,
    BIN_SET_TO,
    BIN_SLEEP,
    BIN_START_LEARN,
    BIN_START_WC,
    BIN_STOP_WC,
    BIN_WAIT_EV,
    BIN_WC_LOAD,
    BIN_WC_READ,
    CRC_CSR_NAMES,
    LEARN_CSR_NAMES,
    REFLEX_CSR_NAMES,
    UNIT_CRC,
    UNIT_LEARN,
    UNIT_REFLEX,
    UNIT_AFFINE,
    WC_CSR_NAMES,
    OP_ALU,
    OP_APPLY_LEARN,
    OP_CALL,
    OP_CFG_REG,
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
    OP_NOP,
    OP_PIN_GET,
    OP_PIN_SET,
    OP_RET,
    OP_SET_TO,
    OP_SLEEP,
    OP_START_LEARN,
    OP_START_WC,
    OP_STOP_WC,
    OP_WAIT_EV,
    OP_WC_LOAD,
    OP_WC_READ,
    assemble_to_words,
)

FIFO_TX_DEPTH = 8
FIFO_RX_DEPTH = 8
FIFO_STAT_DEPTH = 8
FIFO_AUX_DEPTH = 4


@dataclass
class MicroFSM:
    sram: List[int] = field(default_factory=lambda: [0] * 512)
    prog_len: int = 0
    pc: int = 0
    link: int = 0
    regs: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    flag_z: bool = False
    flag_lt: bool = False
    halted: bool = True

    # Execution state (models 1-cycle synchronous SRAM fetch)
    fetch_stall: bool = True
    sleep_cnt: int = 0
    waiting_ev: bool = False
    wait_mask: int = 0
    wait_timeout: int = 0
    wait_timeout_pc: int = 0
    timeout_reg: int = 0

    # Manual pin override registers (for I2C START/STOP, SPI CS#, 1-Wire reset)
    pin_out_ovr: int = 0
    pin_oe_ovr: int = 0

    def load_program(self, program: List[Any]) -> None:
        words = assemble_to_words(program)
        self.load_words(words)

    def load_words(self, words: List[int]) -> None:
        if len(words) > 512:
            raise ValueError(f"Program exceeds 512 words: {len(words)}")
        self.sram = [w & 0xFFFFFFFF for w in words] + [0] * (512 - len(words))
        self.prog_len = len(words)
        self.reset()

    def reset(self) -> None:
        self.pc = 0
        self.link = 0
        self.regs = [0, 0, 0, 0]
        self.flag_z = False
        self.flag_lt = False
        self.halted = self.prog_len == 0
        self.fetch_stall = True
        self.sleep_cnt = 0
        self.waiting_ev = False
        self.wait_mask = 0
        self.wait_timeout = 0
        self.wait_timeout_pc = 0
        self.timeout_reg = 0
        self.pin_out_ovr = 0
        self.pin_oe_ovr = 0

    def _write_csr(self, chip: Any, unit: int, msel: int, csr_id: int, imm16: int) -> None:
        val32 = self.regs[imm16 & 3] if msel == 2 else (imm16 & 0xFFFF)

        if unit < 4:
            wc = chip.wcs[unit]
            attr = WC_CSR_NAMES[csr_id]
            if attr in ("static_val", "static_mask"):
                cur = getattr(wc, attr)
                if msel == 1:
                    new_v = ((imm16 & 0xFFFF) << 16) | (cur & 0xFFFF)
                elif msel == 0:
                    new_v = imm16 & 0xFFFF
                else:
                    new_v = val32
                setattr(wc, attr, new_v & wc.data_mask)
            elif attr in ("open_drain", "clk_open_drain", "clk_idle", "cpha", "bit_order",
                          "idle_out", "drive_when_idle", "fuzz_en", "fuzz_invert",
                          "rx_maj_en", "rx_pwm_mode", "rx_pwm_inv"):
                if attr in ("open_drain", "clk_open_drain", "drive_when_idle",
                            "fuzz_en", "fuzz_invert", "rx_maj_en", "rx_pwm_mode", "rx_pwm_inv"):
                    setattr(wc, attr, bool(val32 & 1))
                else:
                    setattr(wc, attr, val32 & 1)
            elif attr == "fuzz_delta":
                b = val32 & 0xFF
                setattr(wc, attr, b - 256 if (b & 0x80) else b)
            elif attr in ("data_pin", "rx_pin", "clk_pin", "fuzz_bit"):
                setattr(wc, attr, val32 & 0x1F)
            elif attr in ("period", "t_split0", "t_split1", "sample_offset", "lut4"):
                setattr(wc, attr, val32 & 0xFFFF)
            elif attr in ("frame_len", "err_tol"):
                v = val32 & 0x3F
                if attr == "frame_len":
                    v = max(1, min(wc.max_bits, v))
                setattr(wc, attr, v)
            elif attr == "mode":
                setattr(wc, attr, val32 & 0x7)
            elif attr in ("clk_src", "rx_start_edge", "rx_enc"):
                setattr(wc, attr, val32 & 0x3)
            elif attr == "stuff":
                wc.stuff_len = val32 & 0x7
                wc.stuff_ones = (val32 >> 3) & 1
        elif unit == UNIT_LEARN:
            attr = LEARN_CSR_NAMES[csr_id]
            setattr(chip.learn, attr, val32)
        elif unit == UNIT_AFFINE:
            chip.affine.write(csr_id, val32, chip.reflex_pending or chip.reflex_tx)
        elif unit == UNIT_REFLEX:
            attr = REFLEX_CSR_NAMES[csr_id]
            if attr == "ctrl":
                chip.reflex_en = bool(val32 & 1)
                chip.reflex_on_match = bool((val32 >> 1) & 1)
                chip.reflex_fwd_payload = bool((val32 >> 2) & 1)
                chip.reflex_rejected |= chip.reflex_pending
                chip.reflex_pending = False
                chip.reflex_timer = 0
            elif attr == "delay":
                chip.reflex_delay = val32 & 0xFFFF
        elif unit == UNIT_CRC:
            attr = CRC_CSR_NAMES[csr_id]
            crc = chip.crc
            if attr == "width_flags":
                crc.width = max(1, min(32, val32 & 0x3F))
                crc.ref_in = bool((val32 >> 6) & 1)
                crc.ref_out = bool((val32 >> 7) & 1)
                crc.poly &= crc._mask()
                crc.init &= crc._mask()
                crc.xor_out &= crc._mask()
                crc.reset()
            else:
                cur = getattr(crc, attr)
                if msel == 1:
                    new_v = ((imm16 & 0xFFFF) << 16) | (cur & 0xFFFF)
                elif msel == 0:
                    new_v = imm16 & 0xFFFF
                else:
                    new_v = val32
                setattr(crc, attr, new_v & 0xFFFFFFFF)
                if attr == "init":
                    crc.reset()

    def step(self, chip: Any, ev_bits: int, pins_in_sync: int) -> None:
        if self.halted:
            return

        # 1. Nibble-serial CRC busy stall
        if chip.crc.busy:
            return

        # 2. Sleep state
        if self.sleep_cnt > 0:
            self.sleep_cnt -= 1
            return

        # 3. Event wait state (with 20-bit hardware timeout!)
        if self.waiting_ev:
            if ev_bits & self.wait_mask:
                self.waiting_ev = False
                self.fetch_stall = True
                return
            if self.wait_timeout > 0:
                self.wait_timeout -= 1
                if self.wait_timeout == 0:
                    self.waiting_ev = False
                    self.pc = self.wait_timeout_pc
                    self.fetch_stall = True
            return

        # 4. Synchronous 1-cycle SRAM read latency
        if self.fetch_stall:
            self.fetch_stall = False
            return

        if self.pc >= 512:
            self.halted = True
            return

        w = self.sram[self.pc]
        op = (w >> 27) & 0x1F
        next_pc = (self.pc + 1) & 0x1FF
        branched = False

        if chip.wc1_reserved:
            if op == BIN_CFG_REG and ((w >> 24) & 7) == 1:
                return
            if op in (BIN_START_WC, BIN_STOP_WC) and (w & 2):
                return
            if op in (BIN_WC_LOAD, BIN_APPLY_LEARN) and ((w >> 25) & 3) == 1:
                return

        if op == BIN_NOP:
            pass
        elif op == BIN_HALT:
            self.halted = True
        elif op == BIN_LDI:
            rd = (w >> 25) & 3
            hi = (w >> 24) & 1
            keep_lo = (w >> 23) & 1
            imm16 = w & 0xFFFF
            if not hi:
                self.regs[rd] = imm16
            elif keep_lo:
                self.regs[rd] = (self.regs[rd] & 0xFFFF) | (imm16 << 16)
            else:
                self.regs[rd] = (imm16 << 16) & 0xFFFFFFFF
        elif op == BIN_ALU:
            rd = (w >> 25) & 3
            sub = (w >> 21) & 0xF
            use_imm = (w >> 20) & 1
            rs = (w >> 18) & 3
            imm16 = w & 0xFFFF
            a = self.regs[rd]
            b = imm16 if use_imm else self.regs[rs]
            if sub == 0:
                res = (a + b) & 0xFFFFFFFF
            elif sub == 1:
                res = (a - b) & 0xFFFFFFFF
            elif sub == 2:
                res = a & b
            elif sub == 3:
                res = a | b
            elif sub == 4:
                res = a ^ b
            elif sub == 5:
                res = (a << (b & 31)) & 0xFFFFFFFF
            elif sub == 6:
                res = (a >> (b & 31)) & 0xFFFFFFFF
            elif sub == 7:
                res = a
                self.flag_z = (a == b)
                self.flag_lt = (a < b)
            else:
                raise ValueError(f"Unknown ALU subop: {sub}")
            if sub != 7:
                self.regs[rd] = res
                self.flag_z = (res == 0)
                self.flag_lt = False
        elif op == BIN_PIN_SET:
            grp = (w >> 26) & 1
            mask8 = (w >> 16) & 0xFF
            val8 = (w >> 8) & 0xFF
            oe8 = w & 0xFF
            if grp == 0:
                mask = mask8
                val = val8
                oe = oe8
            else:
                mask = (mask8 & 0x3F) << 13
                val = (val8 & 0x3F) << 13
                oe = (oe8 & 0x3F) << 13
            self.pin_out_ovr = (self.pin_out_ovr & ~mask) | (val & mask)
            self.pin_oe_ovr = (self.pin_oe_ovr & ~mask) | (oe & mask)
        elif op == BIN_PIN_GET:
            rd = (w >> 25) & 3
            pin_idx = w & 0x1F
            v = (pins_in_sync >> pin_idx) & 1 if pin_idx < 19 else 1
            self.regs[rd] = v
            self.flag_z = (v == 0)
        elif op == BIN_CFG_REG:
            unit = (w >> 24) & 7
            msel = (w >> 22) & 3
            csr_id = (w >> 16) & 0x3F
            imm16 = w & 0xFFFF
            self._write_csr(chip, unit, msel, csr_id, imm16)
        elif op == BIN_START_WC:
            wc_mask = w & 0xF
            for i in range(4):
                if (wc_mask >> i) & 1:
                    wc = chip.wcs[i]
                    pin_v = (pins_in_sync >> wc.rx_pin) & 1 if wc.rx_pin < 19 else 1
                    clk_v = (pins_in_sync >> wc.clk_pin) & 1 if wc.clk_pin < 19 else 0
                    wc.start(tx_word=wc.tx_data, pin_in=pin_v, clk_in=clk_v)
        elif op == BIN_STOP_WC:
            wc_mask = w & 0xF
            for i in range(4):
                if (wc_mask >> i) & 1:
                    chip.wcs[i].stop()
        elif op == BIN_WC_LOAD:
            wc_id = (w >> 25) & 3
            from_fifo = (w >> 24) & 1
            rs = (w >> 22) & 3
            wc = chip.wcs[wc_id]
            if wc.has_shadow and wc.active and wc.tx_shadow_valid:
                return  # Hardware backpressure stall until shadow buffer is consumed
            if from_fifo:
                if not chip.host_tx_fifo:
                    return  # Stall until FIFO0 has data
                val = chip.host_tx_fifo.pop(0)
            else:
                val = self.regs[rs]
            wc.load_tx_word(val)
        elif op == BIN_WC_READ:
            wc_id = (w >> 25) & 3
            dst_kind = (w >> 23) & 3
            rd = (w >> 21) & 3
            fld = (w >> 19) & 3
            wc = chip.wcs[wc_id]
            if fld == 0:
                val = wc.rx_payload
            elif fld == 1:
                val = wc.rx_raw
            elif fld == 2:
                val = 1 if wc.match_ok else 0
            else:
                val = wc.mismatch_cnt
            if dst_kind == 1:
                if len(chip.host_rx_fifo) >= FIFO_RX_DEPTH:
                    return
                chip.host_rx_fifo.append(val & 0xFFFFFFFF)
            elif dst_kind == 2:
                if len(chip.host_status_fifo) >= FIFO_STAT_DEPTH:
                    return
                chip.host_status_fifo.append(val & 0xFFFFFFFF)
            else:
                self.regs[rd] = val & 0xFFFFFFFF
                self.flag_z = (val == 0)
            if fld == 0 or (fld == 1 and not wc.active):
                wc.rx_unread = False
        elif op == BIN_SET_TO:
            self.timeout_reg = w & 0xFFFFF
        elif op == BIN_WAIT_EV:
            use_to = (w >> 26) & 1
            ev_mask = (w >> 14) & 0xFFF
            to_pc = w & 0x1FF
            if not (ev_bits & ev_mask):
                self.waiting_ev = True
                self.wait_mask = ev_mask
                self.wait_timeout = self.timeout_reg if use_to else 0
                self.wait_timeout_pc = to_pc
        elif op == BIN_START_LEARN:
            p1 = (w >> 22) & 0x1F
            p2 = (w >> 17) & 0x1F
            nf = (w >> 13) & 0xF
            chip.learn.pin_primary = p1
            chip.learn.pin_secondary = p2
            chip.learn.target_frames = nf
            chip.learn.start(pins_in_sync)
        elif op == BIN_OBSERVE:
            self.regs[3] = ((int(chip.affine.reason != 0) << 21)
                            | ((chip.affine.status >> 28) << 17)
                            | (chip.learn.idle_lvl << 16) | chip.learn.t_min)
        elif op == BIN_APPLY_LEARN:
            wc_id = (w >> 25) & 3
            tx_pin = (w >> 20) & 0x1F
            mode = (w >> 17) & 7
            chip.rx_overrun |= chip.wcs[wc_id].rx_unread or chip.wcs[wc_id].rx_lost
            chip.learn.apply_to_wire_cell(chip.wcs[wc_id], tx_pin=tx_pin, mode=mode)
            self.regs[3] = chip.learn.resp_delay & 0xFFFFFFFF
        elif op == BIN_FIFO_PULL:
            rd = (w >> 25) & 3
            ch = (w >> 24) & 1
            q = chip.host_tx_fifo if ch == 0 else chip.host_aux_fifo
            if not q:
                return
            self.regs[rd] = q.pop(0) & 0xFFFFFFFF
            self.flag_z = (self.regs[rd] == 0)
        elif op == BIN_FIFO_PUSH:
            use_imm = (w >> 26) & 1
            rs = (w >> 24) & 3
            ch = (w >> 23) & 1
            imm16 = w & 0xFFFF
            val = imm16 if use_imm else self.regs[rs]
            q = chip.host_rx_fifo if ch == 0 else chip.host_status_fifo
            lim = FIFO_RX_DEPTH if ch == 0 else FIFO_STAT_DEPTH
            if len(q) >= lim:
                return
            q.append(val & 0xFFFFFFFF)
        elif op == BIN_CRC_FEED:
            rs = (w >> 25) & 3
            nbits = (w >> 18) & 0x3F
            chip.crc.start_feed(self.regs[rs], nbits)
        elif op == BIN_CRC_READ:
            rd = (w >> 25) & 3
            self.regs[rd] = chip.crc.value() & 0xFFFFFFFF
        elif op == BIN_SLEEP:
            use_reg = (w >> 26) & 1
            rs = (w >> 24) & 3
            cyc = self.regs[rs] & 0xFFFFF if use_reg else (w & 0xFFFFF)
            self.sleep_cnt = max(0, cyc - 1)
        elif op == BIN_JMP:
            cond = (w >> 24) & 7
            target = w & 0x1FF
            take = (
                cond == 0
                or (cond == 1 and self.flag_z)
                or (cond == 2 and not self.flag_z)
                or (cond == 3 and self.flag_lt)
                or (cond == 4 and not self.flag_lt)
            )
            if take:
                next_pc = target
                branched = True
        elif op == BIN_DJNZ:
            rd = (w >> 25) & 3
            target = w & 0x1FF
            self.regs[rd] = (self.regs[rd] - 1) & 0xFFFFFFFF
            self.flag_z = (self.regs[rd] == 0)
            if not self.flag_z:
                next_pc = target
                branched = True
        elif op == BIN_CALL:
            self.link = next_pc
            next_pc = w & 0x1FF
            branched = True
        elif op == BIN_RET:
            next_pc = self.link
            branched = True
        else:
            raise ValueError(f"Unknown binary opcode: {op:#x} in word {w:#010x}")

        self.pc = next_pc
        if branched:
            self.fetch_stall = True
