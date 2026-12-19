"""Frozen 32-bit binary ISA, CSR map, and two-pass assembler/disassembler for Camaleon.

Instruction word layout (32 bits):
  [31:27] opcode (5 bits)
  [26:0]  instruction-specific fields

Designed for 1x IHP RM_IHPSG13_1P_512x32_c2_bm_bist (512 x 32-bit SRAM).
"""

from dataclasses import dataclass
from typing import Any, Dict, List, Tuple

# ---------------------------------------------------------------------------
# Symbolic Opcodes (high-level assembly mnemonics)
# ---------------------------------------------------------------------------
OP_NOP = "NOP"
OP_HALT = "HALT"
OP_LDI = "LDI"
OP_ALU = "ALU"
OP_PIN_SET = "PIN_SET"
OP_PIN_GET = "PIN_GET"
OP_CFG_WC = "CFG_WC"
OP_CFG_REG = "CFG_REG"
OP_START_WC = "START_WC"
OP_STOP_WC = "STOP_WC"
OP_WC_LOAD = "WC_LOAD"
OP_WC_READ = "WC_READ"
OP_SET_TO = "SET_TO"
OP_WAIT_EV = "WAIT_EV"
OP_APPLY_LEARN = "APPLY_LEARN"
OP_START_LEARN = "START_LEARN"
OP_FIFO_PULL = "FIFO_PULL"
OP_FIFO_PUSH = "FIFO_PUSH"
OP_CRC_CFG = "CRC_CFG"
OP_CRC_FEED = "CRC_FEED"
OP_CRC_READ = "CRC_READ"
OP_SLEEP = "SLEEP"
OP_JMP = "JMP"
OP_DJNZ = "DJNZ"
OP_CALL = "CALL"
OP_RET = "RET"
OP_OBSERVE = "OBSERVE"

# ---------------------------------------------------------------------------
# Binary 5-bit Opcodes (instr[31:27])
# ---------------------------------------------------------------------------
BIN_NOP = 0x00
BIN_HALT = 0x01
BIN_LDI = 0x02
BIN_ALU = 0x03
BIN_PIN_SET = 0x04
BIN_PIN_GET = 0x05
BIN_CFG_REG = 0x06
BIN_START_WC = 0x07
BIN_STOP_WC = 0x08
BIN_WC_LOAD = 0x09
BIN_WC_READ = 0x0A
BIN_SET_TO = 0x0B
BIN_WAIT_EV = 0x0C
BIN_START_LEARN = 0x0D
BIN_APPLY_LEARN = 0x0E
BIN_FIFO_PULL = 0x0F
BIN_FIFO_PUSH = 0x10
BIN_CRC_FEED = 0x11
BIN_CRC_READ = 0x12
BIN_SLEEP = 0x13
BIN_JMP = 0x14
BIN_DJNZ = 0x15
BIN_CALL = 0x16
BIN_RET = 0x17
BIN_OBSERVE = 0x18

ALU_SUBOPS: Dict[str, int] = {
    "ADD": 0,
    "SUB": 1,
    "AND": 2,
    "OR": 3,
    "XOR": 4,
    "SHL": 5,
    "SHR": 6,
    "CMP": 7,
}
ALU_SUBOP_NAMES: Dict[int, str] = {v: k for k, v in ALU_SUBOPS.items()}

JMP_CONDS: Dict[str, int] = {
    "ALWAYS": 0,
    "Z": 1,
    "NZ": 2,
    "LT": 3,
    "GE": 4,
}
JMP_COND_NAMES: Dict[int, str] = {v: k for k, v in JMP_CONDS.items()}

WC_READ_FIELDS: Dict[str, int] = {
    "payload": 0,
    "raw": 1,
    "match": 2,
    "errors": 3,
}
WC_READ_FIELD_NAMES: Dict[int, str] = {v: k for k, v in WC_READ_FIELDS.items()}

# ---------------------------------------------------------------------------
# CSR Map (unit[26:24], csr_id[21:16])
# ---------------------------------------------------------------------------
UNIT_WC0 = 0
UNIT_WC1 = 1
UNIT_WC2 = 2
UNIT_WC3 = 3
UNIT_LEARN = 4
UNIT_CRC = 5
UNIT_REFLEX = 6
UNIT_AFFINE = 7
AFF_OFF, AFF_TRAIN, AFF_CHECK, AFF_RESPOND = range(4)
AFFINE_CSR_IDS = {"mode": 0, "cycles": 1, "ack": 2}

WC_CSR_IDS: Dict[str, int] = {
    "data_pin": 0,
    "rx_pin": 1,
    "clk_pin": 2,
    "open_drain": 3,
    "clk_open_drain": 4,
    "clk_idle": 5,
    "cpha": 6,
    "mode": 7,
    "bit_order": 8,
    "period": 9,
    "t_split0": 10,
    "t_split1": 11,
    "sample_offset": 12,
    "clk_src": 13,
    "rx_start_edge": 14,
    "lut4": 15,
    "frame_len": 16,
    "idle_out": 17,
    "drive_when_idle": 18,
    "static_val": 19,
    "static_mask": 20,
    "err_tol": 21,
    "fuzz_en": 22,
    "fuzz_bit": 23,
    "fuzz_invert": 24,
    "fuzz_delta": 25,
    "rx_maj_en": 26,
    "rx_pwm_mode": 27,
    "rx_pwm_inv": 28,
    "rx_enc": 29,
    "stuff": 30,          # {ones_only[3], run_len[2:0]}; run_len 0 = off
}
WC_CSR_NAMES: Dict[int, str] = {v: k for k, v in WC_CSR_IDS.items()}
WC_32B_CSRS = {"static_val", "static_mask"}

LEARN_CSR_IDS: Dict[str, int] = {
    "pin_primary": 0,
    "pin_secondary": 1,
    "glitch_min": 2,
    "cal_edges_target": 3,
    "eop_mult": 4,
    "target_frames": 5,
    "trailing_idle_bits": 6,
}
LEARN_CSR_NAMES: Dict[int, str] = {v: k for k, v in LEARN_CSR_IDS.items()}

CRC_CSR_IDS: Dict[str, int] = {
    "width_flags": 0,  # {ref_out[7], ref_in[6], width[5:0]}
    "poly": 1,         # 32-bit
    "init": 2,         # 32-bit (also resets crc.reg <= init)
    "xor_out": 3,      # 32-bit
}
CRC_CSR_NAMES: Dict[int, str] = {v: k for k, v in CRC_CSR_IDS.items()}

REFLEX_CSR_IDS: Dict[str, int] = {
    "ctrl": 0,         # {fwd_payload[2], on_match[1], en[0]}
    "delay": 1,        # 16-bit deterministic hardware delay cycles
}
REFLEX_CSR_NAMES: Dict[int, str] = {v: k for k, v in REFLEX_CSR_IDS.items()}


@dataclass
class Instr:
    op: str
    args: Tuple[Any, ...] = ()


def _parse_reg(r: Any) -> int:
    if isinstance(r, str) and r.upper().startswith("R"):
        idx = int(r[1:])
        if 0 <= idx <= 3:
            return idx
    raise ValueError(f"Invalid register: {r!r}")


def _is_reg(x: Any) -> bool:
    return isinstance(x, str) and x.upper().startswith("R") and x[1:].isdigit()


def _enc_ldi(rd: int, hi: int, keep_lo: int, imm16: int) -> int:
    return (
        (BIN_LDI << 27)
        | ((rd & 3) << 25)
        | ((hi & 1) << 24)
        | ((keep_lo & 1) << 23)
        | (imm16 & 0xFFFF)
    )


def _enc_cfg_reg(unit: int, mode_sel: int, csr_id: int, imm16: int) -> int:
    return (
        (BIN_CFG_REG << 27)
        | ((unit & 7) << 24)
        | ((mode_sel & 3) << 22)
        | ((csr_id & 0x3F) << 16)
        | (imm16 & 0xFFFF)
    )


def _enc_cfg_32b_imm(unit: int, csr_id: int, val: int) -> List[int]:
    val &= 0xFFFFFFFF
    lo = val & 0xFFFF
    hi = (val >> 16) & 0xFFFF
    words = [_enc_cfg_reg(unit, 0, csr_id, lo)]
    if hi != 0:
        words.append(_enc_cfg_reg(unit, 1, csr_id, hi))
    return words


def _expand_item(ins: Instr, labels: Dict[str, int], resolve_labels: bool) -> List[int]:
    """Expand a single high-level Instr into 1..N 32-bit machine words."""
    op = ins.op
    args = ins.args

    def res_lbl(a: Any) -> int:
        if isinstance(a, str) and a.startswith("@"):
            if not resolve_labels:
                return 0
            lbl = a[1:]
            if lbl not in labels:
                raise ValueError(f"Unknown label: {lbl}")
            return labels[lbl]
        return int(a)

    if op == OP_NOP:
        return [BIN_NOP << 27]
    if op == OP_HALT:
        return [BIN_HALT << 27]
    if op == OP_LDI:
        rd = _parse_reg(args[0])
        imm = int(args[1]) & 0xFFFFFFFF
        lo = imm & 0xFFFF
        hi = (imm >> 16) & 0xFFFF
        if hi == 0:
            return [_enc_ldi(rd, 0, 0, lo)]
        elif lo == 0:
            return [_enc_ldi(rd, 1, 0, hi)]
        else:
            return [_enc_ldi(rd, 0, 0, lo), _enc_ldi(rd, 1, 1, hi)]
    if op == OP_ALU:
        sub = ALU_SUBOPS[str(args[0]).upper()]
        rd = _parse_reg(args[1])
        rhs = args[2]
        if _is_reg(rhs):
            rs = _parse_reg(rhs)
            return [(BIN_ALU << 27) | (rd << 25) | (sub << 21) | (0 << 20) | (rs << 18)]
        else:
            imm = int(rhs) & 0xFFFF
            return [(BIN_ALU << 27) | (rd << 25) | (sub << 21) | (1 << 20) | imm]
    if op == OP_PIN_SET:
        mask = int(args[0])
        val = int(args[1])
        oe = int(args[2])
        if len(args) > 3:
            grp = int(args[3]) & 1
            return [
                (BIN_PIN_SET << 27)
                | (grp << 26)
                | ((mask & 0xFF) << 16)
                | ((val & 0xFF) << 8)
                | (oe & 0xFF)
            ]
        has_lo = (mask & 0xFF) != 0
        has_hi = ((mask >> 13) & 0x3F) != 0
        out_words: List[int] = []
        if has_lo or not has_hi:
            out_words.append(
                (BIN_PIN_SET << 27)
                | (0 << 26)
                | ((mask & 0xFF) << 16)
                | ((val & 0xFF) << 8)
                | (oe & 0xFF)
            )
        if has_hi:
            out_words.append(
                (BIN_PIN_SET << 27)
                | (1 << 26)
                | (((mask >> 13) & 0x3F) << 16)
                | (((val >> 13) & 0x3F) << 8)
                | (((oe >> 13) & 0x3F) & 0xFF)
            )
        return out_words
    if op == OP_PIN_GET:
        rd = _parse_reg(args[0])
        pin_idx = int(args[1]) & 0x1F
        return [(BIN_PIN_GET << 27) | (rd << 25) | pin_idx]
    if op in (OP_CFG_WC, OP_CFG_REG):
        if op == OP_CFG_WC and str(args[0]).upper() == "LEARN":
            unit = UNIT_LEARN
        elif op == OP_CFG_WC and str(args[0]).upper() == "CRC":
            unit = UNIT_CRC
        elif op == OP_CFG_WC and str(args[0]).upper() == "REFLEX":
            unit = UNIT_REFLEX
        elif op == OP_CFG_WC and str(args[0]).upper() == "AFFINE":
            unit = UNIT_AFFINE
        else:
            unit = int(args[0])
        attr = str(args[1])
        val = args[2]
        if unit < 4:
            csr_id = WC_CSR_IDS[attr]
        elif unit == UNIT_LEARN:
            csr_id = LEARN_CSR_IDS[attr]
        elif unit == UNIT_CRC:
            csr_id = CRC_CSR_IDS[attr]
        elif unit == UNIT_REFLEX:
            csr_id = REFLEX_CSR_IDS[attr]
        elif unit == UNIT_AFFINE:
            csr_id = AFFINE_CSR_IDS[attr]
        else:
            raise ValueError(f"Invalid unit {unit}")

        if _is_reg(val):
            rs = _parse_reg(val)
            return [_enc_cfg_reg(unit, 2, csr_id, rs)]
        if isinstance(val, bool):
            iv = 1 if val else 0
        else:
            iv = int(val)
        if attr == "fuzz_delta":
            iv = iv & 0xFF
        else:
            iv = iv & 0xFFFFFFFF
        if unit < 4 and attr in WC_32B_CSRS:
            return _enc_cfg_32b_imm(unit, csr_id, iv)
        if unit == UNIT_CRC and attr in ("poly", "init", "xor_out"):
            return _enc_cfg_32b_imm(unit, csr_id, iv)
        return [_enc_cfg_reg(unit, 0, csr_id, iv & 0xFFFF)]
    if op == OP_START_WC:
        return [(BIN_START_WC << 27) | (int(args[0]) & 0xF)]
    if op == OP_STOP_WC:
        return [(BIN_STOP_WC << 27) | (int(args[0]) & 0xF)]
    if op == OP_WC_LOAD:
        wc_id = int(args[0]) & 3
        src = args[1]
        if src == "FIFO0":
            return [(BIN_WC_LOAD << 27) | (wc_id << 25) | (1 << 24)]
        rs = _parse_reg(src)
        return [(BIN_WC_LOAD << 27) | (wc_id << 25) | (0 << 24) | (rs << 22)]
    if op == OP_WC_READ:
        wc_id = int(args[0]) & 3
        dst = args[1]
        fld_s = str(args[2]) if len(args) > 2 else "payload"
        fld = WC_READ_FIELDS[fld_s]
        if dst == "FIFO1":
            dst_kind, rd = 1, 0
        elif dst == "FIFO2":
            dst_kind, rd = 2, 0
        else:
            dst_kind, rd = 0, _parse_reg(dst)
        return [
            (BIN_WC_READ << 27)
            | (wc_id << 25)
            | (dst_kind << 23)
            | (rd << 21)
            | (fld << 19)
        ]
    if op == OP_SET_TO:
        return [(BIN_SET_TO << 27) | (int(args[0]) & 0xFFFFF)]
    if op == OP_WAIT_EV:
        ev_mask = int(args[0]) & 0xFFF
        to_val = int(args[1])
        to_pc = res_lbl(args[2]) if len(args) > 2 else 0
        words: List[int] = []
        if to_val > 0:
            words.append((BIN_SET_TO << 27) | (to_val & 0xFFFFF))
            use_to = 1
        else:
            use_to = 0
        words.append(
            (BIN_WAIT_EV << 27)
            | (use_to << 26)
            | (ev_mask << 14)
            | (to_pc & 0x1FF)
        )
        return words
    if op == OP_START_LEARN:
        p1 = int(args[0]) & 0x1F
        p2 = int(args[1]) & 0x1F
        nf = int(args[2]) & 0xF
        return [(BIN_START_LEARN << 27) | (p1 << 22) | (p2 << 17) | (nf << 13)]
    if op == OP_APPLY_LEARN:
        wc_id = int(args[0]) & 3
        tx_pin = int(args[1]) & 0x1F
        mode = int(args[2]) & 0x7
        return [(BIN_APPLY_LEARN << 27) | (wc_id << 25) | (tx_pin << 20) | (mode << 17)]
    if op == OP_FIFO_PULL:
        rd = _parse_reg(args[0])
        ch = 0 if int(args[1]) == 0 else 1
        return [(BIN_FIFO_PULL << 27) | (rd << 25) | (ch << 24)]
    if op == OP_FIFO_PUSH:
        src = args[0]
        ch_in = int(args[1])
        # Map logical FIFO1 -> ch=0, FIFO2 -> ch=1 (also accept 0/1)
        ch = 0 if ch_in in (0, 1) else 1
        if _is_reg(src):
            rs = _parse_reg(src)
            return [(BIN_FIFO_PUSH << 27) | (0 << 26) | (rs << 24) | (ch << 23)]
        imm = int(src) & 0xFFFF
        return [(BIN_FIFO_PUSH << 27) | (1 << 26) | (ch << 23) | imm]
    if op == OP_CRC_CFG:
        width = int(args[0]) & 0x3F
        poly = int(args[1]) & 0xFFFFFFFF
        init = int(args[2]) & 0xFFFFFFFF
        ref_in = 1 if (len(args) > 3 and args[3]) else 0
        ref_out = 1 if (len(args) > 4 and args[4]) else 0
        xor_out = int(args[5]) & 0xFFFFFFFF if len(args) > 5 else 0
        wf = (ref_out << 7) | (ref_in << 6) | width
        words = []
        words.extend(_enc_cfg_32b_imm(UNIT_CRC, CRC_CSR_IDS["poly"], poly))
        words.extend(_enc_cfg_32b_imm(UNIT_CRC, CRC_CSR_IDS["init"], init))
        words.extend(_enc_cfg_32b_imm(UNIT_CRC, CRC_CSR_IDS["xor_out"], xor_out))
        words.append(_enc_cfg_reg(UNIT_CRC, 0, CRC_CSR_IDS["width_flags"], wf))
        return words
    if op == OP_CRC_FEED:
        rs = _parse_reg(args[0])
        nbits = int(args[1]) & 0x3F
        return [(BIN_CRC_FEED << 27) | (rs << 25) | (nbits << 18)]
    if op == OP_CRC_READ:
        rd = _parse_reg(args[0])
        return [(BIN_CRC_READ << 27) | (rd << 25)]
    if op == OP_SLEEP:
        arg = args[0]
        if _is_reg(arg):
            rs = _parse_reg(arg)
            return [(BIN_SLEEP << 27) | (1 << 26) | (rs << 24)]
        return [(BIN_SLEEP << 27) | (0 << 26) | (int(arg) & 0xFFFFF)]
    if op == OP_JMP:
        cond = JMP_CONDS[str(args[0]).upper()]
        target = res_lbl(args[1]) & 0x1FF
        return [(BIN_JMP << 27) | (cond << 24) | target]
    if op == OP_DJNZ:
        rd = _parse_reg(args[0])
        target = res_lbl(args[1]) & 0x1FF
        return [(BIN_DJNZ << 27) | (rd << 25) | target]
    if op == OP_CALL:
        target = res_lbl(args[0]) & 0x1FF
        return [(BIN_CALL << 27) | target]
    if op == OP_OBSERVE:
        return [BIN_OBSERVE << 27]
    if op == OP_RET:
        return [BIN_RET << 27]

    raise ValueError(f"Unknown opcode: {op}")


def assemble_to_words(program: List[Any]) -> List[int]:
    """Two-pass assembler: expands macros, resolves @labels to exact 9-bit SRAM addresses."""
    items: List[Any] = []
    labels: Dict[str, int] = {}
    pc = 0

    # Pass 1: expand macro sizes to compute exact word addresses for labels
    for item in program:
        if isinstance(item, str) and item.endswith(":"):
            lbl = item[:-1].strip()
            if lbl in labels:
                raise ValueError(f"Duplicate label: {lbl}")
            labels[lbl] = pc
        elif isinstance(item, tuple):
            ins = Instr(op=item[0], args=item[1:])
            items.append(ins)
            pc += len(_expand_item(ins, labels, resolve_labels=False))
        elif isinstance(item, Instr):
            items.append(item)
            pc += len(_expand_item(item, labels, resolve_labels=False))
        else:
            raise ValueError(f"Unsupported program item: {item!r}")

    # Pass 2: emit final 32-bit machine words
    words: List[int] = []
    for ins in items:
        words.extend(_expand_item(ins, labels, resolve_labels=True))

    if len(words) > 512:
        raise ValueError(f"Program exceeds 512-word IHP SRAM: {len(words)} words")
    return words


def disassemble_word(w: int) -> str:
    """Human-readable disassembler for debugging 32-bit SRAM words."""
    op = (w >> 27) & 0x1F
    if op == BIN_OBSERVE:
        return "OBSERVE"
    if op == BIN_NOP:
        return "NOP"
    if op == BIN_HALT:
        return "HALT"
    if op == BIN_LDI:
        rd = (w >> 25) & 3
        hi = (w >> 24) & 1
        keep = (w >> 23) & 1
        imm = w & 0xFFFF
        return f"LDI R{rd}, 0x{imm:04x} (hi={hi}, keep_lo={keep})"
    if op == BIN_ALU:
        rd = (w >> 25) & 3
        sub = ALU_SUBOP_NAMES.get((w >> 21) & 0xF, "?")
        use_imm = (w >> 20) & 1
        rs = (w >> 18) & 3
        imm = w & 0xFFFF
        rhs = f"0x{imm:04x}" if use_imm else f"R{rs}"
        return f"ALU {sub}, R{rd}, {rhs}"
    if op == BIN_CFG_REG:
        unit = (w >> 24) & 7
        msel = (w >> 22) & 3
        cid = (w >> 16) & 0x3F
        imm = w & 0xFFFF
        names = {UNIT_LEARN: ("LEARN", LEARN_CSR_NAMES), UNIT_CRC: ("CRC", CRC_CSR_NAMES),
                 UNIT_REFLEX: ("REFLEX", REFLEX_CSR_NAMES),
                 UNIT_AFFINE: ("AFFINE", {v: k for k, v in AFFINE_CSR_IDS.items()})}
        uname, csrs = names.get(unit, (f"WC{unit}", WC_CSR_NAMES))
        src = f"R{imm & 3}" if msel == 2 else f"0x{imm:04x}" + (" (hi)" if msel == 1 else "")
        return f"CFG {uname}.{csrs.get(cid, cid)} = {src}"
    if op == BIN_START_WC:
        return f"START_WC 0x{w & 0xF:x}"
    if op == BIN_WAIT_EV:
        return f"WAIT_EV mask=0x{(w >> 14) & 0xFFF:03x} to_pc={w & 0x1FF}"
    if op == BIN_JMP:
        cond = JMP_COND_NAMES.get((w >> 24) & 7, "?")
        return f"JMP {cond}, {w & 0x1FF}"
    if op == BIN_DJNZ:
        return f"DJNZ R{(w >> 25) & 3}, {w & 0x1FF}"
    name = next((k[4:] for k, v in globals().items() if k.startswith("BIN_") and v == op), f"OP_{op:02x}")
    return f"{name} (0x{w & 0x7FFFFFF:07x})"
