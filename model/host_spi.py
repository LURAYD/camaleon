"""Cycle-accurate Host SPI Mode 0 Slave model (2-FF oversampled on 50 MHz clk).

Pin mapping (Tiny Tapeout):
  ui_in[0] = SPI_SCK
  ui_in[1] = SPI_MOSI
  ui_in[2] = SPI_CS_N (active low)
  uo_out[0] = SPI_MISO
  uo_out[1] = HOST_IRQ

SPI Commands:
  0x01 CTRL_WRITE : [cmd, ctrl_byte] -> bit0=fsm_run, bit1=soft_rst_all, bit2=irq_en
  0x41 AFFINE_READ: [cmd, 0, 0, 0, 0] -> mode/rank, flags/reason, pairs, replies
  0x02 STATUS_READ: [cmd, 0x00, 0x00] -> returns {halted, learn_done, rx_ne, stat_ne, tx_full, wc1_reserved, rx_overrun, reflex_rejected}, pc[7:0]
  0x10 SRAM_WRITE : [cmd, addr_hi_1b, addr_lo_8b, w3, w2, w1, w0] (512x32)
  0x11 SRAM_READ  : [cmd, addr_hi_1b, addr_lo_8b, 0x00, r3, r2, r1, r0] (dummy byte then 4B)
  0x20 FIFO0_PUSH : [cmd, w3, w2, w1, w0]
  0x21 FIFO3_PUSH : [cmd, w3, w2, w1, w0]
  0x30 FIFO1_POP  : [cmd, r3, r2, r1, r0]
  0x31 FIFO2_POP  : [cmd, r3, r2, r1, r0]
  0x40 LEARN_READ : [cmd, 16 bytes -> t_min(4B), learned_len_idle(4B), static_mask(4B), static_val(4B)]
"""

from dataclasses import dataclass
from typing import Any

CMD_CTRL_WRITE = 0x01
CMD_STATUS_READ = 0x02
CMD_SRAM_WRITE = 0x10
CMD_SRAM_READ = 0x11
CMD_FIFO0_PUSH = 0x20
CMD_FIFO3_PUSH = 0x21
CMD_FIFO1_POP = 0x30
CMD_FIFO2_POP = 0x31
CMD_LEARN_READ = 0x40
CMD_AFFINE_READ = 0x41


@dataclass
class HostSpiSlave:
    # 2-FF synchronizers
    sck_s1: int = 0
    sck_s2: int = 0
    sck_prev: int = 0
    mosi_s1: int = 0
    mosi_s2: int = 0
    csn_s1: int = 1
    csn_s2: int = 1
    csn_prev: int = 1

    # Shift state
    bit_cnt: int = 0
    rx_shift: int = 0
    tx_shift: int = 0
    miso: int = 0
    byte_idx: int = 0
    cur_cmd: int = 0
    addr_reg: int = 0
    word_acc: int = 0

    # Control
    irq_en: bool = True

    def reset(self) -> None:
        self.sck_s1 = 0
        self.sck_s2 = 0
        self.sck_prev = 0
        self.mosi_s1 = 0
        self.mosi_s2 = 0
        self.csn_s1 = 1
        self.csn_s2 = 1
        self.csn_prev = 1
        self.bit_cnt = 0
        self.rx_shift = 0
        self.tx_shift = 0
        self.miso = 0
        self.byte_idx = 0
        self.cur_cmd = 0
        self.addr_reg = 0
        self.word_acc = 0
        self.irq_en = True

    def _next_tx_byte(self, chip: Any, cmd: int, bidx: int) -> int:
        if cmd == CMD_STATUS_READ:
            if bidx == 1:
                return (
                    ((1 if chip.fsm.halted else 0) << 7)
                    | ((1 if chip.learn.state == 3 else 0) << 6)
                    | ((1 if len(chip.host_rx_fifo) > 0 else 0) << 5)
                    | ((1 if len(chip.host_status_fifo) > 0 else 0) << 4)
                    | ((1 if len(chip.host_tx_fifo) >= 8 else 0) << 3)
                    | (int(chip.wc1_reserved) << 2)
                    | (int(chip.rx_overrun) << 1)
                    | int(chip.reflex_rejected)
                )
            elif bidx == 2:
                return chip.fsm.pc & 0xFF
        elif cmd == CMD_SRAM_READ:
            if bidx == 3:
                self.word_acc = chip.fsm.sram[self.addr_reg & 0x1FF]
                return (self.word_acc >> 24) & 0xFF
            elif bidx == 4:
                return (self.word_acc >> 16) & 0xFF
            elif bidx == 5:
                return (self.word_acc >> 8) & 0xFF
            elif bidx == 6:
                return self.word_acc & 0xFF
        elif cmd == CMD_FIFO1_POP:
            sub = (bidx - 1) & 3
            if sub == 0:
                self.word_acc = chip.host_rx_fifo[0] if chip.host_rx_fifo else 0
                return (self.word_acc >> 24) & 0xFF
            elif sub == 1:
                if chip.host_rx_fifo:
                    chip.host_rx_fifo.pop(0)
                return (self.word_acc >> 16) & 0xFF
            elif sub == 2:
                return (self.word_acc >> 8) & 0xFF
            else:
                return self.word_acc & 0xFF
        elif cmd == CMD_FIFO2_POP:
            sub = (bidx - 1) & 3
            if sub == 0:
                self.word_acc = chip.host_status_fifo[0] if chip.host_status_fifo else 0
                return (self.word_acc >> 24) & 0xFF
            elif sub == 1:
                if chip.host_status_fifo:
                    chip.host_status_fifo.pop(0)
                return (self.word_acc >> 16) & 0xFF
            elif sub == 2:
                return (self.word_acc >> 8) & 0xFF
            else:
                return self.word_acc & 0xFF
        elif cmd == CMD_AFFINE_READ:
            if bidx == 1:
                self.word_acc = chip.affine.status
            if 1 <= bidx <= 4:
                return (self.word_acc >> (8 * (4 - bidx))) & 255
        elif cmd == CMD_LEARN_READ:
            vals = [
                chip.learn.t_min & 0xFFFFFFFF,
                ((chip.learn.idle_lvl & 1) << 8) | (chip.learn.learned_len & 0x3F),
                chip.learn.static_mask & 0xFFFFFFFF,
                chip.learn.static_val & 0xFFFFFFFF,
            ]
            idx = bidx - 1
            if 0 <= idx < 16:
                w = vals[idx // 4]
                shift = 24 - 8 * (idx % 4)
                return (w >> shift) & 0xFF
        return 0

    def step(self, chip: Any, sck_pin: int, mosi_pin: int, csn_pin: int) -> None:
        csn = self.csn_s2
        sck = self.sck_s2
        mosi = self.mosi_s2

        cs_falling = (self.csn_prev == 1 and csn == 0)
        sck_rising = (self.sck_prev == 0 and sck == 1)
        sck_falling = (self.sck_prev == 1 and sck == 0)

        if csn == 1:
            self.bit_cnt = 0
            self.byte_idx = 0
            self.miso = 0
        else:
            if cs_falling:
                self.bit_cnt = 0
                self.byte_idx = 0
                self.tx_shift = 0
                self.miso = 0
            elif sck_rising:
                new_byte = ((self.rx_shift << 1) | mosi) & 0xFF
                self.rx_shift = new_byte
                if self.bit_cnt == 7:
                    self.bit_cnt = 0
                    if self.byte_idx == 0:
                        self.cur_cmd = new_byte
                    else:
                        self._on_rx_byte(chip, self.cur_cmd, self.byte_idx, new_byte)
                    self.byte_idx += 1
                    self.tx_shift = self._next_tx_byte(chip, self.cur_cmd, self.byte_idx)
                else:
                    self.bit_cnt += 1
            elif sck_falling:
                self.miso = (self.tx_shift >> 7) & 1
                self.tx_shift = (self.tx_shift << 1) & 0xFF

        self.sck_prev = sck
        self.csn_prev = csn
        self.sck_s2 = self.sck_s1
        self.sck_s1 = sck_pin & 1
        self.mosi_s2 = self.mosi_s1
        self.mosi_s1 = mosi_pin & 1
        self.csn_s2 = self.csn_s1
        self.csn_s1 = csn_pin & 1

    def _on_rx_byte(self, chip: Any, cmd: int, bidx: int, val: int) -> None:
        if cmd == CMD_CTRL_WRITE and bidx == 1:
            if val & 0x02:
                chip.soft_reset_subsystems()
            if val & 0x01:
                chip.fsm.reset()
                chip.fsm.halted = False
            else:
                chip.fsm.halted = True
            self.irq_en = bool((val >> 2) & 1)
        elif cmd == CMD_SRAM_WRITE:
            if bidx == 1:
                self.addr_reg = (val & 1) << 8
            elif bidx == 2:
                self.addr_reg |= val & 0xFF
            elif bidx >= 3:
                self.word_acc = ((self.word_acc << 8) | val) & 0xFFFFFFFF
                if ((bidx - 3) & 3) == 3:
                    chip.fsm.sram[self.addr_reg & 0x1FF] = self.word_acc
                    chip.fsm.prog_len = max(chip.fsm.prog_len, (self.addr_reg & 0x1FF) + 1)
                    self.addr_reg = (self.addr_reg + 1) & 0x1FF
        elif cmd == CMD_SRAM_READ:
            if bidx == 1:
                self.addr_reg = (val & 1) << 8
            elif bidx == 2:
                self.addr_reg |= val & 0xFF
        elif cmd == CMD_FIFO0_PUSH:
            self.word_acc = ((self.word_acc << 8) | val) & 0xFFFFFFFF
            if bidx >= 1 and ((bidx - 1) & 3) == 3 and len(chip.host_tx_fifo) < 8:
                chip.host_tx_fifo.append(self.word_acc)
        elif cmd == CMD_FIFO3_PUSH:
            self.word_acc = ((self.word_acc << 8) | val) & 0xFFFFFFFF
            if bidx >= 1 and ((bidx - 1) & 3) == 3 and len(chip.host_aux_fifo) < 4:
                chip.host_aux_fifo.append(self.word_acc)
