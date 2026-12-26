# Frozen Architecture — Camaleón: Self-Configuring Spatial Wire-Cell Protocol Emulator

**Target:** Jane Street Protocol Emulator ASIC Competition (Tiny Tapeout `ttihp27a`, IHP 130 nm CMOS5L `ihp-sg13cmos5l`, `8×4` tiles, `tt_um_lurayd_camaleon`, single `posedge` clock at 50 MHz).

## 1. Overview (3 Layers)

1. **4 Spatial Wire Cells (`WC0`–`WC3`):**
   - `WC0` and `WC1`: full **32-bit** channels with a `LUT4` line coder, dual split timer (`T_SPLIT0`, `T_SPLIT1`), native open drain, clock stretching (`CLK_SRC = WAIT_RELEASE`), `STATIC_VAL`/`STATIC_MASK` frame template, **on-the-fly payload extraction and mismatch counting** (`mismatch_cnt` as a link-quality score), **3-FF RX majority filter** (`rx_maj_en`), **pulse-width RX decoder** (`rx_pwm_mode` / `rx_pwm_inv` for WS2812 and 1-Wire) and the **`FUZZ` engine**.
   - `WC2` and `WC3`: compact **16-bit** channels (`HAS_FUZZ = 0`) for auxiliary protocols and parallel triggering.
2. **`LEARN` Inference Engine:**
   - Observes an unknown pin (and an optional second response pin), filters EMI glitches with 3-FF hysteresis, builds a 4-bin histogram to infer `T_MIN` (confirmed at least twice within ±12.5 %), separates constant from variable bits with `ACC_AND`/`ACC_OR` over $N$ consecutive frames, measures `RESP_DELAY`, and configures `WC0..WC3` directly in one cycle through `APPLY_LEARN`.
3. **32-bit Micro-FSM (`512×32` SRAM) + Nibble-Serial CRC/LFSR (4 bits/cycle):**
   - Backed by one IHP `RM_IHPSG13_1P_512x32_c2_bm_bist` SRAM macro.
   - Orchestrates complete transactions (I²C START/STOP/ACK, SPI CS#, frame chaining, 20-bit timeouts) with one-cycle synchronous reads from SRAM.

## 2. Pin Map (24 Tiny Tapeout digital pins)

| Tiny Tapeout pins | Function | Notes |
| :--- | :--- | :--- |
| `ui_in[2:0]`, `uo_out[0]` | Host SPI target, mode 0 (`SCK`, `MOSI`, `CS_N`, `MISO`) | 2-FF synchronized to `clk` (50 MHz) |
| `uo_out[1]` | `HOST_IRQ` | Interrupt (`halted`, `rx_ne`, `stat_ne`, `learn_done`) |
| `uio[7:0]` (`P0..P7`) | 8 bidirectional protocol pins | Push-pull or native open drain |
| `ui_in[7:3]` (`P8..P12`) | 5 dedicated protocol inputs | RX / external clock / passive `LEARN` |
| `uo_out[7:2]` (`P13..P18`) | 6 dedicated protocol outputs | TX / SCLK / CS# / trigger |

## 3. Frozen 32-bit Binary ISA (`instr[31:27]`)

The FSM has four 32-bit registers `R0..R3`, a zero flag `Z` (set by the ALU and `PIN_GET`), a less-than flag (set by the ALU), and a single `link` register for `CALL`/`RET`. The assembler and example programs are described in [examples/README.md](../examples/README.md).

| Opcode | Mnemonic | Fields `[26:0]` | Description |
| :---: | :--- | :--- | :--- |
| `0x00` | `NOP` | `27'd0` | No operation |
| `0x01` | `HALT` | `27'd0` | Stops the micro-FSM and raises `halted` |
| `0x02` | `LDI` | `rd[26:25], hi[24], keep_lo[23], 7'd0, imm16[15:0]` | Loads the low or high 16 bits of `R0..R3` |
| `0x03` | `ALU` | `rd[26:25], sub[24:21], use_imm[20], rs[19:18], 2'd0, imm16[15:0]` | `ADD, SUB, AND, OR, XOR, SHL, SHR, CMP` |
| `0x04` | `PIN_SET` | `grp[26], 2'd0, mask8[23:16], val8[15:8], oe8[7:0]` | Manual pin override (`grp=0`: `P0..7`, `grp=1`: `P13..18`) |
| `0x05` | `PIN_GET` | `rd[26:25], 20'd0, pin_idx[4:0]` | Reads pin `P0..P18` into `R[rd]` and updates `Z` |
| `0x06` | `CFG_REG` | `unit[26:24], msel[23:22], csr_id[21:16], imm16[15:0]` | Writes a CSR in `WC0..3` (`0..3`), `LEARN` (`4`), `CRC` (`5`), `REFLEX` (`6`) or `AFFINE` (`7`) |
| `0x07` | `START_WC` | `23'd0, wc_mask[3:0]` | Starts the selected wire cells in the same cycle |
| `0x08` | `STOP_WC` | `23'd0, wc_mask[3:0]` | Stops the selected wire cells |
| `0x09` | `WC_LOAD` | `wc_id[26:25], from_fifo[24], rs[23:22], 22'd0` | Loads `tx_data` from `FIFO0` (stalls if empty) or `R[rs]` |
| `0x0A` | `WC_READ` | `wc_id[26:25], dst[24:23], rd[22:21], fld[20:19], 19'd0` | `fld`: `0=payload, 1=raw, 2=match, 3=errors`; `dst`: `R/FIFO1/FIFO2` |
| `0x0B` | `SET_TO` | `7'd0, timeout20[19:0]` | Sets the 20-bit timeout register |
| `0x0C` | `WAIT_EV` | `use_to[26], ev_mask[25:14], 5'd0, to_pc[8:0]` | Waits for an event, with an optional timeout that jumps to `to_pc` |
| `0x0D` | `START_LEARN` | `pin1[26:22], pin2[21:17], nframes[16:13], 13'd0` | Starts the `LEARN` hardware engine |
| `0x0E` | `APPLY_LEARN` | `wc_id[26:25], tx_pin[24:20], mode[19:17], 17'd0` | Copies the inferred parameters into `WC[wc_id]` and `RESP_DELAY` into `R3` |
| `0x0F` | `FIFO_PULL` | `rd[26:25], ch[24], 24'd0` | Pops a word from `FIFO0` (`ch=0`) or `FIFO3` (`ch=1`) |
| `0x10` | `FIFO_PUSH` | `use_imm[26], rs[25:24], ch[23], 7'd0, imm16[15:0]` | Pushes to `FIFO1` (`ch=0`) or `FIFO2` (`ch=1`) |
| `0x11` | `CRC_FEED` | `rs[26:25], 1'b0, nbits[23:18], 18'd0` | Feeds 1–32 bits into the nibble-serial CRC (4 bits/cycle) |
| `0x12` | `CRC_READ` | `rd[26:25], 25'd0` | Reads the final CRC (`ref_out ^ xor_out`) into `R[rd]` |
| `0x13` | `SLEEP` | `use_reg[26], rs[25:24], 4'd0, cycles20[19:0]` | Deterministic pause of 1 to $2^{20}-1$ cycles |
| `0x14` | `JMP` | `cond[26:24], 15'd0, target9[8:0]` | Jump (`ALWAYS, Z, NZ, LT, GE`) |
| `0x15` | `DJNZ` | `rd[26:25], 16'd0, target9[8:0]` | Decrements `R[rd]` and jumps if `!= 0` |
| `0x16` | `CALL` | `18'd0, target9[8:0]` | Saves `PC+1` in `link` and jumps |
| `0x17` | `RET` | `27'd0` | Returns to `link` |
| `0x18` | `OBSERVE` | `27'd0` | Copies into R3 the LEARN interval [15:0], idle level [16], affine rank [20:17], affine error [21] and zeros [31:22]. ALU and cell flags are kept |

`WAIT_EV` event bits: 0–3 `WC0..WC3` done, 4–5 `WC0`/`WC1` match, 6–7 `WC0`/`WC1` edge, 8 LEARN done, 9 FIFO0 ready, 10 affine result, 11 affine error.

## 4. Host SPI Protocol

Mode 0 on `ui_in[2:0]` / `uo_out[0]`. Each command is one CS# transaction.

- `0x01 CTRL_WRITE`: `[cmd, {5'b0, irq_en, soft_rst_all, fsm_run}]`
- `0x02 STATUS_READ`: `[cmd, status_byte, pc_lo]`
- `0x10 SRAM_WRITE`: `[cmd, addr[8], addr[7:0], w3, w2, w1, w0, ...]` (address auto-increments)
- `0x11 SRAM_READ`: `[cmd, addr[8], addr[7:0], r3, r2, r1, r0]`
- `0x20 FIFO0_PUSH` / `0x21 FIFO3_PUSH`: `[cmd, w3, w2, w1, w0]`
- `0x30 FIFO1_POP` / `0x31 FIFO2_POP`: `[cmd, r3, r2, r1, r0]`
- `0x40 LEARN_READ`: `[cmd, t_min(4B), {idle_lvl, learned_len}(4B), static_mask(4B), static_val(4B)]`
- `0x41 AFFINE_READ`: see [SPI diagnostics](#spi-diagnostics)

### Status and arbitration

Bits 7 to 3 of `status_byte` report, in order: micro-FSM halted, LEARN done, FIFO1 has data, FIFO2 has data, and FIFO0 full.

| Bit | Meaning | Duration |
| --- | --- | --- |
| 2 | WC1 reserved by REFLEX | From acceptance until the reply ends or the pending wait is canceled |
| 1 | A cell overwrote or dropped an unread RX result | Until reset |
| 0 | REFLEX request rejected, or wait canceled by a control write | Until reset |

Reading the status keeps the flags. The SPI global reset `[0x01, 0x02]` releases WC1 even if the external clock has stopped. It also clears the FIFOs and the cell configuration.

REFLEX CSR 0 uses bits 0, 1 and 2 to enable, to trigger on match instead of end of frame, and to forward the payload. CSR 1 sets the delay, in cycles, for future requests. A write to CSR 0 cancels a pending wait even at expiry, without interrupting a transmission already started.

WC1 must be free and configured for TX, duplex or TX_MIMIC. An already registered command has priority. Once a request is accepted, REFLEX keeps the first payload and reserves WC1. START, STOP, LOAD, CFG and APPLY instructions aimed at WC1 wait without consuming any FIFO. Multi-cell masks execute in full once WC1 is released. The program must give the reply exclusive pins. The WC1 reservation does not arbitrate between different cells that share a pin.

Each cell holds a single RX result. An accepted payload read or an accepted forward consumes it. A raw read is only meaningful while the cell is idle, because in duplex with automatic reload raw already belongs to the next frame. Reading the match status or the error count leaves the result pending.

Wire-cell CSR 30 (`stuff`) enables bit stuffing: bits [2:0] give the run length N (0 = off), and bit 3 selects counting ones (USB, HDLC) instead of equal bits (CAN). After N counted bits the next slot carries the stuff bit (0, or the complement of the run) without advancing the data index. RX checks that slot, counts a wrong value in `mismatch_cnt`, and drops it. The run continues across `tx_shadow` reloads and restarts at `START_WC`. `APPLY_LEARN` clears the setting.

The LUT4 register keeps its 16-bit format. The address bit `state_ff` stays at zero, which leaves three variable inputs in internal-clock mode.

## 5. One-Byte Affine Reply (unit 7)

The program [reply_program](../model/affine.py) arms WC0 on P8 and WC2 on P9. WC1 replies on P0. Each frame has a start bit, eight data bits LSB first and a high stop bit. Every request and example must produce a match event with eight extracted bits. Training data arrives on the pins.

Each stage takes `(mode, count, cycles, encoding)`. If the fourth field is omitted, `"nrz"` is used. Between stages the firmware reconfigures the cells and keeps the learned basis. The transmitter must leave time to re-arm them. Test 22 uses 232 cycles between request starts and separates request and example starts by 96 cycles. For Manchester and PWM the period must be a multiple of four and at least eight cycles.

| Encoding | Logical start | Waveform for each bit |
| --- | --- | --- |
| `"nrz"` | 0 | Constant level |
| `"manchester"` | 1 | A 1 rises at mid-bit and a 0 falls |
| `"pwm"` | 0 | Low pulse for ¼ of the period for 0 and ¾ for 1 |

The reply deadline is measured from internal acceptance by WC0. The moment of acceptance can depend on the encoding. Format selection is left to the program.

| CSR | Field | Use |
| --- | --- | --- |
| 0 | `mode` | 0 disabled, 1 learn, 2 check without changing the basis, 3 respond |
| 1 | `cycles` | In modes 1 and 2, the maximum gap between frame ends, 1 to 65535 cycles inclusive. In mode 3, the deadline from acceptance to the registered output, 11 to 65535 cycles |
| 2 | `ack` | Writing 1 clears the result event, 2 clears the error and 3 acknowledges both. A new indication takes priority |

`WAIT_EV` uses bits 10 and 11 for result and error. A result is signaled when training completes, when a reply is checked, or when a transmission ends. Before re-arming, the program must acknowledge earlier events. Writing the mode requires the unit to be free and no simultaneous inputs. A deadline write affects future requests. The demonstration assumes a global reset at start and that the reference transmitter is disconnected before P0 is enabled. Mode 0 keeps the basis and returns REFLEX to normal use. The SPI global reset clears the basis and the locks.

While the unit is enabled, P0 is exclusive and stays high-impedance outside replies, even if an idle output level was configured. REFLEX forwarding is suspended. In mode 3, WC1 must be free, internally clocked, with a period of at least two cycles, no clock pin and its output on P0, in 8-bit TX or TX_MIMIC. The program must configure eight data positions in the TX_MIMIC template. WC1 is reserved from acceptance until the end of TX. A second input before launch cancels the operation. If a transmission is already running, it finishes and the collision is reported.

### Autonomous discovery

[auto_reply_program()](../model/auto_reply.py) takes 207 words. Start it after a global reset with P8 and P9 high. The reference device transmits on P9 and must be electrically isolated from P0. Both directions use the same period, the same encoding and the ten-symbol format above. The program reserves all four cells and FIFO1.

1. LEARN waits for at least six edges and a repeated minimum interval `q`. The first example in the test is `0x55`. The firmware does not know its value. A high pause of at least `16q` and another frame are needed to complete the capture. Values of `q` from 4 to 1023 cycles are supported. A pattern without enough transitions can produce a harmonic estimate.
2. The LEARN capture can end at position 32 of a 40-position PWM frame. The program leaves a `16q` margin and arms all four cells on P8. Two new isolated requests must agree on the format. Cell `j` takes positions `4i+j` for `i=0..10`. The model tests use `56q + 128` cycles between starts during acquisition. The RTL test uses `56T + 128`, with `T` the symbol period.
3. The program configures WC0 on P8, WC2 on P9 and WC1 on P0. It accepts up to 32 pairs to reach rank nine and validates two more pairs with the basis frozen. The RTL test places the reply `12T` after the request start and separates requests by `24T + 64` cycles. The maximum window between frame ends is 65,535 cycles. The default timeout per operation is 262,143 cycles.
4. After validation, FIFO1 reports in two words the number of positions per symbol (1, 2 or 4) and the period in cycles. The program enters a reply loop with an 11-cycle deadline from internal acceptance. The first acquisition, training or validation error halts the program with a zero in FIFO1 and P0 undriven. Retrying requires a reset. An invalid frame during service is dropped and WC0 is re-armed.

The format checks apply to the two discovery frames. During service the normal cell decoders are used. Finite validation cannot guarantee that the observed device is affine or stateless.

### Takeover

[takeover_program()](../model/auto_reply.py) takes 220 words. It shares the discovery code above, but P0 can be wired to P9: it stays high impedance until the program decides that the reference device is gone.

1. Discovery runs as above. If the traffic does not fit, the program listens again instead of halting. FIFO1 then reports the number of positions per symbol and the period.
2. The program learns from every request/answer pair for as long as the device answers. It counts the redundant pairs that agreed since the last error. Repeated requests are counted too, and a pair that raises the rank does not restart the count.
3. A request is unanswered if no pair completes within 16 symbol times of its end. The program needs two in a row, because a spike on an idle line can decode as a valid `0xFF` request.
4. It takes over only after at least eight agreeing pairs. FIFO1 then reports the learned rank, which can be below nine. Requests outside the learned span get no answer. A contradiction blocks replies until reset.

In 400 random model runs of the [watchdog demo](../examples/takeover.py) with a clean line, the program never gave a wrong answer. It always took over when the device was removed after at least 44 requests, which are eleven watchdog questions of four requests each. With fewer requests it sometimes stayed silent.

Limits:

- A device with an exception to its rule on a request that was never heard will be answered by the rule.
- Repeated requests count as agreeing pairs, but they do not test whether the device is affine. In one model run, a non-affine device answered the same nine requests four times. No pair contradicted the learned map, so the program took over and answered six of seven new requests wrongly.
- 8N1 has no parity. In one model run with injected spikes, a corrupted example that no later pair contradicted caused wrong answers.
- Requests must arrive without being asked for. The program does not poll, so it cannot stand in for a bus controller that reads the question first.
- The device must answer within 16 symbol times. If it is still connected and skips two valid requests in a row, both would drive the wire.

### SPI diagnostics

`0x41 AFFINE_READ` takes a snapshot when the command is received. The host sends four dummy bytes and reads the following fields, without clearing the state.

| Byte | Contents |
| --- | --- |
| 1 | Rank [7:4], mode [3:2], lock [1], busy [0] |
| 2 | Result [7], error [6], contradiction [5], failed validation or ambiguous capture [4], cause [3:0] |
| 3 | Accepted training pairs, saturating at 255 |
| 4 | Replies launched, saturating at 255 |

Causes are 0 no error, 1 invalid frame, 2 orphan response, 3 window expired, 4 collision, 5 WC1 unavailable, 6 deadline too short, 7 uncovered query, 8 contradiction, 9 failed validation, 10 conflicting mode change and 11 earlier lock. Acknowledging an error does not remove the lock. The rank measures the linear independence of the inputs augmented with a constant bit, not the quality of the samples.

## 6. RTL Resources

Generic synthesis with Yosys 0.71 and `synth -noabc` counts 3,583 flip-flops with hierarchy and 3,570 with `-flatten`. The 16,384-bit SRAM macro is treated as a black box. The [commands and breakdown](DESIGN_NOTES.md#generic-rtl-resource-counts) reproduce the figures. Physical occupancy needs a separate evaluation.
