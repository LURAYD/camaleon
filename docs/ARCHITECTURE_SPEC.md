# Arquitectura Congelada — Camaleón: Self-Configuring Spatial Wire-Cell Protocol Emulator

**Target:** Jane Street Protocol Emulator ASIC Competition (Tiny Tapeout `ttihp27a`, IHP 130 nm CMOS5L `ihp-sg13cmos5l`, `8×4` tiles, `tt_um_lurayd_camaleon`, 100 % `posedge` a 50 MHz).

## 1. Visión General (3 Capas)

1. **4 *Wire Cells* Espaciales (`WC0`–`WC3`):**
   - `WC0` y `WC1`: canales completos de **32 bits** con `LUT4` de codificación de línea, temporizador dual (`T_SPLIT0`, `T_SPLIT1`), *open-drain* nativo, *clock stretching* (`CLK_SRC = WAIT_RELEASE`), máscara `STATIC_VAL`/`STATIC_MASK`, **extracción de payload y conteo de discrepancias al vuelo** (`mismatch_cnt` como puntaje de calidad de enlace), **filtro de mayoría RX 3-FF** (`rx_maj_en`), **decodificador RX por ancho de pulso** (`rx_pwm_mode` / `rx_pwm_inv` para WS2812 y 1-Wire) y **motor `FUZZ`**.
   - `WC2` y `WC3`: canales compactos de **16 bits** (`HAS_FUZZ = 0`) para protocolos auxiliares y disparo paralelo.
2. **Motor de Inferencia `LEARN`:**
   - Observa un pin desconocido (y un 2.º pin opcional de respuesta), filtra *glitches* EMI con histéresis 3-FF, calcula un histograma de 4 cubetas para inferir `T_MIN` (confirmado ≥ 2 veces dentro de ±12.5 %), separa bits constantes vs. variables mediante `ACC_AND`/`ACC_OR` en $N$ tramas consecutivas, mide `RESP_DELAY` y auto-configura directamente a `WC0..WC3` en 1 ciclo mediante `APPLY_LEARN`.
3. **Micro-FSM de 32 bits (`512×32` SRAM) + CRC/LFSR Nibble-Serial (4 bits/ciclo):**
   - Respaldado por 1 macro SRAM IHP `RM_IHPSG13_1P_512x32_c2_bm_bist`.
   - Orquesta transacciones completas (I²C START/STOP/ACK, CS# de SPI, encadenamiento de tramas, timeouts de 20 bits) con lectura síncrona de 1 ciclo desde SRAM.

## 2. Mapa de Pines (24 pines digitales Tiny Tapeout)

| Pines Tiny Tapeout | Función | Notas |
| :--- | :--- | :--- |
| `ui_in[2:0]`, `uo_out[0]` | Host SPI Slave Mode 0 (`SCK`, `MOSI`, `CS_N`, `MISO`) | Muestreados por 2-FF en `clk` (50 MHz) |
| `uo_out[1]` | `HOST_IRQ` | Interrupción (`halted`, `rx_ne`, `stat_ne`, `learn_done`) |
| `uio[7:0]` (`P0..P7`) | 8 pines bidireccionales de protocolo | *Push-pull* u *open-drain* nativo |
| `ui_in[7:3]` (`P8..P12`) | 5 entradas dedicadas de protocolo | RX / reloj externo / `LEARN` pasivo |
| `uo_out[7:2]` (`P13..P18`) | 6 salidas dedicadas de protocolo | TX / SCLK / CS# / trigger |

## 3. ISA Binaria Congelada de 32 bits (`instr[31:27]`)

| Opcode | Mnemónico | Campos `[26:0]` | Descripción |
| :---: | :--- | :--- | :--- |
| `0x00` | `NOP` | `27'd0` | Sin operación |
| `0x01` | `HALT` | `27'd0` | Detiene la Micro-FSM y activa `halted` |
| `0x02` | `LDI` | `rd[26:25], hi[24], keep_lo[23], 7'd0, imm16[15:0]` | Carga 16 bits bajos o altos en `R0..R3` |
| `0x03` | `ALU` | `rd[26:25], sub[24:21], use_imm[20], rs[19:18], 2'd0, imm16[15:0]` | `ADD, SUB, AND, OR, XOR, SHL, SHR, CMP` |
| `0x04` | `PIN_SET` | `grp[26], 2'd0, mask8[23:16], val8[15:8], oe8[7:0]` | Override manual (`grp=0`: `P0..7`, `grp=1`: `P13..18`) |
| `0x05` | `PIN_GET` | `rd[26:25], 20'd0, pin_idx[4:0]` | Lee pin `P0..P18` en `R[rd]` y actualiza `Z` |
| `0x06` | `CFG_REG` | `unit[26:24], msel[23:22], csr_id[21:16], imm16[15:0]` | Escribe CSR en `WC0..3` (`0..3`), `LEARN` (`4`) o `CRC` (`5`) |
| `0x07` | `START_WC` | `23'd0, wc_mask[3:0]` | Inicia en paralelo las *Wire Cells* seleccionadas |
| `0x08` | `STOP_WC` | `23'd0, wc_mask[3:0]` | Detiene *Wire Cells* seleccionadas |
| `0x09` | `WC_LOAD` | `wc_id[26:25], from_fifo[24], rs[23:22], 22'd0` | Carga `tx_data` desde `FIFO0` (con stall) o `R[rs]` |
| `0x0A` | `WC_READ` | `wc_id[26:25], dst[24:23], rd[22:21], fld[20:19], 19'd0` | `fld`: `0=payload, 1=raw, 2=match, 3=errors`; `dst`: `R/FIFO1/FIFO2` |
| `0x0B` | `SET_TO` | `7'd0, timeout20[19:0]` | Fija registro de timeout (20 bits) |
| `0x0C` | `WAIT_EV` | `use_to[26], ev_mask[25:14], 5'd0, to_pc[8:0]` | Espera evento con timeout opcional a `to_pc` |
| `0x0D` | `START_LEARN` | `pin1[26:22], pin2[21:17], nframes[16:13], 13'd0` | Inicia motor hardware `LEARN` |
| `0x0E` | `APPLY_LEARN` | `wc_id[26:25], tx_pin[24:20], mode[19:17], 17'd0` | Copia parámetros inferidos a `WC[wc_id]` y `RESP_DELAY -> R3` |
| `0x0F` | `FIFO_PULL` | `rd[26:25], ch[24], 24'd0` | Extrae palabra de `FIFO0` (`ch=0`) o `FIFO3` (`ch=1`) |
| `0x10` | `FIFO_PUSH` | `use_imm[26], rs[25:24], ch[23], 7'd0, imm16[15:0]` | Envía a `FIFO1` (`ch=0`) o `FIFO2` (`ch=1`) |
| `0x11` | `CRC_FEED` | `rs[26:25], 1'b0, nbits[23:18], 18'd0` | Alimenta 1–32 bits al CRC nibble-serial (4 bits/ciclo) |
| `0x12` | `CRC_READ` | `rd[26:25], 25'd0` | Lee resultado CRC final (`ref_out ^ xor_out`) en `R[rd]` |
| `0x13` | `SLEEP` | `use_reg[26], rs[25:24], 4'd0, cycles20[19:0]` | Pausa determinista de 1 a $2^{20}-1$ ciclos |
| `0x14` | `JMP` | `cond[26:24], 15'd0, target9[8:0]` | Salto (`ALWAYS, Z, NZ, LT, GE`) |
| `0x15` | `DJNZ` | `rd[26:25], 16'd0, target9[8:0]` | Decrementa `R[rd]` y salta si `!= 0` |
| `0x16` | `CALL` | `18'd0, target9[8:0]` | Guarda `PC+1` en `link` y salta |
| `0x17` | `RET` | `27'd0` | Retorna a `link` |

## 4. Protocolo Host SPI (Mode 0 sobre `ui_in[2:0]` / `uo_out[0]`)

- `0x01 CTRL_WRITE`: `[cmd, {5'b0, irq_en, soft_rst_fifos, fsm_run}]`
- `0x02 STATUS_READ`: `[cmd, status_byte, pc_lo]`
- `0x10 SRAM_WRITE`: `[cmd, addr[8], addr[7:0], w3, w2, w1, w0, ...]` (auto-incrementa dirección)
- `0x11 SRAM_READ`: `[cmd, addr[8], addr[7:0], r3, r2, r1, r0]`
- `0x20 FIFO0_PUSH` / `0x21 FIFO3_PUSH`: `[cmd, w3, w2, w1, w0]`
- `0x30 FIFO1_POP` / `0x31 FIFO2_POP`: `[cmd, r3, r2, r1, r0]`
- `0x40 LEARN_READ`: `[cmd, t_min(4B), {idle_lvl, learned_len}(4B), static_mask(4B), static_val(4B)]`

## 5. Presupuesto Estimado en Silicio (`ihp-sg13cmos5l`, `8×4` tiles)

- **Flip-Flops totales:** ~1,352 (`WC0/1`: 352, `WC2/3`: 236, `LEARN`: 210, `Micro-FSM`: 148, `CRC`: 96, `Host SPI + FIFOs + Sync`: 310).
- **Macro SRAM:** 1 × `RM_IHPSG13_1P_512x32_c2_bm_bist` (16,384 bits).
- **Celdas combinacionales estimadas:** ~4,100 de ~32,000 disponibles (~17 % de utilización lógica + 1 macro SRAM).
