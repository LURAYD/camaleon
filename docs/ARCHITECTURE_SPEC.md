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
| `0x06` | `CFG_REG` | `unit[26:24], msel[23:22], csr_id[21:16], imm16[15:0]` | Escribe CSR en `WC0..3` (`0..3`), `LEARN` (`4`), `CRC` (`5`), `REFLEX` (`6`) o `AFFINE` (`7`) |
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
| `0x18` | `OBSERVE` | `27'd0` | Copia en R3 el intervalo de LEARN [15:0], reposo [16], rango afín [20:17], error afín [21] y ceros [31:22]. Conserva los indicadores de la ALU y las celdas |

## 4. Protocolo Host SPI (Mode 0 sobre `ui_in[2:0]` / `uo_out[0]`)

- `0x01 CTRL_WRITE`: `[cmd, {5'b0, irq_en, soft_rst_all, fsm_run}]`
- `0x02 STATUS_READ`: `[cmd, status_byte, pc_lo]`
- `0x10 SRAM_WRITE`: `[cmd, addr[8], addr[7:0], w3, w2, w1, w0, ...]` (auto-incrementa dirección)
- `0x11 SRAM_READ`: `[cmd, addr[8], addr[7:0], r3, r2, r1, r0]`
- `0x20 FIFO0_PUSH` / `0x21 FIFO3_PUSH`: `[cmd, w3, w2, w1, w0]`
- `0x30 FIFO1_POP` / `0x31 FIFO2_POP`: `[cmd, r3, r2, r1, r0]`
- `0x40 LEARN_READ`: `[cmd, t_min(4B), {idle_lvl, learned_len}(4B), static_mask(4B), static_val(4B)]`

### Estado y arbitraje

Los bits 7 a 3 de `status_byte` siguen indicando, en orden, micro-FSM detenida, LEARN terminado, FIFO1 y FIFO2 con datos, y FIFO0 llena.

| Bit | Significado | Duración |
| --- | --- | --- |
| 2 | WC1 reservada por REFLEX | Desde la aceptación hasta el fin de la respuesta o la cancelación de la espera |
| 1 | Una celda sobrescribió o descartó un resultado RX sin consumir | Hasta reinicio |
| 0 | Petición REFLEX rechazada o espera cancelada por escritura de control | Hasta reinicio |

La lectura de estado conserva los indicadores. El reinicio global por SPI `[0x01, 0x02]` libera WC1 incluso si el reloj externo se detuvo. También borra las FIFO y la configuración de las celdas.

El CSR 0 de REFLEX usa los bits 0, 1 y 2 para habilitar, elegir coincidencia en vez de fin de trama y reenviar el payload. El CSR 1 fija la espera de las próximas peticiones en ciclos. Una escritura del CSR 0 cancela una espera pendiente incluso en el vencimiento, sin interrumpir una transmisión iniciada.

WC1 debe estar libre y configurada para TX, dúplex o TX_MIMIC. Un comando ya registrado tiene prioridad. Una vez aceptada la petición, REFLEX conserva el primer dato y reserva WC1. Las instrucciones START, STOP, LOAD, CFG y APPLY dirigidas a WC1 esperan sin consumir ninguna FIFO. Las máscaras multicelda se ejecutan completas al liberarse WC1. El programa debe asignar pines exclusivos a la respuesta. La reserva de WC1 no arbitra entre celdas distintas que comparten pin.

Cada celda conserva un único resultado RX. Una lectura aceptada de payload o un reenvío aceptado lo consume. La lectura de raw cuenta únicamente con la celda inactiva, porque en dúplex con recarga automática raw ya corresponde a la trama siguiente. Leer el estado de coincidencia o el número de errores deja el resultado pendiente.

El registro LUT4 mantiene su formato de 16 bits. El bit de dirección `state_ff` permanece en cero y deja tres entradas variables en modo de reloj interno.

## 5. Respuesta afín de un byte (unidad 7)

El programa [reply_program](../model/affine.py) arma WC0 en P8 y WC2 en P9. WC1 responde en P0. Cada trama incluye inicio, ocho bits de datos con el menos significativo primero y parada alta. Cada petición y ejemplo deben producir un evento de coincidencia con ocho bits extraídos. Los datos de entrenamiento llegan por los pines.

Cada etapa admite `(modo, cantidad, ciclos, codificación)`. Si se omite el cuarto campo se usa `"nrz"`. Entre etapas el firmware cambia las celdas y conserva la base aprendida. El emisor debe dejar tiempo para rearmarlas. La prueba 22 usa 232 ciclos entre inicios de petición y separa los inicios de petición y ejemplo por 96 ciclos. Para Manchester y PWM el periodo debe ser múltiplo de cuatro y de al menos ocho ciclos.

| Codificación | Inicio lógico | Forma de onda en cada bit |
| --- | --- | --- |
| `"nrz"` | 0 | Nivel constante |
| `"manchester"` | 1 | El 1 sube a mitad del bit y el 0 baja |
| `"pwm"` | 0 | Pulso bajo durante ¼ del periodo para 0 y ¾ para 1 |

El plazo de respuesta se mide desde la aceptación interna por WC0. El instante de aceptación puede variar con la codificación. La selección de formato queda a cargo del programa.

| CSR | Campo | Uso |
| --- | --- | --- |
| 0 | `mode` | 0 desactiva, 1 aprende, 2 verifica sin modificar la base, 3 responde |
| 1 | `cycles` | En 1 y 2 fija la separación máxima entre finales de tramas, de 1 a 65535 ciclos, inclusive. En 3 fija el plazo desde la aceptación hasta la salida registrada, de 11 a 65535 ciclos |
| 2 | `ack` | Escribir 1 borra el evento de resultado, 2 borra el error y 3 reconoce ambos. Una indicación nueva tiene prioridad |

`WAIT_EV` usa los bits 10 y 11 para resultado y error, respectivamente. El resultado se indica al completar el entrenamiento, verificar una respuesta o terminar la transmisión. Antes de rearmar, el programa debe reconocer los eventos anteriores. Escribir el modo requiere la unidad libre y ausencia de entradas simultáneas. Una escritura de plazo afecta a futuras peticiones. Al iniciar la demostración se presupone un reinicio global y la desconexión del transmisor de referencia antes de habilitar P0. El modo 0 conserva la base y habilita el uso normal de REFLEX. El reinicio global por SPI borra la base y los bloqueos.

Mientras la unidad está habilitada, P0 es exclusivo y permanece en alta impedancia fuera de las respuestas, aunque se haya configurado salida en reposo. El reenvío REFLEX queda suspendido. En modo 3, WC1 debe estar libre, con reloj interno, periodo de al menos dos ciclos, pin de reloj desconectado y salida en P0, en TX de ocho bits o TX_MIMIC. El programa debe configurar ocho posiciones de datos en la plantilla de TX_MIMIC. WC1 se reserva desde la aceptación hasta el final de TX. Una segunda entrada antes del lanzamiento cancela la operación. Si ya hay transmisión, esta termina y se indica la colisión.

### Descubrimiento autónomo

[auto_reply_program()](../model/auto_reply.py) ocupa 207 palabras. Iniciar después de un reinicio global con P8 y P9 en alto. El dispositivo de referencia transmite por P9 y debe estar eléctricamente aislado de P0. Ambas direcciones usan el mismo periodo, la misma codificación y el formato de diez símbolos anterior. El programa reserva las cuatro celdas y FIFO1.

1. LEARN espera al menos seis flancos y un intervalo mínimo repetido `q`. El primer ejemplo de la prueba es `0x55`. El firmware desconoce su valor. Se requiere una pausa alta de al menos `16q` y otra trama para completar la captura. Se admiten valores de `q` entre 4 y 1023 ciclos. Un patrón sin suficientes transiciones puede producir una estimación armónica.
2. La captura de LEARN puede acabar en la posición 32 de una trama PWM de 40 posiciones. El programa deja un margen de `16q` y arma las cuatro celdas sobre P8. Dos nuevas peticiones aisladas deben coincidir en formato. La celda `j` toma las posiciones `4i+j` para `i=0..10`. Las pruebas de modelo usan una separación de `56q + 128` ciclos entre inicios durante la adquisición. La prueba RTL usa `56T + 128`, con `T` igual al periodo de símbolo.
3. El programa configura WC0 en P8, WC2 en P9 y WC1 en P0. Acepta hasta 32 pares para alcanzar rango nueve y valida dos pares adicionales con la base fija. La prueba RTL sitúa la respuesta a `12T` del inicio de la petición y separa peticiones por `24T + 64` ciclos. La ventana máxima entre finales de trama es de 65 535 ciclos. El tiempo de espera predeterminado por operación es de 262 143 ciclos.
4. Tras validar, FIFO1 informa en dos palabras del número de posiciones por símbolo (1, 2 o 4) y del periodo en ciclos. El programa entra en un bucle de respuesta con plazo de 11 ciclos desde la aceptación interna. El primer error de adquisición, entrenamiento o validación detiene el programa con un cero en FIFO1 y P0 sin conducir. Para reintentar hay que reiniciar. Una trama inválida durante el servicio se descarta y se vuelve a armar WC0.

Las comprobaciones de formato se aplican a las dos tramas de descubrimiento. Durante el servicio se usan los decodificadores normales de las celdas. La validación finita no garantiza que el dispositivo observado sea afín o carezca de estado.

### Diagnóstico por SPI

`0x41 AFFINE_READ` toma una instantánea al recibir el comando. El host envía cuatro bytes de relleno y lee los siguientes campos, sin borrar el estado.

| Byte | Contenido |
| --- | --- |
| 1 | Rango [7:4], modo [3:2], bloqueo [1], ocupado [0] |
| 2 | Resultado [7], error [6], contradicción [5], validación fallida o captura ambigua [4], causa [3:0] |
| 3 | Pares de entrenamiento aceptados, con saturación en 255 |
| 4 | Respuestas lanzadas, con saturación en 255 |

Las causas son 0 sin error, 1 trama inválida, 2 respuesta huérfana, 3 ventana vencida, 4 colisión, 5 WC1 no disponible, 6 plazo insuficiente, 7 consulta sin cobertura, 8 contradicción, 9 validación fallida, 10 cambio de modo en conflicto y 11 bloqueo previo. Reconocer un error no elimina el bloqueo. El rango mide independencia lineal de las entradas aumentadas con un bit constante, no la calidad de las muestras.

## 6. Recursos RTL

La síntesis genérica con Yosys 0.71 y `synth -noabc` cuenta 3.823 flip-flops con jerarquía y 3.810 con `-flatten`. La macro SRAM de 16.384 bits se trata como caja negra. Los [comandos y el desglose](../WRITEUP.md#generic-rtl-resource-counts) permiten reproducir las cifras. La ocupación física requiere una evaluación independiente.
