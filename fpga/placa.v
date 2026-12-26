// Camaleon en la Basys 3. Los archivos de camaleon/ son los de Jane Street, sin cambios.
//
//   preguntador --pregunta (JA1)--> microcontrolador: uno dentro de la FPGA o uno real conectado al Pmod JA
//        ^--------respuesta (JA2)---------'
//   Camaleon oye los dos cables. Si el microcontrolador deja de contestar, contesta el.
//
// Cada pregunta manda una linea por USB (115200): ensayo regla P|Q pregunta respuesta quien ciclos
`default_nettype none

module placa #(
    parameter MITADES  = 1,         // 1 = reloj de 50 MHz, 2 = 25 MHz. Lo cambia crear.tcl junto con los tiempos de abajo
    parameter BIT      = 868,       // ciclos por bit del cable: 57600 baudios
    parameter RAPIDO   = 125000,    // ciclos entre preguntas: 2,5 ms
    parameter LENTO    = 12500000,  // 0,25 s
    parameter USB      = 434,       // 115200 baudios
    parameter ARRANQUE = 50000,     // 1 ms en reinicio antes de cada ensayo
    parameter REBOTE   = 19,        // los interruptores se leen cada 2^19 ciclos (10 ms)
    parameter OIR_MIN  = 8,         // en modo solo: preguntas oidas en el primer ensayo...
    parameter OIR_MAX  = 55         // ...y en el ultimo; despues vuelve a empezar
) (
    input  wire        clk,         // 100 MHz
    input  wire [15:0] sw,
    input  wire        btnC,
    output wire [15:0] led,
    output reg  [ 6:0] seg,
    output wire        dp,
    output reg  [ 3:0] an,
    output wire        pregunta,    // JA1
    inout  wire        respuesta,   // JA2, con resistencia a 3,3 V
    output wire        activo,      // JA3: Camaleon esta manejando el cable
    output wire        permiso,     // JA4: 1 = el microcontrolador externo puede contestar
    output wire        marca,       // JA7: sube justo cuando termina la pregunta
    output wire        RsTx
);

  // ---------------------------------------------------------------- reloj e interruptores
  reg [1:0] cuenta = 0;
  always @(posedge clk) cuenta <= cuenta + 1'b1;
  wire ck;
`ifdef SIN_XILINX
  assign ck = cuenta[MITADES-1];
`else
  BUFG u_ck (.I(cuenta[MITADES-1]), .O(ck));
`endif

  reg [16:0] e1 = 0, e2 = 0, e3 = 0, e4 = 0;
  reg [REBOTE-1:0] cada = 0;
  always @(posedge ck) begin
    e1 <= {btnC, sw}; e2 <= e1; e4 <= e3; cada <= cada + 1'b1;
    if (&cada) e3 <= e2;
  end
  wire       sw_micro = e3[0];      // SW0: microcontrolador puesto
  wire       rapido   = e3[1];      // SW1: 400 preguntas por segundo en vez de 4
  wire       externo  = e3[2];      // SW2: el microcontrolador es uno real, por el Pmod JA
  wire       solo     = e3[3];      // SW3: repite ensayos sin ayuda
  wire [1:0] cual     = e3[5:4];    // SW5-4: 0 watchdog de TI, 1 LIN, 2 CRC-8 de 1-Wire, 3 suma (no sigue la regla)
  wire       sin_cam  = e3[6];      // SW6: Camaleon desconectado
  wire       cambia   = (|(e3[6:2] ^ e4[6:2])) || (!solo && e3[0] && !e4[0]);

  reg  [19:0] arr = 0;
  wire        quieto = (arr != ARRANQUE);
  wire        fin_ensayo;
  always @(posedge ck)
    if (e3[16] || cambia || fin_ensayo) arr <= 0;
    else if (quieto) arr <= arr + 1'b1;

  // ---------------------------------------------------------------- carga el programa por el SPI del chip y lo arranca
  wire [31:0] pal;
  wire [ 8:0] total;
  reg  [ 9:0] k;
  wire [ 9:0] km1 = k - 1'b1;
  programa u_prog (.ck(ck), .dir(km1[8:0]), .pal(pal), .total(total));
  reg  [ 2:0] tic;
  reg  [ 5:0] quedan;
  reg  [31:0] des;
  reg         sck, cs_n, envia, lista;
  always @(posedge ck)
    if (quieto) begin
      tic <= 0; k <= 0; quedan <= 6'd4; des <= 0; sck <= 0; cs_n <= 1; envia <= 0; lista <= 0;
    end else if (!lista) begin
      tic <= tic + 1'b1;
      if (tic == 3'd3) sck <= envia;
      if (tic == 3'd7) begin
        sck <= 0; des <= des << 1; quedan <= quedan - 1'b1;
        if (quedan == 6'd1) begin
          k <= k + 1'b1;
          if      (k == 0)          begin cs_n <= 0; envia <= 1; des <= 32'h10000000; quedan <= 6'd24; end  // escribir desde la direccion 0
          else if (k <= total)      begin des <= pal; quedan <= 6'd32; end
          else if (k == total + 1)  begin envia <= 0; quedan <= 6'd2; end
          else if (k == total + 2)  begin cs_n <= 1; quedan <= 6'd4; end
          else if (k == total + 3)  begin cs_n <= 0; envia <= 1; des <= 32'h01010000; quedan <= 6'd16; end  // arrancar
          else if (k == total + 4)  begin envia <= 0; quedan <= 6'd2; end
          else if (k == total + 5)  begin cs_n <= 1; quedan <= 6'd32; end
          else lista <= 1;
        end
      end
    end

  // ---------------------------------------------------------------- Camaleon
  wire [7:0] uio_out, uio_oe, uo_out;
  tt_um_lurayd_camaleon u_chip (
      .ui_in({3'b111, respuesta, pregunta, cs_n, des[31], sck}), .uo_out(uo_out),
      .uio_in({7'h7F, respuesta}), .uio_out(uio_out), .uio_oe(uio_oe), .ena(1'b1), .clk(ck), .rst_n(!quieto));
  wire cam_oe = uio_oe[0] && !sin_cam;

  // ---------------------------------------------------------------- las cuatro reglas
  function [31:0] fila(input [3:0] q);  // tabla publicada por TI para el TPS6593-Q1: respuestas 3, 2, 1 y 0
    case (q)
      4'd0: fila = 32'hFF0FF000;  4'd1: fila = 32'hB040BF4F;  4'd2: fila = 32'hE919E616;  4'd3: fila = 32'hA656A959;
      4'd4: fila = 32'h75857A8A;  4'd5: fila = 32'h3ACA35C5;  4'd6: fila = 32'h63936C9C;  4'd7: fila = 32'h2CDC23D3;
      4'd8: fila = 32'hD222DD2D;  4'd9: fila = 32'h9D6D9262;  4'd10: fila = 32'hC434CB3B; 4'd11: fila = 32'h8B7B8474;
      4'd12: fila = 32'h58A857A7; 4'd13: fila = 32'h17E718E8; 4'd14: fila = 32'h4EBE41B1; default: fila = 32'h01F10EFE;
    endcase
  endfunction
  function [7:0] crc(input [7:0] x);
    integer i;
    begin
      crc = x;
      for (i = 0; i < 8; i = i + 1) crc = crc[0] ? ({1'b0, crc[7:1]} ^ 8'h8C) : {1'b0, crc[7:1]};
    end
  endfunction
  function [7:0] regla(input [1:0] r, input [7:0] x);
    reg [31:0] f;
    begin
      f = fila(x[3:0]);
      case (r)
        2'd0: regla = f[{x[5:4], 3'b000} +: 8];
        2'd1: regla = {~(x[1] ^ x[3] ^ x[4] ^ x[5]), x[0] ^ x[1] ^ x[2] ^ x[4], x[5:0]};
        2'd2: regla = crc(x);
        default: regla = {x[6:0], 1'b0} + x + 8'd37;
      endcase
    end
  endfunction

  // ---------------------------------------------------------------- el aparato original
  reg        puesto;
  wire [7:0] m_dato;
  wire       m_ok, m_linea;
  reg  [7:0] m_x;
  reg [15:0] m_esp;
  receptor   #(BIT) u_mrx (.ck(ck), .rst(quieto), .linea(pregunta), .dato(m_dato), .ok(m_ok), .mal(), .baja());
  transmisor #(BIT) u_mtx (.ck(ck), .rst(quieto), .va(m_esp == 16'd1), .dato(regla(cual, m_x)), .linea(m_linea), .libre(), .fin());
  always @(posedge ck)
    if (quieto) m_esp <= 0;
    else if (m_ok && puesto) begin m_x <= m_dato; m_esp <= 2 * BIT; end  // contesta dos bits despues
    else if (m_esp != 0) m_esp <= m_esp - 1'b1;

  wire maneja = cam_oe || (puesto && !externo);   // la placa maneja el cable; si no, lo deja suelto
  wire nivel  = cam_oe ? uio_out[0] : m_linea;
  assign respuesta = maneja ? nivel : 1'bz;
  assign activo    = cam_oe;
  assign permiso   = puesto;

  // ---------------------------------------------------------------- preguntador
  function [3:0] orden(input [3:0] i);  // el mismo orden de examples/takeover.py
    case (i)
      4'd0: orden = 0;  4'd1: orden = 1;  4'd2: orden = 2;   4'd3: orden = 4;   4'd4: orden = 8;   4'd5: orden = 3;   4'd6: orden = 6;   4'd7: orden = 12;
      4'd8: orden = 11; 4'd9: orden = 5;  4'd10: orden = 10; 4'd11: orden = 7;  4'd12: orden = 14; 4'd13: orden = 15; 4'd14: orden = 13; default: orden = 9;
    endcase
  endfunction

  reg [31:0] azar = 32'h1BADF00D;
  reg [15:0] ensayo = 0;
  reg [ 5:0] oir = OIR_MIN;
  reg [24:0] ran;                         // ciclo dentro del turno de esta pregunta
  reg [ 8:0] num;                         // preguntas hechas en este ensayo
  reg [ 7:0] preg, barre, masc;
  reg [ 3:0] ind;                         // pregunta 0..15 del watchdog
  reg [ 1:0] cue;                         // cada una pide cuatro respuestas: 3, 2, 1, 0
  reg [ 2:0] fallas;
  reg        apagada, arranca;
  wire       marcha  = !quieto && lista && !apagada;
  wire [7:0] dom     = cual[1] ? 8'hFF : 8'h3F;
  wire       fin_ran = marcha && !arranca && ran >= (rapido ? RAPIDO : LENTO) - 1;
  assign     fin_ensayo = fin_ran && solo && num == oir + 9'd2 + dom;

  wire       p_fin, got_ok, got_mal, got_baja;
  wire [7:0] got_dato;
  transmisor #(BIT) u_ptx (.ck(ck), .rst(quieto), .va(marcha && !arranca && ran == 0), .dato(preg), .linea(pregunta), .libre(), .fin(p_fin));
  reg r1 = 1, r2 = 1;
  always @(posedge ck) begin r1 <= respuesta; r2 <= r1; end
  receptor #(BIT) u_prx (.ck(ck), .rst(quieto), .linea(r2), .dato(got_dato), .ok(got_ok), .mal(got_mal), .baja(got_baja));

  reg [ 7:0] got;
  reg        hay, err, fue_cam, tiene_t;
  reg [15:0] cron, tiempo;                // ciclos desde el final de la pregunta hasta que baja el cable de respuesta
  reg        corre;
  assign marca = corre;
  wire       bien = hay && !err && got == regla(cual, preg);
  wire       quita = puesto && !solo && !sw_micro;
  wire [3:0] ind_sig = quita ? 4'd9 : !(bien && cue == 0) ? ind : (puesto && ind == 4'd8) ? 4'd0 : ind + 1'b1;
  wire [1:0] cue_sig = (quita || !bien || cue == 0) ? 2'd3 : cue - 1'b1;

  reg [255:0] oida, hecha;
  reg [  9:0] c_oidas, c_bien, c_nunca, c_mal, c_sin;
  reg [ 15:0] t_cam;

  always @(posedge ck) begin
    azar <= {azar[30:0], azar[31] ^ azar[21] ^ azar[1] ^ azar[0]};
    if (e3[16]) begin ensayo <= 0; oir <= OIR_MIN; end
    else if (fin_ensayo) begin ensayo <= ensayo + 1'b1; oir <= (oir == OIR_MAX) ? OIR_MIN : oir + 1'b1; end

    if (quieto) begin
      ran <= 0; num <= 0; barre <= 0; masc <= azar[15:8]; ind <= 0; cue <= 2'd3; fallas <= 0; apagada <= 0; arranca <= 1;
      puesto <= solo || sw_micro; preg <= solo ? (azar[7:0] & dom) : 8'h30;
      hay <= 0; err <= 0; fue_cam <= 0; tiene_t <= 0; corre <= 0; cron <= 0; tiempo <= 0; got <= 0; t_cam <= 0;
      oida <= 0; hecha <= 0; c_oidas <= 0; c_bien <= 0; c_nunca <= 0; c_mal <= 0; c_sin <= 0;
    end else if (marcha) begin
      if (arranca) begin                  // cuatro bits en reposo antes de la primera pregunta
        ran <= ran + 1'b1;
        if (ran == 4 * BIT) begin ran <= 0; arranca <= 0; end
      end else ran <= fin_ran ? 25'd0 : ran + 1'b1;

      if (p_fin) begin corre <= 1; cron <= 0; end else if (corre && !(&cron)) cron <= cron + 1'b1;
      if (got_baja && corre && !tiene_t) begin tiene_t <= 1; tiempo <= cron - 2'd2; end  // 2 = los dos registros r1 y r2
      if (got_ok || got_mal) begin hay <= 1; err <= got_mal; got <= got_dato; end
      if (cam_oe) fue_cam <= 1;

      if (fin_ran) begin
        hay <= 0; err <= 0; fue_cam <= 0; tiene_t <= 0; corre <= 0; num <= num + 1'b1;
        // cuentas para la pantalla
        if (puesto) begin
          if (bien && !oida[preg]) begin oida[preg] <= 1; c_oidas <= c_oidas + 1'b1; end
        end else if (!hay) begin if (c_sin != 10'd999) c_sin <= c_sin + 1'b1; end
        else if (!bien)    begin if (c_mal != 10'd999) c_mal <= c_mal + 1'b1; end
        else begin
          t_cam <= tiempo;
          if (!hecha[preg]) begin
            hecha[preg] <= 1; c_bien <= c_bien + 1'b1;
            if (!oida[preg]) c_nunca <= c_nunca + 1'b1;
          end
        end
        // siguiente pregunta
        if (solo) begin                   // oir al azar, dos mas sin nadie que conteste y despues todas, una vez cada una
          puesto <= (num + 9'd1 < oir);
          if (num > oir) begin preg <= (barre ^ masc) & dom; barre <= barre + 1'b1; end
          else preg <= azar[7:0] & dom;
        end else begin                    // la historia de examples/takeover.py; con el micro puesto repite 36 de las 64 preguntas
          puesto <= puesto && sw_micro; ind <= ind_sig; cue <= cue_sig; preg <= {2'b00, cue_sig, orden(ind_sig)};
          if (!bien) begin fallas <= fallas + 1'b1; apagada <= (fallas == 3'd6); end
          else if (cue == 0 && fallas != 0) fallas <= fallas - 1'b1;
        end
      end
    end
  end

  // ---------------------------------------------------------------- una linea por pregunta hacia la computadora
  function [7:0] hx(input [3:0] v); hx = (v < 4'd10) ? 8'h30 + v : 8'h37 + v; endfunction
  reg  [183:0] texto;
  reg  [  4:0] faltan = 0;
  wire         u_libre;
  wire         u_va = (faltan != 0) && u_libre;
  transmisor #(USB) u_usb (.ck(ck), .rst(1'b0), .va(u_va), .dato(texto[183:176]), .linea(RsTx), .libre(u_libre), .fin());
  always @(posedge ck)
    if (fin_ran) begin
      faltan <= 5'd23;
      texto <= {hx(ensayo[15:12]), hx(ensayo[11:8]), hx(ensayo[7:4]), hx(ensayo[3:0]), " ", hx({2'b00, cual}), " ", puesto ? "P" : "Q", " ", hx(preg[7:4]), hx(preg[3:0]), " ",
                !hay ? "--" : err ? "XX" : {hx(got[7:4]), hx(got[3:0])}, " ", !hay ? "-" : fue_cam ? "C" : "m", " ",
                tiene_t ? {hx(tiempo[15:12]), hx(tiempo[11:8]), hx(tiempo[7:4]), hx(tiempo[3:0])} : "----", 8'h0D, 8'h0A};
    end else if (u_va) begin texto <= texto << 8; faltan <= faltan - 1'b1; end

  // ---------------------------------------------------------------- pantalla y luces
  function [11:0] bcd(input [9:0] v);
    integer i;
    begin
      bcd = 0;
      for (i = 9; i >= 0; i = i - 1) begin
        if (bcd[3:0] > 4) bcd[3:0] = bcd[3:0] + 4'd3;
        if (bcd[7:4] > 4) bcd[7:4] = bcd[7:4] + 4'd3;
        if (bcd[11:8] > 4) bcd[11:8] = bcd[11:8] + 4'd3;
        bcd = {bcd[10:0], v[i]};
      end
    end
  endfunction
  function [6:0] cifra(input [3:0] v);
    case (v)
      4'd0: cifra = 7'b1000000; 4'd1: cifra = 7'b1111001; 4'd2: cifra = 7'b0100100; 4'd3: cifra = 7'b0110000; 4'd4: cifra = 7'b0011001;
      4'd5: cifra = 7'b0010010; 4'd6: cifra = 7'b0000010; 4'd7: cifra = 7'b1111000; 4'd8: cifra = 7'b0000000; default: cifra = 7'b0010000;
    endcase
  endfunction
  reg [ 9:0] v;
  reg [ 6:0] letra;
  reg [11:0] b;
  reg [17:0] refresco = 0;
  always @(posedge ck) begin
    refresco <= refresco + 1'b1;
    case (e2[15:13])                      // SW15-13: que se muestra
      3'd0: begin v <= c_oidas; letra <= 7'b0100011; end  // o: preguntas distintas que oyo
      3'd1: begin v <= c_bien;  letra <= 7'b0000011; end  // b: distintas que Camaleon contesto bien
      3'd2: begin v <= c_nunca; letra <= 7'b0101011; end  // n: de esas, las que nunca habia oido
      3'd3: begin v <= c_mal;   letra <= 7'b0000110; end  // E: respuestas malas
      3'd4: begin v <= c_sin;   letra <= 7'b0010010; end  // S: preguntas sin respuesta
      default: begin v <= (t_cam > 16'd999) ? 10'd999 : t_cam[9:0]; letra <= 7'b0000111; end  // t: ciclos que tardo
    endcase
    b <= bcd(v);
    an <= ~(4'b0001 << refresco[17:16]);
    case (refresco[17:16])                // OFF = la placa vigilada se apago por falta de respuestas
      2'd0: seg <= apagada ? 7'b0001110 : cifra(b[3:0]);
      2'd1: seg <= apagada ? 7'b0001110 : cifra(b[7:4]);
      2'd2: seg <= apagada ? 7'b1000000 : cifra(b[11:8]);
      default: seg <= apagada ? 7'b1111111 : letra;
    endcase
  end
  assign dp  = 1'b1;
  // LD0 programa cargado, LD1 microcontrolador puesto, LD2 Camaleon ya lo reemplazo, LD3 contesto esta pregunta, LD15 la placa vigilada se apago
  assign led = {apagada, 11'd0, fue_cam, !puesto && c_bien != 0, puesto, lista};
endmodule

// 8N1. fin sube en el ultimo ciclo del bit de parada.
module transmisor #(parameter B = 434) (
    input wire ck, rst, va, input wire [7:0] dato, output wire linea, libre, fin);
  reg [ 9:0] r = 10'h3FF;
  reg [ 3:0] n = 0;
  reg [15:0] t = 0;
  assign linea = r[0];
  assign libre = (n == 0);
  assign fin   = (n == 4'd1) && (t == B - 1);
  always @(posedge ck)
    if (rst) begin r <= 10'h3FF; n <= 0; t <= 0; end
    else if (libre) begin if (va) begin r <= {1'b1, dato, 1'b0}; n <= 4'd10; t <= 0; end end
    else if (t == B - 1) begin t <= 0; r <= {1'b1, r[9:1]}; n <= n - 1'b1; end
    else t <= t + 1'b1;
endmodule

// 8N1. Muestrea a mitad de cada bit. mal = arranque o parada con el nivel equivocado.
module receptor #(parameter B = 434) (
    input wire ck, rst, linea, output reg [7:0] dato, output reg ok, mal, output wire baja);
  reg        ant, act;
  reg [ 3:0] n;
  reg [15:0] t;
  reg [ 8:0] s;
  assign baja = !act && ant && !linea;
  always @(posedge ck) begin
    ok <= 0; mal <= 0; ant <= linea;
    if (rst) begin act <= 0; ant <= 1; n <= 0; t <= 0; end
    else if (!act) begin act <= baja; t <= 16'd1; n <= 0; end
    else begin
      t <= (t == B - 1) ? 16'd0 : t + 1'b1;
      if (t == B / 2) begin
        n <= n + 1'b1; s <= {linea, s[8:1]};
        if (n == 4'd9) begin act <= 0; dato <= s[8:1]; ok <= !s[0] && linea; mal <= s[0] || !linea; end
      end
    end
  end
endmodule
`default_nettype wire
