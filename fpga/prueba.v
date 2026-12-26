// Simula la placa entera y escribe lo mismo que llegaria por USB.
`timescale 1ns / 1ps
module prueba;
  parameter BIT = 16, TURNO = 1024, USB = 4, OIR_MIN = 8, OIR_MAX = 55;
  reg clk = 0; always #5 clk = ~clk;
  reg [15:0] sw = 0; reg btn = 0;
  wire [15:0] led; wire [6:0] seg; wire [3:0] an; wire dp, preg, act, per, marca, usb; tri1 resp;
  placa #(.BIT(BIT), .RAPIDO(TURNO), .LENTO(TURNO), .USB(USB), .ARRANQUE(50), .REBOTE(4), .OIR_MIN(OIR_MIN), .OIR_MAX(OIR_MAX)) dut (
      .clk(clk), .sw(sw), .btnC(btn), .led(led), .seg(seg), .dp(dp), .an(an), .pregunta(preg), .respuesta(resp), .activo(act), .permiso(per), .marca(marca), .RsTx(usb));
  wire [7:0] d; wire ok; integer lineas = 0, quitar, hasta, oir, ciclos = 0; reg ant_men = 0;
  reg r0 = 1; initial #400 r0 = 0;
  receptor #(USB) lee (.ck(dut.ck), .rst(r0), .linea(usb), .dato(d), .ok(ok), .mal(), .baja());
  always @(posedge dut.ck) begin
    ciclos <= ciclos + 1;
    if (ok) begin if (d != 8'h0D) $write("%c", d); if (d == 8'h0A) lineas = lineas + 1; end
    if (dut.u_chip.sram_wen && dut.u_chip.sram_ren) $display("# ERROR: la memoria lee y escribe a la vez");
    if (dut.u_chip.sram_men && !dut.u_chip.sram_wen && !dut.u_chip.sram_ren) $display("# ERROR: memoria activa sin orden");
  end
  // tiempo medido en los cables, aparte del contador de la placa: desde que acaba el bit de parada hasta que Camaleon baja la respuesta
  reg pa = 1, ra = 1, ya = 0; integer ini = 0, t_min = 99999, t_max = -99999;
  always @(posedge dut.ck) begin
    pa <= preg; ra <= resp;
    if (pa && !preg && ciclos - ini > 10 * BIT) begin ini = ciclos; ya = 0; end
    if (ra && !resp && act && !ya) begin
      ya = 1;
      if (ciclos - ini - 10 * BIT < t_min) t_min = ciclos - ini - 10 * BIT;
      if (ciclos - ini - 10 * BIT > t_max) t_max = ciclos - ini - 10 * BIT;
    end
  end
  // microcontrolador externo (SW2 arriba): reloj 1,5 % mas lento, tarda tres bits en contestar y solo baja el cable
  reg ext = 0; reg [7:0] xq; reg [9:0] xf; integer j; real tb = BIT * 20.0;
  assign resp = ext ? 1'b0 : 1'bz;
  always @(negedge preg) if (sw[2]) begin
    #(tb * 1.5); for (j = 0; j < 8; j = j + 1) begin xq[j] = preg; #(tb); end
    if (per) begin
      #(tb * 3); xf = {1'b1, dut.regla(2'd0, xq), 1'b0};
      for (j = 0; j < 10; j = j + 1) begin ext = !xf[j]; #(tb * 1.015); end
    end
  end
  initial begin
    if (!$value$plusargs("sw=%h", sw)) sw = 0;
    if (!$value$plusargs("quitar=%d", quitar)) quitar = 0;
    if (!$value$plusargs("hasta=%d", hasta)) hasta = 10;
    if ($value$plusargs("oir=%d", oir)) #1 dut.oir = oir;     // cuantas preguntas oye en el primer ensayo
    if (quitar != 0) begin wait (lineas == quitar - 1); sw[0] = 0; end
    wait (lineas == hasta || dut.apagada);
    repeat (1200) @(posedge dut.ck);
    $display("\n# oidas=%0d bien=%0d nunca=%0d mal=%0d sin=%0d t=%0d apagada=%b en_cable=%0d..%0d ciclos=%0d", dut.c_oidas, dut.c_bien, dut.c_nunca, dut.c_mal, dut.c_sin, dut.t_cam, dut.apagada, t_min, t_max, ciclos);
    $finish;
  end
endmodule
