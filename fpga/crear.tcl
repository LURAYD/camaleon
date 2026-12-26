# Crea salida/placa.bit para la Basys 3. En Ubuntu lo llama hacer.sh. Tambien sirve en la consola Tcl de Vivado:
#   (antes, en una terminal: python3 generar.py)
#   cd {carpeta fpga}
#   source crear.tcl
# ---------------- PARAMETROS ----------------
set MITADES 1      ;# 1 = 50 MHz. Si dice NO CUMPLE, pon 2 (25 MHz) y repite
# --------------------------------------------
if {[info exists ::env(MITADES)]} {set MITADES $::env(MITADES)}   ;# asi lo cambia hacer.sh
cd [file dirname [file normalize [info script]]]
file mkdir salida
set gen [list -generic MITADES=$MITADES]
# A 25 MHz pregunta cada 3 ms y no cada 2,5: la pausa debe pasar de 65535 ciclos, como a 50 MHz, para que LEARN la trate igual
if {$MITADES == 2} {lappend gen -generic BIT=434 -generic RAPIDO=75000 -generic LENTO=6250000 -generic USB=217 -generic ARRANQUE=25000 -generic REBOTE=18}
# Copia de basys3.xdc con el divisor de reloj que toca
set f [open basys3.xdc r]; set xdc [read $f]; close $f
set xdc [string map [list "-divide_by 2 " "-divide_by [expr {1 << $MITADES}] "] $xdc]
set f [open salida/placa.xdc w]; puts $f $xdc; close $f
read_verilog [concat [list placa.v memoria_fpga.v programa.v] [glob camaleon/*.v]]
read_xdc salida/placa.xdc
synth_design -top placa -part xc7a35tcpg236-1 {*}$gen
if {[llength [get_clocks -quiet ck]] == 0} {eval [lindex [regexp -inline -line {^create_generated_clock.*$} $xdc] 0]}
opt_design
place_design
phys_opt_design
route_design
report_utilization -hierarchical -file salida/tamano.txt
report_timing_summary -file salida/tiempo.txt
report_power -file salida/consumo.txt
report_drc -file salida/reglas.txt
set margen [get_property -quiet SLACK [get_timing_paths -quiet -setup -group ck]]
set retencion [get_property -quiet SLACK [get_timing_paths -quiet -hold -group ck]]
set mhz [expr {100 >> $MITADES}]
puts "Margen a $mhz MHz: $margen ns (setup), $retencion ns (hold)"
if {![string is double -strict $margen] || ![string is double -strict $retencion]} {
  puts "SIN COMPROBAR: Vivado no reconocio el reloj del chip. No hay archivo; copia este mensaje y avisa."
} elseif {$margen < 0 || $retencion < 0} {
  puts "NO CUMPLE a $mhz MHz: pon MITADES en 2, cierra Vivado, abrelo y repite. hacer.sh lo hace solo."
} else {
  write_bitstream -force salida/placa.bit
  set f [open salida/reloj.txt w]; puts $f $mhz; close $f   ;# lo usa leer.py
  puts "LISTO: salida/placa.bit, a $mhz MHz"
}
