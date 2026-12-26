# Carga salida/placa.bit en la Basys 3 conectada por USB:  source cargar.tcl
cd [file dirname [file normalize [info script]]]
if {![file exists salida/placa.bit]} {error "Falta salida/placa.bit: primero hay que crearlo"}
if {[catch {open_hw_manager}]} {open_hw}                    ;# open_hw es el nombre en los Vivado viejos
catch {close_hw_target}; catch {disconnect_hw_server}       ;# por si ya estaba conectada
connect_hw_server
open_hw_target
set d [lindex [get_hw_devices xc7a35t*] 0]
current_hw_device $d
set_property PROGRAM.FILE [file normalize salida/placa.bit] $d
program_hw_devices $d
puts "LISTO: placa cargada"
