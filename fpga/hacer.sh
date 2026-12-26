#!/bin/bash
# Crea el archivo de la placa y lo carga en la Basys 3. En Ubuntu, dentro de la carpeta fpga:
#   bash hacer.sh           crea y carga
#   bash hacer.sh cargar    solo carga (la placa olvida el diseño cuando se apaga)
# ---------------- PARAMETROS ----------------
VIVADO=""        # vacío: lo busca solo. Si no lo encuentra, escribe aquí su ruta completa, terminada en /bin/vivado
# --------------------------------------------
cd "$(dirname "$(readlink -f "$0")")" || exit 1
export LC_ALL=C   # con coma decimal, Vivado puede leer mal los números
[ -n "$VIVADO" ] || VIVADO=$(command -v vivado)
[ -n "$VIVADO" ] || VIVADO=$(find /tools /opt /usr/local "$HOME" -maxdepth 7 -path '*/Vivado/*bin/vivado' 2>/dev/null | sort -V | tail -n 1)
if [ ! -x "$VIVADO" ]; then
  echo "No encuentro Vivado. Búscalo con:   find / -path '*/bin/vivado' 2>/dev/null"
  echo "y escribe esa ruta en VIVADO, al principio de hacer.sh."; exit 1
fi
VIVADO=$(readlink -f "$VIVADO"); echo "Vivado: $VIVADO"; mkdir -p salida

corre() {   # guion, nombre: en pantalla solo lo importante; todo queda en salida/nombre.txt
  "$VIVADO" -mode batch -nolog -nojournal -source "$1" 2>&1 | tee "salida/$2.txt" | grep --line-buffered -E '^(ERROR|Starting|Margen|LISTO|NO CUMPLE|SIN COMPROBAR)'
}
fallo() { echo; echo "$1 Últimas líneas:"; tail -n 12 "salida/$2.txt"; echo; echo "El detalle completo está en salida/$2.txt."; exit 1; }

if [ "$1" != cargar ]; then
  python3 generar.py || exit 1   # programa.v y la copia de los archivos del chip
  rm -f salida/placa.bit salida/reloj.txt
  echo "Creando a 50 MHz. Tarda; no cierres la terminal."
  export MITADES=1; corre crear.tcl crear_50; ultimo=crear_50
  if grep -q '^NO CUMPLE' salida/crear_50.txt; then
    echo "No llega a 50 MHz. Lo repito a 25 MHz."
    export MITADES=2; corre crear.tcl crear_25; ultimo=crear_25
  fi
  [ -f salida/placa.bit ] || fallo "No se creó el archivo de la placa." $ultimo
fi
[ -f salida/placa.bit ] || { echo "Todavía no hay salida/placa.bit. Ejecuta primero:   bash hacer.sh"; exit 1; }

echo "Cargando en la placa."
corre cargar.tcl cargar
if ! grep -q '^LISTO' salida/cargar.txt; then
  echo; echo "El archivo está creado, pero no pude cargarlo. Revisa que la placa esté encendida y el cable USB en el conector PROG."
  echo "Si Vivado nunca la ha visto en este Ubuntu, instala los controladores del cable, desconecta la placa y vuelve a conectarla:"
  echo "  cd ${VIVADO%/bin/vivado}/data/xicom/cable_drivers/lin64/install_script/install_drivers && sudo ./install_drivers"
  echo "Después:   bash hacer.sh cargar"
  fallo "No se cargó." cargar
fi
python3 -c 'import serial' 2>/dev/null || echo "Para leer los datos te falta:   sudo apt install python3-serial"
id -nG | grep -qw dialout || echo "Para leer los datos te falta:   sudo usermod -aG dialout $USER     y reiniciar Ubuntu"
echo "La placa ya tiene el diseño, con reloj de $(cat salida/reloj.txt) MHz. Sigue con README.md."
