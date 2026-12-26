# Genera programa.v (lo que ejecuta Camaleon) y copia los archivos del chip a camaleon/ sin cambiarlos.
# ---------------- PARAMETROS ----------------
REPO = '..'                           # la carpeta principal del repositorio
COMPROBAR = 8                         # respuestas que deben coincidir antes de atreverse a reemplazar al aparato
# --------------------------------------------
import os, shutil, sys
AQUI = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.normpath(os.path.join(AQUI, REPO)); sys.dont_write_bytecode = True; sys.path.insert(0, REPO)
ARCHIVOS = ['project', 'iscpe_fifo', 'iscpe_crc', 'iscpe_wire_cell', 'iscpe_learn', 'iscpe_affine', 'iscpe_micro_fsm', 'iscpe_host_spi']

def programa():
    """El programa de examples/takeover.py. Solo cambian sus esperas de 21 ms: aqui espera lo que haga falta."""
    from model.auto_reply import takeover_program
    from model.isa import OP_WAIT_EV, assemble_to_words
    MAX = 0xFFFFF
    p = [(*i[:2], 0) if isinstance(i, tuple) and i[0] == OP_WAIT_EV and len(i) == 4 and i[2] == MAX else i for i in takeover_program(checks=COMPROBAR, timeout=MAX)]
    return p, assemble_to_words(p)

if __name__ == '__main__':
    w = programa()[1]
    with open(AQUI + '/programa.v', 'w', newline='\n') as f:
        f.write('// Generado por generar.py. No editar.\nmodule programa (input wire ck, input wire [8:0] dir, output reg [31:0] pal, output wire [8:0] total);\n')
        f.write(f"  assign total = {len(w)};\n  always @(posedge ck) case (dir)\n" + ''.join(f"    {i}: pal <= 32'h{v:08X};\n" for i, v in enumerate(w)) + "    default: pal <= 32'd0;\n  endcase\nendmodule\n")
    os.makedirs(AQUI + '/camaleon', exist_ok=True)
    for a in ARCHIVOS: shutil.copyfile(f'{REPO}/src/{a}.v', f'{AQUI}/camaleon/{a}.v')
    print(len(w), 'palabras;', len(ARCHIVOS), 'archivos del chip copiados')
