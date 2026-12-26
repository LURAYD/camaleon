# Simula la placa completa y la compara, pregunta por pregunta, con el modelo de Python de Camaleon.
import os, subprocess, sys, time
from concurrent.futures import ProcessPoolExecutor
import generar, leer; from generar import AQUI
from examples.takeover import Board, Microcontroller, Receiver, SafetyChip, frame, ti_answer
from model.chip import ProtocolChip
FUENTES = ['prueba.v', 'placa.v', 'memoria_fpga.v', 'programa.v'] + [f'camaleon/{a}.v' for a in generar.ARCHIVOS]

def lin(i): b = lambda k: i >> k & 1; return i | (b(0) ^ b(1) ^ b(2) ^ b(4)) << 6 | (1 ^ b(1) ^ b(3) ^ b(4) ^ b(5)) << 7
def crc(x):
    for _ in range(8): x = x >> 1 ^ (0x8C if x & 1 else 0)
    return x
REGLAS = [ti_answer, lin, crc, lambda x: (3 * x + 37) & 255]

def compila(v='sim.vvp', **p):
    subprocess.run(['iverilog', '-g2012', '-DSIN_XILINX', '-s', 'prueba', '-o', v, *[f'-Pprueba.{k}={x}' for k, x in p.items()], *FUENTES], cwd=AQUI, check=True, stderr=subprocess.DEVNULL)

def simula(args, v='sim.vvp'):
    o = subprocess.run(['vvp', '-n', v, *args], cwd=AQUI, capture_output=True, text=True).stdout.split('\n')
    assert not any('ERROR' in l for l in o), o
    return [l.split() for l in o if l and l[0] != '#' and len(l.split()) == 7], [l for l in o if l.startswith('#')][-1]

def modelo(regla, turnos, bit=16):
    """El mismo ensayo en el modelo: [(hay microcontrolador, pregunta)] -> [(respuesta, quien)]"""
    c = ProtocolChip(); c.reset(); c.fsm.load_program(generar.programa()[0]); o = oe = 0
    for _ in range(4 * bit): o, oe = c.step(0x7FFFF)
    micro, rx, sale = Microcontroller(bit, REGLAS[regla]), Receiver(bit), []
    for hay, preg in turnos:
        w, got, cam = frame(preg, bit), None, False
        for t in range(SafetyChip.SLOT * bit):
            p8 = w[t] if t < len(w) else 1; m = micro.step(p8) if hay else 1; r = o & 1 if oe & 1 else m; cam |= oe & 1
            g = rx.step(r); got = got if g is None else g
            o, oe = c.step(0x7FCFF | p8 << 8 | r << 9)
        sale.append(('--' if got is None else 'XX' if got < 0 else f'{got:02X}', '-' if got is None else 'C' if cam else 'm'))
    return sale

def ensayo(caso):
    regla, oir = caso; dom = 256 if regla > 1 else 64; n = oir + 2 + dom
    L, pie = simula([f'+sw={0x0B | regla << 4:04x}', f'+hasta={n}', f'+oir={oir}'])
    L = L[:n]; assert len(L) == n and all(int(l[1]) == regla and l[0] == '0000' for l in L), (caso, len(L))
    assert [l[2] for l in L] == ['P'] * oir + ['Q'] * (2 + dom) and len({l[3] for l in L[oir + 2:]}) == dom
    igual = modelo(regla, [(l[2] == 'P', int(l[3], 16)) for l in L]) == [(l[4], l[5]) for l in L]
    fin = L[oir + 2:]; f = REGLAS[regla]
    bien = sum(l[4] == f'{f(int(l[3], 16)):02X}' for l in fin); nada = sum(l[4] == '--' for l in fin)
    return caso, igual, bien, dom - bien - nada, nada, {int(l[6], 16) for l in L if l[5] == 'C'}, pie.split('en_cable=')[1].split()[0], [' '.join(l) for l in L]

def historia(caso):
    """Los tres pasos a mano de README.md, con el interruptor SW1 abajo en el segundo."""
    nombre, sw = caso
    L, fin = simula([f'+sw={sw:04x}', '+quitar=36', '+hasta=102']); dif = None
    if nombre == 'con Camaleon':
        from examples.takeover import run
        b = Board(bit=16); run(b, 102); ref = [(f'{q:02X}', '--' if g is None else f'{g:02X}') for q, g in b.safety.log]
        dif = sum(a != b for a, b in zip([(l[3], l[4]) for l in L[:102]], ref)) + abs(len(ref) - 102)
    return f'{nombre}: {fin[2:]}' + ('' if dif is None else f' | preguntas distintas al modelo: {dif} de 102')

def seguidos(caso):
    """Varios ensayos sin parar, como con SW3 arriba. Devuelve las lineas para leer.py."""
    nombre, args = caso; L, _ = simula(args); return nombre, [' '.join(l) for l in L]

if __name__ == '__main__':
    t = time.time(); compila(); casos = [(0, 20), (0, 24), (0, 28), (0, 40), (1, 26), (2, 24), (2, 32), (3, 32), (3, 45)]
    with ProcessPoolExecutor(10) as ex:
        h = [ex.submit(historia, c) for c in (('con Camaleon', 0x0003), ('sin Camaleon', 0x0041), ('aparato que no sigue la regla', 0x0033))]; z = [ex.submit(seguidos, c) for c in (('Tres ensayos seguidos: 54, 55 y 8 preguntas oidas', ['+sw=000b', '+oir=54', '+hasta=315']), ('Microcontrolador externo por el conector JA', ['+sw=000f', '+oir=30', '+hasta=96']))]
        e = [ex.submit(ensayo, c) for c in sorted(casos, key=lambda c: -c[0])]
        for x in h: print(x.result())
        todo = []
        for (r, n), igual, b, m, s, lat, cable, L in (x.result() for x in e): todo += L + ['#']; assert igual, 'NO coincide con el modelo'; print(f'regla {r}, oyo {n:2d}: igual al modelo {igual} | bien {b}, mal {m}, callado {s} | ciclos {sorted(lat)}, en el cable {cable}')
    print('\nLa misma tabla que sacara leer.py con la placa:'); assert leer.analiza(todo, True) == 0
    for x in z: n, L = x.result(); print('\n----', n); assert leer.analiza(L, True) == 0
    os.remove(AQUI + '/sim.vvp'); print('s', round(time.time() - t, 1))
