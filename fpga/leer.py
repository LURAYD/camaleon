# Lee por USB lo que mide la Basys 3, lo guarda y saca la tabla del paper.
#   python3 leer.py                  mide lo que digan los parametros
#   python3 leer.py 1                mide 1 minuto
#   python3 leer.py 10 esp32.txt     mide 10 minutos y lo guarda en otro archivo
#   python3 leer.py 0                no usa la placa, vuelve a sacar la tabla de lo guardado
#   python3 leer.py 0 results/trials.txt.xz     la tabla de los ensayos publicados
# ---------------- PARAMETROS ----------------
PUERTO = ''                # vacio = busca la placa. Si no la encuentra: '/dev/ttyUSB1' en Ubuntu, 'COM5' en Windows
MINUTOS = 10               # cuanto medir (Ctrl+C termina antes)
ARCHIVO = 'datos.txt'      # aqui queda todo lo medido, sin procesar. Usa otro para el ESP32
RELOJ_MHZ = 0              # 0 = el que anoto crear.tcl en salida/reloj.txt
# --------------------------------------------
import lzma, os, re, statistics, sys, time
from collections import defaultdict

TI = [bytes.fromhex(f) for f in ('FF0FF000 B040BF4F E919E616 A656A959 75857A8A 3ACA35C5 63936C9C 2CDC23D3 '
                                 'D222DD2D 9D6D9262 C434CB3B 8B7B8474 58A857A7 17E718E8 4EBE41B1 01F10EFE').split()]
def lin(i): b = lambda k: i >> k & 1; return i | (b(0) ^ b(1) ^ b(2) ^ b(4)) << 6 | (1 ^ b(1) ^ b(3) ^ b(4) ^ b(5)) << 7
def crc(x):
    for _ in range(8): x = x >> 1 ^ (0x8C if x & 1 else 0)
    return x
REGLAS = [('Watchdog de TI', lambda x: TI[x & 15][3 - (x >> 4)], 64), ('Identificador de LIN', lin, 64),
          ('CRC-8 de 1-Wire', crc, 256), ('Suma (no sigue la regla)', lambda x: (3 * x + 37) & 255, 256)]
LINEA = re.compile(r'^([0-9A-F]{4}) ([0-3]) ([PQ]) ([0-9A-F]{2}) ([0-9A-F]{2}|--|XX) ([Cm-]) ([0-9A-F]{4}|----)$')

def reloj():
    r = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'salida', 'reloj.txt')
    return RELOJ_MHZ or (int(open(r).read()) if os.path.exists(r) else 50)

def previsto(pares, corta=False):
    """Lo que debe hacer Camaleon tras oir esos pares (pregunta, respuesta): cuantos confirmaron lo aprendido.
    Con 8 o mas, reemplaza. corta: pausas de menos de 65536 ciclos, que LEARN toma como un pulso mas."""
    pulsos, faltan, base, confirma = 0, None, {}, 0
    for i, (q, a) in enumerate(pares):
        if faltan is None:                       # LEARN junta 32 pulsos del cable de preguntas...
            b = 1 | q << 2 | 1 << 10             # reposo, arranque, datos y parada
            pulsos += bin((b ^ b >> 1) & 0x3FF).count('1') - (i > 0 and not corta)
            if pulsos >= 32: faltan = 3          # ...y gasta una pregunta mas en medir y dos en reconocer el codigo
        elif faltan: faltan -= 1
        elif a is not None:
            v = q | 256 | a << 9                 # eliminacion, igual que la unidad del chip
            while v & 511 and (v & 511).bit_length() in base: v ^= base[(v & 511).bit_length()]
            if v & 511: base[(v & 511).bit_length()] = v
            elif v: return 0                     # contradiccion: ya no vuelve a confiar
            else: confirma += 1                  # ojo: una pregunta repetida tambien cuenta
    return confirma

def analiza(lineas, corta=False):
    """Separa los ensayos, descarta los incompletos y compara cada respuesta con la regla calculada aqui, no en la placa."""
    ensayos, rotas, ant = [], 0, None
    for l in lineas:
        l = l.strip()
        if not l or l[0] == '#': ant = None; continue
        m = LINEA.match(l)
        if not m: rotas += 1; ant = None; continue
        e, r, fase, q, a, quien, t = m.groups()
        if ant is None or (e, r) != ant[:2] or (fase == 'P' and ant[2] == 'Q'): ensayos.append([])
        ensayos[-1].append((int(r), fase, int(q, 16), None if a == '--' else -1 if a == 'XX' else int(a, 16), quien, None if t == '----' else int(t, 16))); ant = (e, r, fase)
    filas, t_cam, t_mic, malos, fuera = defaultdict(list), [], [], 0, 0
    for E in ensayos:
        r = E[0][0]; _, f, dom = REGLAS[r]; P = [x for x in E if x[1] == 'P']; Q = [x for x in E if x[1] == 'Q']
        if not P or len(Q) != dom + 2: malos += 1; continue
        fin = Q[2:]; assert len({x[2] for x in fin}) == dom
        oidas = {x[2] for x in P if x[3] is not None}; ok = [x[2] for x in fin if x[3] == f(x[2])]; calla = sum(x[3] is None for x in fin)
        real, prev = any(x[4] == 'C' for x in Q), previsto([(x[2], None if x[3] == -1 else x[3]) for x in P], corta) >= 8; fuera += real != prev
        filas[r, len(P)].append((real, len(ok), dom - len(ok) - calla, calla, len(set(ok) - oidas), len(oidas), prev))
        t_cam += [x[5] for x in Q if x[4] == 'C' and x[5] is not None]; t_mic += [x[5] for x in P if x[4] == 'm' and x[5] is not None]
    print(f'ensayos completos {sum(map(len, filas.values()))}, incompletos {malos}, lineas danadas {rotas}; no hicieron lo previsto {fuera}')
    for r, (nom, _, dom) in enumerate(REGLAS):
        F = {n: v for (x, n), v in sorted(filas.items()) if x == r}
        if not F: continue
        print(f'\n{nom}\n  oyo  distintas  ensayos  reemplazo  previsto   bien    mal  callado  bien y nunca oidas')
        for n, v in F.items():
            p = lambda k: 100 * sum(x[k] for x in v) / len(v) / dom
            print(f'  {n:3d}  {sum(x[5] for x in v) / len(v):9.1f}  {len(v):7d}  {100 * sum(x[0] for x in v) / len(v):7.0f} %  {100 * sum(x[6] for x in v) / len(v):6.0f} %  {p(1):5.1f}  {p(2):5.1f}  {p(3):7.1f}  {p(4):8.1f} %')
    print()
    for nom, t in (('Camaleon', t_cam), ('Microcontrolador', t_mic)):
        if t: print(f'{nom}: tarda entre {min(t)} y {max(t)} ciclos, mediana {statistics.median(t):g} = {statistics.median(t) / reloj():.2f} us ({len(t)} respuestas)')
    return fuera

def mide():
    import serial                          # en Ubuntu: sudo apt install python3-serial
    from serial.tools import list_ports
    # el chip USB de la placa (0403:6010) puede salir como dos puertos: el ultimo es el de los datos
    puerto = PUERTO or max((p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x0403, 0x6010)), key=lambda d: (len(d), d), default='')
    if not puerto: raise SystemExit('No veo la Basys 3 por USB. Revisa el cable y que este encendida.')
    print('Leyendo', puerto, 'durante', MINUTOS, 'minutos. No muevas los interruptores.')
    ini = time.time(); fin = ini + 60 * MINUTOS; n = 0
    with serial.Serial(puerto, 115200, timeout=1) as s, open(ARCHIVO, 'a', encoding='ascii') as f:
        s.reset_input_buffer(); s.readline(); f.write(time.strftime(f'# %Y-%m-%d %H:%M:%S, reloj de {reloj()} MHz\n'))
        try:
            while time.time() < fin:
                l = s.readline().decode('ascii', 'replace').strip()
                if l:
                    f.write(l.encode('ascii', 'replace').decode() + '\n'); n += 1
                    if n % 2000 == 0: print(n, 'preguntas', end='\r')
                elif not n and time.time() - ini > 5: raise SystemExit(f'Por {puerto} no llega nada. Carga la placa con hacer.sh, sube SW3 y SW1 y repite.')
        except KeyboardInterrupt: pass
    print(n, 'preguntas guardadas en', ARCHIVO)

if __name__ == '__main__':
    if len(sys.argv) > 1: MINUTOS = float(sys.argv[1])
    if len(sys.argv) > 2: ARCHIVO = sys.argv[2]
    if MINUTOS: mide()
    analiza((lzma.open if ARCHIVO.endswith('.xz') else open)(ARCHIVO, 'rt', encoding='ascii').read().split('\n'))
