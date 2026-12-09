"""Banco general del carro (P4 por USB, COM8). Uso: python -I banco_general.py <fase> [salida.jsonl]
Fases: servo | estatico | rampa <v cm/s> <dist cm>. Guarda todo lo que llega ($T, $L, $A, $R y logs) con la hora del PC."""
import json, sys, time, serial

PORT = 'COM8'

def abrir():
    s = serial.Serial(); s.port = PORT; s.baudrate = 115200; s.timeout = 0.05; s.dtr = False; s.rts = False; s.open()
    return s

def leer(s, seg, out, buf):
    fin = time.time() + seg
    while time.time() < fin:
        buf += s.read(4096)
        while b'\n' in buf:
            ln, buf = buf.split(b'\n', 1)
            t = ln.decode('utf-8', 'replace').strip()
            if t: out.append((time.time(), t))
    return buf

def guardar(out, fn):
    with open(fn, 'w', encoding='utf-8') as f:
        for ts, t in out: f.write(json.dumps({'pc': round(ts, 3), 'l': t}, ensure_ascii=False) + '\n')

if __name__ == '__main__':
    fase = sys.argv[1]; fn = sys.argv[-1] if sys.argv[-1].endswith('.jsonl') else f'banco_{fase}.jsonl'
    s = abrir(); out = []; buf = b''
    buf = leer(s, 1.0, out, buf)
    if fase == 'servo':
        t0 = time.time(); pos = [-32, 34]; i = 0
        while time.time() - t0 < 5.0:
            s.write(f'A {pos[i % 2]}\n'.encode()); i += 1
            buf = leer(s, 1.25, out, buf)
        s.write(b'A 0\n'); buf = leer(s, 1.5, out, buf)
    elif fase == 'estatico':
        buf = leer(s, float(sys.argv[2]) if len(sys.argv) > 3 else 12.0, out, buf)
    elif fase == 'rampa':
        v, d = sys.argv[2], sys.argv[3]
        aire = ' a' if len(sys.argv) > 4 and sys.argv[4] == 'a' else ''   # 'a': carro levantado, sin la guarda del ToF
        for intento in range(6):   # el ToF a veces da 0 (lectura invalida): se reintenta
            n0 = len(out)
            s.write(f'R {v} {d}{aire}\n'.encode()); buf = leer(s, 1.5, out, buf)
            if not any('NO ARRANCA' in t for _, t in out[n0:]): break
        buf = leer(s, 10.0, out, buf); s.write(b'S\n'); buf = leer(s, 1.0, out, buf)
    guardar(out, fn); print(fase, 'lineas', len(out), '->', fn)
