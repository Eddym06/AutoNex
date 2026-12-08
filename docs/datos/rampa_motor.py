"""Rampa de motor por la orden "M <pct>" del firmware. Graba orden, cuentas y velocidad."""
import json, sys, time, serial

CPM = 1964.0                                      # cuentas por metro, calibradas
s = serial.Serial(); s.port, s.baudrate, s.timeout = "COM15", 115200, 0.02
s.dtr = False; s.rts = False; s.open(); s.reset_input_buffer()
# (hasta_s, pct_inicial, pct_final)
perfil = [(2, 0, 0), (14, 20, 100), (18, 100, 100), (21, 100, 20), (23, 0, 0)]
rows, buf, last_tx, t0, prev, quieto = [], b"", 0.0, time.time(), 0.0, 0
try:
    while True:
        t = time.time() - t0
        ini = 0.0
        for fin, a, b in perfil:
            if t < fin:
                pct = a + (b - a) * (t - ini) / (fin - ini)
                break
            ini = fin
        else:
            break
        if time.time() - last_tx > 0.15:
            s.write(b"M %d\n" % round(pct) if pct > 0 else b"S\n")
            last_tx = time.time()
        buf += s.read(2048)
        *lines, buf = buf.split(b"\n")
        for l in lines:
            if l.startswith(b"$T "):
                try:
                    d = json.loads(l[3:])
                except (ValueError, UnicodeDecodeError):
                    continue
                rows.append((d["t"], d["cmd"], d["enc"]))
finally:
    for _ in range(3):
        s.write(b"S\n"); s.flush(); time.sleep(0.1)
    s.close()
if len(rows) < 20:
    sys.exit("sin telemetria suficiente")
out = []
for i in range(5, len(rows)):                      # velocidad sobre ventanas de 0,5 s
    dt = (rows[i][0] - rows[i - 5][0]) / 1000.0
    v = abs(rows[i][2] - rows[i - 5][2]) / CPM / dt
    out.append((rows[i][0] / 1000.0, rows[i][1], rows[i][2], v))
with open(sys.argv[1], "w") as f:
    f.write("t_s,orden_pct,cuentas,velocidad_m_s\n")
    f.writelines(f"{a:.2f},{b:.0f},{c},{d:.3f}\n" for a, b, c, d in out)
total = abs(rows[-1][2] - rows[0][2])
arr = next((o for o in out if o[3] > 0.05 and o[1] > 0), None)
tope = sorted(o[3] for o in out if o[1] >= 99)
print(f"cuentas totales={total}  muestras={len(rows)}")
print(f"empieza a girar con orden ~{arr[1]:.0f} %" if arr else "no llego a girar")
if tope:
    print(f"al 100 %: velocidad media={sum(tope[3:]) / len(tope[3:]):.3f} m/s  max={tope[-1]:.3f} m/s  (n={len(tope)})")
subida = [o for o in out if o[1] > 0]
i_max = max(range(len(subida)), key=lambda i: subida[i][1])
for objetivo in range(20, 101, 10):
    v = [o[3] for o in subida[:i_max + 40] if objetivo - 3 <= o[1] <= objetivo + 3]
    if v:
        print(f"  orden {objetivo:3d} %: {sum(v) / len(v):.2f} m/s")
