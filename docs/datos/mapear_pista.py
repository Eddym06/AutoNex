"""Mapea la pista con el LiDAR mientras se empuja el carro a mano por una vuelta, con el USB conectado.

Usa el firmware normal del P4: $L (barrido), $T (encoder y rumbo del IMU). No mueve el motor.

  python mapear_pista.py descargar NOMBRE       baja lo que el P4 grabo en pista (sin reiniciarlo) y genera todo
  python mapear_pista.py grabar NOMBRE          reinicia el P4, graba por cable y genera los archivos
  python mapear_pista.py procesar NOMBRE.log    vuelve a generar los archivos de una grabacion

Genera NOMBRE.log (crudo), NOMBRE.json (poses y barridos), NOMBRE.csv (puntos en el mapa) y NOMBRE.svg (dibujo).
Marco del mapa: origen en el eje trasero al empezar, y hacia donde mira el carro, x a su derecha, en cm."""
import json
import math
import re
import sys
import time

CPM = 1964.0                 # cuentas del encoder por metro
LIDAR_FWD = -0.6             # LiDAR respecto al eje trasero (cm)
LIDAR_RIGHT = 0.7            # y respecto al centro del carro
BODY = (22.8, 3.0, 5.2, 6.6)  # LiDAR -> frente, atras, derecha, izquierda (cm)
MAX_S, STILL_S, MIN_PATH = 240.0, 12.0, 200.0


def own_body(a, d):
    f, r = math.cos(math.radians(a)), math.sin(math.radians(a))
    tl = (BODY[0] if f > 0 else BODY[1]) / abs(f) if abs(f) > 1e-3 else 1e6
    ts = (BODY[2] if r > 0 else BODY[3]) / abs(r) if abs(r) > 1e-3 else 1e6
    return d - min(tl, ts) <= 1.0 or (-45 <= a <= -33 and d <= 12.5)


def grabar(nombre):
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = "COM15", 115200, 0.1
    s.dtr = False
    s.rts = False
    s.open()
    s.rts = True
    s.dtr = s.dtr
    time.sleep(0.2)
    s.rts = False
    s.dtr = s.dtr
    print("Reiniciando: deja el carro QUIETO en el punto de salida...", flush=True)
    t0 = time.time()
    while time.time() - t0 < 10:
        s.read(8192)
    print("LISTO: empuja despacio y solo hacia adelante, una vuelta completa.", flush=True)
    chunks, buf, t0, last_move, first_enc, enc = [], b"", time.time(), None, None, 0
    while time.time() - t0 < MAX_S:
        data = s.read(8192)
        chunks.append(data)
        buf += data
        *lines, buf = buf.split(b"\n")
        for line in lines:
            if line.startswith(b"$T "):
                try:
                    t = json.loads(line[3:])
                except (ValueError, UnicodeDecodeError):
                    continue
                if first_enc is None:
                    first_enc = enc = t["enc"]
                if abs(t["enc"] - enc) > 5:
                    enc, last_move = t["enc"], time.time()
        if last_move and time.time() - last_move > STILL_S and abs(enc - first_enc) / CPM * 100 > MIN_PATH:
            break
    s.close()
    with open(nombre + ".log", "wb") as f:
        f.write(b"".join(chunks))
    print("Grabacion terminada.")
    procesar(nombre + ".log")


def descargar(nombre):
    """Pide al P4 la grabadora de la corrida ("D"). NO reinicia la placa: se perderia."""
    import serial
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = "COM15", 115200, 0.1
    s.dtr = False
    s.rts = False
    s.open()
    s.reset_input_buffer()
    s.write(b"D\n")
    buf, t0, quiet = b"", time.time(), time.time()
    while time.time() - t0 < 600 and time.time() - quiet < 8:
        data = s.read(65536)
        if data:
            buf += data
            quiet = time.time()
            if b"$R_FIN" in data or b"$R_FIN" in buf[-200:]:
                break
    s.close()
    with open(nombre + ".log", "wb") as f:
        f.write(buf)
    total = [int(x) for x in re.findall(rb"\$R_INI (\d+)", buf)]     # puede llegar pegada a otra linea
    got = sum(l.startswith(b"$R ") and l.rstrip().endswith(b"]") for l in buf.split(b"\n"))
    if not total:
        sys.exit("el P4 no respondio: esta en marcha, o no tiene el firmware con grabadora")
    print(f"barridos descargados: {got} de {total[0]}")
    if got < total[0]:
        print("faltan lineas: repite 'descargar', los datos siguen en el P4")
    if got:
        procesar_corridas(nombre)


def procesar_corridas(nombre):
    """Convierte las lineas $R en un mapa y un registro por corrida."""
    runs = {}
    for line in open(nombre + ".log", encoding="utf-8", errors="replace"):
        if not line.startswith("$R "):
            continue
        try:
            head, pts = line[3:].split("[", 1)
            k, run, t_ms, enc, yaw10, steer10, v_cmd, corners, flags = map(int, head.split())
            puntos = [(a / 10.0, d / 10.0) for a, d in json.loads("[" + pts)]
        except (ValueError, TypeError):
            continue
        runs.setdefault(run, []).append((k, t_ms, enc, yaw10 / 10.0, steer10 / 10.0, v_cmd, corners, flags, puntos))
    for run, filas in sorted(runs.items()):
        filas.sort()
        base = f"{nombre}_corrida{run}"
        with open(base + ".log", "w") as f:
            for k, t_ms, enc, yaw, steer, v_cmd, corners, flags, puntos in filas:
                f.write("$T " + json.dumps({"t": t_ms, "enc": enc, "yaw": yaw}) + "\n")
                f.write("$L " + json.dumps(puntos) + "\n")
        with open(base + "_mando.csv", "w") as f:
            f.write("t_ms,cuentas,rumbo_deg,volante_deg,velocidad_cm_s,esquinas,pose,manda_it,plan_it,en_seco\n")
            for k, t_ms, enc, yaw, steer, v_cmd, corners, flags, _ in filas:
                f.write(f"{t_ms},{enc},{yaw},{steer},{v_cmd},{corners},{flags & 1},{flags >> 1 & 1},{flags >> 2 & 1},{flags >> 3 & 1}\n")
        print(f"--- corrida {run}: {len(filas)} barridos, esquinas={filas[-1][6]}, "
              f"IT mando en {sum(f[7] >> 1 & 1 for f in filas)} barridos")
        procesar(base + ".log")
        camara_csv(nombre + ".log", base, filas)


def camara_csv(log, base, filas):
    """Lo que dijo la camara en cada barrido, y donde caen sus objetos en el mapa."""
    cam = {}
    for line in open(log, encoding="utf-8", errors="replace"):
        if line.startswith("$C "):
            try:
                head, objs = line[3:].split("[", 1)
                k, age, seq, orange, blue = map(int, head.split())
                cam[k] = (age, seq, orange, blue, json.loads("[" + objs))
            except (ValueError, TypeError):
                continue
    if not cam:
        return
    poses = json.load(open(base + ".json"))["barridos"]
    colores = {1: "rojo", 2: "verde", 3: "magenta"}
    vistos, con_linea, n_obj = 0, 0, 0
    with open(base + "_camara.csv", "w") as f:
        f.write("t_ms,edad_ms,secuencia,linea_naranja,linea_azul,color,rumbo_deg,distancia_cm,x_cm,y_cm\n")
        for i, fila in enumerate(filas):
            if fila[0] not in cam:
                continue
            age, seq, orange, blue, objs = cam[fila[0]]
            vistos += age < 1000
            con_linea += bool(orange or blue)
            base_row = f"{fila[1]},{age},{seq},{orange},{blue}"
            if not objs:
                f.write(base_row + ",,,,,\n")
            for color, bearing10, mm in objs:
                n_obj += 1
                x = y = ""
                if i < len(poses):
                    h = math.radians(poses[i]["rumbo_deg"])
                    g = h + math.radians(bearing10 / 10.0)
                    x = round(poses[i]["x_cm"] + 13.0 * math.sin(h) + mm / 10.0 * math.sin(g), 1)
                    y = round(poses[i]["y_cm"] + 13.0 * math.cos(h) + mm / 10.0 * math.cos(g), 1)
                f.write(f"{base_row},{colores.get(color, color)},{bearing10 / 10.0},{mm / 10.0},{x},{y}\n")
    print(f"camara: con datos frescos en {vistos} de {len(filas)} barridos, linea del piso en {con_linea}, objetos {n_obj}")


def procesar(log):
    nombre = log[:-4] if log.endswith(".log") else log
    scans, x, y, prev_enc, yaw0, pose, path = [], 0.0, 0.0, None, None, None, 0.0
    for line in open(log, encoding="utf-8", errors="replace"):
        try:
            if line.startswith("$T "):
                t = json.loads(line[3:])
                if yaw0 is None:
                    yaw0 = t["yaw"]
                h = t["yaw"] - yaw0
                if pose is not None:
                    h = pose[2] + (h - pose[2] + 180.0) % 360.0 - 180.0
                if prev_enc is not None:
                    ds = (t["enc"] - prev_enc) / CPM * 100.0
                    mid = math.radians(h if pose is None else (h + pose[2]) / 2.0)
                    x += ds * math.sin(mid)
                    y += ds * math.cos(mid)
                    path += abs(ds)
                prev_enc, pose = t["enc"], (x, y, h)
            elif line.startswith("$L ") and pose is not None:
                pts = [(a, d) for a, d in json.loads(line[3:]) if not own_body(a, d) and d < 450]
                scans.append({"x_cm": round(pose[0], 1), "y_cm": round(pose[1], 1),
                              "rumbo_deg": round(pose[2], 1), "puntos": pts})
        except (ValueError, KeyError, TypeError):
            continue
    if not scans:
        sys.exit("la grabacion no tiene barridos")
    world = []
    for i, sc in enumerate(scans):
        h = math.radians(sc["rumbo_deg"])
        lx = sc["x_cm"] + LIDAR_FWD * math.sin(h) + LIDAR_RIGHT * math.cos(h)
        ly = sc["y_cm"] + LIDAR_FWD * math.cos(h) - LIDAR_RIGHT * math.sin(h)
        for a, d in sc["puntos"]:
            g = h + math.radians(a)
            world.append((i, lx + d * math.sin(g), ly + d * math.cos(g)))

    xs, ys = sorted(p[1] for p in world), sorted(p[2] for p in world)
    q = lambda v, f: v[int(f * (len(v) - 1))]
    ancho, alto = q(xs, 0.99) - q(xs, 0.01), q(ys, 0.99) - q(ys, 0.01)
    fin = scans[-1]
    resumen = {"barridos": len(scans), "puntos": len(world), "recorrido_cm": round(path, 1),
               "giro_total_deg": fin["rumbo_deg"], "cierre_cm": round(math.hypot(fin["x_cm"], fin["y_cm"]), 1),
               "extension_x_cm": round(ancho, 1), "extension_y_cm": round(alto, 1)}
    with open(nombre + ".json", "w") as f:
        json.dump({"resumen": resumen, "barridos": scans}, f)
    with open(nombre + ".csv", "w") as f:
        f.write("barrido,x_cm,y_cm\n")
        f.writelines(f"{i},{px:.1f},{py:.1f}\n" for i, px, py in world)

    x0, x1 = min(q(xs, 0.002), -50) - 20, max(q(xs, 0.998), 50) + 20
    y0, y1 = min(q(ys, 0.002), -50) - 20, max(q(ys, 0.998), 50) + 20
    with open(nombre + ".svg", "w") as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0:.0f} {-y1:.0f} {x1 - x0:.0f} {y1 - y0:.0f}" width="900">\n')
        f.write(f'<rect x="{x0:.0f}" y="{-y1:.0f}" width="{x1 - x0:.0f}" height="{y1 - y0:.0f}" fill="white"/>\n')
        for _, px, py in world:
            if x0 <= px <= x1 and y0 <= py <= y1:
                f.write(f'<circle cx="{px:.1f}" cy="{-py:.1f}" r="0.7" fill="black" fill-opacity="0.35"/>\n')
        ruta = " ".join(f"{s['x_cm']},{-s['y_cm']}" for s in scans)
        f.write(f'<polyline points="{ruta}" fill="none" stroke="red" stroke-width="1.5"/>\n<circle r="3" fill="red"/>\n</svg>\n')
    print(json.dumps(resumen, indent=1))


if __name__ == "__main__":
    modos = {"grabar": grabar, "procesar": procesar, "descargar": descargar}
    if len(sys.argv) != 3 or sys.argv[1] not in modos:
        sys.exit(__doc__)
    modos[sys.argv[1]](sys.argv[2])
