"""Que ve el LiDAR en el frente, a partir de una captura de docs/bench/captura_t.ps1.

    python -I docs\\datos\\lidar_frente.py docs\\bench\\tof_A1.jsonl [-s 20]

El objetivo es cruzar el LiDAR con el ToF: el ToF mira al frente pero en un cono estrecho (25
grados) y a una altura concreta; el LiDAR barre 360 grados a la altura del disco. Si el LiDAR ve
un objeto a 40 cm en el frente y el ToF no lo ve, el problema es de punteria del ToF (o de altura),
no del objeto.

$L viene como  $L [[angulo, distancia_cm], ...]  con angulo 0 = frente y positivo = derecha.
No necesita el puerto: trabaja sobre el JSONL ya capturado.
"""
import argparse
import json
import os
import sys

import numpy as np


def leer(ruta):
    escaneos = []          # cada uno: lista de (angulo, cm)
    otras = 0
    with open(ruta, encoding="utf-8", errors="replace") as f:
        for linea in f:
            try:
                o = json.loads(linea)
            except json.JSONDecodeError:
                continue
            s = str(o.get("l", "")).strip()
            if not s.startswith("$L "):
                continue
            cuerpo = s[3:].strip()
            if not cuerpo.startswith("["):
                otras += 1
                continue
            try:
                pts = json.loads(cuerpo)
            except json.JSONDecodeError:
                otras += 1
                continue
            esc = []
            for p in pts:
                try:
                    a, d = float(p[0]), float(p[1])
                except (TypeError, ValueError, IndexError):
                    continue
                if d > 0:
                    esc.append((a, d))
            if esc:
                escaneos.append(esc)
    return escaneos, otras


def resumen_sector(escaneos, centro, media_ancho):
    """Distancias de los puntos del sector |angulo - centro| <= media_ancho, por escaneo."""
    por_escaneo = []
    for esc in escaneos:
        d = [dist for a, dist in esc if abs(a - centro) <= media_ancho]
        if d:
            por_escaneo.append(min(d))
    return np.array(por_escaneo, dtype=float) if por_escaneo else np.array([])


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("jsonl")
    ap.add_argument("-c", "--centro", type=float, default=0.0, help="angulo central del sector en grados (0 = frente)")
    ap.add_argument("-a", "--ancho", type=float, default=20.0, help="semi-ancho del sector en grados")
    ap.add_argument("-n", "--cerca-cm", type=float, default=50.0, help="se cuentan los escaneos con algo mas cerca que esto")
    args = ap.parse_args()

    if not os.path.exists(args.jsonl):
        sys.exit("no existe: %s" % args.jsonl)

    escaneos, otras = leer(args.jsonl)
    if not escaneos:
        sys.exit("no hay lineas $L con puntos en %s" % args.jsonl)

    todos = [(a, d) for esc in escaneos for a, d in esc]
    ang = np.array([a for a, _ in todos])
    dist = np.array([d for _, d in todos])
    n_puntos = len(todos)

    print("== LiDAR  %s" % os.path.basename(args.jsonl))
    print("   escaneos %d, puntos %d (%.1f por escaneo), lineas $L ilegibles %d"
          % (len(escaneos), n_puntos, n_puntos / len(escaneos), otras))
    print("   angulos %.1f..%.1f grados (0 = frente, positivo = derecha)" % (ang.min(), ang.max()))

    # El ToF mide en un cono estrecho del centro, asi que lo que importa es el sector frontal.
    sector = resumen_sector(escaneos, args.centro, args.ancho)
    if sector.size:
        print("   sector %.0f +-%.0f grados: %d escaneos con puntos; min %.0f cm, mediana %.0f cm, max %.0f cm"
              % (args.centro, args.ancho, sector.size, sector.min(), np.median(sector), sector.max()))
        cerca = int((sector <= args.cerca_cm).sum())
        print("   escaneos con algo a <= %.0f cm en ese sector: %d de %d (%.0f %%)"
              % (args.cerca_cm, cerca, sector.size, 100.0 * cerca / sector.size))
    else:
        print("   sector %.0f +-%.0f grados: SIN puntos (arco ciego o nada en el rango)" % (args.centro, args.ancho))

    # Donde esta lo mas cercano de cada escaneo: sirve para saber que objeto esta delante.
    cercanos = []
    for esc in escaneos:
        a, d = min(esc, key=lambda p: p[1])
        cercanos.append((a, d))
    ca = np.array([a for a, _ in cercanos])
    cd = np.array([d for _, d in cercanos])
    print("   punto mas cercano de cada escaneo: mediana %.1f cm a %.1f grados (min %.0f, max %.0f cm)"
          % (np.median(cd), np.median(ca), cd.min(), cd.max()))

    # Histograma fino del sector frontal, para ver si hay un objeto a una distancia concreta.
    if sector.size:
        lo = int(sector.min() // 10 * 10)
        hi = int(sector.max() // 10 * 10) + 10
        print("   histograma del sector (bandas de 10 cm):")
        bordes = np.arange(lo, hi + 10, 10)
        cuenta, _ = np.histogram(sector, bins=bordes)
        for a, b, c in zip(bordes[:-1], bordes[1:], cuenta):
            if c:
                print("     %3.0f-%3.0f cm  %3d  %5.1f %%  %s" % (a, b, c, 100.0 * c / sector.size, "#" * max(1, int(round(100.0 * c / sector.size / 2)))))

    # Franjas de 5 grados a cada lado del centro: asi se ve a que angulo esta el obstaculo.
    print("   distancia minima por franja de 5 grados alrededor del centro:")
    for ini in np.arange(-40, 40, 5.0):
        franja = [min(d for a, d in esc if ini <= a - args.centro < ini + 5.0)
                  for esc in escaneos if any(ini <= a - args.centro < ini + 5.0 for a, _ in esc)]
        if franja:
            print("     %5.0f..%5.0f grados  min %.0f cm  (n=%d)" % (ini, ini + 5, min(franja), len(franja)))


if __name__ == "__main__":
    main()
