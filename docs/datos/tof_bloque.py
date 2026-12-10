"""Analisis de una prueba de distancia con el ToF del cerebro (VL53L0X/L1X).

Lee el JSONL que deja docs/bench/captura_t.ps1 (una linea por linea del puerto, con la hora
del PC) y se queda con las lineas `$T` para sacar las cifras del ToF:

    python -I docs\\datos\\tof_bloque.py docs\\bench\\tof_A_bloque16in.jsonl -n 406.4 -e "A: bloque a 16 in"

Por que existe: el banco del 9-dic dejo el ToF en duda (con el bloque delante 371 mm, sin el
bloque 412-419 mm con 20-25 % de lecturas invalidas, y al avanzar 27,6 cm la lectura no bajo).
Este script mide el bloque rojo de 10x5 cm a 16 in = 40,64 cm y dice si la lectura coincide,
si tiene sesgo o si hay dos poblaciones (bloque y fondo mezclados).

No necesita pyserial ni el puerto: el ToF se lee del JSONL ya capturado.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

# VL53L0X: cono de 25 grados (dato del fabricante, no medido aqui). A 40 cm el punto que ve
# el sensor tiene ~18 cm de diametro, o sea MAS que el bloque de 10x5 cm: parte de la luz
# vuelve del fondo. Por eso se mide tambien el fondo, no solo el bloque.
FOV_DEG = 25.0
BLOQUE_LARGO_MM = 100.0
BLOQUE_ANCHO_MM = 50.0
IN_MM = 25.4


def leer(ruta):
    """Devuelve listas de (t_ms, tof_ok, tof_mm) de las lineas $T."""
    t_ms, ok, mm = [], [], []

    def campos(d):
        for k in ("tof_ok", "tof_mm", "t"):
            if k not in d:
                return False
        return True

    n_lineas = n_t = 0
    with open(ruta, encoding="utf-8", errors="replace") as f:
        for linea in f:
            n_lineas += 1
            try:
                o = json.loads(linea)
            except json.JSONDecodeError:
                continue
            s = str(o.get("l", "")).strip()
            if not s.startswith("$T "):
                continue
            try:
                d = json.loads(s[3:])
            except json.JSONDecodeError:
                continue
            if not campos(d):
                continue
            n_t += 1
            t_ms.append(float(d["t"]))
            ok.append(int(d["tof_ok"]))
            mm.append(float(d["tof_mm"]))
    return np.array(t_ms), np.array(ok, dtype=int), np.array(mm), n_lineas, n_t


def histograma(v, ancho_mm=10.0, max_filas=14):
    """Histograma compacto (bins de ancho_mm) con el numero y el porcentaje."""
    lo = math.floor(v.min() / ancho_mm) * ancho_mm
    hi = math.ceil(v.max() / ancho_mm) * ancho_mm
    bordes = np.arange(lo, hi + ancho_mm, ancho_mm)
    if len(bordes) < 2:
        bordes = np.array([lo, lo + ancho_mm])
    cuenta, _ = np.histogram(v, bins=bordes)
    total = max(1, int(cuenta.sum()))
    filas = list(zip(bordes[:-1], bordes[1:], cuenta))
    if len(filas) > max_filas:  # quedarse con las bandas llenas y resumir el resto
        filas = sorted(filas, key=lambda r: r[2], reverse=True)[:max_filas]
        filas.sort(key=lambda r: r[0])
    out = []
    for a, b, c in filas:
        out.append((a, b, int(c), 100.0 * c / total))
    return out


def dos_poblaciones(v):
    """Si hay dos grupos separados por un hueco > 15 mm, los devuelve ordenados por tamano."""
    if len(v) < 12:
        return None
    s = np.sort(v)
    huecos = np.diff(s)
    i = int(np.argmax(huecos))
    if huecos[i] < 15.0:
        return None
    a, b = s[: i + 1], s[i + 1:]
    if len(b) < 3 or len(a) < 3:
        return None
    grupos = [a, b] if len(a) >= len(b) else [b, a]
    return [(float(g.mean()), 100.0 * len(g) / len(s), float(g.min()), float(g.max())) for g in grupos]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("jsonl", help="captura de docs/bench/captura_t.ps1")
    ap.add_argument("-n", "--nominal-mm", type=float, default=16 * IN_MM,
                    help="distancia real cara del sensor -> cara del bloque, en mm (16 in por defecto)")
    ap.add_argument("-e", "--etiqueta", default="", help="nombre de la fase (A, B, C...)")
    ap.add_argument("--sin-histograma", action="store_true")
    args = ap.parse_args()

    if not os.path.exists(args.jsonl):
        sys.exit("no existe: %s" % args.jsonl)

    t_ms, ok, mm, n_lineas, n_t = leer(args.jsonl)
    if n_t == 0:
        sys.exit("no hay lineas $T en %s (¿captura vacia, puerto equivocado o placa reiniciando?)" % args.jsonl)

    validas = mm[ok == 1]
    pct_validas = 100.0 * len(validas) / n_t
    dt = np.diff(t_ms) / 1000.0
    duracion = (t_ms[-1] - t_ms[0]) / 1000.0
    hz = (n_t - 1) / duracion if duracion > 0 else float("nan")
    hueco_max = float(dt.max()) if len(dt) else float("nan")

    etiqueta = (" [%s]" % args.etiqueta) if args.etiqueta else ""
    print("== ToF%s  %s" % (etiqueta, os.path.basename(args.jsonl)))
    print("   lineas totales %d, $T %d, duracion %.1f s, %.1f Hz, hueco maximo %.0f ms"
          % (n_lineas, n_t, duracion, hz, hueco_max * 1000))
    print("   nominal: %.1f mm (%.2f in)" % (args.nominal_mm, args.nominal_mm / IN_MM))

    resumen = {
        "jsonl": os.path.abspath(args.jsonl),
        "etiqueta": args.etiqueta,
        "nominal_mm": args.nominal_mm,
        "n_t": n_t,
        "duracion_s": round(duracion, 2),
        "hz": round(hz, 2),
        "hueco_max_ms": round(hueco_max * 1000.0, 1),
    }

    if len(validas) == 0:
        print("   SIN LECTURAS VALIDAS: todas las muestras traen tof_ok=0")
        resumen["veredicto"] = "sin lecturas validas"
        _guardar(args.jsonl, resumen)
        print("\n   veredicto: FALLA - el ToF no entrega ninguna distancia")
        return

    media = float(validas.mean())
    sd = float(validas.std(ddof=1)) if len(validas) > 1 else 0.0
    mediana = float(np.median(validas))
    p5, p95 = (float(x) for x in np.percentile(validas, [5, 95]))
    error = media - args.nominal_mm
    spot_mm = 2.0 * args.nominal_mm * math.tan(math.radians(FOV_DEG / 2.0))
    cobertura = (BLOQUE_LARGO_MM * BLOQUE_ANCHO_MM) / (math.pi * (spot_mm / 2.0) ** 2)

    print("   validas %d (%.1f %%), invalidas %d" % (len(validas), pct_validas, n_t - len(validas)))
    print("   media %.1f mm, sd %.1f mm, mediana %.1f mm, p5 %.1f, p95 %.1f, min %.0f, max %.0f"
          % (media, sd, mediana, p5, p95, validas.min(), validas.max()))
    print("   error contra el nominal: %+.1f mm (%+.1f %%)" % (error, 100.0 * error / args.nominal_mm))
    print("   cono de %.0f grados a esa distancia = punto de %.0f mm; el bloque cubre ~%.0f %% del area"
          % (FOV_DEG, spot_mm, 100.0 * min(1.0, cobertura)))

    grupos = None if args.sin_histograma else dos_poblaciones(validas)
    if grupos:
        print("   DOS POBLACIONES (hueco > 15 mm):")
        for g_media, g_pct, g_min, g_max in grupos:
            print("     grupo de %.1f mm (%.0f %% de las muestras, %.0f-%.0f mm)" % (g_media, g_pct, g_min, g_max))
        resumen["grupos"] = [{"media_mm": round(g[0], 1), "pct": round(g[1], 1),
                              "min_mm": round(g[2], 1), "max_mm": round(g[3], 1)} for g in grupos]

    if not args.sin_histograma:
        print("   histograma (bandas de 10 mm):")
        for a, b, c, pct in histograma(validas):
            barra = "#" * max(1, int(round(pct / 2.0))) if c else ""
            print("     %5.0f-%5.0f mm  %4d  %5.1f %%  %s" % (a, b, c, pct, barra))

    # ---- veredicto ----
    if pct_validas < 90.0:
        veredicto = "INESTABLE: %.0f %% de lecturas validas (<90 %%)" % pct_validas
    elif grupos:
        veredicto = "DOS POBLACIONES: la lectura mezcla dos distancias (bloque y fondo)"
    elif abs(error) <= 15.0:
        veredicto = "COINCIDE con el nominal (error %+.0f mm)" % error
    elif abs(error) <= 40.0:
        veredicto = "SESGO de %+.0f mm (fuera de ruido, dentro de 4 cm)" % error
    else:
        veredicto = "NO COINCIDE: %+.0f mm de error" % error

    if sd > 25.0 and not grupos:
        veredicto += "; ademas ruido alto (sd %.0f mm)" % sd

    resumen.update({
        "validas": int(len(validas)),
        "pct_validas": round(pct_validas, 1),
        "media_mm": round(media, 1),
        "sd_mm": round(sd, 1),
        "mediana_mm": round(mediana, 1),
        "p5_mm": round(p5, 1),
        "p95_mm": round(p95, 1),
        "min_mm": round(float(validas.min()), 1),
        "max_mm": round(float(validas.max()), 1),
        "error_mm": round(error, 1),
        "error_pct": round(100.0 * error / args.nominal_mm, 1),
        "spot_mm": round(spot_mm, 1),
        "cobertura_bloque_pct": round(100.0 * min(1.0, cobertura), 1),
        "veredicto": veredicto,
    })
    print("\n   veredicto: %s" % veredicto)
    print("\n   fila para el informe:")
    print("   | %s | %.1f | %d | %.0f %% | %.1f | %.1f | %+.1f | %s |"
          % (args.etiqueta or os.path.basename(args.jsonl), args.nominal_mm, len(validas),
             pct_validas, media, sd, error, veredicto))
    _guardar(args.jsonl, resumen)


def _guardar(jsonl, resumen):
    salida = os.path.splitext(jsonl)[0] + "_tof.json"
    with open(salida, "w", encoding="utf-8") as f:
        json.dump(resumen, f, ensure_ascii=False, indent=2)
        f.write("\n")
    print("   cifras en %s" % salida)


if __name__ == "__main__":
    main()
