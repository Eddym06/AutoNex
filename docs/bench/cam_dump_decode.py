"""Saca las imagenes de una captura de consola del firmware de diagnostico de la camara.

    python -I docs\\bench\\cam_dump_decode.py <captura.txt> [-o carpeta]

La captura es texto del puerto USB de la placa (cam_diag): los volcados vienen como

    ---JPEG <bytes>
    ...base64 en lineas de 320 caracteres...
    ---FIN-JPEG
    ---RGB565 <bytes>
    ...
    ---FIN-RGB565

De cada bloque guarda un .jpg o un .png (RGB565 -> RGB con PIL) en la carpeta de salida, y
escribe un resumen con el color medio y del centro del cuadro, que es lo que interesa para
decir si el rojo del objeto sale rojo.
"""
import argparse
import base64
import os
import sys

import numpy as np
from PIL import Image

MARCA_FIN = {"JPEG": "---FIN-JPEG", "RGB565": "---FIN-RGB565"}


def bloques(texto):
    """Devuelve [(etiqueta, bytes)] de cada volcado completo de la captura."""
    salida = []
    i = 0
    lineas = texto.splitlines()
    while i < len(lineas):
        ln = lineas[i].strip()
        if ln.startswith("---JPEG ") or ln.startswith("---RGB565 "):
            etiqueta, resto = ln[3:].split(" ", 1)
            esperado = int(resto)
            fin = MARCA_FIN[etiqueta]
            b64 = []
            i += 1
            while i < len(lineas) and lineas[i].strip() != fin:
                b64.append(lineas[i].strip())
                i += 1
            crudo = base64.b64decode("".join(b64), validate=False)
            salida.append((etiqueta, crudo, esperado))
        i += 1
    return salida


def rgb565_a_rgb(crudo, ancho, alto):
    """RGB565 con el byte alto primero -> array (alto, ancho, 3) uint8."""
    b = np.frombuffer(crudo, dtype=np.uint8)
    pares = b[: (b.size // 2) * 2].reshape(-1, 2).astype(np.uint16)
    v = (pares[:, 0] << 8) | pares[:, 1]
    r = ((v >> 11) & 0x1F) * 255 // 31
    g = ((v >> 5) & 0x3F) * 255 // 63
    bl = (v & 0x1F) * 255 // 31
    rgb = np.stack([r, g, bl], axis=1).astype(np.uint8)
    return rgb.reshape(alto, ancho, 3)


def resumen_color(rgb, etiqueta):
    alto, ancho, _ = rgb.shape
    centro = rgb[alto // 2 - 2: alto // 2 + 3, ancho // 2 - 2: ancho // 2 + 3].reshape(-1, 3).mean(axis=0)
    media = rgb.reshape(-1, 3).mean(axis=0)
    print("   %s %dx%d  media RGB (%.0f, %.0f, %.0f)  centro RGB (%.0f, %.0f, %.0f)"
          % (etiqueta, ancho, alto, media[0], media[1], media[2], centro[0], centro[1], centro[2]))
    return centro


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("captura")
    ap.add_argument("-o", "--salida", default=None)
    ap.add_argument("--ancho", type=int, default=160)
    ap.add_argument("--alto", type=int, default=120)
    args = ap.parse_args()

    if not os.path.exists(args.captura):
        sys.exit("no existe: %s" % args.captura)
    carpeta = args.salida or os.path.dirname(os.path.abspath(args.captura))
    base = os.path.splitext(os.path.basename(args.captura))[0]
    with open(args.captura, encoding="utf-8", errors="replace") as f:
        texto = f.read()

    bs = bloques(texto)
    if not bs:
        sys.exit("no hay volcados completos en %s" % args.captura)

    n_jpg = n_raw = 0
    for etiqueta, crudo, esperado in bs:
        if esperado and len(crudo) != esperado:
            print("   aviso: %s llego con %d de %d bytes" % (etiqueta, len(crudo), esperado))
        if etiqueta == "JPEG":
            n_jpg += 1
            salida = os.path.join(carpeta, "%s_%d.jpg" % (base, n_jpg))
            with open(salida, "wb") as f:
                f.write(crudo)
            img = Image.open(salida)
            print("   JPEG %dx%d -> %s" % (img.width, img.height, salida))
            rgb = np.asarray(img.convert("RGB"))
            resumen_color(rgb, "jpeg")
        else:
            n_raw += 1
            if len(crudo) != args.ancho * args.alto * 2:
                print("   aviso: RGB565 de %d bytes, se esperaban %d" % (len(crudo), args.ancho * args.alto * 2))
                continue
            rgb = rgb565_a_rgb(crudo, args.ancho, args.alto)
            salida = os.path.join(carpeta, "%s_rgb565_%d.png" % (base, n_raw))
            Image.fromarray(rgb).save(salida)
            print("   RGB565 %dx%d -> %s" % (args.ancho, args.alto, salida))
            centro = resumen_color(rgb, "rgb565")
            r, g, b = int(centro[0]), int(centro[1]), int(centro[2])
            if r > 1.4 * max(g, b):
                print("   el centro del cuadro es ROJO dominante")
            elif g > 1.4 * max(r, b):
                print("   el centro del cuadro es VERDE dominante")
            elif b > 1.4 * max(r, g):
                print("   el centro cuadro es AZUL dominante")
            else:
                print("   el centro no domina ningun canal (gris/neutro)")


if __name__ == "__main__":
    main()
