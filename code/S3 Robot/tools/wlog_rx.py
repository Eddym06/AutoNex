"""Receptor de los logs por WiFi del S3 (main/wlog.c): escucha UDP broadcast en el puerto 4444 y los imprime.
Uso: python wlog_rx.py [segundos]   (sin argumento, hasta Ctrl+C). El PC debe estar en la misma red que el S3."""
import socket
import sys
import time

secs = float(sys.argv[1]) if len(sys.argv) > 1 else None
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("", 4444))
s.settimeout(0.5)
t0 = time.time()
src = None
while secs is None or time.time() - t0 < secs:
    try:
        data, addr = s.recvfrom(2048)
    except socket.timeout:
        continue
    if addr[0] != src:
        src = addr[0]
        print(f"--- logs desde {src} ---", flush=True)
    sys.stdout.write(data.decode("utf-8", "replace"))
    sys.stdout.flush()
