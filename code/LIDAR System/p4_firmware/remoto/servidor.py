#!/usr/bin/env python3
"""Lado PC de la depuracion remota del P4 (solo libreria estandar + cloudflared).

    python servidor.py              tunel + logs del robot en vivo (dejar abierto)
    python servidor.py subir [bin]  cargar firmware (por defecto ../build/wro_p4.bin)
    python servidor.py reiniciar    reiniciar el P4
"""
import hashlib
import hmac
import re
import secrets
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
KEY_FILE = ROOT / "clave_remota.txt"
PENDING = HERE / "pendiente"
LOGS = HERE / "logs"
PORT = 8765
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def load_key():
    if not KEY_FILE.exists():
        KEY_FILE.write_text(secrets.token_hex(32) + "\n", encoding="ascii")
        print(f"Clave nueva en {KEY_FILE}\nPasasela a tu equipo en privado (no va en git).")
    return KEY_FILE.read_text(encoding="ascii").splitlines()[0].strip()


class Link:
    def __init__(self, key):
        self.key = key
        self.lock = threading.Lock()
        self.partial = ""
        self.last_post = 0.0
        self.last_t_shown = 0.0
        LOGS.mkdir(exist_ok=True)
        PENDING.mkdir(exist_ok=True)
        self.log_path = LOGS / time.strftime("p4_%Y%m%d_%H%M%S.log")
        self.log = self.log_path.open("a", encoding="utf-8")

    def feed(self, text):
        """Al archivo va todo; a la pantalla, $T una vez por segundo y sin $L."""
        with self.lock:
            now = time.time()
            if now - self.last_post > 15:
                print(f"--- robot conectado {time.strftime('%H:%M:%S')} ---")
            self.last_post = now
            *lines, self.partial = (self.partial + text).split("\n")
            for line in lines:
                line = ANSI.sub("", line).rstrip("\r")
                self.log.write(f"{time.strftime('%H:%M:%S')} {line}\n")
                if line.startswith("$L"):
                    continue
                if line.startswith("$T"):
                    if now - self.last_t_shown < 1:
                        continue
                    self.last_t_shown = now
                print(line, flush=True)
            self.log.flush()

    def command(self):
        with self.lock:
            if (PENDING / "reiniciar").exists():
                (PENDING / "reiniciar").unlink()
                return "REBOOT"
            fw = PENDING / "firmware.bin"
            if fw.exists():
                data = fw.read_bytes()
                fw.replace(PENDING / "enviado.bin")      # se ofrece una sola vez
                return f"OTA {len(data)} {hashlib.sha256(data).hexdigest()}"
            return ""


class Server(ThreadingHTTPServer):
    def handle_error(self, request, client_address):
        # Cloudflare corta conexiones ociosas: no es un fallo.
        if not isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):
            super().handle_error(request, client_address)


def make_handler(link):
    expected = f"Bearer {link.key}".encode()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        timeout = 60

        def log_message(self, *args):
            pass

        def reply(self, code, body=b"", close=False):
            self.send_response(code)
            self.send_header("Content-Length", str(len(body)))
            if close:
                self.send_header("Connection", "close")
                self.close_connection = True
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            got = self.headers.get("Authorization", "").encode("latin-1", "replace")
            return hmac.compare_digest(got, expected)

        def do_POST(self):
            if self.path != "/dev/log" or not self.authorized():
                return self.reply(404, close=True)
            n = int(self.headers.get("Content-Length", 0))
            if not 0 <= n <= 65536:
                return self.reply(413, close=True)
            link.feed(self.rfile.read(n).decode("utf-8", "replace"))
            self.reply(200, link.command().encode())

        def do_GET(self):
            fw = PENDING / "enviado.bin"
            if self.path != "/dev/fw" or not self.authorized() or not fw.exists():
                return self.reply(404, close=True)
            self.reply(200, fw.read_bytes())

    return Handler


def publish(key, url):
    """Deja la URL del tunel, firmada, donde el robot la busca."""
    topic = "autonex-" + hashlib.sha256(key.encode()).hexdigest()[:24]
    sig = hmac.new(key.encode(), url.encode(), hashlib.sha256).hexdigest()
    req = urllib.request.Request(f"https://ntfy.sh/{topic}", data=f"{url} {sig}".encode(), method="POST")
    urllib.request.urlopen(req, timeout=15).close()


def run_tunnel(key):
    exe = shutil.which("cloudflared")
    if not exe:
        sys.exit("No se encuentra cloudflared en el PATH")
    proc = subprocess.Popen([exe, "tunnel", "--no-autoupdate", "--url", f"http://127.0.0.1:{PORT}"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    state = {"url": None}

    def read():
        for line in proc.stdout:
            m = re.search(r"https://(?!api\.)[a-z0-9-]+\.trycloudflare\.com", line)
            if m and not state["url"]:
                state["url"] = m.group(0)

    def announce():
        while proc.poll() is None:
            if not state["url"]:
                time.sleep(1)
                continue
            try:
                publish(key, state["url"])
                print(f"Tunel publicado: {state['url']}", flush=True)
                time.sleep(20 * 60)
            except OSError as e:
                print(f"No se pudo publicar la direccion ({e}); reintento en 30 s")
                time.sleep(30)
        print("cloudflared se cerro: vuelve a arrancar el servidor")

    threading.Thread(target=read, daemon=True).start()
    threading.Thread(target=announce, daemon=True).start()
    return proc


def main(argv):
    cmd = argv[0] if argv else "servir"
    if cmd == "subir":
        src = Path(argv[1]) if len(argv) > 1 else ROOT / "build" / "wro_p4.bin"
        data = src.read_bytes()
        if data[:1] != b"\xe9":
            sys.exit(f"{src} no es una imagen de ESP32")
        if load_key().encode() not in data:
            sys.exit("Ese firmware se compilo sin esta clave: perderias el robot. Recompila y repite.")
        PENDING.mkdir(exist_ok=True)
        tmp = PENDING / "firmware.tmp"
        tmp.write_bytes(data)
        tmp.replace(PENDING / "firmware.bin")
        print(f"En cola: {src} ({len(data)} bytes). El servidor lo envia en cuanto el robot conecte.")
    elif cmd == "reiniciar":
        PENDING.mkdir(exist_ok=True)
        (PENDING / "reiniciar").touch()
        print("Reinicio en cola.")
    elif cmd in ("servir", "--sin-tunel"):
        key = load_key()
        link = Link(key)
        server = Server(("127.0.0.1", PORT), make_handler(link))
        proc = None if cmd == "--sin-tunel" else run_tunnel(key)
        print(f"Log completo en {link.log_path}\nCtrl+C para salir.", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if proc:
                proc.terminate()
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
