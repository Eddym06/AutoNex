#!/usr/bin/env python
"""Panel AutoNex: backend local (FastAPI) para ver sensores, ajustar parametros, compilar y flashear.

    python panel.py            -> http://127.0.0.1:8765

Una sola conexion por placa. El backend es el dueno del puerto serie; el navegador solo habla con el
por HTTP/WebSocket. Escucha unicamente en 127.0.0.1 y rechaza peticiones de otros origenes.
"""
from __future__ import annotations

import asyncio
import html
import json
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

import params

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
STATIC = HERE / "static"
PROFILES = HERE / "perfiles"
PROFILES.mkdir(exist_ok=True)
HOST, PORT = "127.0.0.1", 8765
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

# --------------------------------------------------------------------------- proyectos compilables
PROJECTS = {
    "s3": dict(name="ESP32-S3 principal (cerebro)", dir="code/LIDAR System/s3_firmware", script="build.ps1", link="brain", sdkconfig="sdkconfig.s3",
               presets=[dict(id="def", name="Por defecto", args=[])]),
    "camdiag": dict(name="ESP32-S3 CAM (WiFi propio AutoNex-Cam)", dir="code/Cam Diag", script=None, link="cam",
                    presets=[dict(id="def", name="Por defecto", args=[])]),
    "cam": dict(name="Cámara delantera (S3 Robot)", dir="code/S3 Robot", script=None, link="cam",
                presets=[dict(id="def", name="Por defecto", args=[]),
                         dict(id="comp", name="Competición (UART, color estándar)", args=[
                             "-B", "build_comp", "--define-cache-entry", "SDKCONFIG=sdkconfig.comp",
                             "--define-cache-entry", "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.linkuart;sdkconfig.camstd;sdkconfig.wlog"])]),
    "vision": dict(name="Banco de visión (Vision System)", dir="code/Vision System", script=None, link="cam",
                   presets=[dict(id="def", name="Por defecto", args=[])]),
    "servo": dict(name="Banco de dirección (Servo Bench)", dir="code/Servo Bench", script="build.ps1", link="brain",
                  presets=[dict(id="def", name="Por defecto", args=[])]),
}

# Opciones de compilacion que se editan directamente en el sdkconfig del proyecto.
KCONFIG_OPTS = [
    dict(key="WRO_MOTORS_ENABLED", label="Motores habilitados", type="b", help="Apagado: el robot calcula pero no mueve las ruedas."),
    dict(key="WRO_MISSION_MODE", label="Corrida por defecto", type="e", options=params.MODES, help="Se puede cambiar luego sin compilar (modo en la pestaña Misión)."),
    dict(key="WRO_WEB_START_ENABLED", label="Permitir INICIAR desde la web", type="b"),
    dict(key="WRO_MOTOR_INVERT_LEFT", label="Invertir rueda izquierda", type="b"),
    dict(key="WRO_MOTOR_INVERT_RIGHT", label="Invertir rueda derecha", type="b"),
    dict(key="WRO_AXLE_ENCODER_INVERT", label="Invertir signo del encoder", type="b"),
    dict(key="WRO_TOF_OFFSET_MM", label="ToF: corrección de fábrica", type="i", unit="mm", help="El valor en caliente se calibra en la pestaña Sensores."),
    dict(key="WRO_START_GPIO", label="GPIO del botón START", type="i", help="-1 = sin botón."),
]


# --------------------------------------------------------------------------- ajustes del panel (se leen al compilar)
SETTINGS_FILE = HERE / "ajustes.json"
SETTINGS_DEFAULT = {"tof_enabled": False}       # el ToF viene apagado: se enciende con el interruptor de la tarjeta ToF


def settings_load() -> dict:
    try:
        return {**SETTINGS_DEFAULT, **json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))}
    except (OSError, ValueError):
        return dict(SETTINGS_DEFAULT)


def settings_save(values: dict) -> dict:
    cur = settings_load()
    cur.update({k: bool(v) for k, v in values.items() if k in SETTINGS_DEFAULT})
    SETTINGS_FILE.write_text(json.dumps(cur, indent=1), encoding="utf-8")
    return cur


def sdkconfig_for(project: str, preset_args: list[str]) -> Path:
    """El sdkconfig que usara este build: el de la variante (SDKCONFIG=...) o el del proyecto."""
    base = REPO / PROJECTS[project]["dir"]
    for a in preset_args:
        if a.startswith("SDKCONFIG="):
            return base / a.split("=", 1)[1]
    return base / PROJECTS[project].get("sdkconfig", "sdkconfig")


def sdkconfig_set_bool(path: Path, key: str, value: bool) -> bool:
    """Pone CONFIG_<key> en y/n. true si cambio algo. Si el archivo no existe aun, no hace nada (el defecto del Kconfig es n)."""
    if not path.exists():
        return False
    new = f"CONFIG_{key}=y" if value else f"# CONFIG_{key} is not set"
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    pat = re.compile(rf"^(CONFIG_{key}=|# CONFIG_{key} is not set)")
    for i, ln in enumerate(lines):
        if pat.match(ln):
            if ln == new:
                return False
            lines[i] = new
            break
    else:
        lines.append(new)                 # el simbolo aun no estaba en el archivo (build anterior al Kconfig nuevo)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return True


def idf_command(project: str, args: list[str]) -> list[str]:
    p = PROJECTS[project]
    base = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File"]
    if p["script"]:
        return base + [str(REPO / p["dir"] / p["script"])] + args
    return base + [str(REPO / "idf55.ps1"), p["dir"].replace("/", "\\")] + args


# --------------------------------------------------------------------------- hub de clientes web
class Hub:
    def __init__(self) -> None:
        self.loop: asyncio.AbstractEventLoop | None = None
        self.clients: set[asyncio.Queue] = set()

    def emit(self, msg: dict) -> None:
        """Seguro desde cualquier hilo."""
        if not self.loop:
            return
        data = json.dumps(msg, separators=(",", ":"))
        self.loop.call_soon_threadsafe(self._put, data)

    def _put(self, data: str) -> None:
        for q in list(self.clients):
            if q.qsize() > 200:          # cliente lento: se descarta lo viejo
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(data)


hub = Hub()


# --------------------------------------------------------------------------- enlaces serie
class Link:
    """Un puerto serie con hilo lector. `role`: brain | cam."""

    def __init__(self, role: str) -> None:
        self.role = role
        self.ser: serial.Serial | None = None
        self.port = ""
        self.demo: Demo | None = None
        self.thread: threading.Thread | None = None
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.tel: dict[str, Any] = {}
        self.tel_at = 0.0
        self.steer: dict[str, Any] = {}
        self.cfg_lines: dict[str, str] = {}     # KG / dump en curso
        self.cfg_collect = False
        self.rx_bytes = 0
        self.last_rx = 0.0
        self.buf = bytearray()

    # -- estado
    @property
    def connected(self) -> bool:
        return self.demo is not None or (self.ser is not None and self.ser.is_open)

    def status(self) -> dict:
        return dict(role=self.role, connected=self.connected, port="DEMO" if self.demo else self.port,
                    demo=self.demo is not None, age=round(time.time() - self.last_rx, 1) if self.last_rx else None,
                    bytes=self.rx_bytes)

    # -- conexion
    def open(self, port: str, baud: int = 115200) -> None:
        self.close()
        self.stop.clear()
        self.rx_bytes = 0
        self.tel = {}
        if port.upper() == "DEMO":
            self.demo = Demo(self)
            self.port = "DEMO"
            self.demo.start()
        else:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = port, baud, 0.05
            s.dtr = False            # no reiniciar la placa al abrir (USB-Serial-JTAG)
            s.rts = False
            s.open()
            self.ser = s
            self.port = port
            self.thread = threading.Thread(target=self._reader, daemon=True, name=f"rx-{self.role}")
            self.thread.start()
        hub.emit(dict(type="link", link=self.status()))
        self.log(f"Conectado a {self.status()['port']}")

    def close(self) -> None:
        self.stop.set()
        if self.demo:
            self.demo.halt()
            self.demo = None
        if self.ser:
            try:
                if self.role == "brain":
                    self.write("S")
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        if self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=1)
        self.thread = None
        hub.emit(dict(type="link", link=self.status()))

    # -- E/S
    def write(self, line: str) -> bool:
        if self.demo:
            self.demo.command(line)
            return True
        if not self.ser or not self.ser.is_open:
            return False
        try:
            with self.lock:
                self.ser.write((line + "\n").encode())
            return True
        except Exception as e:
            self.log(f"Error al escribir: {e}", "err")
            return False

    def log(self, text: str, level: str = "info") -> None:
        hub.emit(dict(type="log", src=self.role, level=level, text=text))

    def _reader(self) -> None:
        while not self.stop.is_set():
            try:
                data = self.ser.read(self.ser.in_waiting or 1) if self.ser else b""
            except Exception as e:
                self.log(f"Puerto perdido: {e}", "err")
                break
            if not data:
                continue
            self.rx_bytes += len(data)
            self.last_rx = time.time()
            self.buf += data
            while (i := self.buf.find(b"\n")) >= 0:
                raw = bytes(self.buf[:i])
                del self.buf[: i + 1]
                self.feed(raw.decode("utf-8", "replace").rstrip("\r"))
            if len(self.buf) > 65536:
                self.buf.clear()
        if not self.stop.is_set():
            try:
                if self.ser:
                    self.ser.close()                 # si no, Windows deja el COM bloqueado y no se puede reconectar
            except Exception:
                pass
            self.ser = None
            hub.emit(dict(type="link", link=self.status()))

    # -- interpretacion de lineas
    def feed(self, line: str) -> None:
        self.last_rx = time.time()
        line = ANSI.sub("", line)
        if line.startswith("$T "):
            try:
                self.tel = json.loads(line[3:])
                self.tel_at = time.time()
            except ValueError:
                pass
        elif line.startswith("$L "):
            try:
                pts = json.loads(line[3:])
                hub.emit(dict(type="scan", pts=pts))
            except ValueError:
                pass
        elif line.startswith("$P ") or line.startswith("$A "):
            try:
                self.steer.update(json.loads(line[3:]))
                self.steer["at"] = time.time()
            except ValueError:
                pass
        elif line.startswith("$C ") or line.startswith("$K "):
            k, _, v = line[3:].partition(" ")
            self.cfg_lines[k] = v.strip()
        elif line.startswith("$C_END") or line.startswith("$K_END"):
            hub.emit(dict(type="cfg", target="brain", values=self.cfg_lines, overrides=line.startswith("$K_END")))
            self.cfg_lines = {}
        elif line.startswith(("$K_OK", "$K_ERR", "$K_SAVED", "$K_CLEARED", "$I", "$Z", "$F")):
            hub.emit(dict(type="ack", text=line))
        elif line.startswith("$"):
            pass                                    # $R / $R_INI ... (rampa del banco): no se usa aqui
        elif line.strip():
            if self.role == "cam" and self.cfg_collect:
                m = re.match(r"^([A-Za-z_][\w.]*) (\S+)$", line.strip())
                if m:
                    self.cfg_lines[m.group(1)] = m.group(2)
                    return
            self.log(line)

    def snapshot(self) -> dict:
        t = self.tel
        age = time.time() - self.tel_at if self.tel_at else None
        return dict(tel=t, age=None if age is None else round(age, 2), steer=self.steer)


brain = Link("brain")
cam = Link("cam")
LINKS = {"brain": brain, "cam": cam}


# --------------------------------------------------------------------------- robot simulado
class Demo:
    """Robot simulado en una arena de 3 x 3 m: mismo protocolo que el firmware real."""

    def __init__(self, link: Link) -> None:
        self.link = link
        self.stop = threading.Event()
        self.x, self.y, self.th = 150.0, 60.0, 0.0       # cm, rumbo (rad) 0 = +y
        self.pct = 0.0
        self.pct_at = 0.0
        self.goal = 0.0
        self.deg = 0.0
        self.enc = 0
        self.speed = 0.0
        self.yaw = 0.0
        self.tof_off = 0
        self.tof_en = 1 if settings_load()["tof_enabled"] else 0     # como el firmware: compilado con el ToF o sin el
        self.bias = 0.021
        self.lid_rev = 0
        self.mode = 0
        self.over: dict[str, str] = {}
        self.cfg = {k: str(v) for k, v in params.defaults("brain").items()}
        self.cfg.update({"tof_enabled": "true", "it_enabled": "true", "race_enabled": "true", "planner.plan_enabled": "true",
                         "lap_memory_enabled": "true", "sidestep_enabled": "true", "odometry_enabled": "true", "arena_enabled": "true",
                         "turnaround_enabled": "true", "planner.enforce_color_side": "true", "parking_enabled": "false",
                         "start_in_lot": "false", "park_ackermann": "true", "park_search_speed_cm_s": "20", "park_lane_w_cm": "30",
                         "park_search_max_cm": "900", "auto_lot_side_cm": "20", "auto_lot_front_cm": "30", "auto_lot_rear_cm": "30",
                         "auto_spot_refreshes": "3", "planner.lidar_forward_cm": "9", "planner.camera_forward_cm": "20",
                         "planner.steer_soft_deg": "20", "tof_max_cm": "200", "odom.wheel_diameter_cm": "5.6",
                         "odom.track_width_cm": "11.5", "odom.left_scale": "1", "odom.right_scale": "1"})
        self.camcfg = {k: ("true" if v is True else "false" if v is False else str(v)) for k, v in params.defaults("cam").items()}
        self.obstacles = [(60, 170, 4), (240, 110, 4), (200, 240, 4)]
        self.target_wall = 90.0
        self.thread = threading.Thread(target=self.run, daemon=True, name="demo")

    def start(self) -> None:
        self.thread.start()

    def halt(self) -> None:
        self.stop.set()

    # -- comandos (igual que el firmware)
    def command(self, line: str) -> None:
        c = line[:1].upper()
        a = line[1:].strip()
        if self.link.role == "cam":
            self.cam_command(line)
            return
        try:
            if c == "M":
                self.pct = max(-100.0, min(100.0, float(a)))
                self.pct_at = time.time()
            elif c in "SX":
                self.pct = 0.0
            elif c == "A":
                self.goal = max(-30.0, min(29.0, float(a)))
            elif c == "I":
                self.yaw = 0.0
                self.bias = random.uniform(-0.05, 0.05)
                self.link.feed(f"$I bias={self.bias:.3f}")
            elif c == "B":
                pass                                  # prueba del boton START: el robot simulado no tiene boton
            elif c == "Z":
                self.lid_rev = 0
                self.link.feed("$Z ok")
            elif c == "F":
                self.tof_off = int(float(a))
                self.link.feed(f"$F {self.tof_off}")
            elif c == "O":
                self.mode = int(a)
            elif c == "P":
                self.link.feed('$P {"t":%d,"goal":%.1f,"ok":1,"pos":%d,"deg":%.1f}' % (time.time() * 1000, self.goal, 387 + self.deg * 2.7, self.deg))
            elif c == "K":
                sub = a[:1].upper() if a else ""
                if sub == "G":
                    for k, v in self.cfg.items():
                        self.link.feed(f"$C {k} {v}")
                    self.link.feed("$C_END")
                elif sub == "D":
                    for k, v in self.over.items():
                        self.link.feed(f"$K {k} {v}")
                    self.link.feed("$K_END")
                elif sub in "SC" and len(a) == 1:
                    if sub == "C":
                        self.over.clear()
                    self.link.feed("$K_SAVED" if sub == "S" else "$K_CLEARED")
                else:
                    k, _, v = a.partition(" ")
                    if k in self.cfg:
                        self.cfg[k] = v
                        self.over[k] = v
                        self.link.feed(f"$K_OK {k} {v}")
                    else:
                        self.link.feed(f"$K_ERR {k} {v}")
        except ValueError:
            pass

    def cam_command(self, line: str) -> None:
        parts = line.split()
        if not parts:
            return
        if parts[0] == "set" and len(parts) == 3 and parts[1] in self.camcfg:
            self.camcfg[parts[1]] = parts[2]
        elif parts[0] == "dump":
            for k, v in self.camcfg.items():
                self.link.feed(f"{k} {v}")
            self.link.feed("# fin")
        elif parts[0] == "defaults":
            self.camcfg = {k: ("true" if v is True else "false" if v is False else str(v)) for k, v in params.defaults("cam").items()}

    # -- fisica y sensores
    def raycast(self, ang_deg: float) -> float:
        a = self.th + math.radians(ang_deg)
        dx, dy = math.sin(a), math.cos(a)
        best = 600.0
        for wall, val, lo in ((dx, 300 - self.x, 0), (-dx, self.x, 0), (dy, 300 - self.y, 1), (-dy, self.y, 1)):
            if wall > 1e-6:
                best = min(best, val / wall)
        for ox, oy, r in self.obstacles:
            fx, fy = ox - self.x, oy - self.y
            t = fx * dx + fy * dy
            if t > 0:
                d2 = fx * fx + fy * fy - t * t
                if d2 < r * r:
                    best = min(best, t - math.sqrt(r * r - d2))
        return best

    def run(self) -> None:
        last = time.time()
        n = 0
        while not self.stop.wait(0.05):
            now = time.time()
            dt = now - last
            last = now
            if now - self.pct_at > 0.6:
                self.pct = 0.0
            target_v = self.pct * 1.35
            self.speed += (target_v - self.speed) * min(1.0, dt * 4)
            self.deg += max(-60 * dt, min(60 * dt, self.goal - self.deg))
            v = self.speed
            self.enc += int(v * dt * 40)
            wb = 16.3
            if abs(self.deg) > 0.2:
                self.th += v * dt / wb * math.tan(math.radians(self.deg))
            self.x += math.sin(self.th) * v * dt
            self.y += math.cos(self.th) * v * dt
            if not (12 < self.x < 288 and 12 < self.y < 288):
                self.x = min(288, max(12, self.x))
                self.y = min(288, max(12, self.y))
                self.speed = 0.0
            self.yaw += math.degrees(v * dt / wb * math.tan(math.radians(self.deg))) if abs(self.deg) > 0.2 else 0.0
            n += 1
            if n % 2 == 0:                               # 10 Hz
                tof = min(2000.0, self.raycast(0) * 10 - 90) + random.gauss(0, 2) + self.tof_off
                tel = dict(t=int(now * 1000), enc_ok=1, enc=self.enc, cps=self.speed * 40, deg=self.enc / 40.0, dist_mm=self.enc / 4.0,
                           speed_cm_s=round(self.speed, 1), cmd=round(self.pct), imu_n=int(now * 100) % 100000, imu_err=0,
                           dps=round(random.gauss(0, 0.04) + math.degrees(v / wb * math.tan(math.radians(self.deg))) if abs(self.deg) > .2 else random.gauss(0, 0.04), 2),
                           acc_ok=1, ax=round(random.gauss(0, 0.004), 3), ay=round(random.gauss(0, 0.004), 3), az=round(1 + random.gauss(0, 0.004), 3),
                           tof_en=self.tof_en, tof_ok=1 if (self.tof_en and tof < 1200) else 0, tof_mm=int(max(0, tof)), tof_off=self.tof_off, yaw=round(self.yaw, 1), bias=round(self.bias, 3),
                           lid_raw=0, lid_pk=int(now * 80) % 99999, lid_chk=0, lid_rev=self.lid_rev, lid_pts=360 * self.lid_rev,
                           cam_ok=1, cam_bytes=int(now * 4000) % 10**8, cam_lost=0, btn=0, btn_n=0, btn_test=0)
                self.link.feed("$T " + json.dumps(tel))
            if n % 2 == 1:
                self.link.feed("$P " + json.dumps(dict(t=int(now * 1000), goal=self.goal, ok=1, pos=int(387 + self.deg * 2.7), deg=round(self.deg, 1))))
            if n % 4 == 0:                               # 5 Hz de barrido
                self.lid_rev += 1
                pts = []
                for k in range(0, 360, 3):
                    d = self.raycast(k) + random.gauss(0, 0.5)
                    if 6 < d < 600:
                        pts.append([round(k if k <= 180 else k - 360, 1), round(d)])
                self.link.feed("$L " + json.dumps(pts))


# --------------------------------------------------------------------------- compilacion y flasheo
class Build:
    def __init__(self) -> None:
        self.proc: subprocess.Popen | None = None
        self.busy = False
        self.info: dict[str, Any] = {}
        self.history = deque(maxlen=400)

    def emit(self, **kw) -> None:
        hub.emit(dict(type="build", **kw))

    def start(self, project: str, action: str, preset: str, port: str | None, reconnect: bool) -> None:
        if self.busy:
            raise HTTPException(409, "Ya hay una compilación en curso")
        p = PROJECTS.get(project)
        if not p:
            raise HTTPException(404, "Proyecto desconocido")
        pr = next((x for x in p["presets"] if x["id"] == preset), p["presets"][0])
        if action in ("flash", "build_flash", "app_flash") and not port:
            raise HTTPException(400, "Elige un puerto para flashear")
        self.busy = True
        self.history.clear()
        if p["link"] == "brain" and project == "s3" and action in ("build", "build_flash", "app_flash", "reconfigure"):
            tof = settings_load()["tof_enabled"]
            changed = sdkconfig_set_bool(sdkconfig_for(project, pr["args"]), "WRO_TOF_ENABLED", tof)
            self.emit(phase="info", line=f"ToF {'ACTIVADO' if tof else 'desactivado'} en este build (interruptor del panel)" + (" · sdkconfig actualizado" if changed else ""))
        threading.Thread(target=self._run, args=(project, action, pr, port, reconnect), daemon=True, name="build").start()

    def stop(self) -> None:
        if self.proc and self.proc.poll() is None:
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(self.proc.pid)], capture_output=True)

    def _run(self, project: str, action: str, pr: dict, port: str | None, reconnect: bool) -> None:
        t0 = time.time()
        steps = {"build": [["build"]], "flash": [["flash"]], "build_flash": [["flash"]],      # idf.py flash ya compila
                 "app_flash": [["app-flash"]], "clean": [["fullclean"]], "reconfigure": [["reconfigure"]]}[action]
        released = []
        try:
            if action in ("flash", "build_flash", "app_flash"):
                for link in LINKS.values():            # el puerto debe quedar libre
                    if link.connected and not link.demo and link.port.upper() == (port or "").upper():
                        released.append((link, link.port))
                        link.close()
                if released:
                    self.emit(phase="info", line=f"Puerto {port} liberado para flashear")
            code = 0
            for st in steps:
                args = list(pr["args"]) + (["-p", port] if port and st[0] in ("flash", "app-flash") else []) + st
                cmd = idf_command(project, args)
                self.emit(phase="start", project=project, action=action, line="> " + " ".join(args))
                self.proc = subprocess.Popen(cmd, cwd=str(REPO), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
                for raw in iter(self.proc.stdout.readline, b""):
                    line = ANSI.sub("", raw.decode("utf-8", "replace")).rstrip()
                    if not line:
                        continue
                    m = re.match(r"\[(\d+)/(\d+)\]", line)
                    self.history.append(line)
                    self.emit(phase="line", line=line, **({"done": int(m.group(1)), "total": int(m.group(2))} if m else {}))
                code = self.proc.wait()
                if code:
                    break
            ok = code == 0
            self.info = dict(project=project, action=action, ok=ok, seconds=round(time.time() - t0, 1), at=time.time())
            self.emit(phase="end", ok=ok, seconds=self.info["seconds"], code=code)
        except Exception as e:
            self.emit(phase="end", ok=False, line=str(e), seconds=round(time.time() - t0, 1), code=-1)
        finally:
            self.busy = False
            if reconnect and released:
                time.sleep(2.0)                        # el USB se vuelve a enumerar tras el reinicio
                for link, p in released:
                    for _ in range(10):
                        try:
                            link.open(p)
                            break
                        except Exception:
                            time.sleep(1.0)


build = Build()


def kconfig_path(project: str) -> Path:
    return REPO / PROJECTS[project]["dir"] / PROJECTS[project].get("sdkconfig", "sdkconfig")


def kconfig_read(project: str) -> dict:
    path = kconfig_path(project)
    vals: dict[str, Any] = {}
    if not path.exists():
        return vals
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = re.match(r"^CONFIG_(\w+)=(.*)$", line)
        if m:
            v = m.group(2).strip('"')
            vals[m.group(1)] = True if v == "y" else int(v) if re.fullmatch(r"-?\d+", v) else v
            continue
        m = re.match(r"^# CONFIG_(\w+) is not set", line)
        if m:
            vals[m.group(1)] = False
    return vals


def kconfig_write(project: str, changes: dict) -> list[str]:
    path = kconfig_path(project)
    if not path.exists():
        raise HTTPException(409, "Aún no hay sdkconfig: compila una vez el proyecto para generarlo")
    types = {o["key"]: o["type"] for o in KCONFIG_OPTS}
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    done = []
    for key, val in changes.items():
        if key not in types:
            raise HTTPException(400, f"Opción no permitida: {key}")
        if types[key] == "b":
            new = f"CONFIG_{key}=y" if val else f"# CONFIG_{key} is not set"
        else:
            try:
                new = f"CONFIG_{key}={int(val)}"
            except (TypeError, ValueError):
                raise HTTPException(400, f"Valor no válido para {key}")
        pat = re.compile(rf"^(CONFIG_{key}=|# CONFIG_{key} is not set)")
        hit = False
        for i, ln in enumerate(lines):
            if pat.match(ln):
                if ln != new:
                    lines[i] = new
                    done.append(new)
                hit = True
                break
        if not hit:
            raise HTTPException(404, f"{key} no existe en este proyecto")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return done


# --------------------------------------------------------------------------- calibracion del volante
CAL_KEYS = {
    "CENTER_POS": (0, 1023), "LEFT_POS": (0, 1023), "RIGHT_POS": (0, 1023),
    "LEFT_DEG": (5, 45), "RIGHT_DEG": (5, 45), "LEFT_DEADBAND": (0, 60), "RIGHT_DEADBAND": (0, 60),
}
CAL_FILES = [
    ("steering_cal.h", REPO / "code/LIDAR System/p4_firmware/main/steering_cal.h", "define"),
    ("s3_firmware/sdkconfig.defaults", REPO / "code/LIDAR System/s3_firmware/sdkconfig.defaults", "kconfig"),
]


def parse_cal(text: str) -> dict[str, int]:
    out: dict[str, int] = {}
    for m in re.finditer(r"^CONFIG_WRO_SERVO_(\w+)=(-?\d+)\s*$", text, re.M):
        k, v = m.group(1), int(m.group(2))
        if k not in CAL_KEYS:
            continue
        lo, hi = CAL_KEYS[k]
        if v < 0 and k.endswith("_POS"):
            raise HTTPException(400, f"{k} = {v}: falta medir ese lado en el banco; no se aplica nada")
        if not lo <= v <= hi:
            raise HTTPException(400, f"{k} = {v} fuera de rango ({lo}..{hi})")
        out[k] = v
    if not out:
        raise HTTPException(400, "No hay ninguna línea CONFIG_WRO_SERVO_*= en el texto")
    if {"LEFT_POS", "CENTER_POS", "RIGHT_POS"} <= out.keys():
        a, c, b = out["LEFT_POS"], out["CENTER_POS"], out["RIGHT_POS"]
        if not (a < c < b or a > c > b):
            raise HTTPException(400, f"Los topes no rodean al centro (izq {a}, centro {c}, der {b})")
    return out


def apply_cal(values: dict[str, int]) -> list[dict]:
    report = []
    for name, path, kind in CAL_FILES:
        if not path.exists():
            continue
        text = path.read_text(encoding="utf-8")
        changed = []
        for k, v in values.items():
            full = f"CONFIG_WRO_SERVO_{k}"
            pat = re.compile(rf"^#define {full} (-?\d+)\s*$" if kind == "define" else rf"^{full}=(-?\d+)\s*$", re.M)
            m = pat.search(text)
            new = f"#define {full} {v}" if kind == "define" else f"{full}={v}"
            if not m:
                continue
            if int(m.group(1)) != v:
                changed.append(f"{k}: {m.group(1)} → {v}")
                text = pat.sub(new, text, count=1)
        if changed:
            path.write_text(text, encoding="utf-8", newline="")
        report.append(dict(file=name, changed=changed))
    return report


# --------------------------------------------------------------------------- aplicacion web
from contextlib import asynccontextmanager


@asynccontextmanager
async def lifespan(_: FastAPI):
    hub.loop = asyncio.get_running_loop()
    task = asyncio.create_task(ticker())
    yield
    task.cancel()
    for link in LINKS.values():
        link.close()


app = FastAPI(title="Panel AutoNex", docs_url=None, redoc_url=None, lifespan=lifespan)
ALLOWED_HOSTS = {f"127.0.0.1:{PORT}", f"localhost:{PORT}"}


@app.middleware("http")
async def guard(request: Request, call_next):
    host = request.headers.get("host", "")
    origin = request.headers.get("origin")
    if host not in ALLOWED_HOSTS:
        return JSONResponse({"error": "host no permitido"}, status_code=403)
    if origin and request.method != "GET" and origin.split("://", 1)[-1] not in ALLOWED_HOSTS:
        return JSONResponse({"error": "origen no permitido"}, status_code=403)
    resp = await call_next(request)
    resp.headers["Cache-Control"] = "no-store"
    return resp




async def ticker() -> None:
    """Telemetria a 20 Hz, aunque el robot hable mas rapido; y consulta de la posicion del volante."""
    n = 0
    while True:
        await asyncio.sleep(0.05)
        n += 1
        if hub.clients:
            hub.emit(dict(type="tel", brain=brain.snapshot(), cam=dict(age=round(time.time() - cam.last_rx, 1) if cam.last_rx else None)))
        if n % 5 == 0 and brain.connected and not build.busy:
            brain.write("P")                         # posicion real del servo (hasta 4 Hz utiles)
        if n % 40 == 0 and hub.clients:
            hub.emit(dict(type="links", brain=brain.status(), cam=cam.status()))


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC / "index.html")


# -- simulador (code/simulator): el que recibe las mejoras. Se ensambla en un solo HTML y se sirve desde aqui.
SIM_DIR = REPO / "code/simulator"
SIM_OUT = HERE / ".cache" / "simulador.html"
sim_state: dict[str, Any] = dict(error=None, built_at=None, building=False)
sim_lock = threading.Lock()


def sim_sources_mtime() -> float:
    files = list((SIM_DIR / "web").glob("*.js")) + list((SIM_DIR / "web").glob("*.html")) + list((SIM_DIR / "web").glob("wro_core.*"))
    files += [SIM_DIR / "build_simulator.py"] + list((SIM_DIR / "wasm").glob("*.py"))
    return max((f.stat().st_mtime for f in files if f.exists()), default=0.0)


def sim_stale() -> bool:
    return not SIM_OUT.exists() or SIM_OUT.stat().st_mtime < sim_sources_mtime()


def sim_build(force: bool = False) -> bool:
    """Ensambla simulador.html con build_simulator.py. false si falla (el motivo queda en sim_state)."""
    with sim_lock:
        if not force and not sim_stale():
            return True
        sim_state["building"] = True
        try:
            SIM_OUT.parent.mkdir(exist_ok=True)
            r = subprocess.run([sys.executable, "build_simulator.py", str(SIM_OUT)], cwd=str(SIM_DIR), capture_output=True, text=True, timeout=120)
            if r.returncode:
                sim_state["error"] = (r.stderr or r.stdout).strip()[-1500:] or "build_simulator.py falló"
                return False
            sim_state.update(error=None, built_at=time.time())
            return True
        except Exception as e:
            sim_state["error"] = str(e)
            return False
        finally:
            sim_state["building"] = False


@app.get("/simulador")
async def simulador() -> Response:
    if not (SIM_DIR / "build_simulator.py").exists():
        raise HTTPException(404, "No se encuentra code/simulator")
    if not await asyncio.to_thread(sim_build):
        return HTMLResponse("<body style='font:14px system-ui;background:#0d1117;color:#e6edf5;padding:24px'><h3>No se pudo ensamblar el simulador</h3>"
                            "<p>Suele ser el WASM desactualizado respecto al C (ver code/simulator/README.md).</p>"
                            f"<pre style='white-space:pre-wrap;color:#f87171'>{html.escape(sim_state['error'] or '')}</pre></body>", status_code=500)
    return FileResponse(SIM_OUT, media_type="text/html")


@app.get("/api/simulador")
async def simulador_info() -> dict:
    return dict(exists=SIM_OUT.exists(), stale=sim_stale(), building=sim_state["building"], error=sim_state["error"],
                built_at=SIM_OUT.stat().st_mtime if SIM_OUT.exists() else None)


@app.post("/api/simulador/reconstruir")
async def simulador_rebuild() -> dict:
    ok = await asyncio.to_thread(sim_build, True)
    return dict(ok=ok, error=sim_state["error"])


@app.get("/banco_direccion")
async def banco() -> HTMLResponse:
    p = REPO / "code/Servo Bench/banco_direccion.html"
    if not p.exists():
        raise HTTPException(404, "No se encuentra code/Servo Bench/banco_direccion.html")
    return HTMLResponse(p.read_text(encoding="utf-8"))


@app.get("/api/ports")
async def ports() -> list[dict]:
    out = []
    for p in serial.tools.list_ports.comports():
        out.append(dict(device=p.device, desc=p.description, vid=p.vid, pid=p.pid, esp=(p.vid == 0x303A),
                        busy=any(l.connected and l.port == p.device for l in LINKS.values())))
    out.sort(key=lambda x: (not x["esp"], x["device"]))
    return out


@app.get("/api/ajustes")
async def ajustes_get() -> dict:
    return settings_load()


@app.post("/api/ajustes")
async def ajustes_set(body: dict) -> dict:
    cur = settings_save(body)
    if "tof_enabled" in body and brain.connected and not build.busy:        # en caliente: el controlador deja de usar las lecturas
        brain.write(f"K tof_enabled {'true' if cur['tof_enabled'] else 'false'}")
    return cur


@app.get("/api/schema")
async def get_schema() -> dict:
    return dict(params.schema(), projects={k: dict(name=v["name"], link=v["link"], presets=v["presets"]) for k, v in PROJECTS.items()},
                kconfig=KCONFIG_OPTS)


@app.post("/api/connect")
async def connect(body: dict) -> dict:
    role, port = body.get("role"), str(body.get("port", ""))
    if role not in LINKS or not port:
        raise HTTPException(400, "role/port")
    if build.busy:
        raise HTTPException(409, "Hay una compilación en curso")
    other = LINKS["cam" if role == "brain" else "brain"]
    if other.connected and other.port.upper() == port.upper() and port.upper() != "DEMO":
        raise HTTPException(409, f"{port} ya lo usa el otro enlace")
    try:
        await asyncio.to_thread(LINKS[role].open, port, int(num(body.get("baud", 115200), 1200, 3_000_000)))
    except serial.SerialException as e:
        raise HTTPException(500, f"No se pudo abrir {port}: {e}")
    return LINKS[role].status()


@app.post("/api/disconnect")
async def disconnect(body: dict) -> dict:
    role = body.get("role")
    if role not in LINKS:
        raise HTTPException(400, "role")
    await asyncio.to_thread(LINKS[role].close)
    return LINKS[role].status()


@app.get("/api/status")
async def status() -> dict:
    return dict(brain=brain.status(), cam=cam.status(), build=dict(busy=build.busy, last=build.info))


# -- mandos: lista cerrada de ordenes que el navegador puede pedir
def num(v: Any, lo: float, hi: float) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise HTTPException(400, "valor numerico")
    if not math.isfinite(f):
        raise HTTPException(400, "valor numerico")
    return max(lo, min(hi, f))


SAFE_KEY = re.compile(r"^[A-Za-z_][\w.]{0,47}$")
SAFE_VAL = re.compile(r"^[\w.+-]{1,39}$")


def cmd_to_line(name: str, b: dict) -> tuple[str, str]:
    if name == "drive":
        return "brain", f"M {num(b.get('pct'), -100, 100):.0f}"
    if name == "stop":
        return "brain", "S"
    if name == "steer":
        return "brain", f"A {num(b.get('deg'), -35, 35):.1f}"
    if name == "imu_reset":
        return "brain", "I"
    if name == "lidar_reset":
        return "brain", "Z"
    if name == "tof_offset":
        return "brain", f"F {int(num(b.get('mm'), -500, 500))}"
    if name == "mode":
        return "brain", f"O {int(num(b.get('mode'), 0, 4))}"
    if name == "btn_test":
        return "brain", f"B {1 if b.get('on') else 0}"
    raise HTTPException(400, "orden desconocida")


@app.post("/api/cmd/{name}")
async def cmd(name: str, body: dict) -> dict:
    role, line = cmd_to_line(name, body)
    link = LINKS[role]
    if not link.connected:
        raise HTTPException(409, "Sin conexión con el cerebro")
    if build.busy:
        raise HTTPException(409, "Hay una compilación en curso")
    return dict(ok=link.write(line), line=line)


@app.post("/api/param")
async def set_param(body: dict) -> dict:
    target, key, value = body.get("target"), str(body.get("key", "")), str(body.get("value", ""))
    if target not in ("cam", "brain") or not SAFE_KEY.match(key) or not SAFE_VAL.match(value):
        raise HTTPException(400, "parametro no valido")
    if key not in params.field_index(target):
        raise HTTPException(400, f"{key} no está en el esquema del panel")
    link = brain if target == "brain" else cam
    if not link.connected:
        raise HTTPException(409, "Sin conexión")
    link.write(f"K {key} {value}" if target == "brain" else f"set {key} {value}")
    return dict(ok=True)


@app.post("/api/params/{target}/{action}")
async def params_action(target: str, action: str) -> dict:
    if target not in ("cam", "brain"):
        raise HTTPException(404)
    link = brain if target == "brain" else cam
    if not link.connected:
        raise HTTPException(409, "Sin conexión")
    lines = {"brain": dict(read="KG", save="KS", reset="KC"), "cam": dict(read="dump", save="save", reset="defaults")}[target]
    if action not in lines:
        raise HTTPException(404)
    if target == "cam" and action == "read":
        link.cfg_lines, link.cfg_collect = {}, True
        link.write("dump")
        await asyncio.sleep(0.8)
        link.cfg_collect = False
        vals, link.cfg_lines = link.cfg_lines, {}
        if not vals:
            raise HTTPException(504, "La cámara no contestó a «dump»: ¿firmware sin consola de ajustes? Flashea «Cámara WiFi (Cam Diag)» actualizado.")
        hub.emit(dict(type="cfg", target="cam", values=vals))
        return dict(ok=True, count=len(vals))
    link.write(lines[action])
    if target == "brain" and action == "reset":
        await asyncio.sleep(0.5)
        link.write("KG")
    return dict(ok=True)


# -- perfiles (JSON en code/Panel/perfiles)
SAFE_NAME = re.compile(r"^[\w .-]{1,60}$")


@app.get("/api/profiles")
async def profiles_list() -> list[str]:
    return sorted(p.stem for p in PROFILES.glob("*.json"))


@app.get("/api/profiles/{name}")
async def profile_get(name: str) -> dict:
    if not SAFE_NAME.match(name) or not (PROFILES / f"{name}.json").exists():
        raise HTTPException(404)
    return json.loads((PROFILES / f"{name}.json").read_text(encoding="utf-8"))


@app.put("/api/profiles/{name}")
async def profile_put(name: str, body: dict) -> dict:
    if not SAFE_NAME.match(name):
        raise HTTPException(400, "nombre no valido")
    (PROFILES / f"{name}.json").write_text(json.dumps(body, indent=1, ensure_ascii=False), encoding="utf-8")
    return dict(ok=True)


@app.delete("/api/profiles/{name}")
async def profile_del(name: str) -> dict:
    if SAFE_NAME.match(name):
        (PROFILES / f"{name}.json").unlink(missing_ok=True)
    return dict(ok=True)


# -- compilar / flashear
@app.post("/api/build")
async def build_start(body: dict) -> dict:
    build.start(str(body.get("project")), str(body.get("action")), str(body.get("preset", "def")),
                body.get("port") or None, bool(body.get("reconnect", True)))
    return dict(ok=True)


@app.post("/api/build/stop")
async def build_stop() -> dict:
    build.stop()
    return dict(ok=True)


@app.get("/api/build/log")
async def build_log() -> dict:
    return dict(busy=build.busy, lines=list(build.history), last=build.info)


@app.get("/api/kconfig/{project}")
async def kconfig_get(project: str) -> dict:
    if project not in PROJECTS:
        raise HTTPException(404)
    vals = kconfig_read(project)
    return dict(exists=kconfig_path(project).exists(), values={o["key"]: vals.get(o["key"]) for o in KCONFIG_OPTS})


@app.post("/api/kconfig/{project}")
async def kconfig_set(project: str, body: dict) -> dict:
    if project not in PROJECTS:
        raise HTTPException(404)
    return dict(changed=kconfig_write(project, body))


# -- calibracion del volante: banco_direccion.html -> codigo
@app.post("/api/calibracion/aplicar")
async def cal_apply(body: dict) -> dict:
    values = parse_cal(str(body.get("text", "")))
    return dict(values=values, files=apply_cal(values))


# -- camara ESP32-S3 CAM: red propia (SoftAP) y peticion de imagenes
CAM_SSID, CAM_PASS, CAM_BASE = "AutoNex-Cam", "autonexcam", "http://192.168.4.1"
CAPTURES = HERE / "capturas"
SSID_OK = re.compile(r"^[\w .\-]{1,32}$")
wifi_prev: dict[str, str | None] = {"ssid": None}


def _oem() -> str:
    try:
        import ctypes
        return f"cp{ctypes.windll.kernel32.GetOEMCP()}"
    except Exception:
        return "utf-8"


def netsh(*args: str, timeout: int = 20) -> tuple[int, str]:
    if os.name != "nt":
        return 1, "El control de la red Wi-Fi solo está disponible en Windows"
    r = subprocess.run(["netsh", "wlan", *args], capture_output=True, timeout=timeout, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    return r.returncode, r.stdout.decode(_oem(), "replace") + r.stderr.decode(_oem(), "replace")


def wifi_interfaces() -> list[dict]:
    """Adaptadores Wi-Fi del sistema, con su SSID y estado.

    Hace falta la lista y no solo "el SSID actual": con dos o mas adaptadores (un USB y el
    interno, por ejemplo) netsh wlan connect exige el parametro interface= y sin el responde
    "Faltan uno o varios parametros del comando", que es lo que fallaba al pulsar Conectar.
    """
    code, out = netsh("show", "interfaces")
    if code or "no hay" in out.lower() or "no wireless" in out.lower():
        return []
    items: list[dict] = []
    cur = None
    for ln in out.splitlines():
        m = re.match(r"^\s*(?:Nombre|Name)\s*:\s*(.*)$", ln)
        if m:
            cur = dict(name=m.group(1).strip(), ssid=None, state="")
            items.append(cur)
            continue
        if cur is None:
            continue
        m = re.match(r"^\s*SSID\s*:\s*(.*)$", ln)
        if m:
            cur["ssid"] = m.group(1).strip() or None
        m = re.match(r"^\s*(?:Estado|State)\s*:\s*(.*)$", ln, re.I)
        if m and not cur["state"]:
            cur["state"] = m.group(1).strip().lower()
    return items


def wifi_current() -> dict:
    items = wifi_interfaces()
    if not items:
        return dict(ssid=None, connected=False, adapter=False, interface=None, interfaces=0)
    live = next((i for i in items if i["ssid"] and i["state"] in ("conectado", "connected")), None)
    pick = live or items[0]
    return dict(ssid=pick["ssid"], connected=live is not None, adapter=True,
                interface=pick["name"], interfaces=len(items))


def wifi_scan() -> list[dict]:
    code, out = netsh("show", "networks", "mode=bssid")
    nets: dict[str, dict] = {}
    cur = None
    for ln in out.splitlines():
        m = re.match(r"^\s*SSID\s+\d+\s*:\s*(.*)$", ln)
        if m:
            name = m.group(1).strip()
            cur = nets.setdefault(name, dict(ssid=name, signal=0, auth="")) if name else None
            continue
        if cur is None:
            continue
        m = re.search(r"(\d{1,3})\s*%", ln)
        if m:
            cur["signal"] = max(cur["signal"], int(m.group(1)))
        m = re.match(r"^\s*(?:Autenticaci.{1,2}n|Authentication)\s*:\s*(.*)$", ln, re.I)
        if m:
            cur["auth"] = m.group(1).strip()
    out_l = sorted(nets.values(), key=lambda n: (n["ssid"] != CAM_SSID, -n["signal"]))
    return out_l


def wifi_has_profile(ssid: str) -> bool:
    _, out = netsh("show", "profiles")
    return any(ln.split(":", 1)[-1].strip() == ssid for ln in out.splitlines() if ":" in ln)


def wlan_connect_args(ssid: str, iface: str | None = None) -> list[str]:
    """Argumentos de `netsh wlan connect`.

    Con dos o mas adaptadores Wi-Fi el parametro interface= es obligatorio; sin el, netsh
    contesta "Faltan uno o varios parametros del comando" y no conecta nada.
    """
    args = ["connect", f"name={ssid}", f"ssid={ssid}"]
    if len(wifi_interfaces()) > 1:
        iface = iface or wifi_current().get("interface")
        if iface:
            args.append(f"interface={iface}")
    return args


def wifi_connect(ssid: str, password: str | None) -> dict:
    if not SSID_OK.match(ssid):
        raise HTTPException(400, "Nombre de red no válido")
    cur = wifi_current()
    if cur["ssid"] and cur["ssid"] != ssid:
        wifi_prev["ssid"] = cur["ssid"]
        wifi_prev["interface"] = cur.get("interface")
    if ssid == CAM_SSID and not password and not wifi_has_profile(ssid):
        password = CAM_PASS
    if password is not None:
        if not (8 <= len(password) <= 63) or not password.isascii() or not password.isprintable():
            raise HTTPException(400, "La clave debe tener 8–63 caracteres ASCII")
        from xml.sax.saxutils import escape
        xml = ('<?xml version="1.0"?><WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">'
               f"<name>{escape(ssid)}</name><SSIDConfig><SSID><name>{escape(ssid)}</name></SSID></SSIDConfig>"
               "<connectionType>ESS</connectionType><connectionMode>manual</connectionMode><MSM><security><authEncryption>"
               "<authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>"
               f"<sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>{escape(password)}</keyMaterial></sharedKey>"
               "</security></MSM></WLANProfile>")
        tmp = HERE / ".cache" / "wifi_profile.xml"
        tmp.parent.mkdir(exist_ok=True)
        tmp.write_text(xml, encoding="utf-8")
        try:
            code, out = netsh("add", "profile", f"filename={tmp}", "user=current")
        finally:
            tmp.unlink(missing_ok=True)               # lleva la clave en claro: no se deja en disco
        if code:
            raise HTTPException(500, "No se pudo crear el perfil Wi-Fi: " + out.strip()[:200])
    code, out = netsh(*wlan_connect_args(ssid))
    if code:
        raise HTTPException(500, "No se pudo conectar: " + out.strip()[:200])
    for _ in range(20):                                # hasta 10 s a que asocie
        time.sleep(0.5)
        c = wifi_current()
        if c["connected"] and c["ssid"] == ssid:
            return dict(ok=True, ssid=ssid, previous=wifi_prev["ssid"])
    raise HTTPException(504, f"El PC no llegó a asociarse a «{ssid}» (¿clave o señal?)")


def cam_base(raw: str | None) -> str:
    base = (raw or CAM_BASE).strip().rstrip("/")
    m = re.fullmatch(r"http://([0-9.]{7,15})(?::(\d{2,5}))?", base)
    import ipaddress
    try:
        ip = ipaddress.ip_address(m.group(1)) if m else None
    except ValueError:
        ip = None
    if not ip or not ip.is_private:
        raise HTTPException(400, "La dirección de la cámara debe ser una IP local (http://192.168.x.x)")
    return base


def http_get(url: str, timeout: float = 6.0, limit: int = 6_000_000) -> tuple[bytes, str]:
    import urllib.request
    import urllib.error
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.read(limit), r.headers.get("Content-Type", "application/octet-stream")
    except (urllib.error.URLError, OSError, TimeoutError) as e:
        raise HTTPException(502, f"La cámara no responde en {url}: {getattr(e, 'reason', e)}")


@app.get("/api/wifi/estado")
async def wifi_estado() -> dict:
    cur = await asyncio.to_thread(wifi_current)
    return dict(**cur, previous=wifi_prev["ssid"], cam_ssid=CAM_SSID)


@app.get("/api/wifi/redes")
async def wifi_redes() -> list[dict]:
    return await asyncio.to_thread(wifi_scan)


@app.post("/api/wifi/conectar")
async def wifi_conectar(body: dict) -> dict:
    ssid = str(body.get("ssid", ""))
    pw = body.get("password")
    return await asyncio.to_thread(wifi_connect, ssid, str(pw) if pw else None)


@app.post("/api/wifi/volver")
async def wifi_volver() -> dict:
    prev, iface = wifi_prev["ssid"], wifi_prev.get("interface")
    if not prev or not SSID_OK.match(prev):
        raise HTTPException(409, "No hay una red anterior guardada")
    code, out = await asyncio.to_thread(lambda: netsh(*wlan_connect_args(prev, iface)))
    if code:
        raise HTTPException(500, out.strip()[:200])
    for _ in range(20):                                # hasta 10 s a que vuelva a asociar
        await asyncio.sleep(0.5)
        c = await asyncio.to_thread(wifi_current)
        if c["connected"] and c["ssid"] == prev:
            return dict(ok=True, ssid=prev)
    raise HTTPException(504, f"El PC no volvió a «{prev}»; conéctate a mano desde Windows")


@app.get("/api/cam/estado")
async def cam_estado(base: str | None = None) -> Response:
    data, _ = await asyncio.to_thread(http_get, cam_base(base) + "/estado", 3.0, 200_000)
    return Response(data, media_type="application/json")


@app.get("/api/cam/captura")
async def cam_captura(fmt: str = "jpg", save: int = 0, base: str | None = None) -> Response:
    if fmt not in ("jpg", "bmp"):
        raise HTTPException(400, "fmt")
    data, ctype = await asyncio.to_thread(http_get, f"{cam_base(base)}/camara.{fmt}", 8.0)
    headers = {}
    if save:
        CAPTURES.mkdir(exist_ok=True)
        name = time.strftime("cam_%Y%m%d_%H%M%S") + f".{fmt}"
        (CAPTURES / name).write_bytes(data)
        headers["X-Guardada"] = name
    return Response(data, media_type="image/jpeg" if fmt == "jpg" else "image/bmp", headers=headers)


@app.post("/api/release")
async def release(body: dict) -> dict:
    """El banco de direccion usa Web Serial: el panel suelta el cerebro para que el navegador pueda abrirlo."""
    port = brain.port
    if brain.connected and not brain.demo:
        await asyncio.to_thread(brain.close)
    return dict(ok=True, port=port)


@app.websocket("/ws")
async def ws(sock: WebSocket) -> None:
    host = sock.headers.get("host", "")
    origin = sock.headers.get("origin")
    if host not in ALLOWED_HOSTS or (origin and origin.split("://", 1)[-1] not in ALLOWED_HOSTS):
        await sock.close(code=4403)
        return
    await sock.accept()
    q: asyncio.Queue = asyncio.Queue()
    hub.clients.add(q)
    await sock.send_text(json.dumps(dict(type="links", brain=brain.status(), cam=cam.status())))

    async def pump() -> None:
        while True:
            await sock.send_text(await q.get())

    task = asyncio.create_task(pump())
    try:
        while True:
            await sock.receive_text()               # el cliente no manda nada importante por aqui
    except WebSocketDisconnect:
        pass
    finally:
        task.cancel()
        hub.clients.discard(q)
        if not hub.clients and brain.connected:
            brain.write("S")                        # sin interfaz abierta no se queda el motor en marcha


app.mount("/static", StaticFiles(directory=STATIC), name="static")

if __name__ == "__main__":
    if "--no-browser" not in sys.argv:
        threading.Timer(1.0, lambda: os.startfile(f"http://{HOST}:{PORT}") if os.name == "nt" else None).start()
    uvicorn.run(app, host=HOST, port=PORT, log_level="warning")
