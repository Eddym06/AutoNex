"""Esquema de los parametros editables desde el panel.

Solo lo que de verdad se toca entre rondas o al cambiar el montaje. Los ~150 pesos del
planificador, del IT y de la linea de carrera NO se exponen: estan optimizados con el simulador
y tocarlos a mano los rompe. Cada clave es exactamente la del firmware (tabla cf_field_t).

target: "cam"   -> placa de la camara (consola: set <clave> <valor>)
        "brain" -> cerebro (consola: K <clave> <valor>, se aplican al reiniciar la corrida)
scope:  "all" | "auto" (solo modo AUTONOMO) | "manual" (solo modos 1..4; en AUTONOMO decide el robot)
"""

def F(key, label, lo, hi, step, unit="", help="", scope="all", adv=False, default=None):
    return dict(key=key, label=label, type="f", min=lo, max=hi, step=step, unit=unit, help=help,
                scope=scope, adv=adv, default=default)

def I(key, label, lo, hi, step=1, unit="", help="", scope="all", adv=False, default=None):
    return dict(key=key, label=label, type="i", min=lo, max=hi, step=step, unit=unit, help=help,
                scope=scope, adv=adv, default=default)

def B(key, label, help="", scope="all", adv=False, default=None):
    return dict(key=key, label=label, type="b", help=help, scope=scope, adv=adv, default=default)

def E(key, label, options, help="", scope="all", adv=False, default=None):
    return dict(key=key, label=label, type="e", options=options, help=help, scope=scope, adv=adv, default=default)

SIDE = [[1, "derecha del pilar"], [-1, "izquierda del pilar"], [0, "sin regla"]]
COLOR = [[0, "ninguno"], [1, "rojo"], [2, "verde"], [3, "magenta"], [4, "naranja"], [5, "azul"]]

# Colores de la camara: (clave, nombre, hex de muestra, defecto hue_lo, hue_hi, sat_min, val_min)
COLORS = [
    ("red", "Rojo", "#e5303c", 335, 14, 50, 40),
    ("green", "Verde", "#3fc75a", 80, 160, 40, 35),
    ("magenta", "Magenta (cajón)", "#d12fd1", 280, 330, 40, 35),
    ("orange", "Naranja (línea)", "#f08a24", 16, 45, 60, 50),
    ("blue", "Azul (línea)", "#2d62d6", 200, 260, 50, 30),
]

def _hsv():
    out = []
    for key, name, hexc, lo, hi, s, v in COLORS:
        out.append(dict(
            id=key, name=name, swatch=hexc,
            fields=[
                I(f"{key}.hue_lo", "Tono desde", 0, 359, 1, "°", default=lo),
                I(f"{key}.hue_hi", "Tono hasta", 0, 359, 1, "°", "Si desde > hasta, la ventana pasa por 0° (el rojo es 335→14).", default=hi),
                I(f"{key}.sat_min", "Saturación mín.", 0, 100, 1, "%", default=s),
                I(f"{key}.val_min", "Brillo mín.", 0, 100, 1, "%", default=v),
                B(f"{key}.enabled", "Detectar este color", default=True),
            ]))
    return out

CAMERA = {
    "hsv": _hsv(),
    "groups": [
        dict(id="sensor", title="Sensor de imagen", note="Los registros solo se tocan con «Aplicar ajustes del sensor» activo.", fields=[
            B("camera.apply", "Aplicar ajustes del sensor", "Apagado: la cámara conserva los valores del driver.", default=False),
            B("camera.auto_exposure", "Exposición automática", default=True),
            I("camera.exposure", "Exposición manual", 0, 1200, 10, "", "Solo con la automática apagada.", default=300),
            I("camera.ae_level", "Nivel de exposición auto", -2, 2, 1, "", default=0),
            B("camera.auto_gain", "Ganancia automática", default=True),
            I("camera.gain", "Ganancia manual", 0, 30, 1, "", default=4),
            B("camera.auto_wb", "Balance de blancos automático", default=True),
            E("camera.wb_mode", "Modo de blancos", [[0, "auto"], [1, "soleado"], [2, "nublado"], [3, "oficina"], [4, "casa"]], default=0),
            I("camera.lock_after_frames", "Congelar tras N cuadros", 0, 600, 10, "cuadros",
              "Deja converger exposición/ganancia/blancos y los fija: una pared brillante no mueve los umbrales a mitad de la ronda. 0 = nunca.", default=0),
            I("camera.brightness", "Brillo", -2, 2, 1, default=0),
            I("camera.contrast", "Contraste", -2, 2, 1, default=0),
            I("camera.saturation", "Saturación", -2, 2, 1, default=0),
            B("camera.hmirror", "Espejo horizontal", default=False),
            B("camera.vflip", "Volteo vertical", default=False),
        ]),
        dict(id="rules", title="Reglas del reto", fields=[
            E("pass_side_red", "Lado de paso del rojo", SIDE, "WRO: rojo → derecha. Una regla sorpresa puede invertirlo.", default=1),
            E("pass_side_green", "Lado de paso del verde", SIDE, "WRO: verde → izquierda.", default=-1),
            B("enforce_color_side", "Exigir el lado por color", "Apagado: la cámara ignora el color y elige el lado más libre.", default=True),
        ]),
        dict(id="calib", title="Calibración del montaje", note="Se mide una vez por montaje: pilar a distancia conocida.", fields=[
            F("focal_px", "Distancia focal", 50, 600, 1, "px", "Bloque de 5 cm a 30 cm = 32 px → 192.", default=192),
            F("camera_height_cm", "Altura de la cámara", 1, 30, 0.1, "cm", default=5),
            F("horizon_row", "Fila del horizonte", -200, 120, 1, "fila", default=30),
            F("pillar_width_cm", "Ancho del pilar", 1, 15, 0.1, "cm", default=5),
            F("pillar_height_cm", "Alto del pilar", 1, 30, 0.1, "cm", default=10),
            B("use_ground_distance", "Distancia por la base del pilar", "Requiere altura de cámara y horizonte medidos.", default=False),
        ]),
        dict(id="det", title="Detección", adv=True, fields=[
            I("roi_start", "Fila inicial del pilar", 0, 119, 1, "fila", default=20, adv=True),
            I("roi_end", "Fila final del pilar", 1, 120, 1, "fila", default=110, adv=True),
            I("min_samples", "Muestras mínimas", 1, 500, 1, default=30, adv=True),
            I("min_span_px", "Ancho mínimo", 1, 80, 1, "px", default=4, adv=True),
            I("line_row_start", "Fila inicial de líneas", 0, 119, 1, default=60, adv=True),
            I("line_row_end", "Fila final de líneas", 1, 120, 1, default=118, adv=True),
            I("line_min_samples", "Muestras para línea", 1, 160, 1, default=24, adv=True),
            I("max_objects", "Objetos máximos", 1, 12, 1, default=12, adv=True),
            F("merged_ratio", "Relación de pilares juntos", 0.1, 1.0, 0.01, default=0.62, adv=True),
            F("act_distance_cm", "Distancia de actuación", 10, 200, 1, "cm", default=45, adv=True),
            F("hard_distance_cm", "Distancia de giro duro", 5, 100, 1, "cm", default=15, adv=True),
        ]),
    ],
}

_PF = "planner."
BRAIN = {
    "groups": [
        dict(id="run", title="Parámetros de la corrida", fields=[
            I("laps", "Vueltas", 1, 5, 1, default=3),
            F(_PF + "speed_cm_s", "Velocidad de crucero", 10, 120, 1, "cm/s", "Velocidad del planificador reactivo.", default=34),
            F(_PF + "maneuver_speed_cm_s", "Velocidad de maniobra", 5, 60, 1, "cm/s", default=20),
            F("time_limit_s", "Tiempo límite", 30, 600, 5, "s", default=180),
            F("it.v_max_cm_s", "Velocidad máxima del IT", 10, 400, 5, "cm/s",
              "Tope de velocidad de la trayectoria óptima (IT). Solo rige tras la primera vuelta y con el módulo IT encendido.", default=150),
            F("it_accel_cm_s2", "Aceleración del IT", 20, 1500, 10, "cm/s²",
              "Cuánto sube como mucho la velocidad ordenada por segundo.", default=250),
            F("it_decel_cm_s2", "Rampa de frenado del IT", 0, 1500, 10, "cm/s²",
              "Cuánto baja como mucho por segundo. 0 = sin rampa (frena libre).", default=0),
        ]),
        dict(id="modules", title="Módulos (interruptores de diagnóstico)", note="Apaga un módulo para comparar con y sin él.", fields=[
            B("tof_enabled", "ToF frontal", "Obstáculos bajos que el LiDAR no ve."),
            B("it_enabled", "IT (trayectoria óptima)"),
            B("race_enabled", "Línea de carrera"),
            B(_PF + "plan_enabled", "Planificador de trayectoria"),
            B("lap_memory_enabled", "Memoria de letreros por vuelta"),
            B("sidestep_enabled", "Paso lateral si se atasca"),
            B("odometry_enabled", "Odometría"),
            B("arena_enabled", "Localización en la arena"),
        ]),
        dict(id="rules", title="Reglas del reto", fields=[
            E(_PF + "pass_side_red", "Lado de paso del rojo", SIDE, default=1),
            E(_PF + "pass_side_green", "Lado de paso del verde", SIDE, default=-1),
            B(_PF + "enforce_color_side", "Exigir el lado por color"),
            B("turnaround_enabled", "Media vuelta tras la 2.ª vuelta"),
            E("reverse_on_color", "Media vuelta si el último letrero es", COLOR, "Reglamento: rojo.", default=1),
            E("continue_on_color", "Seguir si el último letrero es", COLOR, "Reglamento: verde.", default=2),
        ]),
        dict(id="park", title="Parqueo", note="En modo AUTÓNOMO el robot decide si aparca y desde dónde: estos tres interruptores quedan bloqueados.", fields=[
            B("parking_enabled", "Buscar el cajón y aparcar", scope="manual"),
            B("start_in_lot", "Arranca dentro del cajón", scope="manual"),
            B("park_ackermann", "Maniobras con reversa (sin pivote)", scope="manual"),
            F("park_speed_cm_s", "Velocidad de maniobra", 5, 40, 1, "cm/s", default=18),
            F("park_search_speed_cm_s", "Velocidad de búsqueda", 5, 60, 1, "cm/s"),
            F("park_approach_speed_cm_s", "Velocidad de aproximación", 5, 60, 1, "cm/s", default=23),
            F("park_margin_cm", "Holgura con topes y pared", 0.5, 3.0, 0.1, "cm", "1,5 validado en simulación; 1,0 toca los topes y 2,0 no cabe.", default=1.5),
            F("park_lane_w_cm", "Distancia a la pared al buscar", 10, 80, 1, "cm"),
            F("park_search_max_cm", "Recorrido máximo de búsqueda", 50, 1500, 10, "cm"),
        ]),
        dict(id="auto", title="Detección del cajón (AUTÓNOMO)", scope="auto", fields=[
            F("auto_lot_side_cm", "Pared exterior a menos de", 5, 60, 1, "cm", scope="auto"),
            F("auto_lot_front_cm", "Tope delantero a menos de", 5, 80, 1, "cm", scope="auto"),
            F("auto_lot_rear_cm", "Tope trasero a menos de", 5, 80, 1, "cm", scope="auto"),
            I("auto_spot_refreshes", "Refrescos para dar la plaza por vista", 1, 20, 1, scope="auto"),
        ]),
        dict(id="body", title="Montaje del robot", note="Se miden una vez. Si cambias el montaje, cámbialos aquí.", fields=[
            F(_PF + "chassis_width_cm", "Ancho del chasis", 5, 30, 0.1, "cm", default=13),
            F(_PF + "chassis_length_cm", "Largo del chasis", 10, 50, 0.1, "cm", default=26),
            F(_PF + "wheelbase_cm", "Distancia entre ejes", 5, 40, 0.1, "cm", default=16.3),
            F(_PF + "chassis_rear_cm", "Voladizo trasero", 0, 15, 0.1, "cm", default=3.8),
            F(_PF + "lidar_forward_cm", "LiDAR delante del eje trasero", -10, 40, 0.1, "cm"),
            F(_PF + "camera_forward_cm", "Cámara delante del eje trasero", -10, 50, 0.1, "cm"),
            F(_PF + "steer_soft_deg", "Giro suave", 5, 45, 0.5, "°", adv=True),
            F(_PF + "steer_hard_deg", "Giro máximo", 5, 45, 0.5, "°",
              "Lo que gira la rueda de verdad: la calibración da 30° a la izquierda y 29° a la derecha, "
              "así que el límite útil es 29. No subirlo: el varillaje no lo sigue y el plan pediría curvas que el coche no hace.",
              default=29),
        ]),
        dict(id="tof", title="ToF: montaje", fields=[
            F("tof_forward_cm", "Delante del eje motriz", -10, 50, 0.1, "cm", default=22.2),
            F("tof_lateral_cm", "A la derecha del centro", -15, 15, 0.1, "cm", default=0),
            F("tof_fov_deg", "Cono del sensor", 5, 60, 1, "°", default=25),
            F("tof_max_cm", "Alcance útil", 5, 400, 1, "cm"),
        ]),
        dict(id="odom", title="Odometría", fields=[
            F("odom.wheel_diameter_cm", "Diámetro de rueda", 2, 15, 0.01, "cm"),
            F("odom.track_width_cm", "Separación de ruedas", 5, 30, 0.1, "cm"),
            F("odom.left_scale", "Escala rueda izquierda", 0.5, 1.5, 0.001),
            F("odom.right_scale", "Escala rueda derecha", 0.5, 1.5, 0.001),
        ]),
    ],
}

MODES = [
    [0, "AUTÓNOMO (decide solo)"],
    [1, "Vuelta libre"],
    [2, "Obstáculos sin parqueo"],
    [3, "Obstáculos y aparcar"],
    [4, "Del cajón al cajón"],
]

def _fields(section):
    for g in section["groups"]:
        yield from g["fields"]

def defaults(target):
    sec = CAMERA if target == "cam" else BRAIN
    out = {f["key"]: f["default"] for f in _fields(sec) if f.get("default") is not None}
    if target == "cam":
        for c in sec["hsv"]:
            for f in c["fields"]:
                out[f["key"]] = f["default"]
    return out

def field_index(target):
    sec = CAMERA if target == "cam" else BRAIN
    idx = {f["key"]: f for f in _fields(sec)}
    if target == "cam":
        for c in sec["hsv"]:
            for f in c["fields"]:
                idx[f["key"]] = f
    return idx

def schema():
    return dict(camera=CAMERA, brain=BRAIN, modes=MODES)
