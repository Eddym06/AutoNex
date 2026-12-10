/* Orquestador del simulador: el mundo (pista, letreros, fisica del carrito, juez),
 * los sensores con sus retardos y el firmware real (WebAssembly). Cada decimo de
 * segundo el firmware recibe lo que recibiria en la pista -el barrido del LiDAR,
 * la trama del S3 con su retraso y los giroscopios a 100 Hz- y devuelve volante y
 * velocidad. Nada de lo que decide el firmware se calcula aqui. */
(function (root) {
  'use strict';
  const WRO = root.WRO = root.WRO || {};
  const req = n => (typeof require !== 'undefined' ? require('./' + n + '.js') : null);
  if (!WRO.geometry) req('geometry');
  if (!WRO.rng) req('rng');
  if (!WRO.field) req('field');
  if (!WRO.sensors) req('sensors');
  if (!WRO.robot) req('robot');
  if (!WRO.judge) req('judge');
  const G = WRO.geometry, F = WRO.field, S = WRO.sensors, R = WRO.robot, J = WRO.judge;

  /* Lo que el equipo sabe del carrito por defecto en el simulador: una camara
   * calibrada (altura y horizonte medidos) para que la distancia salga del suelo. */
  const DEFAULT_VISION_TEXT = [
    'use_ground_distance on', 'camera_height_cm 5', 'horizon_row 30', 'focal_px 192'
  ].join('\n');

  /* Costes medidos en el ESP32-P4 real (MEDIDAS_HARDWARE_P4.md, banco perf_bench): el simulador los aplica por defecto (opcion `p4: false` = ideal, sin costes).
   *  - barrido del controlador: 84,5 ms (p50) / 92,5 ms (p95) con el planificador reactivo; en PARK_EXIT y PARKING (sin el, con el seguimiento del cajon
   *    de 26,8 ms + 9 ms de mapa y analisis) 37 ms -> la orden sale ese tiempo despues de recibir el barrido;
   *  - plan del IT en la tarea del nucleo 1: 0,3485 ms por evaluacion -> 287 evaluaciones por barrido de 100 ms;
   *  - A* del parqueo en la tarea del nucleo 1: 11.000 nodos/s (el coche espera parado) y 0,55 s la maniobra de entrada;
   *  - busqueda de la posicion en el campo (arena_acquire): 340-660 ms por barrido (docs/FALLO_LOCALIZACION_Y_DATOS.md); estimada de las corridas grabadas en pista (docs/FALLO_LOCALIZACION_Y_DATOS.md, seccion 10): 560 ms con 2,08 M de evaluaciones y 415 ms con 1,45 M, es decir 3,6 M evaluaciones/s (+-20 %, sin cronometro en arena_acquire). WRO_P4_ARENA=0 la quita. */
  /* Perfiles de hardware del cerebro (`hw`): lo que cuesta calcular en cada placa. Por defecto el ESP32-S3 (el cerebro actual).
   *  - p4:     lo de arriba (ESP32-P4 a 360 MHz, medido). El P4 se quemo; queda para comparar.
   *  - s3:     ESP32-S3 a 160 MHz, MEDIDO el 9-dic con perf_bench (s3_firmware/README.md): barrido 600 ms (p95 624), IT 1,266 ms por
   *            evaluacion, A* 3.933 nodos/s, park_localize_track 221 ms por barrido. Es el defecto porque no extrapola nada.
   *  - s3_240: lo mismo a 240 MHz (lo que fija sdkconfig.defaults): ESTIMADO como medido x 160/240, sin medir en la placa. El README del S3
   *            espera ~400 ms de barrido.
   * Con un barrido mas largo que el periodo del LiDAR (100 ms) el firmware solo procesa el barrido mas reciente cuando termina: los que llegan
   * mientras calcula se pierden (hw_lidar_poll_scan), asi que la orden sale cada `scanMs` y no cada 100 ms. El presupuesto del plan de IT crece con
   * ese intervalo (la tarea del nucleo 1 corre en paralelo). arena_acquire se escala con el IT (misma aritmetica de punto flotante). */
  const scaleHw = (h, k) => Object.assign({}, h, {
    scanMs: h.scanMs * k, scanSigmaMs: h.scanSigmaMs * k, scanParkMs: h.scanParkMs * k, scanParkSigmaMs: h.scanParkSigmaMs * k,
    itEvalMs: h.itEvalMs * k, nodesPerS: h.nodesPerS / k, arenaEvalsPerS: h.arenaEvalsPerS / k, maneuverS: h.maneuverS * k });
  const HW = {
    p4: { name: 'ESP32-P4 360 MHz (medido)', scanMs: 84.5, scanSigmaMs: 4.8, scanParkMs: 37, scanParkSigmaMs: 1.5, itEvalMs: 0.3485, nodesPerS: 11000, maneuverS: 0.55, arenaEvalsPerS: 3.6e6 },
    s3: { name: 'ESP32-S3 160 MHz (medido)', scanMs: 600, scanSigmaMs: 8, scanParkMs: 254, scanParkSigmaMs: 6, itEvalMs: 1.266, nodesPerS: 3933, maneuverS: 2.0, arenaEvalsPerS: 0.99e6 }
  };
  HW.s3_240 = Object.assign(scaleHw(HW.s3, 160 / 240), { name: 'ESP32-S3 240 MHz (estimado)' });
  const envHw = (typeof process !== 'undefined' && process.env) ? process.env : {};
  function hwProfile(name) {
    if (name === false || name === 'ideal') return null;
    const base = HW[name === true || name == null ? 's3' : name];
    if (!base) throw new Error('hardware desconocido (hw): ' + name + ' (p4, s3, s3_240, ideal)');
    const P = Object.assign({}, base);
    if (envHw.WRO_P4_SCANMS !== undefined) P.scanMs = Number(envHw.WRO_P4_SCANMS);   // depuracion: aislar el efecto del retardo del barrido
    P.itBudget = Math.round(Math.max(100, P.scanMs) / P.itEvalMs);
    P.config = [envHw.WRO_P4_IT === '0' ? '' : 'it_external_worker 1',
                envHw.WRO_P4_PARK === '0' ? '' : 'park_external_worker 1\npark_emu_nodes_per_s ' + P.nodesPerS,
                envHw.WRO_P4_ARENA === '0' ? '' : 'arena_emu_evals_per_s ' + P.arenaEvalsPerS].filter(Boolean).join('\n') + '\n';
    return P;
  }

  class Simulation {
    constructor(core, options) {
      const o = this.options = Object.assign({
        seed: 1, dt: 0.01, startDelay: 1.5, procDelayMs: 8, cmdDelayMs: 12,
        visionConfig: DEFAULT_VISION_TEXT, ctrlConfig: '', lidar: {}, camera: {}, imu: {}, robot: {}, judge: {},
        lightDrift: 0.06, record: true,
        /* Hardware del cerebro: 's3' (defecto), 's3_240', 'p4' o 'ideal' (sin costes). `p4: false` se conserva como 'ideal'. WRO_SIM_IDEAL=1 tambien. */
        hw: (typeof process !== 'undefined' && process.env && process.env.WRO_SIM_IDEAL) ? 'ideal' : 's3'
      }, options || {});
      this.p4 = hwProfile(o.p4 === false ? 'ideal' : o.hw);   // null = ideal; si no, los costes de la placa (nombre historico: antes solo existia el P4)
      this.busyUntil = 0;
      this.core = core;
      this.field = o.field || F.create({});
      this.rng = WRO.rng(o.seed);
      this.dt = o.dt;
      this.camCfg = Object.assign({}, S.DEFAULT_CAMERA, o.camera);
      /* Una sola fuente para la frecuencia de camara: el modelo de la camara (`camera.fps`).
       * Antes habia ademas `cameraFps` en las opciones y `fps` en el modelo, y cambiar el que
       * no tocaba no hacia nada. */
      this.frameHz = Number(this.camCfg.fps);
      if (!(Number.isFinite(this.frameHz) && this.frameHz > 0 && this.frameHz <= 240))
        throw new Error('frecuencia de camara invalida (camera.fps): ' + this.camCfg.fps);
      this.lidar = new S.Lidar(o.lidar, this.rng);
      this.gyro = new S.Gyro(o.imu, this.rng);
      /* ToF frontal (propio generador: no altera las secuencias del LiDAR ni de la camara). */
      this.tof = new S.Tof(o.tof, WRO.rng(o.seed * 3301 + 17));
      /* Obstaculos bajos: por debajo del plano del LiDAR (6 cm); los ven la camara y el ToF. {x, z, w, d, h, color}. */
      this.low = (o.lowObstacles || []).map(b => ({ x: b.x, z: b.z, w: b.w || 4, d: b.d || 4, rot: b.rot || 0, h: b.h || 4, kind: 'low', color: b.color || null }));
      /* Un plano puede declarar para que chasis se dibujo (`robot`): el perfil manda y las
       * opciones solo retocan parametros. Reproducir un plano de otro robot da un cajon que
       * no le corresponde y maniobras sin solucion. */
      const profile = this.field.robotProfile ? R.PROFILES[this.field.robotProfile] : null;
      if (this.field.robotProfile && !profile)
        throw new Error('perfil de robot desconocido en el plano: ' + this.field.robotProfile);
      this.robotProfile = profile ? this.field.robotProfile : 'default';
      /* Cada rueda real mide distinto del nominal (6,4 cm): el firmware lo ignora hasta calibrar. */
      const encRng = WRO.rng(o.seed * 7919 + 101);       // propio: no altera las secuencias del LiDAR, la camara ni el giroscopio
      const enc = Object.assign({}, S.DEFAULT_ENCODER, o.encoder || {});
      const dia = (o.robot && o.robot.wheelDiameterL) || (profile && profile.wheelDiameterL) || R.DEFAULT_ROBOT.wheelDiameterL;
      this.nominalWheelDiameter = dia;
      const robotCfg = Object.assign({}, profile, o.robot);
      if ((o.robot == null || o.robot.wheelDiameterL == null) && (profile == null || profile.wheelDiameterL == null)) {
        robotCfg.wheelDiameterL = dia * (1 + encRng.range(-1, 1) * enc.diameterErrorPct / 100);
        robotCfg.wheelDiameterR = dia * (1 + encRng.range(-1, 1) * enc.diameterErrorPct / 100);
      }
      /* Los limites de velocidad y aceleracion salen del modelo del motor (MIC con las rpm de R.MOTOR_RPM), no de topes sueltos:
       *  - la planta cinematica (sin MIC) acelera y se limita como lo hace el motor (maxAccel, maxSpeed);
       *  - el planificador IT recibe it.v_max_cm_s e it.a_motor_cm_s2 del mismo modelo.
       * Solo los chasis marcados `motorModel` (largo26, largo26d). Quien pase maxAccel, maxSpeed o it.* a mano los sustituye. */
      const motorRpm = (o.motor && o.motor.rpm) || R.MOTOR_RPM;
      this.motorRpm = motorRpm;
      this.motorCaps = null;
      this.motorConfig = '';
      if (robotCfg.motorModel && core.hasMic()) {
        core.micSetRpm(motorRpm);
        core.micInit();
        const vMax = core.micVMax();
        this.motorCaps = { vMax, aMax: core.micMaxAccel(0.5 * vMax) };
        if (robotCfg.maxAccel == null) robotCfg.maxAccel = this.motorCaps.aMax;
        if (robotCfg.maxSpeed == null) robotCfg.maxSpeed = vMax;
        this.motorConfig = 'it.v_max_cm_s ' + vMax.toFixed(2) + '\nit.a_motor_cm_s2 ' + this.motorCaps.aMax.toFixed(2) + '\n';
      }
      this.robot = new R.Robot(robotCfg);
      /* Centrado del servo: en el robot real se calibra una vez (el volante ordenado como 0 debe ir recto). Sin
       * calibrar, el descentrado de 0,8 grados hacia que la salida acabara a 9 grados en ccw y a 4 en cw (igual en
       * las 12 semillas) y que el parqueo cw tardara ~3 s mas. `steerCalibDeg` es lo que resta la calibracion
       * (por defecto todo el descentrado); 0 reproduce un servo sin calibrar. */
      {
        const calib = o.steerCalibDeg == null ? (this.robot.cfg.steerTrimDeg || 0) : o.steerCalibDeg;
        this.robot.cfg.steerTrimDeg = (this.robot.cfg.steerTrimDeg || 0) - calib;
      }
      /* MIC: la traccion pasa por el controlador del motor (Motor Control/MIC) con un motor fisico. */
      this.mic = !!o.mic;
      if (this.mic) {
        if (!core.hasMic()) throw new Error('WASM sin MIC: recompilalo (simulator/wasm/build.ps1)');
        if (this.robot.cfg.drive !== 'bicycle') throw new Error('MIC solo con el chasis Ackermann (bicycle)');
        core.micSetRpm(motorRpm);   /* la misma rpm para el modelo de MIC y para el motor fisico */
        core.micInit();
        this.robot.enableMotor((counts, vbat, h) => core.micUpdate(counts, vbat, h), Object.assign({ rpm: motorRpm }, o.motor));
      }
      this.robot.rng = encRng;
      this.encoders = new S.Encoders(o.encoder, encRng);
      if (this.robot.cfg.drive === 'bicycle' && this.encoders.cfg.enabled && !core.hasAxleEncoder())
        throw new Error('WASM antiguo: recompila para usar el encoder Ackermann');
      this.judge = new J.Judge(this.field, Object.assign({ wheelbase: this.robot.cfg.wheelbase }, o.judge));
      this.reset();
    }

    reset() {
      const o = this.options, core = this.core;
      this.t = 0;
      this.queue = [];
      this.nextCapture = 0;
      this.nextEncoder = 0;
      this.sequence = 0;
      this.started = false;
      this.cmd = null;
      this.lastCommandTime = 0;
      this.log = { poses: [], events: [], phases: [] };
      this.lastPhase = '';
      this.stats = { scans: 0, frames: 0, framesDropped: 0, framesRejected: 0, maxLatencyMs: 0 };
      this.field.signs.forEach(s => { s.x = s.seat.x; s.z = s.seat.z; });
      /* El cajon y la pose de arranque se ajustan al chasis que corre: un cajon dibujado
       * para otro robot deja el cuerpo fuera del sitio y la maniobra de salida no tiene
       * solucion (el planificador se queda parado). */
      F.fitToRobot(this.field, { length: this.robot.cfg.bodyLength, rear: this.robot.cfg.rearOverhang });
      this._lidarBoxes = null;                // el cajon pudo cambiar: no reutilizar la lista
      const start = F.startPose(this.field);
      this.start = start;                     // para llevar la odometria (marco del giroscopio) al del campo
      this.robot.reset(start);
      this.prev = this.robot.pose();
      this.lidar.reset(0);
      this.judge.reset();
      core.visionDefaults();
      let r = core.visionConfig(o.visionConfig);
      if (!r.ok) throw new Error('configuracion de vision: ' + r.error);
      /* `competition`: la configuracion que se flashea (lap_mission.c), con su modo (0 = autonomo). Sin ella, la de siempre. */
      this.competition = o.competition != null;
      if (this.competition) {
        if (!core.hasCompetition()) throw new Error('WASM sin la configuracion de competicion: recompilalo');
        core.ctrlCompetitionDefaults(Number(o.competition) || 0, o.steerLeftDeg || (o.robot && o.robot.maxSteerDegL) || 32, o.steerRightDeg || (o.robot && o.robot.maxSteerDegR) || 34);
      } else core.ctrlDefaults();
      /* Lo que el equipo sabe de la sede: si hay cajon de parqueo y si el robot arranca dentro. */
      /* Modo autonomo (`auto`): el robot NO recibe nada de la sede; decide solo si arranca en el cajon y si hay que aparcar. */
      const venue = this.competition ? '' : o.auto
        ? 'auto_mode 1\nparking_enabled 0\nstart_in_lot 0\npark_demo_dir 0\n'
        : (core.hasTof() ? 'auto_mode 0\n' : '') + 'parking_enabled ' + (this.field.lot && o.parking !== false ? 1 : 0) + '\n' +
          'start_in_lot ' + (this.field.lot && this.field.startInLot ? 1 : 0) + '\n' +
          'park_demo_dir ' + (this.field.lot && this.field.startOnTrack ? (this.field.direction === 'cw' ? 1 : -1) : 0) + '\n';
      const tc = this.tof.cfg, tofOn = tc.enabled && core.hasTof();
      const tofText = core.hasTof() ? ['tof_enabled ' + (tofOn ? 1 : 0), 'tof_forward_cm ' + tc.mountForward, 'tof_lateral_cm ' + tc.mountLateral, 'tof_fov_deg ' + tc.fovDeg] : [];
      this.nextTof = 0;
      /* Despues de la configuracion del usuario: el cuadro de texto de la interfaz guarda el volcado
       * de los valores por defecto (`start_in_lot false`) y taparia lo que la pista dice. */
      /* El parqueo y el pivote del controlador se basan en girar en el sitio. */
      const ackermann = this.robot.cfg.drive === 'bicycle' && !this.competition
        ? '\npivot_enabled 0\nsidestep_enabled 0\npeek_enabled 0\npark_ackermann 1\npark_margin_cm 1\n' : '';
      const rb = this.robot.cfg;
      const geometry = [
        'planner.wheelbase_cm ' + rb.wheelbase, 'planner.chassis_width_cm ' + rb.bodyWidth,
        'planner.chassis_length_cm ' + rb.bodyLength, 'planner.chassis_rear_cm ' + rb.rearOverhang,
        'planner.lidar_forward_cm ' + this.lidar.cfg.mountForward,
        'planner.camera_forward_cm ' + this.camCfg.mountForward,
        /* El volante del robot es el limite del planificador (el firmware lo recibe de CONFIG_WRO_SERVO_*_DEG): sin esto el controlador planea con 40 grados. */
        ...(rb.drive === 'bicycle' && rb.maxSteerDeg < 40 ? ['planner.steer_hard_deg ' + rb.maxSteerDeg, 'planner.steer_soft_deg ' + Math.min(14, rb.maxSteerDeg), 'planner.steer_nudge_deg ' + Math.min(4, rb.maxSteerDeg)] : []),
        'odom.wheel_diameter_cm ' + this.nominalWheelDiameter,
        /* El cajon de la sede es el que es: si la pista no mide 1,5 x este chasis (un plano
         * dibujado para otro robot, una sede distinta), el controlador tiene que saberlo. Con
         * el valor por defecto (0) supondria 1,5 x su propio largo, localizaria el cajon con
         * un sesgo de centimetros y la maniobra de salida se quedaria sin camino. */
        'park_lot_length_cm ' + (this.field.lot ? this.field.lot.length : 0),
        ...tofText
      ].join('\n');
      /* El diferencial historico pierde holgura con la latencia medida del P4 a 34 cm/s.
       * Arranca a 30 cm/s en ese perfil; una configuracion explicita puede sustituirlo. */
      const diffP4 = this.p4 && rb.drive === 'differential' ? 'planner.speed_cm_s 30\n' : '';
      /* En competicion manda el firmware: sin los topes del modelo de MIC (el P4 no lo usa). El giroscopio simulado tiene sesgo y el
       * controlador lo mide en reposo (en el P4 lo quita el driver del IMU antes de START). */
      const pre = this.competition ? '' : this.motorConfig;
      /* Lo que emula el hardware va DESPUES de la configuracion del usuario: la interfaz manda el volcado completo de la configuracion
       * (gyro_min_samples infinito del firmware, costes del P4 a 0) y lo tapaba; el giroscopio simulado derivaba sin calibrar. */
      const hw = (this.competition ? 'gyro_min_samples 50\n' : '') + (this.p4 ? this.p4.config : '');
      r = core.ctrlConfig(pre + diffP4 + (o.ctrlConfig || '') + '\n' + hw + venue + ackermann + '\n' + geometry);
      if (!r.ok) throw new Error('configuracion del controlador: ' + r.error);
      core.ctrlInit();
      core.itWorkerBudget(this.p4 ? this.p4.itBudget : 250);
      core.cameraFocal(this.camCfg.focal);
      core.cameraPitch(S.camState(this.camCfg).pitch * 180 / Math.PI);
      this.snapshot = { scan: [], camera: null, vision: null, debug: null, map: null };
    }

    solids() {
      const f = this.field;
      return f.walls.concat(f.lot ? f.lot.limiters : [], this.low);
    }
    renderBoxes() {
      const f = this.field, lim = (f.lot ? f.lot.limiters : []).map(b => Object.assign({}, b, { kind: 'magenta' }));
      return f.walls.concat(f.signs, lim, this.low.map(b => Object.assign({}, b, { kind: b.color || 'low' })));
    }
    /* Lo que puede ver el ToF: todo lo que tiene altura. */
    tofBoxes() {
      const f = this.field;
      return f.walls.concat(f.signs, f.lot ? f.lot.limiters : [], this.low);
    }

    schedule(time, type, payload) {
      const e = { time, type, payload };
      let i = this.queue.length;
      while (i > 0 && this.queue[i - 1].time > time) i--;
      this.queue.splice(i, 0, e);
    }

    poseBetween(a, b, u) {
      let dyaw = G.wrapPi(b.yaw - a.yaw);
      return { x: a.x + (b.x - a.x) * u, z: a.z + (b.z - a.z) * u, yaw: a.yaw + dyaw * u };
    }

    note(text) {
      if (this.options.record) this.log.events.push({ t: +this.t.toFixed(3), text });
    }

    handle(e) {
      const core = this.core;
      if (e.type === 'scan') {
        /* El cerebro sigue calculando el barrido anterior: este se pierde (el firmware solo toma el mas reciente al terminar). */
        if (this.p4 && this.t < this.busyUntil) { this.stats.scansDropped = (this.stats.scansDropped | 0) + 1; return; }
        /* El perro guardian se aplica una sola vez por paso, en tick(); aqui solo se
         * entrega el barrido al firmware. */
        const cmd = this.core.scan(e.payload.points, e.payload.tEnd * 1e6);
        /* Firmware: quieto mientras busca la pose del campo al arrancar (lap_mission_holding). */
        if (this.competition && this.options.hold !== false && core.holding()) cmd.speed = 0;
        this.stats.scans++;
        this.lastCommandTime = this.t;
        this.lastScanEnd = e.payload.tEnd;     // instante al que corresponde la pose estimada (para dibujarla adelantada)
        this.cmd = cmd;
        this.snapshot.scan = e.payload.points;
        this.snapshot.debug = core.debug();
        if (cmd.phase !== this.lastPhase) {
          this.note('fase ' + this.lastPhase + ' -> ' + cmd.phase);
          this.lastPhase = cmd.phase;
        }
        const parkScan = cmd.phase === 'PARK_EXIT' || cmd.phase === 'PARKING';
        const compute = this.p4 && this.p4.scanMs > 0 ? (parkScan ? this.p4.scanParkMs + this.rng.gauss() * this.p4.scanParkSigmaMs : Math.max(40, this.p4.scanMs + this.rng.gauss() * this.p4.scanSigmaMs)) : 0;   // lo que tarda el P4 en calcular este barrido
        this.busyUntil = this.t + compute / 1000;
        this.schedule(this.t + (this.options.cmdDelayMs + compute) / 1000, 'cmd', { steer: cmd.steer, speed: cmd.speed, yawRate: cmd.yawRate, moveCm: cmd.moveCm, moveId: cmd.moveId });
      } else if (e.type === 'cmd') {
        /* Lazo de velocidad del P4 (shared/speed_loop.h): una orden entre 0,5 cm/s y su minimo se ejecuta AL minimo (el motor no
         * despega por debajo). `speedFloor` (cm/s, o funcion de la fase) lo reproduce; por defecto en competicion el del firmware:
         * SPEED_MIN_TARGET = 28 y SPEED_MIN_TARGET_PARK = 18 en el parqueo. 0 = sin suelo. */
        let v = e.payload.speed;
        const floor = this.options.speedFloor != null ? this.options.speedFloor : (this.competition ? (ph => (/PARK/.test(ph) ? 18 : 28)) : 0);
        const fl = typeof floor === 'function' ? floor(this.cmd ? this.cmd.phase : '') : floor;
        if (fl > 0 && Math.abs(v) > 0.5 && Math.abs(v) < fl) v = Math.sign(v) * fl;
        this.robot.cmd = { steer: e.payload.steer, speed: v, yawRate: e.payload.yawRate };
        if (this.mic) {
          /* Avance exacto nuevo (move_id distinto): MIC lo ejecuta y queda parado; si no, solo velocidad. */
          if (e.payload.moveCm && e.payload.moveId !== this.lastMoveId) {
            this.lastMoveId = e.payload.moveId;
            this.core.micRequestMove(e.payload.moveCm, Math.max(Math.abs(e.payload.speed), 4), 0, false);
          } else if (!e.payload.moveCm) {
            this.core.micRequestSpeed(e.payload.speed, false);
          }
        }
      } else if (e.type === 'enc') {
        if (this.robot.cfg.drive === 'bicycle') core.axleEncoder(e.payload.t * 1e6, e.payload.axle);
        else core.encoders(e.payload.t * 1e6, e.payload.left, e.payload.right);
      } else if (e.type === 'tof') {
        core.tof(e.payload.t * 1e6, e.payload.cm, e.payload.valid);
      } else if (e.type === 'frame') {
        const ok = core.cameraFeed(e.payload.wire, this.t * 1e6);
        if (ok) this.stats.frames++; else this.stats.framesRejected++;
        const latency = (this.t - e.payload.captured) * 1000;
        if (latency > this.stats.maxLatencyMs) this.stats.maxLatencyMs = latency;
      }
    }

    capture() {
      const cfg = this.camCfg, t = this.t;
      const pose = this.poseBetween(this.prev, this.robot.pose(), 1);
      const light = 1 + this.options.lightDrift * Math.sin(2 * Math.PI * t / 17) + this.rng.gauss() * 0.01;
      const img = S.renderCamera(this.field, this.renderBoxes(), pose, cfg, this.rng, { yawRate: this.robot.yawRate, light });
      const out = this.core.cameraFrame(img.rgb565, this.sequence++ & 0xffff, Math.round(t * 1000) >>> 0, false);
      this.snapshot.camera = img.rgba;
      this.snapshot.vision = out.vision;
      let wire = out.wire;
      if (cfg.bitErrorRate > 0 && this.rng() < cfg.bitErrorRate) {
        wire = wire.slice();
        wire[Math.floor(this.rng() * wire.length)] ^= 1 << Math.floor(this.rng() * 8);
      }
      if (cfg.dropRate > 0 && this.rng() < cfg.dropRate) { this.stats.framesDropped++; return; }
      const latency = (cfg.latencyMs + this.rng.gauss() * cfg.latencyJitterMs) / 1000;
      this.schedule(t + Math.max(0.01, latency), 'frame', { wire, captured: t });
    }

    /* Un paso de fisica (dt). */
    tick() {
      const dt = this.dt, t0 = this.t, t1 = t0 + dt, core = this.core, o = this.options;
      this.t = t1;
      if (!this.started && t1 >= o.startDelay) {
        this.started = true;
        const calibrated = core.start(t1 * 1e6);
        this.judge.start(t1);
        this.note('arranque (giroscopio calibrado: ' + calibrated + ')');
      }
      /* Ordenes y tramas con hora <= ahora. */
      while (this.queue.length && this.queue[0].time <= t1) this.handle(this.queue.shift());
      /* Lazo rapido de la trayectoria inteligente: cada 20 ms recalcula con encoders y giroscopio sin esperar al escaneo. */
      if (this.started && core.itFast && t1 >= (this.nextFast || 0)) {
        this.nextFast = t1 + 0.02;
        const f = core.itFast(t1 * 1e6);
        if (f) this.schedule(t1 + this.options.cmdDelayMs / 1000, 'cmd', { steer: f.steer, speed: f.speed, yawRate: f.yawRate, moveCm: 0, moveId: this.lastMoveId });
      }
      this.prev = this.robot.pose();
      const events = this.robot.step(dt, { solids: this.solids(), signs: this.field.signs });
      const now = this.robot.pose();
      const poseAt = tt => this.poseBetween(this.prev, now, Math.max(0, Math.min(1, (tt - t0) / dt)));
      core.imu(t1 * 1e6, this.gyro.sample(this.robot.yawRate, dt), NaN);
      if (this.encoders.cfg.enabled) {
        while (this.nextEncoder <= t1) {
          this.nextEncoder += 1 / this.encoders.cfg.hz;
          if (this.encoders.rng() < this.encoders.cfg.dropRate) continue;
          const s = this.robot.cfg.drive === 'bicycle'
            ? { axle: this.encoders.sampleAxle(this.robot) } : this.encoders.sample(this.robot);
          this.schedule(t1 + this.encoders.cfg.latencyMs / 1000, 'enc', Object.assign({ t: t1 }, s));
        }
      }
      if (this.tof.cfg.enabled && core.hasTof()) {
        while (this.nextTof <= t1) {
          this.nextTof += 1 / this.tof.cfg.hz;
          const m = this.tof.measure(now, this.tofBoxes());
          this.schedule(t1 + this.tof.cfg.latencyMs / 1000, 'tof', { t: t1, cm: m.cm, valid: m.valid });
        }
      }
      const rev = this.lidar.advance(t1, poseAt, this.renderLidarBoxes());
      if (rev) {
        this.schedule(rev.tEnd + o.procDelayMs / 1000, 'scan', { points: rev.points, tEnd: rev.tEnd });
      }
      while (this.nextCapture <= t1) {
        this.capture();
        this.nextCapture += 1 / this.frameHz;
      }
      /* Perro guardian del P4: sin escaneos recientes, la orden pasa a parar. */
      if (this.started && this.cmd) {
        const stop = core.watchdog(t1 * 1e6);
        if (stop) {
          this.cmd = stop;
          this.queue = this.queue.filter(e => e.type !== 'cmd');
          this.robot.cmd = { steer: 0, speed: 0 };
          if (this.mic) this.core.micStop(true);
        }
      }
      const body = this.robot.body();
      /* `yawRate` en grados por segundo (la unidad del juez): girar en el sitio no es estar
       * parado. El robot lo lleva en rad/s. */
      this.judge.update(t1, { x: now.x, z: now.z, yaw: now.yaw, v: this.robot.v, yawRate: this.robot.yawRate * 180 / Math.PI }, body, events, !!(this.cmd && this.cmd.done));
      for (const e of events) if (e.kind === 'wall' || e.kind === 'limiter') this.note('contacto con ' + e.kind);
      if (o.record && Math.round(t1 * 100) % 5 === 0)
        this.log.poses.push([+t1.toFixed(2), +now.x.toFixed(1), +now.z.toFixed(1), +now.yaw.toFixed(3)]);
    }

    renderLidarBoxes() {
      /* Para el LiDAR basta lo que mide mas de su plano: paredes, letreros y topes. */
      if (!this._lidarBoxes) this._lidarBoxes = this.field.walls.concat(this.field.lot ? this.field.lot.limiters : []);
      return this._lidarBoxes.concat(this.field.signs);
    }

    get finished() { return !!this.judge.ended; }

    /* Avanza hasta `seconds` de simulacion o hasta que termine la ronda. */
    run(seconds) {
      const end = this.t + seconds;
      while (this.t < end && !this.finished) this.tick();
      return this.result();
    }
    runUntil(predicate, maxSeconds) {
      const end = this.t + maxSeconds;
      while (this.t < end && !this.finished && !predicate(this)) this.tick();
      return this.result();
    }

    result() {
      const rep = this.judge.report(this.robot.body());
      rep.t = this.t;
      rep.command = this.cmd;
      rep.travelled = this.robot.travelled;
      rep.stats = this.stats;
      return rep;
    }
  }

  WRO.sim = { Simulation, DEFAULT_VISION_TEXT, HW, hwProfile, P4: HW.p4 };
  if (typeof module !== 'undefined') module.exports = WRO;
})(typeof window !== 'undefined' ? window : globalThis);
