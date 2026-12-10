/* Banco de COMPETICION: la configuracion que se flashea (lap_mission.c, modo autonomo por defecto) con el chasis real (largo26d:
 * 28,5 cm, volante 32/34, neumaticos que saturan), los costes medidos del P4 y el ToF. Corre las cuatro corridas sin decirle al robot
 * cual es: el modo autonomo tiene que descubrirla.
 *
 *   node simulator/tools/competition_bench.js [escenarios] [semillas] [opciones]
 *     escenarios: open,open60,obst,park,lot,low,ghost,lowpark,lowlot (coma; por defecto todos)
 *     semillas:   1-6 o 3,7,9 (por defecto 1-4)
 *     opciones:   hw=s3|s3_240|p4|ideal (cerebro; por defecto s3), oldsteer=1 (volante anterior 32/34 sin cuantizar), steer=0.9,0.85 (ganancia real del volante izq,der), mode=N (0 autonomo, 1..4 manual), cw|ccw (solo un sentido)
 *
 * Una linea por ronda; al final el resumen. Sale con 1 si alguna ronda no consigue lo que su corrida exige. */
'use strict';
const fs = require('node:fs'), path = require('node:path');
const web = path.join(__dirname, '../web'), W = require(path.join(web, 'sim.js'));
require(path.join(web, 'core.js'));
const F = W.field;

const args = process.argv.slice(2);
const pick = (i, d) => (args[i] && !args[i].includes('=') && !/^c?cw$/.test(args[i]) ? args[i] : d);
const scen = pick(0, 'open,open60,obst,park,lot,low,ghost').split(',');
const seedArg = pick(1, '1-4');
const seeds = seedArg.includes('-') ? (() => { const [a, b] = seedArg.split('-').map(Number); return Array.from({ length: b - a + 1 }, (_, i) => a + i); })()
  : seedArg.split(',').map(Number);
const opt = Object.fromEntries(args.filter(a => a.includes('=')).map(a => a.split('=')));
const dirs = args.includes('cw') ? ['cw'] : args.includes('ccw') ? ['ccw'] : ['ccw', 'cw'];
const mode = opt.mode != null ? Number(opt.mode) : 0;
const steer = opt.steer ? opt.steer.split(',').map(Number) : null;

/* Que exige cada corrida (reglamento 2026) y que tipo debe decidir el modo autonomo. */
const SCEN = {
  open:   { run: 'vuelta libre', field: (s, d) => F.randomLayout(s, { direction: d, signs: 0, parking: false }), park: false },
  open60: { run: 'vuelta libre', field: (s, d) => F.randomLayout(s, { direction: d, signs: 0, parking: false, inner: s % 2 ? [90, 50] : [50, 90] }), park: false },
  obst:   { run: 'obstaculos sin parqueo', field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: false, feasible: true }), park: false },
  park:   { run: 'obstaculos y aparcar', field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: true, feasible: true }), park: true },
  lot:    { run: 'del cajon al cajon', field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: true, startInLot: true, feasible: true }), park: true },
  /* Obstaculo bajo (4 cm, por debajo del LiDAR) en mitad de una recta del reto abierto: solo lo ven la camara y el ToF. */
  low:    { run: 'vuelta libre', field: (s, d) => F.randomLayout(s, { direction: d, signs: 0, parking: false }), park: false,
            low: (s) => [{ x: (s % 2 ? 1 : -1) * 100, z: (s % 3 - 1) * 12, w: 5, d: 5, h: 4 }] },
  /* ToF que ve siempre algo a 35 cm (el suelo o el propio carro): el firmware tiene que ignorarlo. */
  ghost:  { run: 'obstaculos sin parqueo', field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: false, feasible: true }), park: false, tof: { ghostCm: 35 } },
  /* Las dos corridas con cajon, con un obstaculo bajo (4 cm) en mitad de la recta: el cajon lo sigue viendo el LiDAR
   * y sus topes siguen siendo de 10 cm; el obstaculo solo lo ven el ToF y la camara. Comprueba que el obstaculo no
   * se lleve por delante el parqueo (que era el sintoma reportado). */
  lowpark: { run: 'obstaculos y aparcar', park: true,
             field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: true, feasible: true }),
             low: (s, d) => [{ x: (d === 'cw' ? -100 : 100), z: 0, w: 5, d: 5, h: 4 }] },
  lowlot:  { run: 'del cajon al cajon', park: true,
             field: (s, d) => F.randomLayout(s, { direction: d, signs: 3 + (s % 4), parking: true, startInLot: true, feasible: true }),
             low: (s, d) => [{ x: (d === 'cw' ? -100 : 100), z: 0, w: 5, d: 5, h: 4 }] }
};

/* Una salida real deja el carro con sitio para decidir: ningun letrero a su costado ni pegado al morro (el generador aleatorio a
 * veces pone uno a 20 cm del costado, y ningun robot puede cambiar de lado desde ahi). Se prueban semillas vecinas hasta una limpia. */
function clearStart(make, seed, dir) {
  for (let k = 0; k < 40; k++) {
    const f = make(seed + 1000 * k, dir);
    if (f.startInLot) return f;
    F.fitToRobot(f, { length: 28.5, rear: 6.3 });
    const p = F.startPose(f), fx = Math.sin(p.yaw), fz = Math.cos(p.yaw);
    const blocked = f.signs.some(s => {
      const dx = s.x - p.x, dz = s.z - p.z, along = dx * fx + dz * fz, lat = Math.abs(dx * fz - dz * fx);
      return along > -15 && along < 60 && lat < 40;
    });
    if (!blocked) return f;
  }
  throw new Error('sin salida despejada para la semilla ' + seed);
}

(async () => {
  const core = await W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const rows = [];
  let bad = 0;
  for (const name of scen) {
    const S = SCEN[name];
    if (!S) throw new Error('escenario desconocido: ' + name);
    for (const seed of seeds) for (const dir of dirs) {
      const field = clearStart(S.field, seed, dir);
      const robot = Object.assign({}, W.robot.PROFILES.largo26d, steer ? { steerGainL: steer[0], steerGainR: steer[1] } : {},
        opt.len ? { bodyLength: +opt.len, rearOverhang: +opt.len - 22.2 } : {});
      const extra = {};
      if (opt.focal) { extra.camera = { focal: +opt.focal }; extra.visionConfig = W.sim.DEFAULT_VISION_TEXT.replace(/focal_px \S+/, 'focal_px ' + opt.focal); }
      if (opt.floor != null) extra.speedFloor = opt.floor.includes(',') ? (() => { const [a, b] = opt.floor.split(',').map(Number); return ph => (/PARK/.test(ph) ? b : a); })() : +opt.floor;
      if (opt.hold === '0') extra.hold = false;
      if (opt.hw) extra.hw = opt.hw;                       // p4 | s3 | s3_240 | ideal (por defecto s3)
      if (opt.oldsteer === '1') { robot.maxSteerDeg = 32; robot.maxSteerDegL = robot.maxSteerDegR = 0; robot.steerCal = null; extra.steerLeftDeg = 32; extra.steerRightDeg = 34; }   // volante anterior (32/34 ideal)
      if (opt.ctrl) extra.ctrlConfig = opt.ctrl.replace(/;/g, String.fromCharCode(10)).replace(/:/g, ' ');
      const sim = new W.sim.Simulation(core, Object.assign({ field, seed, robot, competition: mode, tof: S.tof || {}, lowObstacles: S.low ? S.low(seed, dir) : [] }, extra));
      const t0 = Date.now();
      let vmax = 0, phases = new Set(), autoRun = '';
      while (sim.t < 200 && !sim.finished) {
        sim.run(0.25);
        vmax = Math.max(vmax, sim.robot.v);
        if (sim.cmd) phases.add(sim.cmd.phase);
      }
      const r = sim.run(0.1), a = core.autoStatus();
      autoRun = a ? a.runName : '?';
      const contacts = r.contacts.wall + r.contacts.sign + r.contacts.limiter + (r.contacts.low || 0);
      const wantPark = S.park;
      const okLaps = r.allLaps && r.endReason === 'finished';
      const okEnd = wantPark ? r.parking === 'full' : r.inStartSection;
      const okRun = mode !== 0 || autoRun === S.run;
      const good = okLaps && okEnd && okRun && contacts === 0 && r.violations.length === 0;
      if (!good) bad++;
      const row = { name, seed, dir, good, end: r.endReason, points: r.points, t: +sim.t.toFixed(1), park: r.parking, inStart: r.inStartSection,
        auto: autoRun, contacts, viol: r.violations.map(v => v.kind).join('+'), vmax: Math.round(vmax), tof: a ? a.tofHits : 0, ghost: a ? a.tofGhost : false,
        cpu: ((Date.now() - t0) / 1000).toFixed(0) };
      rows.push(row);
      console.log(`${good ? 'ok   ' : 'FALLA'} ${name.padEnd(6)} ${String(seed).padStart(2)} ${dir.padEnd(3)} | ${row.end.padEnd(9)} ${String(row.points).padStart(2)} pts ${String(row.t).padStart(5)} s` +
        ` | parqueo=${row.park} salida=${row.inStart} | auto="${row.auto}" | contactos=${contacts}${row.viol ? ' infr=' + row.viol : ''} | vmax=${row.vmax} tof=${row.tof}${row.ghost ? ' (fantasma)' : ''} | ${row.cpu} s CPU`);
    }
  }
  console.log(`\n${rows.length - bad}/${rows.length} rondas correctas`);
  process.exit(bad ? 1 : 0);
})();
