/* Traza una ronda completa con la verdad del simulador al lado de lo que estima el
 * controlador, para localizar por que no aparca. Uso:
 *   node trace_ronda.js base|v2|ruta.wasm semilla ccw|cw [segundos] [paso]
 * No lee la verdad desde el controlador: solo la usa para evaluar. */
'use strict';
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const root = path.resolve(__dirname, '../../..'), web = path.join(root, 'simulator/web');
const W = require(path.join(web, 'sim.js')); require(path.join(web, 'core.js'));

function load(mode) {
  if (mode === 'base') return W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const file = mode === 'v2' ? path.join(__dirname, 'controller_v2.wasm') : path.resolve(mode);
  const sandbox = { WRO: W, WebAssembly, TextEncoder, TextDecoder, Uint8Array, Uint8ClampedArray, Float32Array, Math, Number, Object, Array, Promise };
  sandbox.globalThis = sandbox;
  vm.runInNewContext(fs.readFileSync(path.join(web, 'core.js'), 'utf8'), sandbox, { filename: 'core.js' });
  return W.core.load(fs.readFileSync(file));
}

/* Pose real en el marco del cajon: u (a lo largo, positivo en el sentido de la
 * carrera), w (desde la pared del cajon hacia la pista) y theta (0 = paralelo). */
function truth(p, lot, ccw) {
  const along = lot.axis === 'x' ? p.x : p.z, lateral = lot.axis === 'x' ? p.z : p.x;
  const centre = (lot.a0 + lot.a1) / 2;
  const dirAlong = lot.axis === 'x' ? Math.sin(p.yaw) : Math.cos(p.yaw);
  const dirLat = lot.axis === 'x' ? Math.cos(p.yaw) : Math.sin(p.yaw);
  const wSign = Math.sign(lot.innerCoord - lot.wallCoord) || 1;
  return { u: (along - centre) * (ccw ? 1 : -1), w: (lateral - lot.wallCoord) * wSign,
           theta: Math.atan2(dirLat * (ccw ? 1 : -1), dirAlong * (ccw ? 1 : -1)) * 180 / Math.PI };
}

(async () => {
  const mode = process.argv[2] || 'v2', seed = Number(process.argv[3] || 22);
  const direction = process.argv[4] === 'cw' ? 'cw' : 'ccw';
  const seconds = Number(process.argv[5] || 180), step = Number(process.argv[6] || 0.5);
  if (!Number.isInteger(seed)) throw Error('semilla invalida');
  const core = await load(mode);
  const field = W.field.randomLayout(seed, { direction, signs: 5, parking: true, startInLot: true, feasible: true, allowGates: false });
  const lot = field.lot, ccw = direction === 'ccw';
  const sim = new W.sim.Simulation(core, { field, seed, robot: W.robot.PROFILES.largo26d, ctrlConfig: 'it_enabled 1' });
  console.log(JSON.stringify({ mode, seed, direction, axis: lot.axis, a0: lot.a0, a1: lot.a1, length: lot.length,
    wallCoord: lot.wallCoord, innerCoord: lot.innerCoord, robot: sim.robot.cfg.bodyLength, fps: sim.camCfg.fps }));
  let lastPhase = null, last = -1, plans = 0, lastPlans = -1, seen = false;
  /* Contactos con instante y posicion: el juez los recibe en cada paso. Sin esto solo
   * se ve el total al final y no se puede localizar el tramo. */
  const contacts = [];
  const judgeUpdate = sim.judge.update.bind(sim.judge);
  sim.judge.update = (t, robot, body, events, done) => {
    for (const e of events) {
      if (e.kind !== 'wall' && e.kind !== 'limiter' && e.kind !== 'sign') continue;
      const c = sim.cmd || {};
      contacts.push({ t: +t.toFixed(2), kind: e.kind, x: +robot.x.toFixed(1), z: +robot.z.toFixed(1),
        yaw: +(robot.yaw * 180 / Math.PI).toFixed(0), v: +(robot.v || 0).toFixed(0),
        phase: c.phase, action: c.action, steer: +(c.steer || 0).toFixed(1) });
      console.log(`t=${t.toFixed(2)} CONTACTO ${e.kind} pos=(${robot.x.toFixed(1)}, ${robot.z.toFixed(1)}) rumbo=${(robot.yaw * 180 / Math.PI).toFixed(0)} v=${(robot.v || 0).toFixed(0)} ${c.phase}/${c.action} volante=${(c.steer || 0).toFixed(1)}`);
    }
    return judgeUpdate(t, robot, body, events, done);
  };
  while (sim.t < seconds && !sim.finished) {
    sim.tick();
    const c = sim.cmd || {};
    if (!seen) {
      const s0 = core.traceParking();
      if (s0.seen) {
        seen = true;
        const t = truth(sim.robot.pose(), lot, ccw);
        console.log(`t=${sim.t.toFixed(2)} CAJON VISTO verdad(u=${t.u.toFixed(1)}, w=${t.w.toFixed(1)}, th=${t.theta.toFixed(1)}) fase=${c.phase}/${c.action} v=${sim.robot.v.toFixed(0)}`);
      }
    }
    const park = c.phase === 'PARK_SEARCH' || c.phase === 'PARKING' || c.phase === 'PARK_EXIT';
    if (c.phase !== lastPhase) {
      lastPhase = c.phase;
      const t = truth(sim.robot.pose(), lot, ccw), e = c.park || {};
      console.log(`t=${sim.t.toFixed(2)} FASE ${c.phase} verdad(u=${t.u.toFixed(1)}, w=${t.w.toFixed(1)}, th=${t.theta.toFixed(1)}) estima(u=${(e.u || 0).toFixed(1)}, w=${(e.w || 0).toFixed(1)}, th=${(e.theta || 0).toFixed(1)}) lost=${e.lost ? 1 : 0} v=${sim.robot.v.toFixed(0)}`);
    }
    if (park && sim.t - last >= step) {
      last = sim.t;
      const t = truth(sim.robot.pose(), lot, ccw), e = c.park || {}, p = core.parkPlan(), s = core.traceParking();
      if (p.plans !== lastPlans) { lastPlans = p.plans; plans++; }
      console.log(`t=${sim.t.toFixed(1)} ${c.phase}/${c.action} v=${sim.robot.v.toFixed(0)} ` +
        `verdad(u=${t.u.toFixed(1)}, w=${t.w.toFixed(1)}, th=${t.theta.toFixed(1)}) est(u=${(e.u || 0).toFixed(1)}, w=${(e.w || 0).toFixed(1)}, th=${(e.theta || 0).toFixed(1)}) ` +
        `lost=${e.lost ? 1 : 0} mov=${e.move || 0} plan(found=${p.found ? 1 : 0} exp=${p.expanded} n=${p.count} idx=${p.index} meta=${p.atGoal ? 1 : 0} abortDev=${p.abortDev} abortArc=${p.abortArc} rest=${(p.remainingCm || 0).toFixed(0)} hits=${p.goalHits} noplan=${p.noplanMoves} planes=${p.plans} nodos=${p.planNodes}) ` +
        `spot(status=${s.status} seen=${s.seen ? 1 : 0} pared=${s.wallCells})`);
    }
  }
  const r = sim.result();
  console.log(JSON.stringify({ fin: { end: r.endReason, points: r.points, sections: r.sections, parking: r.parking,
    seconds: +sim.t.toFixed(2), contacts: r.contacts, violations: r.violations.map(v => v.kind + '@' + v.t.toFixed(1)) } }));
  if (contacts.length) console.log(JSON.stringify({ contactos: contacts }));
})().catch(e => { console.error(e); process.exitCode = 1; });
