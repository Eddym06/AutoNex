/* Diagnostico de fusion usando exclusivamente la verdad del simulador para evaluar,
 * nunca como entrada al controlador. Uso: node simulator/tools/fusion_diagnostic.js semilla [segundos] */
'use strict';
const fs = require('node:fs'), path = require('node:path');
const web = path.join(__dirname, '../web');
const W = require(path.join(web, 'sim.js'));
require(path.join(web, 'core.js'));
(async () => {
  const seed = Number(process.argv[2] || 7), seconds = Number(process.argv[3] || 45);
  if (!Number.isInteger(seed) || seed < 1 || !Number.isFinite(seconds) || seconds <= 0)
    throw new Error('semilla o duracion invalida');
  const core = await W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const field = W.field.create({ signs: [{ color: 'green', x: 100, z: -30 }, { color: 'red', x: 100, z: 25 }] });
  const sim = new W.sim.Simulation(core, { field, robot: W.robot.PROFILES.largo26d, seed });
  const counts = { scans: 0, confirmed: 0, correct: 0, wrongColor: 0, distant: 0, unconfirmed: 0 };
  const examples = [];
  const original = sim.handle.bind(sim);
  sim.handle = event => {
    original(event);
    if (event.type !== 'scan' || !sim.started) return;
    counts.scans++;
    const pose = sim.robot.pose(), sn = Math.sin(pose.yaw), cs = Math.cos(pose.yaw);
    for (const obj of (sim.snapshot.debug.colored || [])) {
      if (!obj.confirmed) { counts.unconfirmed++; continue; }
      counts.confirmed++;
      const wx = pose.x + cs * obj.x + sn * obj.forward;
      const wz = pose.z - sn * obj.x + cs * obj.forward;
      let nearest = null, distance = Infinity;
      for (const sign of field.signs) {
        const d = Math.hypot(sign.x - wx, sign.z - wz);
        if (d < distance) { distance = d; nearest = sign; }
      }
      const label = obj.color === 1 ? 'red' : obj.color === 2 ? 'green' : 'other';
      /* 15 cm admite error de pose, avance hasta la orden y la cara del pilar. */
      let kind = 'correct';
      if (!nearest || distance > 15) kind = 'distant';
      else if (label !== nearest.color) kind = 'wrongColor';
      counts[kind]++;
      if (kind !== 'correct' && examples.length < 8)
        examples.push({ t: +sim.t.toFixed(2), kind, assigned: label, nearest: nearest && nearest.color,
          errorCm: +distance.toFixed(1), estimated: [+wx.toFixed(1), +wz.toFixed(1)],
          truth: nearest && [+nearest.x.toFixed(1), +nearest.z.toFixed(1)] });
    }
  };
  const result = sim.run(seconds);
  console.log(JSON.stringify({ seed, fps: sim.camCfg.fps, counts, examples,
    outcome: { end: result.endReason, sections: result.sections, violations: result.violations, contacts: result.contacts } }, null, 2));
})().catch(e => { console.error(e); process.exitCode = 1; });
