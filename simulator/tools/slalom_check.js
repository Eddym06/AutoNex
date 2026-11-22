/* Reproduce el eslalon con el chasis actual: node simulator/tools/slalom_check.js [semilla-inicio] [semilla-fin] [velocidad-cm-s] [fps]
 * Devuelve error si toca algo, pasa por el lado incorrecto o no llega a la cuarta seccion. */
const fs = require('node:fs'), path = require('node:path');
const web = path.join(__dirname, '../web');
const W = require(path.join(web, 'sim.js'));
require(path.join(web, 'core.js'));
(async () => {
  const core = await W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const first = Number(process.argv[2] || 6), last = Number(process.argv[3] || first);
  const speed = process.argv[4] == null ? null : Number(process.argv[4]);
  const fps = process.argv[5] == null ? null : Number(process.argv[5]);
  if (!Number.isInteger(first) || !Number.isInteger(last) || last < first ||
      (speed != null && (!Number.isFinite(speed) || speed < 3 || speed > 200)) ||
      (fps != null && (!Number.isFinite(fps) || fps <= 0 || fps > 240))) throw Error('semillas o velocidad invalidas');
  let failures = 0;
  for (let seed = first; seed <= last; seed++) {
    const field = W.field.create({ signs: [{ color: 'green', x: 100, z: -30 }, { color: 'red', x: 100, z: 25 }] });
    const sim = new W.sim.Simulation(core, { field, robot: W.robot.PROFILES.largo26d, seed,
      ctrlConfig: speed == null ? '' : 'planner.speed_cm_s ' + speed, camera: fps == null ? {} : { fps } });
    const r = sim.run(45), contacts = r.contacts.wall + r.contacts.sign + r.contacts.limiter;
    const ok = !contacts && !r.violations.length && r.sections >= 4;
    if (!ok) failures++;
    console.log(JSON.stringify({ seed, fps: sim.camCfg.fps, ok, contacts: r.contacts, violations: r.violations, sections: r.sections, end: r.endReason }));
  }
  if (failures) process.exitCode = 1;
})().catch(e => { console.error(e); process.exitCode = 1; });
