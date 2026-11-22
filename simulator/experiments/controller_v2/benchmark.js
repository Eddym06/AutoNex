/* Comparacion emparejada con el mismo simulador y sin leer la verdad de la pista
 * desde el controlador. node benchmark.js base|v2 inicio fin [slalom|ronda] */
'use strict';
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const root = path.resolve(__dirname, '../../..'), web = path.join(root, 'simulator/web');
const W = require(path.join(web, 'sim.js')); require(path.join(web, 'core.js'));
async function load(mode) {
  if (mode === 'base') return W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  if (mode !== 'v2') throw Error('controlador: base o v2');
  /* El cargador normal comprueba su propio manifiesto; esta variante aislada
   * mantiene la comprobacion ABI y carga el binario experimental por separado. */
  const sandbox = { WRO: W, WebAssembly, TextEncoder, TextDecoder, Uint8Array, Uint8ClampedArray, Float32Array, Math, Number, Object, Array, Promise };
  sandbox.globalThis = sandbox;
  vm.runInNewContext(fs.readFileSync(path.join(web, 'core.js'), 'utf8'), sandbox, { filename: 'core.js' });
  return W.core.load(fs.readFileSync(path.join(__dirname, 'controller_v2.wasm')));
}
(async () => {
  const mode = process.argv[2] || 'base', first = Number(process.argv[3] || 6), last = Number(process.argv[4] || first), kind = process.argv[5] || 'slalom';
  if (!Number.isInteger(first) || !Number.isInteger(last) || first > last || !['slalom', 'ronda'].includes(kind)) throw Error('argumentos invalidos');
  const core = await load(mode);
  for (let seed = first; seed <= last; seed++) {
    for (const direction of (kind === 'ronda' ? ['ccw', 'cw'] : ['ccw'])) {
      const field = kind === 'slalom'
        ? W.field.create({ direction, signs: [{ color: 'green', x: 100, z: -30 }, { color: 'red', x: 100, z: 25 }] })
        : W.field.randomLayout(seed, { direction, signs: 5, parking: true, startInLot: true, feasible: true, allowGates: false });
      const sim = new W.sim.Simulation(core, { field, seed, robot: W.robot.PROFILES.largo26d, ctrlConfig: kind === 'ronda' ? 'it_enabled 1' : '' });
      const r = sim.run(kind === 'ronda' ? 180 : 45);
      const contacts = r.contacts.wall + r.contacts.sign + r.contacts.limiter;
      const ok = kind === 'ronda' ? r.endReason === 'finished' && r.parking === 'full' && r.points === 62 && !contacts && !r.violations.length
        : r.sections >= 4 && !contacts && !r.violations.length;
      console.log(JSON.stringify({ mode, kind, seed, direction, ok, end: r.endReason, points: r.points, seconds: +sim.t.toFixed(2), sections: r.sections, parking: r.parking, contacts: r.contacts, violations: r.violations }));
    }
  }
})().catch(e => { console.error(e); process.exitCode = 1; });
