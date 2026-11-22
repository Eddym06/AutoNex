/* Comparacion emparejada con el mismo simulador y sin leer la verdad de la pista
 * desde el controlador.
 *   node benchmark.js base|v2|<ruta.wasm> inicio fin [slalom|ronda]
 * Cualquier otro nombre se interpreta como una variante compilada con build.ps1
 * (ruta absoluta o relativa a esta carpeta). */
'use strict';
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const root = path.resolve(__dirname, '../../..'), web = path.join(root, 'simulator/web');
const W = require(path.join(web, 'sim.js')); require(path.join(web, 'core.js'));
const manifest = require(path.join(__dirname, 'manifest.js'));

function wasmPath(mode) {
  if (mode === 'v2') return path.join(__dirname, 'controller_v2.wasm');
  return path.isAbsolute(mode) ? mode : path.resolve(process.cwd(), mode);
}

/* Comprobacion del manifiesto de fuentes: el binario debe coincidir con el que se
 * compilo y, si las fuentes han cambiado desde entonces, se avisa por stderr para
 * que la medicion no quede como si fuera del arbol actual. */
function checkManifest(file) {
  const v = manifest.verify(file);
  if (v.status === 'wasm-mismatch') throw Error('el wasm no coincide con su manifiesto: ' + v.wasm + ' (recompila con build.ps1)');
  if (v.status === 'missing-manifest') throw Error('wasm sin manifiesto (compilalo con build.ps1): ' + v.wasm);
  if (v.status === 'sources-drift') {
    console.error('aviso: fuentes cambiadas desde la compilacion de ' + v.wasm + ': ' + [...v.sources_changed, ...v.sources_missing].join(', '));
  }
  return v.status;
}

async function load(mode) {
  if (mode === 'base') return W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const file = wasmPath(mode);
  checkManifest(file);
  /* El cargador normal comprueba su propio manifiesto; esta variante aislada
   * mantiene la comprobacion ABI y carga el binario experimental por separado. */
  const sandbox = { WRO: W, WebAssembly, TextEncoder, TextDecoder, Uint8Array, Uint8ClampedArray, Float32Array, Math, Number, Object, Array, Promise };
  sandbox.globalThis = sandbox;
  vm.runInNewContext(fs.readFileSync(path.join(web, 'core.js'), 'utf8'), sandbox, { filename: 'core.js' });
  return W.core.load(fs.readFileSync(file));
}
(async () => {
  const mode = process.argv[2] || 'base', first = Number(process.argv[3] || 6), last = Number(process.argv[4] || first), kind = process.argv[5] || 'slalom';
  /* Extra de configuracion separado por ';' (por ejemplo "park_margin_cm 2") para
   * medir un parametro de produccion sin recompilar. */
  const extra = (process.argv[6] || '').split(';').map(s => s.trim()).filter(Boolean).join('\n');
  if (!Number.isInteger(first) || !Number.isInteger(last) || first > last || !['slalom', 'ronda'].includes(kind)) throw Error('argumentos invalidos');
  const core = await load(mode);
  for (let seed = first; seed <= last; seed++) {
    for (const direction of (kind === 'ronda' ? ['ccw', 'cw'] : ['ccw'])) {
      const field = kind === 'slalom'
        ? W.field.create({ direction, signs: [{ color: 'green', x: 100, z: -30 }, { color: 'red', x: 100, z: 25 }] })
        : W.field.randomLayout(seed, { direction, signs: 5, parking: true, startInLot: true, feasible: true, allowGates: false });
      const base = kind === 'ronda' ? 'it_enabled 1' : '';
      const sim = new W.sim.Simulation(core, { field, seed, robot: W.robot.PROFILES.largo26d,
        ctrlConfig: [base, extra].filter(Boolean).join('\n') });
      /* Repasadas: cambios de sentido con movimiento durante el parqueo, con el mismo criterio
       * que simulator/tests/parkentry.js (por debajo de 2 cm/s el motor no arranca). */
      const speeds = [];
      const tick = sim.tick.bind(sim);
      sim.tick = () => {
        const r = tick();
        const c = sim.cmd;
        if (c && (c.phase === 'PARKING' || c.phase === 'PARK_EXIT')) speeds.push(c.speed);
        return r;
      };
      const r = sim.run(kind === 'ronda' ? 180 : 45);
      let reversals = 0, lastSign = 0;
      for (const s of speeds) {
        if (Math.abs(s) < 2.0) continue;
        const sign = s > 0 ? 1 : -1;
        if (lastSign && sign !== lastSign) reversals++;
        lastSign = sign;
      }
      const contacts = r.contacts.wall + r.contacts.sign + r.contacts.limiter;
      const ok = kind === 'ronda' ? r.endReason === 'finished' && r.parking === 'full' && r.points === 62 && !contacts && !r.violations.length
        : r.sections >= 4 && !contacts && !r.violations.length;
      console.log(JSON.stringify({ mode, kind, seed, direction, ok, end: r.endReason, points: r.points, seconds: +sim.t.toFixed(2), sections: r.sections, parking: r.parking, reversals, contacts: r.contacts, violations: r.violations }));
    }
  }
})().catch(e => { console.error(e); process.exitCode = 1; });
