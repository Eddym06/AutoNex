/* Controlador experimental de direccion (simulator/experiments/controller_v2):
 * manifiesto de fuentes, carga estricta del binario y criterio del banco.
 * node simulator/tests/test_experiment_v2.js */
const fs = require('node:fs'), path = require('node:path'), assert = require('node:assert/strict');
const exp = path.join(__dirname, '../experiments/controller_v2');
const manifest = require(path.join(exp, 'manifest.js'));
const { load, W } = require(path.join(exp, 'loader.js'));

(async () => {
  /* --- 1. Manifiesto: el binario es el que se compilo y sus fuentes no han cambiado ---
   * Si falla, la medicion guardada en *.jsonl no se corresponde con este arbol. */
  for (const wasm of ['controller_v1.wasm', 'controller_v2.wasm', 'controller_v3.wasm']) {
    const v = manifest.verify(path.join(exp, wasm));
    assert.equal(v.status, 'ok', wasm + ': ' + v.status + ' ' + [...v.sources_changed, ...v.sources_missing].join(', ') +
      ' (recompila con build.ps1 y vuelve a medir el banco)');
  }
  console.log('ok    : el manifiesto ata el binario experimental a sus fuentes');

  /* --- 2. Un wasm sin manifiesto no se carga (no se mide a ciegas) --- */
  const dir = path.join(exp, 'variants');
  fs.mkdirSync(dir, { recursive: true });
  const loose = path.join(dir, 'sin_manifiesto.wasm');
  fs.copyFileSync(path.join(exp, 'controller_v2.wasm'), loose);
  await assert.rejects(() => load(loose), /sin manifiesto/);
  fs.rmSync(loose, { force: true });
  console.log('ok    : un wasm sin manifiesto se rechaza');

  /* --- 3. Criterio del banco: el binario experimental completa el caso de regresion ---
   * No se fija el numero de secciones porque cambia con el C de produccion; si toca
   * algo, pasa por el lado incorrecto o no llega a la cuarta seccion, falla.
   * La correspondencia fuentes -> binario se comprueba con sweep.ps1 -Set verificar. */
  const core = await load('v2');
  const field = W.field.create({ direction: 'ccw', signs: [{ color: 'green', x: 100, z: -30 }, { color: 'red', x: 100, z: 25 }] });
  const sim = new W.sim.Simulation(core, { field, seed: 6, robot: W.robot.PROFILES.largo26d });
  const r = sim.run(45);
  const contacts = r.contacts.wall + r.contacts.sign + r.contacts.limiter;
  assert.equal(contacts, 0, 'el eslalon del banco no debe tocar nada');
  assert.equal(r.violations.length, 0, 'sin infracciones: ' + JSON.stringify(r.violations));
  assert(r.sections >= 4, 'al menos cuatro secciones, seccionó en ' + r.sections);
  console.log('ok    : v2 completa el eslalon de regresion (semilla 6, ' + r.sections + ' secciones)');

  console.log('PASS: manifiesto, carga estricta y criterio del banco');
})().catch(e => { console.error('FALLO:', e.message); process.exitCode = 1; });
