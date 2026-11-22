/* Carga el controlador del simulador: el de produccion o un binario experimental.
 *
 * El cargador de produccion (core.js) comprueba el manifiesto de fuentes del wasm
 * de produccion y aborta si la ABI no coincide. Un binario experimental se carga en
 * un contexto aislado con esa misma comprobacion de ABI, y su manifiesto se
 * verifica aqui (manifest.js): error si el wasm no es el que se compilo, aviso si
 * las fuentes han cambiado desde entonces. */
'use strict';
const fs = require('node:fs'), path = require('node:path'), vm = require('node:vm');
const here = __dirname, root = path.resolve(here, '../../..'), web = path.join(root, 'simulator/web');
const W = require(path.join(web, 'sim.js'));
require(path.join(web, 'core.js'));
const manifest = require(path.join(here, 'manifest.js'));

function wasmPath(mode) {
  if (mode === 'v2') return path.join(here, 'controller_v2.wasm');
  if (mode === 'v1') return path.join(here, 'controller_v1.wasm');
  return path.isAbsolute(mode) ? mode : path.resolve(process.cwd(), mode);
}

function checkManifest(file) {
  const v = manifest.verify(file);
  if (v.status === 'wasm-mismatch') throw Error('el wasm no coincide con su manifiesto: ' + v.wasm + ' (recompila con build.ps1)');
  if (v.status === 'missing-manifest') throw Error('wasm sin manifiesto (compilalo con build.ps1): ' + v.wasm);
  if (v.status === 'missing-wasm') throw Error('no existe el wasm: ' + v.wasm);
  if (v.status === 'sources-drift') {
    console.error('aviso: fuentes cambiadas desde la compilacion de ' + v.wasm + ': ' + [...v.sources_changed, ...v.sources_missing].join(', '));
  }
  return v;
}

async function load(mode) {
  if (mode === 'base') return W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  const file = wasmPath(mode);
  checkManifest(file);
  const sandbox = { WRO: W, WebAssembly, TextEncoder, TextDecoder, Uint8Array, Uint8ClampedArray, Float32Array, Math, Number, Object, Array, Promise };
  sandbox.globalThis = sandbox;
  vm.runInNewContext(fs.readFileSync(path.join(web, 'core.js'), 'utf8'), sandbox, { filename: 'core.js' });
  return W.core.load(fs.readFileSync(file));
}

module.exports = { load, wasmPath, checkManifest, W, root, web };
