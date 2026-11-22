/* Manifiesto de fuentes del controlador experimental.
 *
 * La produccion usa simulator/wasm/manifest.py y core.js aborta si el binario no
 * cuadra con sus fuentes. Aqui el binario es una variante aislada, asi que el
 * manifiesto se guarda a su lado (<wasm>.manifest.json) y benchmark.js lo
 * comprueba: error si el binario no coincide con su manifiesto, aviso si los
 * fuentes han cambiado desde que se compilo.
 *
 *   node manifest.js --sources <mapa.c> <controlador.c>   lista de unidades a compilar
 *   node manifest.js --write <wasm> <mapa.c> <controlador.c>
 *   node manifest.js --verify <wasm>
 */
'use strict';
const fs = require('node:fs'), path = require('node:path'), crypto = require('node:crypto');
const here = __dirname, root = path.resolve(here, '../../..');
const rel = p => path.relative(root, p).split(path.sep).join('/');

/* Orden de compilacion de produccion (simulator/wasm/build.ps1), con las dos piezas
 * que cambian en la variante marcadas. El orden importa: clang enlaza en el orden
 * dado y el binario resultante solo coincide byte a byte con el de produccion si se
 * respeta (comprobado: A0M0 = wro_core.wasm). */
const ORDER = [
  'simulator/wasm/core_api.c',
  'LIDAR System/orchestrator/p4_runtime.c',
  'LIDAR System/main/park_ackermann.c',
  'Motor Control/MIC/mic.c',
  'LIDAR System/main/trace_map.c',
  'LIDAR System/main/trace_parking.c',
  '{map}',
  'LIDAR System/main/camera_table_receiver.c',
  'LIDAR System/main/imu_yaw.c',
  '{controller}',
  'LIDAR System/main/park_planner.c',
  'LIDAR System/main/park_localize.c',
  'LIDAR System/main/odometry.c',
  'LIDAR System/main/race_line.c',
  'LIDAR System/main/it_plan.c',
  'LIDAR System/main/arena_localizer.c',
  'Vision System/main/vision.c',
  'Vision System/main/vision_table.c',
  'shared/sensor_table_protocol.c',
  'shared/config_fields.c'
];
const IMAP = ['LIDAR System/main', 'LIDAR System/orchestrator', 'Vision System/main', 'shared', 'Motor Control/MIC'];

function units(map, controller) {
  return ORDER.map(entry => entry === '{map}' ? map : entry === '{controller}' ? controller : path.join(root, entry));
}

/* Cabeceras visibles desde los directorios de include: si cambia una interface,
 * la medicion puede cambiar aunque la unidad no se haya recompilado. */
function headers() {
  const out = [];
  for (const dir of IMAP) {
    const stack = [path.join(root, dir)];
    while (stack.length) {
      const d = stack.pop();
      for (const e of fs.readdirSync(d, { withFileTypes: true })) {
        const p = path.join(d, e.name);
        if (e.isDirectory()) { if (!e.name.startsWith('.')) stack.push(p); }
        else if (e.name.endsWith('.h')) out.push(p);
      }
    }
  }
  return out;
}

/* Git puede extraer CRLF en Windows y LF en Linux: se normaliza como manifest.py. */
function digest(files) {
  const sha = crypto.createHash('sha256');
  for (const p of [...new Set(files)].sort((a, b) => rel(a).localeCompare(rel(b)))) {
    sha.update(Buffer.from(rel(p), 'utf8')); sha.update('\0');
    sha.update(fs.readFileSync(p).toString('latin1').replace(/\r\n/g, '\n'), 'latin1'); sha.update('\0');
  }
  return sha.digest('hex');
}
const sha256 = p => crypto.createHash('sha256').update(fs.readFileSync(p)).digest('hex');
/* Huella de una fuente con CRLF normalizado: el mismo archivo da lo mismo en un
 * checkout de Windows y de Linux (si no, verificar daria falsa deriva). */
const sha256Source = p => crypto.createHash('sha256').update(fs.readFileSync(p).toString('latin1').replace(/\r\n/g, '\n'), 'latin1').digest('hex');

function fingerprint(map, controller) {
  const u = units(map, controller);
  return { sources_sha256: digest([...u, ...headers()]), wasm_sha256: null,
           files: u.map(p => ({ path: rel(p), sha256: sha256Source(p) })) };
}

function verify(wasm) {
  const file = path.resolve(wasm), mf = file + '.manifest.json';
  if (!fs.existsSync(file)) return { status: 'missing-wasm', wasm: file };
  if (!fs.existsSync(mf)) return { status: 'missing-manifest', wasm: file };
  const saved = JSON.parse(fs.readFileSync(mf, 'utf8'));
  const wasmNow = sha256(file);
  const out = { status: 'ok', wasm: rel(file), sources_changed: [], sources_missing: [] };
  if (saved.wasm_sha256 !== wasmNow) { out.status = 'wasm-mismatch'; out.wasm_sha256 = wasmNow; out.wasm_expected = saved.wasm_sha256; }
  for (const f of saved.files || []) {
    const p = path.join(root, f.path);
    if (!fs.existsSync(p)) out.sources_missing.push(f.path);
    else if (sha256Source(p) !== f.sha256) out.sources_changed.push(f.path);
  }
  if (!out.sources_changed.length && !out.sources_missing.length) return out;
  if (out.status === 'ok') out.status = 'sources-drift';
  return out;
}

module.exports = { fingerprint, verify, units, ORDER, IMAP };

if (require.main === module) {
  const arg = from => process.argv.slice(2 + from);
  /* Una ruta relativa puede venir del directorio actual (por ejemplo
   * simulator/experiments/controller_v2/controller_v2.wasm) o de esta carpeta
   * (local_obstacle_map_v2.c): se acepta la que exista. */
  const abs = p => path.isAbsolute(p) ? p : (fs.existsSync(p) ? path.resolve(p) : path.join(here, p));
  const mode = process.argv[2];
  try {
    if (mode === '--sources') {
      const [map, ctrl] = arg(1).map((p, i) => path.resolve(abs(p)));
      for (const p of units(map, ctrl)) console.log(p);
    } else if (mode === '--write') {
      const [wasm, map, ctrl, ...defines] = arg(1);
      const file = path.resolve(abs(wasm || 'controller_v2.wasm'));
      const fp = fingerprint(path.resolve(abs(map || 'local_obstacle_map_v2.c')), path.resolve(abs(ctrl || 'wro_controller_v2.c')));
      fp.wasm = rel(file); fp.wasm_sha256 = sha256(file);
      if (defines.length) fp.defines = defines;   /* -D con los que se compilo */
      fs.writeFileSync(file + '.manifest.json', JSON.stringify(fp, null, 2) + '\n');
      console.log('manifiesto: ' + rel(file) + '.manifest.json');
    } else if (mode === '--verify') {
      const r = verify(abs(arg(1)[0] || 'controller_v2.wasm'));
      console.log(JSON.stringify(r));
      if (r.status === 'wasm-mismatch' || r.status === 'missing-manifest' || r.status === 'missing-wasm') process.exitCode = 1;
    } else {
      throw Error('uso: --sources <mapa> <controlador> | --write <wasm> [mapa] [controlador] | --verify <wasm>');
    }
  } catch (e) { console.error(e.message); process.exitCode = 1; }
}
