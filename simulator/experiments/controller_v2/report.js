/* Resumen con comparacion emparejada de los resultados del banco.
 *
 *   node report.js                        todos los variants/results/*.jsonl
 *   node report.js ruta.jsonl [...]       solo esos
 *
 * Referencia: la configuracion que se llame A0M0 (controlador de produccion). Para
 * cada semilla comun se usa el avance (secciones) y el resultado (ok); con tan pocas
 * semillas se dan los contrastes exactos en vez de promedios sueltos: Fisher para el
 * numero de aprobados y signo para el avance emparejado.
 */
'use strict';
const fs = require('node:fs'), path = require('node:path');
const dir = path.join(__dirname, 'variants/results');

function comb(n, k) { if (k < 0 || k > n) return 0; let r = 1; for (let i = 1; i <= k; i++) r = r * (n - k + i) / i; return r; }
/* McNemar exacto (dos colas) para datos EMPAREJADOS: b = la referencia si y la otra
 * no, c = al contrario. Fisher no vale aqui porque las semillas son las mismas. */
function mcnemar(b, c) {
  const n = b + c;
  if (!n) return 1;
  let tail = 0;
  for (let k = 0; k <= Math.min(b, c); k++) tail += comb(n, k) / Math.pow(2, n);
  return Math.min(1, 2 * tail);
}
/* Prueba de signos, dos colas: k aciertos de n (empates ya descartados). */
function sign(k, n) {
  const ref = comb(n, k) / Math.pow(2, n); let p = 0;
  for (let i = 0; i <= n; i++) { const pr = comb(n, i) / Math.pow(2, n); if (pr <= ref + 1e-12) p += pr; }
  return p;
}
const f3 = x => x.toFixed(3).replace('.', ',');
const mean = a => a.length ? a.reduce((x, y) => x + y, 0) / a.length : NaN;

function load(files) {
  const rows = [];
  for (const f of files) for (const line of fs.readFileSync(f, 'utf8').replace(/^\uFEFF/, '').split(/\r?\n/)) {
    if (!line.trim()) continue;
    try { rows.push(JSON.parse(line)); } catch (e) { console.error('linea ilegible en ' + f); }
  }
  return rows;
}

const files = process.argv.length > 2 ? process.argv.slice(2) : fs.readdirSync(dir).filter(f => f.endsWith('.jsonl')).map(f => path.join(dir, f));
for (const file of files) {
  const rows = load([file]);
  if (!rows.length) continue;
  const configs = [...new Set(rows.map(r => r.mode))];
  const kind = rows[0].kind;
  console.log('\n== ' + path.basename(file) + '  (' + kind + ', ' + rows.length + ' pruebas)');
  /* Por configuracion: aprobados, avance medio de los aprobados y de todas. */
  const stats = {};
  for (const c of configs) {
    const g = rows.filter(r => r.mode === c), ok = g.filter(r => r.ok);
    stats[c] = { n: g.length, ok: ok.length, secOk: mean(ok.map(r => r.sections)), secAll: mean(g.map(r => r.sections)),
                 pts: mean(g.map(r => r.points)), sec: mean(g.map(r => r.seconds)) };
    const s = stats[c];
    console.log(`  ${c.padEnd(8)} ${String(s.ok).padStart(2)}/${String(s.n).padEnd(2)} aprobadas` +
      `  avance medio ${Number.isNaN(s.secOk) ? '   -  ' : s.secOk.toFixed(2).padStart(6)}` +
      `  (todas ${s.secAll.toFixed(2)})  puntos ${s.pts.toFixed(1)}  tiempo ${s.sec.toFixed(1)} s`);
  }
  /* Emparejado contra la referencia: mismas semillas y sentido. */
  const ref = configs.includes('A0M0') ? 'A0M0' : configs[0];
  console.log('  emparejado contra ' + ref + ':');
  for (const c of configs) {
    if (c === ref) continue;
    const pairs = [];
    for (const r of rows.filter(r => r.mode === ref)) {
      const other = rows.find(x => x.mode === c && x.seed === r.seed && x.direction === r.direction);
      if (other) pairs.push({ seed: r.seed, a: r, b: other });
    }
    if (!pairs.length) continue;
    const both = pairs.filter(p => p.a.ok && p.b.ok);
    const dif = both.map(p => p.b.sections - p.a.sections);
    const lower = dif.filter(d => d < 0).length, higher = dif.filter(d => d > 0).length, ties = dif.filter(d => d === 0).length;
    const fa = pairs.filter(p => p.a.ok).length, fb = pairs.filter(p => p.b.ok).length;
    /* Discordantes: solo esos dos numeros dicen algo del cambio de aprobados. */
    const refOkOtherKo = pairs.filter(p => p.a.ok && !p.b.ok).length;
    const refKoOtherOk = pairs.filter(p => !p.a.ok && p.b.ok).length;
    const pM = mcnemar(refOkOtherKo, refKoOtherOk);
    const pS = (lower + higher) ? sign(Math.min(lower, higher), lower + higher) : NaN;
    console.log(`    ${c.padEnd(8)} aprobadas ${fa} -> ${fb} de ${pairs.length}` +
      ` (discordantes ${refOkOtherKo} en contra, ${refKoOtherOk} a favor; McNemar p=${f3(pM)})` +
      `  avance emparejado: menor ${lower}, igual ${ties}, mayor ${higher}` +
      `  media ${Number.isNaN(mean(dif)) ? '-' : mean(dif).toFixed(2)}` + (Number.isNaN(pS) ? '' : ` (signo p=${f3(pS)})`));
  }
}
