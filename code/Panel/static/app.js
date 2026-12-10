'use strict';
/* Panel AutoNex: toda la logica de la interfaz. Sin dependencias. */
const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v; else if (k === 'html') e.innerHTML = v;
    else if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v !== false && v != null) e.setAttribute(k, v === true ? '' : v);
  }
  for (const c of kids.flat()) if (c != null) e.append(c.nodeType ? c : document.createTextNode(c));
  return e;
};
const fmt = (v, d = 0) => (v == null || Number.isNaN(v)) ? '–' : Number(v).toFixed(d);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const api = async (path, method = 'GET', body) => {
  const r = await fetch(path, { method, headers: body ? { 'Content-Type': 'application/json' } : {}, body: body ? JSON.stringify(body) : undefined });
  let data = null; try { data = await r.json(); } catch (e) { /* sin cuerpo */ }
  if (!r.ok) throw new Error((data && (data.detail || data.error)) || r.statusText);
  return data;
};
function toast(msg, bad = false) {
  const t = el('div', { class: bad ? 'bad' : '' }, msg); $('#toast').append(t);
  setTimeout(() => t.remove(), bad ? 6000 : 3200);
}
const cssv = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

/* ------------------------------------------------------------------ estado */
const S = {
  schema: null, links: { brain: {}, cam: {} }, tel: {}, steer: {}, telAge: null,
  scan: [], prevScan: [], scanAt: 0, range: 400,
  vals: { cam: {}, brain: {} }, base: { cam: {}, brain: {} }, ctl: {},
  mode: +(localStorage.mode ?? 0), project: localStorage.project || 's3', ports: [],
  driveDir: 0, sweeping: false, dirty: true,
};

/* ------------------------------------------------------------------ websocket */
let ws, wsTimer;
function connectWS() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = ev => onMsg(JSON.parse(ev.data));
  ws.onclose = () => { clearTimeout(wsTimer); wsTimer = setTimeout(connectWS, 1000); };
}
function onMsg(m) {
  switch (m.type) {
    case 'tel': S.tel = m.brain.tel || {}; S.steer = m.brain.steer || {}; S.telAge = m.brain.age; S.camAge = m.cam.age; updateSensors(); break;
    case 'scan': S.prevScan = S.scan; S.scan = m.pts; S.scanAt = performance.now(); S.dirty = true; break;
    case 'links': case 'link': if (m.brain) { S.links.brain = m.brain; S.links.cam = m.cam; } else S.links[m.link.role] = m.link; renderLinks(); break;
    case 'log': addLog(m.src, m.level, m.text); break;
    case 'ack': addLog('brain', 'ack', m.text); break;
    case 'cfg': onCfg(m); break;
    case 'build': onBuild(m); break;
  }
}

/* ------------------------------------------------------------------ conexion */
async function loadPorts() {
  try { S.ports = await api('/api/ports'); } catch (e) { return; }
  for (const box of $$('.conn')) {
    const sel = $('.port', box), cur = sel.value;
    sel.replaceChildren(...S.ports.map(p => el('option', { value: p.device }, `${p.device} · ${p.desc.replace(/\s*\(COM\d+\)/, '')}${p.esp ? ' ★' : ''}`)),
      el('option', { value: 'DEMO' }, 'Demo (simulado)'));
    if (cur && [...sel.options].some(o => o.value === cur)) sel.value = cur;
    else { const esp = S.ports.find(p => p.esp); if (esp && box.dataset.role === 'brain') sel.value = esp.device; }
  }
  fillFlashPorts();
}
function renderLinks() {
  for (const box of $$('.conn')) {
    const l = S.links[box.dataset.role] || {};
    box.classList.toggle('on', !!l.connected);
    $('.go', box).textContent = l.connected ? 'Desconectar' : 'Conectar';
    $('.port', box).disabled = !!l.connected;
    if (l.connected && l.port) { const s = $('.port', box); if ([...s.options].some(o => o.value === l.port)) s.value = l.port; }
  }
  $('#motorNote').hidden = true;
}
for (const box of $$('.conn')) {
  $('.go', box).onclick = async () => {
    const role = box.dataset.role, l = S.links[role] || {};
    try {
      if (l.connected) await api('/api/disconnect', 'POST', { role });
      else {
        await api('/api/connect', 'POST', { role, port: $('.port', box).value });
        if (role === 'brain') setTimeout(() => readParams('brain', true), 900);
        if (role === 'cam') setTimeout(() => readParams('cam', true), 600);
      }
    } catch (e) { toast(e.message, true); }
  };
}
$('#btnPorts').onclick = loadPorts;
setInterval(() => { if (document.visibilityState === 'visible' && !document.activeElement?.matches?.('select.port')) loadPorts(); }, 4000);

/* ------------------------------------------------------------------ pestanas */
function showTab(name) {
  $$('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.tab === name));
  $$('.tab').forEach(t => t.classList.toggle('on', t.id === 'tab-' + name));
  localStorage.tab = name; S.dirty = true;
  if (name === 'sensors') requestAnimationFrame(resizeCanvases);
  if (name === 'sim') loadSim(false);
  if (name === 'mission') requestAnimationFrame(drawRampa);
  if (name === 'camera') { wifiStatus(); if (!$('#wifiSel').options.length) wifiScan(); }
}
$('#tabs').onclick = e => { const b = e.target.closest('button'); if (b) showTab(b.dataset.tab); };

/* ------------------------------------------------------------------ registro del robot */
let logN = 0;
function addLog(src, level, text) {
  const pre = $('#log'), line = el('div', { class: level === 'err' ? 'e' : '' }, `[${src === 'cam' ? 'cám' : 'cer'}] ${text}`);
  pre.append(line); logN++; $('#logCount').textContent = logN;
  while (pre.childElementCount > 300) pre.firstChild.remove();
  pre.scrollTop = pre.scrollHeight;
}
$('#logToggle').onclick = () => $('#logdock').classList.toggle('open');

/* ================================================================== SENSORES */
const map = $('#map'), car = $('#car'), dial = $('#imuDial');
function fit(c) {
  const dpr = devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight;
  if (w && (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr))) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
  const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); return [g, w, h];
}
const resizeCanvases = () => { S.dirty = true; };
addEventListener('resize', resizeCanvases);

const distColor = (d, max) => { const t = clamp(d / max, 0, 1); return `hsl(${170 - t * 150} 85% ${62 - t * 10}%)`; };

function drawMap() {
  const [g, w, h] = fit(map); if (!w) return;
  g.clearRect(0, 0, w, h);
  const cx = w / 2, cy = h * 0.62, max = S.range, pxcm = Math.min(w / 2, cy, h - cy) * 0.94 / max;
  const maxPx = Math.min(w / 2 - 8, cy - 8);
  // anillos y ejes
  g.lineWidth = 1; g.font = '11px system-ui'; g.fillStyle = '#5d6b7d';
  const stepCm = max <= 100 ? 25 : max <= 200 ? 50 : 100;
  for (let r = stepCm; r <= max; r += stepCm) {
    g.strokeStyle = '#1b2633'; g.beginPath(); g.arc(cx, cy, r * pxcm, 0, 7); g.stroke();
    g.fillText(r >= 100 ? (r / 100) + ' m' : r + ' cm', cx + 4, cy - r * pxcm - 3);
  }
  g.strokeStyle = '#1b2633'; g.beginPath(); g.moveTo(cx, cy - maxPx - 6); g.lineTo(cx, cy + maxPx * .55); g.moveTo(cx - maxPx, cy); g.lineTo(cx + maxPx, cy); g.stroke();
  // cono del ToF
  const t = S.tel;
  if (t.tof_ok) {
    const L = Math.min(t.tof_mm / 10, max) * pxcm, half = 12.5 * Math.PI / 180;
    g.fillStyle = 'rgba(251,191,36,.14)'; g.strokeStyle = 'rgba(251,191,36,.5)';
    g.beginPath(); g.moveTo(cx, cy - 20 * pxcm); g.arc(cx, cy - 20 * pxcm, L, -Math.PI / 2 - half, -Math.PI / 2 + half); g.closePath(); g.fill(); g.stroke();
  }
  // barridos: el anterior tenue y el actual brillante
  let vis = 0, nearest = Infinity;
  const plot = (pts, alpha, size) => {
    g.globalAlpha = alpha;
    for (const [a, d] of pts) {
      if (d > max) continue;
      const r = a * Math.PI / 180, x = cx + Math.sin(r) * d * pxcm, y = cy - Math.cos(r) * d * pxcm;
      g.fillStyle = distColor(d, max); g.fillRect(x - size / 2, y - size / 2, size, size);
      if (alpha === 1) { vis++; if (d < nearest) nearest = d; }
    }
    g.globalAlpha = 1;
  };
  plot(S.prevScan, .25, 2.5); plot(S.scan, 1, 3.5);
  // robot (26 x 13 cm)
  const rw = 13 * pxcm, rl = 26 * pxcm;
  g.fillStyle = '#243447'; g.strokeStyle = '#4b6682'; g.lineWidth = 1.5;
  g.beginPath(); g.roundRect(cx - rw / 2, cy - rl * .38, rw, rl, 3); g.fill(); g.stroke();
  g.fillStyle = '#2dd4bf'; g.beginPath(); g.moveTo(cx, cy - rl * .38 - 6); g.lineTo(cx - 5, cy - rl * .38 + 2); g.lineTo(cx + 5, cy - rl * .38 + 2); g.fill();
  const live = performance.now() - S.scanAt < 2000;
  if (!live) { g.fillStyle = '#8a99ab'; g.font = '14px system-ui'; g.textAlign = 'center'; g.fillText(S.links.brain.connected ? 'Esperando barridos del LiDAR…' : 'Sin conexión con el cerebro', cx, cy + maxPx * .45); g.textAlign = 'start'; }
  $('#lidVis').textContent = live ? vis : '–'; $('#lidMin').textContent = live && isFinite(nearest) ? Math.round(nearest) + ' cm' : '–';
  const chip = $('#lidChip'); chip.textContent = live ? 'recibiendo' : 'sin datos'; chip.className = 'chip ' + (live ? 'ok' : 'bad');
}

function drawDial() {
  const g = dial.getContext('2d'), W = dial.width, c = W / 2, yaw = (S.tel.yaw || 0) * Math.PI / 180;
  g.clearRect(0, 0, W, W);
  g.strokeStyle = '#2a3544'; g.lineWidth = 2; g.beginPath(); g.arc(c, c, c - 6, 0, 7); g.stroke();
  g.fillStyle = '#5d6b7d'; g.font = '10px system-ui'; g.textAlign = 'center';
  for (const [t, a] of [['N', 0], ['E', 90], ['S', 180], ['O', 270]]) { const r = a * Math.PI / 180; g.fillText(t, c + Math.sin(r) * (c - 15), c - Math.cos(r) * (c - 15) + 3); }
  g.save(); g.translate(c, c); g.rotate(yaw);
  g.fillStyle = '#2dd4bf'; g.beginPath(); g.moveTo(0, -c + 22); g.lineTo(-9, 10); g.lineTo(0, 4); g.lineTo(9, 10); g.fill(); g.restore();
}

/* Ackermann: vista superior. Angulo + = derecha. */
const WB = 16.3, TRACK = 11.5;
function drawCar() {
  const [g, w, h] = fit(car); if (!w) return;
  g.clearRect(0, 0, w, h);
  const deg = S.steer.deg ?? 0, goal = S.steer.goal ?? deg;
  const sc = Math.min(h / 44, w / 80), cx = w / 2, cy = h * 0.58;
  const X = x => cx + x * sc, Y = y => cy - y * sc;           // y hacia delante (cm); eje trasero en y=0
  g.lineWidth = 1; g.strokeStyle = '#1b2633';
  for (let i = -3; i <= 3; i++) { g.beginPath(); g.moveTo(X(i * 15), 0); g.lineTo(X(i * 15), h); g.stroke(); }
  // chasis
  g.fillStyle = '#1e2c3d'; g.strokeStyle = '#4b6682'; g.lineWidth = 1.5;
  g.beginPath(); g.roundRect(X(-6.5), Y(WB + 5), 13 * sc, (WB + 9) * sc, 4); g.fill(); g.stroke();
  // ruedas traseras
  const wheel = (x, y, ang, color) => {
    g.save(); g.translate(X(x), Y(y)); g.rotate(ang * Math.PI / 180);
    g.fillStyle = color; g.fillRect(-1.1 * sc, -2.8 * sc, 2.2 * sc, 5.6 * sc); g.restore();
  };
  wheel(-TRACK / 2, 0, 0, '#64748b'); wheel(TRACK / 2, 0, 0, '#64748b');
  // Ackermann: centro de giro sobre la prolongacion del eje trasero
  const a = Math.abs(deg) * Math.PI / 180;
  let inner = deg, outer = deg;
  if (Math.abs(deg) > 0.3) {
    const R = WB / Math.tan(a);                               // radio al eje trasero
    const ai = Math.atan(WB / (R - TRACK / 2)) * 180 / Math.PI, ao = Math.atan(WB / (R + TRACK / 2)) * 180 / Math.PI;
    const s = Math.sign(deg); inner = s * ai; outer = s * ao;
    const icx = s * R;                                         // centro (x): derecha si deg>0
    g.setLineDash([4, 4]); g.strokeStyle = '#2dd4bf88'; g.lineWidth = 1;
    for (const wx of [-TRACK / 2, TRACK / 2]) { g.beginPath(); g.moveTo(X(wx), Y(WB)); g.lineTo(X(icx), Y(0)); g.stroke(); }
    g.beginPath(); g.moveTo(X(-TRACK / 2), Y(0)); g.lineTo(X(icx), Y(0)); g.stroke();
    g.setLineDash([]);
    if (Math.abs(icx) < w / sc / 2) { g.fillStyle = '#2dd4bf'; g.beginPath(); g.arc(X(icx), Y(0), 3.5, 0, 7); g.fill(); }
    $('#stRad').textContent = fmt(R, 0);
  } else $('#stRad').textContent = '∞';
  const right = deg >= 0;                                      // rueda derecha es la interior si gira a la derecha
  wheel(-TRACK / 2, WB, right ? outer : inner, '#2dd4bf'); wheel(TRACK / 2, WB, right ? inner : outer, '#2dd4bf');
  // pedido (fantasma)
  if (Math.abs(goal - deg) > 0.6) { g.globalAlpha = .35; for (const wx of [-TRACK / 2, TRACK / 2]) wheel(wx, WB, goal, '#fbbf24'); g.globalAlpha = 1; }
  // flecha de rumbo
  g.strokeStyle = '#8a99ab'; g.fillStyle = '#8a99ab'; g.lineWidth = 2;
  g.beginPath(); g.moveTo(X(0), Y(WB + 7)); g.lineTo(X(0), Y(WB + 12)); g.stroke();
  g.beginPath(); g.moveTo(X(0), Y(WB + 14)); g.lineTo(X(-1.6), Y(WB + 11.5)); g.lineTo(X(1.6), Y(WB + 11.5)); g.fill();
  g.fillStyle = '#8a99ab'; g.font = '12px system-ui'; g.textAlign = 'center';
  g.fillText(`${fmt(deg, 1)}°`, X(0), Y(-5)); g.textAlign = 'start';
}

function updateSensors() {
  const t = S.tel, brain = S.links.brain;
  const stale = S.telAge == null || S.telAge > 1.2;
  const box = $('#connBrain'); box.classList.toggle('stale', !!brain.connected && stale);
  // encoder
  const spd = t.speed_cm_s ?? 0, moving = Math.abs(t.cps ?? 0) > 8 || Math.abs(spd) > 0.5;
  $('#encCnt').textContent = t.enc == null ? '–' : t.enc - (S.encZero || 0);
  $('#encSpd').textContent = fmt(Math.abs(spd), 1);
  const dir = $('#encDir'); dir.className = 'dir ' + (!moving ? 'idle' : (t.cps ?? spd) >= 0 ? 'f' : 'r');
  dir.textContent = !moving ? 'PARADO' : (t.cps ?? spd) >= 0 ? '▲ ADELANTE' : '▼ ATRÁS';
  $('#encDist').textContent = fmt((t.dist_mm ?? NaN) / 10, 1);
  const ec = $('#encChip'); ec.textContent = t.enc_ok ? 'listo' : 'sin encoder'; ec.className = 'chip ' + (t.enc_ok ? 'ok' : 'bad');
  // imu
  $('#imuDps').textContent = fmt(t.dps, 2); $('#imuYaw').textContent = fmt(t.yaw, 1); $('#imuBias').textContent = fmt(t.bias, 3);
  $('#imuN').textContent = t.imu_n ?? '–';
  const ic = $('#imuChip'); ic.textContent = t.imu_n ? (t.imu_err ? `${t.imu_err} errores` : 'autocalibrado') : 'sin datos'; ic.className = 'chip ' + (t.imu_n ? (t.imu_err ? 'warn' : 'ok') : 'bad');
  [['ax', t.ax], ['ay', t.ay], ['az', t.az]].forEach(([k, v]) => {
    const row = $('#ax_' + k); if (!row) return;
    const hi = k === 'az' ? 1.5 : 0.5, c = k === 'az' ? 1 : 0; const p = clamp((v - c) / hi, -1, 1);
    $('i', row).style.left = (50 + Math.min(0, p) * 50) + '%'; $('i', row).style.width = Math.abs(p) * 50 + '%'; $('b', row).textContent = fmt(v, 3);
  });
  // tof
  $('#tofMm').textContent = t.tof_ok ? t.tof_mm : '–'; $('#tofBar').style.width = t.tof_ok ? clamp(t.tof_mm / 1200, 0, 1) * 100 + '%' : '0';
  $('#tofOff').textContent = t.tof_off ?? 0;
  const tc = $('#tofChip');
  if (t.tof_en === 0) { tc.textContent = 'desactivado en el firmware'; tc.className = 'chip'; }
  else { tc.textContent = t.tof_ok ? 'con eco' : 'sin eco'; tc.className = 'chip ' + (t.tof_ok ? 'ok' : 'warn'); }
  S.fwTof = t.tof_en; tofNote();
  if (tofCollect) { if (t.tof_ok && t.t !== tofCollect.last) { tofCollect.vals.push(t.tof_mm); tofCollect.last = t.t; } }
  updateBtn(t);
  // lidar
  $('#lidRev').textContent = t.lid_rev ?? '–'; $('#lidPk').textContent = t.lid_pk ?? '–'; $('#lidChk').textContent = t.lid_chk ?? '–'; $('#lidPts').textContent = t.lid_pts ?? '–';
  // volante
  const st = S.steer, sc = $('#steerChip'); const ok = st.ok ?? st.ready;
  sc.textContent = ok ? 'servo responde' : (st.at ? 'servo sin respuesta' : '–'); sc.className = 'chip ' + (ok ? 'ok' : st.at ? 'bad' : '');
  $('#stGoal').textContent = fmt(st.goal ?? st.deg, 1); $('#stDeg').textContent = fmt(st.deg, 1); $('#stPos').textContent = st.pos ?? '–';
  // camara
  const cb = $('#connCam'); cb.classList.toggle('stale', !!S.links.cam.connected && (S.camAge == null || S.camAge > 3));
  S.dirty = true;
}

function frame() {
  if (S.dirty && $('#tab-sensors').classList.contains('on')) { S.dirty = false; drawMap(); drawCar(); drawDial(); }
  requestAnimationFrame(frame);
}

/* acelerometro: barras */
$('#accBars').append(...['ax', 'ay', 'az'].map(k => el('div', { class: 'ax', id: 'ax_' + k }, el('div', {}, k.toUpperCase() + ' (g)'), el('div', { class: 'bar' }, el('i')), el('b', {}, '–'))));
$('#lidRange').onchange = e => { S.range = +e.target.value; localStorage.range = S.range; S.dirty = true; };
if (localStorage.range) { S.range = +localStorage.range; $('#lidRange').value = S.range; }

/* -- botones de sensores */
const brainCmd = async (name, body = {}) => { try { return await api('/api/cmd/' + name, 'POST', body); } catch (e) { toast(e.message, true); } };
$('#lidReset').onclick = async () => { await brainCmd('lidar_reset'); S.scan = S.prevScan = []; toast('LiDAR: contadores a cero y resincronizado'); };
$('#imuReset').onclick = async () => { toast('IMU: midiendo el sesgo (hasta 8 s, con el robot quieto)…'); await brainCmd('imu_reset'); };
$('#encZero').onclick = () => { S.encZero = S.tel.enc || 0; };

let tofCollect = null;
$('#tofCal').onclick = async () => {
  const known = +$('#tofKnown').value, msg = $('#tofMsg');
  if (!(known >= 20 && known <= 1500)) { msg.textContent = 'Escribe la distancia real en mm (20–1500).'; return; }
  if (S.tel.tof_en === 0) { msg.textContent = 'El firmware conectado se compiló con el ToF desactivado: actívalo en el interruptor, compila y flashea.'; return; }
  if (!S.tel.tof_ok) { msg.textContent = 'El ToF no devuelve eco: apunta a un objeto plano dentro de su alcance.'; return; }
  msg.textContent = 'Midiendo 2 s…'; tofCollect = { vals: [], last: null };
  await new Promise(r => setTimeout(r, 2000));
  const v = tofCollect.vals; tofCollect = null;
  if (v.length < 8) { msg.textContent = `Pocas lecturas válidas (${v.length}). Acércate o cambia de superficie.`; return; }
  const mean = v.reduce((a, b) => a + b, 0) / v.length, sd = Math.sqrt(v.reduce((a, b) => a + (b - mean) ** 2, 0) / v.length);
  if (sd > 8) { msg.textContent = `Lectura inestable (±${sd.toFixed(1)} mm): sujeta el robot o el objeto y repite.`; return; }
  const off = Math.round((S.tel.tof_off || 0) + known - mean);
  if (Math.abs(off) > 500) { msg.textContent = `Corrección de ${off} mm: demasiado grande, revisa el montaje.`; return; }
  await brainCmd('tof_offset', { mm: off });
  msg.textContent = `Medido ${mean.toFixed(1)} mm (±${sd.toFixed(1)}) con ${known} mm reales → corrección ${off} mm, guardada en el robot.`;
};

/* -- ToF: interruptor de compilacion (se lee al compilar y flashear; por defecto apagado) */
function tofNote() {
  const sw = $('#tofEnable'), want = sw.checked, fw = S.fwTof;
  $('#tofSwTxt').textContent = want ? 'ON' : 'OFF'; $('.swl', $('#cardTof')).classList.toggle('on', want);
  $('#tofNote').textContent = fw == null ? (want ? 'Se activará en el próximo build.' : 'Apagado: el próximo build no usa el ToF.')
    : (!!fw === want ? `El firmware conectado ${fw ? 'lo usa' : 'no lo usa'}.` : `⚠ El firmware conectado ${fw ? 'lo usa' : 'no lo usa'}: compila y flashea para aplicar el cambio.`);
}
api('/api/ajustes').then(a => { $('#tofEnable').checked = !!a.tof_enabled; tofNote(); }).catch(() => {});
$('#tofEnable').onchange = async e => {
  try { await api('/api/ajustes', 'POST', { tof_enabled: e.target.checked }); toast(e.target.checked ? 'ToF ACTIVADO: se aplicará al compilar y flashear' : 'ToF desactivado'); }
  catch (err) { toast(err.message, true); e.target.checked = !e.target.checked; }
  tofNote();
};

/* -- boton START: nivel en vivo, contador y modo prueba (las pulsaciones no arrancan la corrida) */
let btnTest = false, btnTestTimer = null, btnN0 = 0, btnDownSince = 0, btnLastN = null, btnLastAt = 0;
function updateBtn(t) {
  const has = t.btn !== undefined, led = $('#btnLed'), chip = $('#btnChip');
  led.className = 'led' + (!has || t.btn < 0 ? ' na' : t.btn ? ' down' : '');
  if (!has) { $('#btnState').textContent = '–'; chip.textContent = 'sin dato'; chip.className = 'chip'; $('#btnCnt').textContent = 'El firmware conectado no informa del botón: recompila y flashea.'; return; }
  if (t.btn < 0) { $('#btnState').textContent = 'SIN BOTÓN'; chip.textContent = 'GPIO desactivado'; chip.className = 'chip warn'; $('#btnCnt').textContent = 'WRO_START_GPIO = −1'; return; }
  $('#btnState').textContent = t.btn ? 'PULSADO' : 'SUELTO';
  if (btnLastN != null && t.btn_n > btnLastN) btnLastAt = performance.now();
  btnLastN = t.btn_n;
  $('#btnCnt').textContent = `Pulsaciones: ${t.btn_n}` + (btnLastAt ? ` · última hace ${Math.round((performance.now() - btnLastAt) / 1000)} s` : '');
  if (t.btn) { if (!btnDownSince) btnDownSince = performance.now(); } else btnDownSince = 0;
  const stuck = btnDownSince && performance.now() - btnDownSince > 4000;
  chip.textContent = stuck ? 'atascado' : btnTest ? 'prueba activa' : 'listo'; chip.className = 'chip ' + (stuck ? 'bad' : btnTest ? 'warn' : 'ok');
  if (stuck) $('#btnMsg').textContent = '⚠ Lleva más de 4 s pulsado: revisa que no esté atascado ni el cable a GND.';
  if (btnTest) {
    const got = t.btn_n - btnN0;
    if (!stuck) $('#btnMsg').textContent = got > 0 ? `✔ El botón responde (${got} pulsación${got > 1 ? 'es' : ''} en esta prueba). Puedes seguir o terminar.` : 'Modo prueba: pulsa el botón del robot. No arrancará la corrida.';
    if (t.btn_test === 0) $('#btnMsg').textContent = '⚠ El robot no confirma el modo prueba (¿firmware viejo?): una pulsación podría arrancar la corrida.';
  }
}
async function btnTestSet(on) {
  btnTest = on; clearInterval(btnTestTimer); btnTestTimer = null;
  $('#btnTest').classList.toggle('on', on); $('#btnTest').textContent = on ? 'Terminar la prueba' : 'Probar el botón';
  if (on) { btnN0 = S.tel.btn_n || 0; $('#btnMsg').textContent = 'Modo prueba: pulsa el botón del robot. No arrancará la corrida.'; }
  else $('#btnMsg').textContent = '';
  await brainCmd('btn_test', { on });
  if (on) btnTestTimer = setInterval(() => { if (!S.links.brain.connected) btnTestSet(false); else brainCmd('btn_test', { on: true }); }, 2000);   // el robot sale solo del modo prueba si dejan de llegar
}
$('#btnTest').onclick = () => { if (!S.links.brain.connected) { toast('Conecta primero el cerebro', true); return; } btnTestSet(!btnTest); };

/* -- motor: flechas con palanca de potencia */
const pwr = $('#pwr'); pwr.value = localStorage.pwr || 50; $('#pwrTxt').textContent = pwr.value + '%';
let driveTimer = null;
const sendDrive = () => api('/api/cmd/drive', 'POST', { pct: S.driveDir * +pwr.value }).catch(e => { stopDrive(false); toast(e.message, true); });
function startDrive(dir) {
  stopDrive(false); S.driveDir = dir; $(dir > 0 ? '#bFwd' : '#bRev').classList.add('hold');
  sendDrive(); driveTimer = setInterval(sendDrive, 150);
}
function stopDrive(send = true) {
  clearInterval(driveTimer); driveTimer = null; const was = S.driveDir; S.driveDir = 0;
  $$('.drv').forEach(b => b.classList.remove('hold'));
  if (send && was && S.links.brain.connected) api('/api/cmd/stop', 'POST', {}).catch(() => {});
}
pwr.oninput = () => { $('#pwrTxt').textContent = pwr.value + '%'; localStorage.pwr = pwr.value; if (S.driveDir) sendDrive(); };
for (const [id, dir] of [['#bFwd', 1], ['#bRev', -1]]) {
  const b = $(id);
  b.addEventListener('pointerdown', e => { b.setPointerCapture(e.pointerId); startDrive(dir); });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(ev => b.addEventListener(ev, () => S.driveDir === dir && stopDrive()));
}
addEventListener('blur', () => stopDrive());
document.addEventListener('visibilitychange', () => document.hidden && stopDrive());
addEventListener('keydown', e => {
  if (e.repeat || e.target.matches('input,select,textarea') || !$('#tab-sensors').classList.contains('on')) return;
  if (e.key === 'ArrowUp') { e.preventDefault(); startDrive(1); } else if (e.key === 'ArrowDown') { e.preventDefault(); startDrive(-1); } else if (e.key === ' ') { e.preventDefault(); stopDrive(); }
});
addEventListener('keyup', e => { if ((e.key === 'ArrowUp' && S.driveDir > 0) || (e.key === 'ArrowDown' && S.driveDir < 0)) stopDrive(); });

/* -- volante */
let sweepTimer = null, sweepT0 = 0, sweepBusy = false;
const SWEEP_AMP = 24, SWEEP_PERIOD_S = 8;          // seno suave: ~19 °/s como mucho, sin llegar a los topes
const steer = deg => api('/api/cmd/steer', 'POST', { deg }).catch(e => { stopSweep(); toast(e.message, true); });
function stopSweep() { clearInterval(sweepTimer); sweepTimer = null; S.sweeping = false; $('#stSweep').classList.remove('on'); }
$('#stSweep').onclick = () => {
  if (S.sweeping) { stopSweep(); steer(0); $('#stSlider').value = 0; return; }
  S.sweeping = true; $('#stSweep').classList.add('on'); sweepT0 = performance.now();
  sweepTimer = setInterval(async () => {
    if (sweepBusy) return;                           // no se encolan ordenes si el robot tarda en contestar
    const deg = +(SWEEP_AMP * Math.sin(2 * Math.PI * (performance.now() - sweepT0) / 1000 / SWEEP_PERIOD_S)).toFixed(1);
    $('#stSlider').value = deg; sweepBusy = true; await steer(deg); sweepBusy = false;
  }, 100);
};
$('#stCenter').onclick = () => { stopSweep(); $('#stSlider').value = 0; steer(0); };
let sliderT = 0;
$('#stSlider').oninput = e => { stopSweep(); const now = performance.now(); if (now - sliderT > 120) { sliderT = now; steer(+e.target.value); } };
$('#stSlider').onchange = e => steer(+e.target.value);

/* -- calibracion: abre el banco de direccion */
$('#stCal').onclick = () => {
  openModal('Calibración de la dirección', el('div', {},
    el('p', {}, 'El banco de dirección habla con su propio firmware (', el('b', {}, 'Servo Bench'), '), que reemplaza al de misión mientras mides. Al terminar, usa «Aplicar al código» dentro del banco y vuelve a flashear la misión.'),
    el('p', {}, 'El panel soltará el puerto del cerebro para que el navegador pueda abrirlo.')),
  [['Cancelar', closeModal], ['Flashear Servo Bench…', () => { closeModal(); S.project = 'servo'; localStorage.project = 'servo'; renderProjects(); showTab('build'); }],
    ['Abrir el banco', async () => { closeModal(); try { await api('/api/release', 'POST', {}); } catch (e) { /* ya libre */ } window.open('/banco_direccion', '_blank'); }, 'accent']]);
};

/* ------------------------------------------------------------------ modal */
function openModal(title, body, actions) {
  const card = $('#mcard'); card.className = 'mcard'; card.replaceChildren(el('h3', {}, title), body, el('div', { class: 'btnrow' }, actions.map(([t, fn, cls]) => el('button', { class: 'btn ' + (cls || ''), onclick: fn }, t))));
  $('#modal').hidden = false;
}
const closeModal = () => { $('#modal').hidden = true; };
$('#modal').addEventListener('click', e => { if (e.target === $('#modal')) closeModal(); });
addEventListener('keydown', e => { if (e.key === 'Escape') closeModal(); });
function ask(title, label, value = '') {
  return new Promise(res => {
    const inp = el('input', { type: 'text', value, maxlength: 60 });
    openModal(title, el('div', {}, el('p', {}, label), inp), [['Cancelar', () => { closeModal(); res(null); }], ['Guardar', () => { closeModal(); res(inp.value.trim() || null); }, 'accent']]);
    inp.focus(); inp.onkeydown = e => { if (e.key === 'Enter') { closeModal(); res(inp.value.trim() || null); } };
  });
}

/* ------------------------------------------------------------------ ayuda («?») */
function helpBtn(key) {
  return HELP[key] ? el('button', { class: 'qm', 'data-help': key, title: 'Qué es y cómo se calibra', 'aria-label': 'Ayuda' }, '?') : null;
}
function showHelp(key) {
  const h = HELP[key]; if (!h) return;
  const body = el('div', {});
  const sec = (title, txt) => { if (txt) body.append(el('h4', {}, title), el('p', {}, txt)); };
  sec('Qué es', h.q); sec('Cómo se calibra o se usa', h.c);
  if (h.p?.length) body.append(el('h4', {}, 'Qué significa cada cosa'), el('dl', {}, h.p.flatMap(([k, v]) => [el('dt', {}, k), el('dd', {}, v)])));
  if (h.n) body.append(el('div', { class: 'hnote' }, h.n));
  openModal(h.t, body, [['Cerrar', closeModal, 'accent']]);
  $('#mcard').classList.add('help');
}
document.addEventListener('click', e => { const b = e.target.closest('[data-help]'); if (b) { e.preventDefault(); showHelp(b.dataset.help); } });

/* ------------------------------------------------------------------ rampa del IT: porcentaje y grafica */
const RAMP_KEYS = ['it.v_max_cm_s', 'it_accel_cm_s2', 'it_decel_cm_s2', 'planner.speed_cm_s'];
S.aMotor = 350;                                   // it.a_motor_cm_s2 por defecto; se actualiza al leer el robot
function rampaWidgets(box) {
  const rng = el('input', { type: 'range', min: 5, max: 100, step: 1, id: 'rampPct' });
  const num = el('input', { type: 'number', min: 5, max: 100, step: 1, id: 'rampPctNum' });
  const apply = pct => {
    pct = clamp(Math.round(pct), 5, 100); rng.value = num.value = pct;
    const acc = clamp(Math.round(pct / 100 * S.aMotor / 10) * 10, 20, 1500), f = S.ctl[keyId('brain', 'it_accel_cm_s2')]?.f;
    if (!f) return; setControl('brain', f.key, acc); commit('brain', f, acc);
  };
  rng.oninput = () => apply(+rng.value); num.onchange = () => apply(+num.value);
  const row = el('div', { class: 'p', title: 'Equivale a la aceleración del IT dividida entre la que da el motor (it.a_motor_cm_s2, 350 cm/s² por defecto)' },
    el('label', {}, el('span', { class: 'mark' }), 'Rampa de aceleración'), el('div', { class: 'val' }, rng, num), el('span', { class: 'unit' }, '% del motor'),
    el('div', { class: 'help', id: 'rampHelp' }));
  const first = $('[data-key="it_accel_cm_s2"]', box); first ? first.after(row) : box.append(row);
  box.append(el('div', { class: 'rampbox' }, el('canvas', { id: 'rampCv' }), el('div', { class: 'rampinfo muted small', id: 'rampInfo' })));
  requestAnimationFrame(drawRampa);
}
function drawRampa() {
  const cv = $('#rampCv'); if (!cv) return;
  const v = S.vals.brain, vmax = v['it.v_max_cm_s'] ?? 150, acc = Math.max(1, v['it_accel_cm_s2'] ?? 250), dec = v['it_decel_cm_s2'] ?? 0, cruise = v['planner.speed_cm_s'] ?? 34;
  const pct = acc / S.aMotor * 100;
  const rng = $('#rampPct'); if (rng && document.activeElement !== $('#rampPctNum')) { rng.value = clamp(Math.round(pct), 5, 100); $('#rampPctNum').value = Math.round(pct); }
  const tUp = vmax / acc, dUp = vmax * vmax / (2 * acc), tDn = dec > 0 ? vmax / dec : 0, dDn = dec > 0 ? vmax * vmax / (2 * dec) : 0;
  const hold = Math.max(0.5, tUp * 0.5), T = tUp + hold + (dec > 0 ? tDn : 0) + 0.3;
  const [g, w, h] = fit(cv); if (!w) return;
  const L = 44, R = 12, Tp = 14, B = 26, W = w - L - R, H = h - Tp - B, Y = vv => Tp + H - vv / (vmax * 1.12) * H, X = t => L + t / T * W;
  g.clearRect(0, 0, w, h); g.font = '11px system-ui'; g.lineWidth = 1;
  // rejilla y ejes
  const step = vmax > 200 ? 100 : vmax > 80 ? 50 : 25; g.textAlign = 'right'; g.fillStyle = '#5d6b7d';
  for (let q = 0; q <= vmax * 1.1; q += step) { g.strokeStyle = '#1b2633'; g.beginPath(); g.moveTo(L, Y(q)); g.lineTo(w - R, Y(q)); g.stroke(); g.fillText(q, L - 6, Y(q) + 4); }
  g.textAlign = 'center'; const ts = T > 4 ? 1 : 0.5; for (let t = 0; t <= T; t += ts) g.fillText(t + ' s', X(t), h - 8);
  // velocidad de crucero del reactivo
  if (cruise < vmax * 1.1) { g.setLineDash([4, 4]); g.strokeStyle = '#fbbf2499'; g.beginPath(); g.moveTo(L, Y(cruise)); g.lineTo(w - R, Y(cruise)); g.stroke(); g.setLineDash([]); g.fillStyle = '#fbbf24'; g.textAlign = 'left'; g.fillText('crucero reactivo ' + cruise, L + 6, Y(cruise) - 4); }
  // perfil: sube con la rampa, mantiene, frena
  const pts = [[0, 0], [tUp, vmax], [tUp + hold, vmax]];
  if (dec > 0) pts.push([tUp + hold + tDn, 0]); else pts.push([tUp + hold + 0.02, 0]);
  g.beginPath(); pts.forEach(([t, q], i) => i ? g.lineTo(X(t), Y(q)) : g.moveTo(X(t), Y(q)));
  g.lineTo(X(pts[pts.length - 1][0]), Y(0)); g.lineTo(X(0), Y(0)); g.closePath(); g.fillStyle = 'rgba(56,189,248,.14)'; g.fill();
  g.beginPath(); pts.forEach(([t, q], i) => i ? g.lineTo(X(t), Y(q)) : g.moveTo(X(t), Y(q))); g.strokeStyle = '#38bdf8'; g.lineWidth = 2.5; g.stroke();
  g.fillStyle = '#38bdf8'; g.textAlign = 'left'; g.fillText(`${Math.round(vmax)} cm/s`, X(tUp) + 6, Y(vmax) - 5);
  g.fillStyle = '#8a99ab'; g.textAlign = 'center'; if (dec <= 0) g.fillText('frena libre', X(tUp + hold) + 34, Y(vmax * .5));
  g.save(); g.translate(12, Tp + H / 2); g.rotate(-Math.PI / 2); g.fillStyle = '#5d6b7d'; g.fillText('cm/s', 0, 0); g.restore();
  $('#rampInfo').textContent = `De 0 a ${Math.round(vmax)} cm/s en ${tUp.toFixed(2)} s y ${Math.round(dUp)} cm de recorrido · ` +
    (dec > 0 ? `frenada de ${Math.round(vmax)} a 0 en ${tDn.toFixed(2)} s (${Math.round(dDn)} cm)` : 'sin rampa de frenado') + ` · aceleración = ${pct.toFixed(0)} % del motor (${S.aMotor} cm/s²)`;
  $('#rampHelp').textContent = pct > 100 ? 'Por encima del 100 %: el motor no llega a esa aceleración, la rampa no se cumplirá.' : '';
}
addEventListener('resize', () => requestAnimationFrame(drawRampa));

/* ================================================================== PARAMETROS */
const keyId = (t, k) => t + ':' + k;
const parseVal = (f, v) => f.type === 'b' ? (v === true || v === 'true' || v === '1') : f.type === 'i' ? Math.round(+v) : f.type === 'e' ? +v : +v;
const sendT = {};

function paramRow(target, f) {
  const id = keyId(target, f.key), row = el('div', { class: 'p', 'data-key': f.key, 'data-scope': f.scope });
  const mark = el('span', { class: 'mark' }), lab = el('label', {}, mark, f.label);
  if (f.help) row.title = f.help;
  let ctl, val;
  const set = v => commit(target, f, v);
  if (f.type === 'b') {
    ctl = el('input', { type: 'checkbox' }); ctl.onchange = () => set(ctl.checked);
    val = el('span', { class: 'sw' }, ctl, el('i'));
  } else if (f.type === 'e') {
    ctl = el('select', {}, f.options.map(([v, t]) => el('option', { value: v }, t))); ctl.onchange = () => set(+ctl.value); val = ctl;
  } else {
    const rng = el('input', { type: 'range', min: f.min, max: f.max, step: f.step });
    const num = el('input', { type: 'number', min: f.min, max: f.max, step: f.step });
    rng.oninput = () => { num.value = rng.value; set(+rng.value); };
    num.onchange = () => { const v = clamp(+num.value, f.min, f.max); rng.value = v; num.value = v; set(v); };
    ctl = { rng, num }; val = el('div', { class: 'val' }, rng, num);
  }
  const rst = el('button', { class: 'rst', title: 'Volver al valor leído del robot', onclick: () => { const b = S.base[target][f.key]; if (b !== undefined) { setControl(target, f.key, b); commit(target, f, b); } } }, '↺');
  row.replaceChildren(lab, val, el('span', { class: 'unit' }, f.unit || '', rst), ...(f.help ? [el('div', { class: 'help' }, f.help)] : []));
  S.ctl[id] = { row, ctl, f, target };
  return row;
}

function setControl(target, key, v) {
  const c = S.ctl[keyId(target, key)]; if (!c) return;
  const f = c.f; v = parseVal(f, v); S.vals[target][key] = v;
  if (f.type === 'b') c.ctl.checked = !!v; else if (f.type === 'e') c.ctl.value = v; else { c.ctl.rng.value = v; c.ctl.num.value = v; }
  markChanged(target, key);
}
function markChanged(target, key) {
  if (target === 'brain' && RAMP_KEYS.includes(key)) drawRampa();
  const c = S.ctl[keyId(target, key)]; if (!c) return;
  const b = S.base[target][key], v = S.vals[target][key];
  c.row.classList.toggle('changed', b !== undefined && v !== b);
}
function commit(target, f, v) {
  S.vals[target][f.key] = v; markChanged(target, f.key);
  if (target === 'cam' && /\.(hue_lo|hue_hi|enabled)$/.test(f.key) && !f.key.startsWith('camera.')) drawHue(f.key.split('.')[0]);
  if (target === 'cam' && f.key.startsWith('camera.') && f.key !== 'camera.apply' && !S.vals.cam['camera.apply'] && performance.now() - (S.applyHint || -1e9) > 10000) {
    S.applyHint = performance.now(); toast('Activa «Aplicar ajustes del sensor»: sin él, este ajuste no llega a la imagen.');
  }
  clearTimeout(sendT[f.key]);
  sendT[f.key] = setTimeout(() => api('/api/param', 'POST', { target, key: f.key, value: f.type === 'b' ? String(!!v) : String(v) }).catch(e => toast(e.message, true)), 180);
  if (target === 'brain' && f.key === 'auto_mode') applyScope();
}

function group(target, g) {
  const box = el('article', { class: 'card group', 'data-scope': g.scope || 'all' },
    el('header', {}, el('h2', {}, g.title), helpBtn((target === 'cam' ? 'cam.' : 'brain.') + g.id)), ...(g.note ? [el('div', { class: 'gnote' }, g.note)] : []), ...g.fields.map(f => paramRow(target, f)));
  if (target === 'brain' && g.id === 'run') rampaWidgets(box);
  return box;
}

function hsvCard(c) {
  const box = el('article', { class: 'card', id: 'hsv-' + c.id });
  box.append(el('header', {}, el('h3', {}, el('span', { class: 'sw-c', style: `background:${c.swatch}` }), c.name), helpBtn('hsv')),
    el('div', { class: 'hue', id: 'hue-' + c.id }), ...c.fields.map(f => paramRow('cam', f)));
  return box;
}
function drawHue(id) {
  const bar = $('#hue-' + id); if (!bar) return;
  const lo = S.vals.cam[id + '.hue_lo'], hi = S.vals.cam[id + '.hue_hi'], on = S.vals.cam[id + '.enabled'] !== false;
  bar.replaceChildren();
  if (lo == null || hi == null) return;
  const seg = (a, b) => bar.append(el('u', { style: `left:${a / 360 * 100}%;width:${Math.max(.8, (b - a) / 360 * 100)}%` }));
  if (lo <= hi) seg(lo, hi + 1); else { seg(lo, 360); seg(0, hi + 1); }
  $('#hsv-' + id).classList.toggle('off', !on);
}

function buildParamTabs() {
  const sc = S.schema;
  const cam = $('#camParams'); cam.replaceChildren(
    el('div', { class: 'hsv' }, sc.camera.hsv.map(hsvCard)),
    el('div', { class: 'pgroups' }, sc.camera.groups.map(g => group('cam', g))));
  const ms = $('#missionParams'); ms.replaceChildren(el('div', { class: 'pgroups' }, sc.brain.groups.map(g => group('brain', g))));
  // modos
  const desc = ['Decide sola la corrida al pulsar START', 'Tres vueltas sin obstáculos', 'Obstáculos, sin aparcar', 'Obstáculos y aparcar', 'Sale del cajón y vuelve a él'];
  $('#modeSeg').replaceChildren(...sc.modes.map(([n, t]) => el('button', { 'data-m': n, onclick: () => setMode(n) }, el('b', {}, t.replace(/ \(.*/, '')), el('span', {}, desc[n]))));
  setModeUI(S.mode);
  for (const t of ['cam', 'brain']) for (const [k, v] of Object.entries(defaultsOf(t))) { S.vals[t][k] = v; setControl(t, k, v); }
  for (const c of sc.camera.hsv) drawHue(c.id);
  applyScope();
}
function defaultsOf(t) {
  const out = {}, sec = S.schema[t === 'cam' ? 'camera' : 'brain'];
  const add = f => { if (f.default != null) out[f.key] = f.default; };
  sec.groups.forEach(g => g.fields.forEach(add)); if (t === 'cam') sec.hsv.forEach(c => c.fields.forEach(add));
  return out;
}
function setModeUI(n) {
  $$('#modeSeg button').forEach(b => b.classList.toggle('on', +b.dataset.m === n));
  $('#modeHelp').textContent = n === 0 ? 'El robot decide si hay cajón y si aparca' : 'Modo manual: tú decides el tipo de corrida';
  S.mode = n; localStorage.mode = n; applyScope();
}
async function setMode(n) {
  setModeUI(n);
  try { await api('/api/cmd/mode', 'POST', { mode: n }); toast('Corrida: ' + S.schema.modes[n][1]); setTimeout(() => readParams('brain', true), 900); } catch (e) { toast(e.message, true); }
}
function applyScope() {
  const auto = S.mode === 0;
  for (const c of Object.values(S.ctl)) {
    if (c.target !== 'brain') continue;
    const lock = (c.f.scope === 'manual' && auto) || (c.f.scope === 'auto' && !auto);
    c.row.classList.toggle('dis', lock);
    c.row.title = lock ? (auto ? 'Lo decide el robot en modo AUTÓNOMO' : 'Solo se usa en modo AUTÓNOMO') : (c.f.help || '');
  }
  $$('#missionParams .group').forEach(g => g.classList.toggle('lock', (g.dataset.scope === 'auto' && !auto)));
}

function onCfg(m) {
  if (m.overrides) return;
  const t = m.target, idx = {};
  const sec = S.schema[t === 'cam' ? 'camera' : 'brain'];
  sec.groups.forEach(g => g.fields.forEach(f => idx[f.key] = f)); if (t === 'cam') sec.hsv.forEach(c => c.fields.forEach(f => idx[f.key] = f));
  let n = 0;
  for (const [k, raw] of Object.entries(m.values)) {
    if (k === 'it.a_motor_cm_s2' && +raw > 0) { S.aMotor = +raw; drawRampa(); }
    if (!idx[k]) continue;
    const v = parseVal(idx[k], raw); S.base[t][k] = v; setControl(t, k, v); n++;
  }
  for (const k of Object.keys(S.ctl)) if (k.startsWith(t + ':')) markChanged(t, k.slice(t.length + 1));
  if (t === 'brain' && 'auto_mode' in m.values) setModeUI(m.values.auto_mode === 'true' ? 0 : (S.mode || 1));
  if (t === 'cam') S.schema.camera.hsv.forEach(c => drawHue(c.id));
  toast(`${t === 'cam' ? 'Cámara' : 'Robot'}: ${n} valores leídos`);
}
async function readParams(target, silent) {
  try { await api(`/api/params/${target}/read`, 'POST'); } catch (e) { if (!silent) toast(e.message, true); }
}

/* barras de herramientas (leer / guardar / restaurar / perfiles) */
async function refreshProfiles() {
  const names = await api('/api/profiles').catch(() => []);
  $$('select.prof').forEach(s => { const cur = s.value; s.replaceChildren(el('option', { value: '' }, names.length ? 'Perfil…' : 'Sin perfiles'), ...names.map(n => el('option', { value: n }, n))); s.value = cur; });
}
for (const bar of $$('.toolbar')) {
  const target = bar.dataset.target;
  bar.onclick = async e => {
    const b = e.target.closest('[data-act]'); if (!b) return;
    const act = b.dataset.act;
    try {
      if (act === 'read') await readParams(target);
      else if (act === 'save') { await api(`/api/params/${target}/save`, 'POST'); toast('Guardado en ' + (target === 'cam' ? 'la cámara' : 'el robot')); }
      else if (act === 'reset') {
        if (!confirm(target === 'cam' ? 'Volver a los valores de fábrica de la cámara?' : 'Quitar todos los ajustes guardados del robot?')) return;
        await api(`/api/params/${target}/reset`, 'POST'); setTimeout(() => readParams(target, true), 600);
      } else if (act === 'psave') {
        const name = await ask('Guardar perfil', 'Nombre del perfil (guarda cámara y misión)'); if (!name) return;
        await api('/api/profiles/' + encodeURIComponent(name), 'PUT', { vals: S.vals, mode: S.mode }); toast('Perfil guardado: ' + name); refreshProfiles();
      } else if (act === 'pload') {
        const name = $('.prof', bar).value; if (!name) { toast('Elige un perfil', true); return; }
        const p = await api('/api/profiles/' + encodeURIComponent(name));
        let n = 0;
        for (const t of ['cam', 'brain']) for (const [k, v] of Object.entries(p.vals?.[t] || {})) {
          const c = S.ctl[keyId(t, k)]; if (!c || S.vals[t][k] === v) continue;
          setControl(t, k, v); commit(t, c.f, parseVal(c.f, v)); n++;
        }
        toast(`Perfil «${name}»: ${n} valores aplicados`);
      }
    } catch (err) { toast(err.message, true); }
  };
}

/* ------------------------------------------------------------------ red y vision de la camara (ESP32-S3 CAM) */
async function wifiStatus() {
  try {
    const s = await api('/api/wifi/estado');
    const chip = $('#wifiChip'), onCam = s.connected && s.ssid === s.cam_ssid;
    $('#wifiNow').textContent = !s.adapter ? 'Este PC no tiene adaptador Wi-Fi activo.' : s.connected ? `Conectado a «${s.ssid}»` : 'Wi-Fi sin conexión';
    chip.textContent = onCam ? 'en la red de la cámara' : s.connected ? 'otra red' : 'desconectado'; chip.className = 'chip ' + (onCam ? 'ok' : '');
    $('#wifiBack').hidden = !(onCam && s.previous);
    if (s.previous) $('#wifiBack').textContent = `Volver a «${s.previous}»`;
  } catch (e) { $('#wifiNow').textContent = e.message; }
}
async function wifiScan() {
  const sel = $('#wifiSel'); sel.replaceChildren(el('option', {}, 'Buscando…'));
  try {
    const nets = await api('/api/wifi/redes');
    sel.replaceChildren(...(nets.length ? nets : [{ ssid: 'AutoNex-Cam', signal: 0, auth: '' }]).map(n =>
      el('option', { value: n.ssid }, `${n.ssid === 'AutoNex-Cam' ? '★ ' : ''}${n.ssid}${n.signal ? ' · ' + n.signal + '%' : ''}${n.auth ? ' · ' + n.auth : ''}`)));
    if ([...sel.options].some(o => o.value === 'AutoNex-Cam')) sel.value = 'AutoNex-Cam';
    if (!nets.some(n => n.ssid === 'AutoNex-Cam')) toast('No veo AutoNex-Cam: enciende la placa de cámara (con el firmware Cam Diag) y vuelve a buscar', true);
  } catch (e) { sel.replaceChildren(el('option', {}, 'sin redes')); toast(e.message, true); }
}
$('#wifiScan').onclick = wifiScan;
$('#wifiGo').onclick = async () => {
  const ssid = $('#wifiSel').value; if (!ssid || ssid === 'Buscando…') return;
  if (!confirm(`Tu PC saldrá de su red actual y se conectará a «${ssid}».\n¿Continuar?`)) return;
  const b = $('#wifiGo'); b.disabled = true; b.textContent = 'Conectando…';
  try { await api('/api/wifi/conectar', 'POST', { ssid, password: $('#wifiPass').value || undefined }); toast('Conectado a ' + ssid); $('#wifiPass').value = ''; }
  catch (e) { toast(e.message, true); }
  b.disabled = false; b.textContent = 'Conectar'; wifiStatus();
};
$('#wifiBack').onclick = async () => { try { const r = await api('/api/wifi/volver', 'POST'); toast('Volviendo a ' + r.ssid); } catch (e) { toast(e.message, true); } setTimeout(wifiStatus, 2500); };

let shotBusy = false, liveTimer = null, lastUrl = null;
async function requestShot(fmt) {
  if (shotBusy) return; shotBusy = true;
  const chip = $('#shotChip'), base = encodeURIComponent($('#camUrl').value.trim());
  chip.textContent = 'pidiendo…'; chip.className = 'chip warn';
  try {
    const r = await fetch(`/api/cam/captura?fmt=${fmt}&save=${$('#shotSave').checked && !$('#shotLive').checked ? 1 : 0}&base=${base}`);
    if (!r.ok) { const d = await r.json().catch(() => ({})); throw new Error(d.detail || r.statusText); }
    const blob = await r.blob(), url = URL.createObjectURL(blob), img = $('#camImg');
    img.onload = () => { img.classList.add('show'); $('#camHint').hidden = true; if (lastUrl) URL.revokeObjectURL(lastUrl); lastUrl = url; };
    img.src = url;
    const saved = r.headers.get('X-Guardada');
    chip.textContent = `${fmt.toUpperCase()} ${(blob.size / 1024).toFixed(0)} KB · ${new Date().toLocaleTimeString()}`; chip.className = 'chip ok';
    if (saved) toast('Guardada en code/Panel/capturas/' + saved);
    visState();
  } catch (e) { chip.textContent = 'sin respuesta'; chip.className = 'chip bad'; $('#camHint').hidden = false; $('#camHint').textContent = e.message; if ($('#shotLive').checked) { $('#shotLive').checked = false; stopLive(); } }
  shotBusy = false;
}
async function visState() {
  try {
    const d = await (await fetch('/api/cam/estado?base=' + encodeURIComponent($('#camUrl').value.trim()))).json();
    const rows = (d.objs || []);
    $('#visTable').replaceChildren(el('div', {}, `Cuadros: ${d.cuadros ?? '–'} · objetos: ${d.objetos ?? rows.length}`),
      rows.length ? el('table', {}, el('thead', {}, el('tr', {}, ['Color', 'x', 'Ancho', 'Distancia'].map(t => el('th', {}, t)))),
        el('tbody', {}, rows.map(o => el('tr', {}, el('td', {}, o.nombre ?? o.color), el('td', {}, o.x), el('td', {}, o.ancho), el('td', {}, o.dist_mm != null ? o.dist_mm + ' mm' : '–'))))) : el('div', {}, 'Sin objetos detectados'));
  } catch (e) { /* sin estado: se queda la imagen */ }
}
const stopLive = () => { clearInterval(liveTimer); liveTimer = null; };
$('#shotJpg').onclick = () => requestShot('jpg');
$('#shotBmp').onclick = () => requestShot('bmp');
$('#shotLive').onchange = e => { stopLive(); if (e.target.checked) { requestShot('jpg'); liveTimer = setInterval(() => $('#tab-camera').classList.contains('on') && requestShot('jpg'), 1200); } };
if (localStorage.camBase) $('#camUrl').value = localStorage.camBase;
$('#camUrl').onchange = e => { localStorage.camBase = e.target.value.trim(); };

/* ================================================================== SIMULACION */
async function loadSim(force) {
  const fr = $('#simFrame'), info = $('#simInfo');
  if (fr.dataset.loaded && !force) return;
  fr.dataset.loaded = '1'; info.textContent = 'ensamblando el simulador…';
  fr.src = '/simulador?t=' + Date.now();
  fr.onload = async () => {
    const r = await api('/api/simulador').catch(() => null);
    info.textContent = r?.built_at ? 'ensamblado ' + new Date(r.built_at * 1000).toLocaleString() + ' · mismo C del firmware (WASM)' : 'mismo C del firmware (WASM)';
  };
}
$('#simReload').onclick = () => loadSim(true);
$('#simRebuild').onclick = async () => {
  $('#simInfo').textContent = 'reconstruyendo…';
  try { const r = await api('/api/simulador/reconstruir', 'POST'); toast(r.ok ? 'Simulador reconstruido' : 'Falló: ' + r.error, !r.ok); } catch (e) { toast(e.message, true); }
  loadSim(true);
};

/* ================================================================== COMPILAR */
function fillFlashPorts() {
  const sel = $('#flashPort'); if (!sel) return; const cur = sel.value;
  const want = (S.schema?.projects[S.project]?.link) || 'brain';
  const linked = S.links[want]?.port;
  sel.replaceChildren(el('option', { value: '' }, '— elegir —'), ...S.ports.map(p => el('option', { value: p.device }, `${p.device} · ${p.desc.replace(/\s*\(COM\d+\)/, '')}${p.esp ? ' ★' : ''}`)));
  sel.value = cur && [...sel.options].some(o => o.value === cur) ? cur : (linked && linked !== 'DEMO' ? linked : (S.ports.find(p => p.esp)?.device || ''));
}
function renderProjects() {
  if (!S.schema) return;
  $('#projList').replaceChildren(...Object.entries(S.schema.projects).map(([id, p]) =>
    el('div', { class: 'proj' + (id === S.project ? ' on' : ''), onclick: () => { S.project = id; localStorage.project = id; renderProjects(); } }, el('b', {}, p.name), el('small', {}, p.link === 'cam' ? 'placa de cámara' : 'cerebro'))));
  const p = S.schema.projects[S.project];
  $('#preset').replaceChildren(...p.presets.map(x => el('option', { value: x.id }, x.name)));
  $('#flashWarn').textContent = S.project === 'servo' ? '⚠ Servo Bench reemplaza el firmware de misión: el coche solo moverá el servo. Después vuelve a flashear «Cerebro ESP32-S3 (misión)».' : '';
  fillFlashPorts(); loadKconfig();
}
async function loadKconfig() {
  const box = $('#kconfig'), note = $('#kcNote'); box.replaceChildren();
  if (S.project !== 's3') { note.textContent = 'solo para el cerebro'; $('#kcApply').disabled = true; return; }
  const r = await api('/api/kconfig/' + S.project).catch(() => null);
  $('#kcApply').disabled = !r?.exists; note.textContent = r?.exists ? 'se escriben en el sdkconfig del proyecto' : 'compila una vez para crear el sdkconfig';
  if (!r?.exists) return;
  for (const o of S.schema.kconfig) {
    const v = r.values[o.key]; if (v === null || v === undefined) continue;
    let ctl;
    if (o.type === 'b') { const i = el('input', { type: 'checkbox', 'data-k': o.key }); i.checked = !!v; ctl = el('span', { class: 'sw' }, i, el('i')); }
    else if (o.type === 'e') { ctl = el('select', { 'data-k': o.key }, o.options.map(([a, b]) => el('option', { value: a }, b))); ctl.value = v; }
    else ctl = el('input', { type: 'number', 'data-k': o.key, value: v });
    box.append(el('div', { class: 'p', title: o.help || '' }, el('label', {}, o.label), ctl));
  }
}
$('#kcApply').onclick = async () => {
  const body = {};
  $$('#kconfig [data-k]').forEach(c => { body[c.dataset.k] = c.type === 'checkbox' ? c.checked : +c.value; });
  try { const r = await api('/api/kconfig/' + S.project, 'POST', body); toast(r.changed.length ? `${r.changed.length} opciones cambiadas: ${r.changed.join(', ')}` : 'Sin cambios'); } catch (e) { toast(e.message, true); }
};
$$('[data-b]').forEach(b => b.onclick = async () => {
  const action = b.dataset.b, port = $('#flashPort').value;
  if (['flash', 'build_flash', 'app_flash'].includes(action) && !port) { toast('Elige el puerto para flashear', true); return; }
  if (S.project === 'servo' && action !== 'build' && !confirm('Servo Bench reemplaza el firmware de misión. ¿Continuar?')) return;
  $('#buildLog').replaceChildren(); $('#progBar').style.width = '0';
  try { await api('/api/build', 'POST', { project: S.project, action, preset: $('#preset').value, port, reconnect: $('#reconn').checked }); } catch (e) { toast(e.message, true); }
});
$('#bStop').onclick = () => api('/api/build/stop', 'POST');
function onBuild(m) {
  const log = $('#buildLog'), st = $('#buildState'), chip = $('#buildChip');
  const busy = m.phase !== 'end';
  $$('[data-b]').forEach(b => b.disabled = busy); $('#bStop').hidden = !busy;
  if (m.line) {
    const cls = /error|fallo|failed/i.test(m.line) ? 'e' : /warning|advertencia/i.test(m.line) ? 'w' : m.phase === 'start' || m.line.startsWith('>') ? 'c' : '';
    const stick = log.scrollTop + log.clientHeight >= log.scrollHeight - 30;
    log.append(el('div', { class: cls }, m.line)); if (stick) log.scrollTop = log.scrollHeight;
    while (log.childElementCount > 1500) log.firstChild.remove();
  }
  if (m.total) { $('#progBar').style.width = (m.done / m.total * 100) + '%'; st.textContent = `compilando ${m.done}/${m.total}`; }
  if (m.phase === 'start') { st.textContent = 'en curso'; st.className = 'chip warn'; chip.hidden = false; chip.textContent = '⚙ compilando'; chip.className = 'chip warn'; }
  if (m.phase === 'end') {
    st.textContent = m.ok ? `listo en ${m.seconds} s` : `falló (${m.seconds} s)`; st.className = 'chip ' + (m.ok ? 'ok' : 'bad');
    chip.textContent = m.ok ? `✔ ${m.seconds} s` : '✘ falló'; chip.className = 'chip ' + (m.ok ? 'ok' : 'bad'); chip.hidden = false;
    if (m.ok) $('#progBar').style.width = '100%';
    toast(m.ok ? `Terminado en ${m.seconds} s` : 'La compilación falló: mira la consola', !m.ok);
    setTimeout(loadKconfig, 500);
  }
}

/* ------------------------------------------------------------------ arranque */
(async function init() {
  S.schema = await api('/api/schema');
  buildParamTabs(); renderProjects(); refreshProfiles();
  const st = await api('/api/status').catch(() => null);
  if (st) { S.links.brain = st.brain; S.links.cam = st.cam; }
  await loadPorts(); renderLinks();
  const log = await api('/api/build/log').catch(() => null);
  if (log?.lines.length) { $('#buildLog').append(...log.lines.map(l => el('div', {}, l))); }
  showTab(location.hash.slice(1) || localStorage.tab || 'sensors');
  if (S.links.brain.connected) setTimeout(() => readParams('brain', true), 300);
  if (S.links.cam.connected) setTimeout(() => readParams('cam', true), 300);
  connectWS(); requestAnimationFrame(frame);
})();
