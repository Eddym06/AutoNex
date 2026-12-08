/* Rampas de aceleracion y de frenado de la IT (vueltas libres, misma configuracion que lap_mission_config).
 * En la corrida real en pista (docs/datos/pista/descarga2_corrida2_mando.csv) la orden saltaba de 40 a 125 cm/s en 0,2 s y bajaba de 125 a 75 en un solo
 * barrido; el eje trasero derrapaba al salir de la curva y al frenar para la siguiente. Aqui se comprueba que, con las rampas puestas, la orden de
 * velocidad de IT no sube ni baja mas de lo configurado (it_accel_cm_s2, it_decel_cm_s2) y que sin ellas si lo hace (la prueba detecta el problema).
 *   node simulator/tests/test_it_ramps.js */
const assert = require('assert/strict');
const fs = require('fs');
const path = require('path');
const web = path.join(__dirname, '../web');
const W = require(path.join(web, 'sim.js'));
require(path.join(web, 'core.js'));

const BASE = ['laps 3', 'it_enabled 1', 'it_external_worker 1', 'it.v_max_cm_s 125', 'planner.speed_cm_s 40', 'parking_enabled 0', 'start_in_lot 0',
  'turnaround_enabled 0', 'pivot_enabled 0', 'sidestep_enabled 0', 'peek_enabled 0', 'odometry_enabled 1', 'odom.wheel_diameter_cm 6.5',
  'arena_enabled 1', 'arena_signs_enabled 0', 'arena_gates_corners 0', 'planner.steer_hard_deg 25'].join('\n');
const ACCEL = 150, BRAKE = 180;
const RAMPS = `it_accel_cm_s2 ${ACCEL}\nit_decel_cm_s2 ${BRAKE}\nit.a_motor_cm_s2 ${ACCEL}\nit.a_brake_cm_s2 ${BRAKE}`;

/* Mayores subida y bajada (cm/s2) de la orden de velocidad entre barridos, mientras manda IT o durante el relevo al reactivo (fase RUN). */
function steps(core, direction, seed, extra) {
  const field = W.field.randomLayout(seed, { direction, signs: 0, parking: false, startInLot: false, feasible: true, allowGates: false });
  const robot = Object.assign({}, W.robot.PROFILES.largo26d, { maxAccel: 350, speedTauS: 0.08, speedGain: 1 });
  const sim = new W.sim.Simulation(core, { field, seed, robot, ctrlConfig: BASE + '\n' + extra });
  let prev = null, up = 0, down = 0, itSeen = false, finished = false;
  while (sim.t < 150 && !sim.finished) {
    sim.run(0.1);
    const c = sim.cmd;
    if (!c) continue;
    const it = sim.core.itState(false).active;
    if (it) itSeen = true;
    /* El arranque desde parado (0 -> 40) y la parada final (DONE) no son de IT. */
    if (prev && c.phase === 'RUN' && prev.phase === 'RUN' && itSeen && prev.speed > 20) {
      const a = (c.speed - prev.speed) / 0.1;
      if (a > up) up = a;
      if (a < down) down = a;
    }
    prev = c;
  }
  finished = sim.finished;
  return { up, down, itSeen, finished };
}

(async () => {
  const core = await W.core.load(fs.readFileSync(path.join(web, 'wro_core.wasm')));
  for (const [direction, seed] of [['ccw', 1], ['cw', 2]]) {
    const sin = steps(core, direction, seed, '');
    const con = steps(core, direction, seed, RAMPS);
    assert(sin.itSeen && con.itSeen, `${direction}: la IT llega a mandar`);
    assert(con.finished, `${direction}: con rampas la ronda termina`);
    /* Sin rampas la orden baja de golpe (la corrida real: 125 -> 75 en un barrido = -500 cm/s2 o mas). */
    assert(sin.down < -2 * BRAKE, `${direction}: sin rampas la orden frena de golpe (${sin.down.toFixed(0)} cm/s2)`);
    /* Con rampas no pasa de lo configurado (margen del 15 % por el reloj de los barridos). */
    assert(con.up <= 1.15 * ACCEL, `${direction}: sube a ${con.up.toFixed(0)} cm/s2, tope ${ACCEL}`);
    assert(con.down >= -1.15 * BRAKE, `${direction}: baja a ${con.down.toFixed(0)} cm/s2, tope ${BRAKE}`);
    console.log(`ok  ${direction} semilla ${seed}: sin rampas sube ${sin.up.toFixed(0)} / baja ${sin.down.toFixed(0)} cm/s2; con rampas sube ${con.up.toFixed(0)} / baja ${con.down.toFixed(0)} cm/s2`);
  }
  console.log('PASS: rampas de aceleracion y de frenado de la IT');
})().catch(e => { console.error(e); process.exit(1); });
