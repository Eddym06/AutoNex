# Fallo de la búsqueda de posición y datos medidos en el carro

Para: **Eddy Manuel** (programador). Fecha: 8 de diciembre de 2026. Rama: `Prueba-1`.

**El fallo está sin corregir a propósito.** Lo corriges tú; este documento reúne lo que se sabe.
En `5e58d26` solo hay un rodeo que cubre las vueltas libres.

## 1. Resumen

La primera búsqueda de la posición en el campo (`arena_acquire`) tarda **entre 340 y 660 ms por
barrido** en el ESP32-P4. El LiDAR entrega un barrido cada ~100 ms. Mientras no encuentra la
posición, el controlador repite la búsqueda en cada barrido, **hasta 40 veces**: unos 14 a 26 s
decidiendo 2 o 3 veces por segundo, con el carro en marcha.

## 2. Cómo se vio

Al activar IT (que necesita la posición), el carro arrancaba y a los ~0,5 s se detenía:

```
I (150350) prueba1: START: arranca en 1 s
W (152115) prueba1: PARADO: sin datos del LiDAR (esquinas=0, rumbo=0)
```

La parada del firmware confundió el cálculo largo con un LiDAR caído.

## 3. Medición

Con el perfilador del propio controlador (`WRO_PROFILE`), milisegundos por sección de un barrido:

```
ciclo 341 ms | sección 0 (arena_step): 327 | planificación y resto: ~14
```

- Sin buscar posición, un ciclo tarda **14 a 27 ms**.
- Según la escena se midieron búsquedas de 336 a 710 ms.

## 4. Causa

- `LIDAR System/main/arena_localizer.c`, `arena_acquire()`: búsqueda por fuerza bruta de
  2 sentidos × 9 rumbos (±8° en pasos de 2°) × 57 posiciones en x (paso 5 cm) × ~22 en z
  (paso 4 cm): unas **22 500 poses**, cada una puntuada contra un tercio de los puntos del barrido.
- `LIDAR System/orchestrator/wro_controller.c`, `arena_step()`: la llama en **cada barrido**
  mientras `!arena.valid`, con `arena_tries < 40` y `corners_done == 0`, en cualquier fase que no
  sea IDLE, DONE o FAULT. No distingue si el carro está parado o rodando.

Límites de la propia búsqueda, útiles en pista: supone que se arranca en la recta de salida, en un
campo de 3 × 3 m con carril de 1 m, y con el carro a **±8° o menos** de la dirección de la recta.

## 5. A qué afecta

| Versión | ¿Afectada? |
|---|---|
| Etiqueta `funcional-una-vuelta` (la que dio la vuelta en pista) | No: la localización está apagada |
| `5e58d26`, 3 vueltas con IT (la que tiene el P4) | Rodeada: busca quieto 5 veces y luego se rinde |
| **Ronda con obstáculos** (`wro_controller` con su configuración por defecto, `arena_enabled = true`) | **Sí, sin ningún rodeo** |
| `main` | Sí: tiene el mismo controlador y localizador |
| Salida desde el parqueo (`start_in_lot`) | Sí: `arena_step` corre antes de mirar la fase, ya en movimiento |
| Simulador | No lo muestra: ver abajo |

**Por qué el simulador nunca lo detectó:** no modela el tiempo de cálculo del barrido. Solo emula
la demora del A* del parqueo (`park_emu_nodes_per_s`). En el PC la búsqueda es instantánea.

## 6. Cómo reproducirlo sin que el carro se mueva

Con el firmware de `5e58d26` y el P4 por USB, envía `G` y un salto de línea: corre la misión
**en seco** (motor y volante desactivados). Otra `G` la detiene. En la consola aparecen
`ciclo lento del controlador: NNN ms` y `ciclo max=NN ms`.

## 7. Qué habría que cambiar (propuestas, sin aplicar)

- `main/arena_localizer.c`: búsqueda de grueso a fino (paso grande y luego afinar alrededor de las
  mejores poses), o repartirla en varios barridos.
- `orchestrator/wro_controller.c` (`arena_step`): no buscar rodando; o calcularla en el segundo
  núcleo, como ya se hace con el plan de IT (`wro_controller_it_worker_step`).
- `orchestrator/lap_mission.c` (`lap_mission_holding`): quitar el rodeo cuando esté resuelto.
- `p4_firmware/main/app_main.c`: revisar la vigilancia del LiDAR (hoy cuenta desde que termina de
  procesarse el barrido).
- **Simulador:** emular el tiempo de cálculo por barrido para que un caso así falle en el PC, y
  recompilar el WebAssembly (`simulator/wasm/build.ps1`, necesita wasi-sdk 25). El WASM actual es
  anterior a los cambios de medidas, rueda y odometría de `Prueba-1`, y los perfiles simulados
  siguen con 28,5 cm de largo y 18,45 cm entre ejes.
- Pruebas a revisar: `tests/test_arena_localizer.c` y `tests/test_wro_controller.c`.

## 8. Datos medidos en el carro

### Velocidad máxima del motor (ruedas en el aire)

Rampa por la orden `M <pct>` del firmware; velocidad con el encoder (1964 cuentas por metro).
CSV completos en [`datos/`](datos/).

| Orden de motor | Pasada 1 (m/s) | Pasada 2 (m/s) |
|---|---|---|
| 20 a 50 % | 0 (no gira) | 0 (no gira) |
| 60 % | 0,19 | 0,10 |
| 70 % | 0,60 | 0,62 |
| 80 % | 1,00 | 1,03 |
| 90 % | 1,40 | 1,43 |
| 100 % | 1,77 | 1,79 |
| **Máximo al 100 %** | **1,79** | **1,81** |
| Empieza a girar | ~56 % | ~61 % |

- El 100 % de la orden es ciclo completo (el tope calculado pasa de 1 y no recorta).
- Es velocidad **en vacío**: en el suelo, con el peso del carro, será menor. Falta medirla.
- El firmware supone `WRO_MOTOR_MAX_CM_S = 135` (también `SPEED_FULL_CM_S` en `speed_loop.h`) y
  la IT está limitada a 125 cm/s.
- **Por confirmar:** 1,8 m/s equivale a unas 1020 rpm en la salida del reductor y la etiqueta del
  motor dice 800 rpm. O el motor es de otra relación, o el encoder cuenta de más a alta velocidad.
  Comprobar con tacómetro o vídeo a cámara lenta antes de ajustar velocidades.

### Otras calibraciones (todas ya en `Prueba-1`)

| Dato | Valor |
|---|---|
| Carro | 26 × 13 cm, entre ejes 16,3 cm, voladizo trasero 3,8 cm, rueda 6,5 cm |
| Encoder (un canal, GPIO23) | 1964 cuentas por metro; pasadas de 1941, 1955 y 1996 |
| LiDAR | desfase -4°, derecha positiva; a 22,8 cm del frente, 5,2 cm del borde derecho, 6,6 cm del izquierdo y 3,0 cm de atrás |
| ToF (SDA 5, SCL 6) | 125 y 128 mm para 127 mm reales; sin corrección |
| Giroscopio | signo +1 (IMU boca abajo); deriva en reposo 0,8°/min; giro de 90° leyó +95,6° |
| Volante | positivo va a la derecha; 32° izquierda, 34° derecha (ver sección 11) |

### Sin probar todavía

- IT en pista.
- La búsqueda de posición con éxito en la pista real.
- Que las cuentas del encoder resten en reversa (solo probado en PC).
- Carril de 60 cm.
- Ronda con obstáculos con las medidas nuevas.

## 9. Cambios posteriores (misma fecha)

- **Centro del servo: 380 → 372** (`sdkconfig.test`). En línea recta el carro tiraba a la derecha y
  el IMU tuvo que mantener el volante 7 a 8° a la izquierda. Los topes no se movieron, así que ahora
  gira algo menos a la izquierda que a la derecha; lo correcto es ajustar el brazo del servo.
- **Velocidad en el suelo:** 1,81 m/s sin y con corrección de rumbo
  (`datos/velocidad_suelo_*.csv`). Igual que en vacío: confirmar que las ruedas no se levantaron y
  medir la distancia con cinta.
- **Grabadora de la corrida:** el firmware guarda en PSRAM cada barrido en marcha (hasta 4000) con
  encoder, rumbo, volante, velocidad, esquinas y estado de IT. Tras la corrida, **sin apagar ni
  reiniciar**, se reconecta el USB y: `python docs/datos/mapear_pista.py descargar NOMBRE`.
  Genera, por corrida, el mapa (`.svg`, `.csv`, `.json`) y el registro de mando (`_mando.csv`).
  Probado en seco; falta una corrida real en pista.
- **Flasheo rápido** (~40 s): `p4_firmware/flash_rapido.ps1`.

## 10. Búsqueda de posición en pista (estimación para calibrar el simulador, 9 dic)

Sacado de las corridas grabadas (`datos/pista/descarga2*`), **no medido con un cronómetro en
`arena_acquire`**. Algoritmo original, compilado con `-O3`.

| Corrida | Tiempo de la búsqueda | Evaluaciones (calculadas) | Puntos válidos (estimados) | Pose |
|---|---|---|---|---|
| 1 | ~560 ms | ~2,08 millones | ~276 | al primer intento |
| 2 | ~415 ms | ~1,45 millones | ~192 | al primer intento |

- **Tasa: ~3,6e6 evaluaciones/s** (±20 %). `sim.js` usa 5,4e6.
- Tiempo = hueco entre el primer y el segundo barrido grabado, menos ~15 ms del resto del ciclo.
- Evaluaciones = 22 572 poses × (puntos / 3) + 8 × puntos. La grabadora guarda 1 de cada 4 puntos.
- La búsqueda de grueso a fino y el caso desviado 10-12° no se midieron.
- En la corrida 2 completó 3 vueltas (12 esquinas) y la IT tomó el mando.

Nota: si el P4 deja de enviar por USB tras correr sin cable, la grabadora se puede leer por JTAG
sin reiniciarlo (OpenOCD `board/esp32p4-builtin.cfg`; símbolo `s_rec`, 532 bytes por barrido).

## 11. Calibración oficial del volante (sustituye al centro 372 de la sección 9)

| | Posición del servo | Ángulo de rueda | Donde llega con motor, en vacío |
|---|---|---|---|
| Izquierda | 330 | 32° | 336 |
| Centro | 384 | 0° | 381 a 385 |
| Derecha | 432 | 34° | 424 a 426 |

- Medido a mano con torque apagado: ruedas rectas 384 (holgura 377 a 388); 30° de rueda en 333
  (izquierda) y 426 (derecha). Los 32° y 34° se ampliaron desde ahí, sin medirlos en la rueda.
- Los valores están en `p4_firmware/main/steering_cal.h`.
- **Sin probar en recta.** Se reporta un detalle mecánico que jala a la izquierda, pero la sección 9
  registró lo contrario: con centro 380 el carro tiraba a la derecha. Comprobarlo antes de correr.
