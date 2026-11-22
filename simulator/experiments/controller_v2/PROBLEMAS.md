# Problemas del controlador experimental

Cada apartado dice qué está comprobado, con qué comando se reproduce y qué falta. Las
mediciones de este documento salen del banco de este directorio sobre el estado
confirmado en `bf7faf2`; el banco reproduce los 30 resultados guardados en `*.jsonl`.

## 1. El parqueo falla en una ronda completa (causa localizada; cerrado con la candidata v3)

- **Reproducción:** `node simulator/experiments/controller_v2/benchmark.js v2 22 22 ronda`
  (dirección `ccw`), o `A0M1` en el factorial.
- **Observado:** 77,71 s simulados, 24 secciones, 44 puntos y `parking: null`, sin contacto
  ni infracción. Producción, en el mismo caso, 62 puntos y parqueo completo. En las rondas
  1–8 aparece también el mismo fallo en la semilla 5 horaria (v2 pasa 14 de 16).
- **Causa medida:** es **la maniobra de observación**, no la asociación. El factorial lo
  aísla: sólo asociación 4/4 rondas (idéntico a producción); sólo maniobra 3/4, con este
  mismo fallo. Quitarle el tope de 22 cm/s a la maniobra también lo arregla (4/4 en las dos
  variantes sin tope), así que el disparador es la aproximación lenta y más separada de la
  pared que introduce el tope. La maniobra llega al cajón unos 7 cm más lejos de la pared y
  **entra en `PARKING` 45,5 cm antes de donde cree**: acepta un ajuste de la adquisición con
  `wall_hits = 50` y `score = 54,2` cuando el mínimo de producción es 50/50
  (`LIDAR System/main/park_localize.c`, `PARK_ACQ_MIN_WALL/SCORE`). Ese ajuste tiene 45,5 cm
  de error en `u` (lateral y rumbo, correctos); el plan se ejecuta desde una pose falsa y
  el coche se detiene 46,7 cm antes del cajón con el planificador ya en la meta. El ajuste
  bueno, cuando llega, tiene `wall_hits = 117` y `score = 130,6` y `u` con 1,3 cm de error.
- **Traza:** `node simulator/experiments/controller_v2/trace_ronda.js v2 22 ccw 180 0,5`
  (`est(u=…)` frente a `verdad(u=…)` en cada barrido de la maniobra).
- **Corrección propuesta y medida:** subir el mínimo a 65/65. Con
  `build.ps1 -Define PARK_ACQ_MIN_WALL=65,PARK_ACQ_MIN_SCORE=65.0f` la semilla 22
  antihoraria pasa (62 puntos, parqueo completo, 80,51 s) y el ajuste aceptado pasa a ser el
  bueno (`wall_hits = 117`, error de `u` 1,3 cm); también pasa la semilla 5 horaria. Las
  rondas 1–8 y 21–22 con el controlador de producción y 65/65 pasan todas (20 de 20) y con v2
  19 de 20 (el fallo que queda es el contacto de pared del apartado 1b, no el parqueo).
- **Pendiente:** decidir si el umbral sube en producción (afecta también al controlador
  actual) y repetir el barrido de rondas que sostiene el valor 50/50 en `ESTADO.md`
  (48 de 48 con 62 puntos) antes de cambiarlo. Combinado con la guarda del apartado 1b, la
  candidata `controller_v3.wasm` deja las 20 rondas en 20 de 20 sin contactos; el experimento
  deja el umbral de producción intacto.

## 1b. Roce con la pared al aparcar (causa localizada; cerrado con la candidata v3)

- **Observado:** `benchmark.js v2 7 7 ronda` en sentido antihorario: 62 puntos y parqueo
  completo, pero **5 contactos con la pared** y ronda no válida. Producción, en el mismo
  caso, 0 contactos. El umbral 65/65 del apartado 1 no lo cambia.
- **Traza:** `trace_ronda.js v2 7 ccw 180 0,2`. Los cinco contactos son **un solo roce de
  0,06 s** (cinco pasos de física) a t ≈ 72,5 s, siempre en el mismo punto: a **7,4 cm de la
  pared** y con el coche a 20–40° respecto a ella, en fase `PARKING` con 30° de volante. No
  ocurre en la fase `RUN`, así que **no es el giro de la maniobra de observación**: es el
  plan de entrada al cajón el que pasa por esa esquina.
- **Lo que no funciona:** acotar el giro de la maniobra con `local_planner_arc_clear` (30 y
  45 cm) no cambia nada (la maniobra no se ejecuta aparcando); y `park_margin_cm` (2 cm) no
  cambia el plan. La guarda que sí manda es `PARK_ENTRY_CHECK_MARGIN_CM` (holgura con la que
  se comprueba cada arco del plan de entrada, `wro_controller.c:1205`, valor 0,75).
- **Corrección medida:** con `PARK_ENTRY_CHECK_MARGIN_CM=1.5f` el roce desaparece (0
  contactos, 62 puntos) y las 20 rondas de 1–8 y 21–22 quedan sin un solo contacto.
- **Pendiente:** repetir el barrido de 24 rondas que fijó 0,75 (comentario en
  `wro_controller.c:1205`) antes de subirlo en producción. En este banco, producción con 1,5
  también pasa 20 de 20, así que no se ha visto coste en aprobados, pero no se ha medido el
  coste en repasadas.

## 2. Menor avance en el eslalon (descompuesto; con significación al ampliar la muestra)

- **Observado (semillas 6–16, emparejadas):** producción 9/11 con 13,22 secciones de media
  en sus aprobadas; v2 11/11 con 11,73.
- **Descomposición:** sólo asociación 6/11 (12,67); sólo maniobra 9/11 (12,44); maniobra sin
  el tope de 22 cm/s 8/11 (12,88); v2 sin el tope 8/11 (12,75).
- **Lo que se puede afirmar:** la asociación sola empeora los aprobados; la maniobra sola no
  los cambia y cuesta ~0,75 secciones; el tope de velocidad es necesario para la tasa de
  aprobados (quitarlo cuesta 3 semillas).
- **Ampliación a las semillas 6–35 (30 emparejadas):** producción 18/30 y v2 28/30, con 11
  pares discordantes a favor y 1 en contra (McNemar p = 0,006); el avance baja 13,00 → 11,68
  secciones (menor en 12, igual en 3, mayor en 2; signo p = 0,013). **Con esta muestra sí
  están demostrados los dos efectos**: más aprobados y menos avance. Con sólo las 11 semillas
  de referencia no se podía afirmar nada (9 → 11, McNemar p = 0,500).
- **Pendiente:** contabilizar el avance por tiempo y no por secciones (el criterio de cuatro
  secciones admite trayectorias limpias pero lentas) y repetir con más pistas y con pilares
  de verdad en vez de los dos del eslalon fijo.

## 3. Asociación provisional (medida en simulación, sin datos reales)

- **Medido contra la verdad del mundo** (`fusion_diagnostic.js`, semillas 7, 8, 9 y 13): el
  original confirma color equivocado 1, 2, 0 y 3 veces; v2 **ninguna**. v2 confirma muchas
  más veces (19 → 204 en la semilla 7) y en esa misma semilla introduce 5 asociaciones
  lejanas (más de 15 cm del pilar más cercano).
- **Lo que no cambia nada:** el ancho del filtro fijo y la puerta `pass_cm`. Cuatro anchos
  (0,90·r − 2 … 1,35·r + 10) y tres puertas (0, 20, 50 cm) dan resultados **idénticos
  semilla por semilla** a v2 en el eslalon. Lo que decide el comportamiento es la maniobra y
  la selección por puntuación, no esos umbrales.
- **Pendiente:** validar con datos reales (errores de distancia, oclusiones, pilares
  cercanos, falsos positivos) y decidir si los parámetros configurables de producción deben
  gobernar esos umbrales en vez de dejarlos fijos. Las asociaciones lejanas de la semilla 7
  no se han explicado.

## 4. Brecha con el hardware (sin cambios)

El modelo de servo no está calibrado con el SCS0009 físico, no se ha medido el coste
adicional del controlador experimental en el P4 y la prueba no valida el enlace I²C real
entre S3 y P4. No se ha instalado ni probado esta variante en el vehículo. Los FPS y tiempos
de la simulación no demuestran rendimiento físico. El coste medido en el PC
(`measure_cost.ps1`) es solo una cota inferior relativa: el P4 es ~40 veces más lento
(`MEDIDAS_HARDWARE_P4.md`).

## 5. Reproducibilidad (cerrado)

Los resultados se midieron sobre un árbol sin confirmar, y por eso el commit del experimento
(`4fcc42a`) no se reproducía. Ya está confirmado en `bf7faf2` (chasis `largo26d` de 28,5 cm,
cámara a 71,4 FPS, límite de 30 cm/s del diferencial con la emulación del P4) y el banco
reproduce **los 30 resultados guardados**, incluidos puntos, secciones y tiempos. Además:

- cada wasm experimental tiene manifiesto de fuentes y `benchmark.js` falla si no cuadra;
- `sweep.ps1 -Set verificar` recompila ambos binarios y los compara byte a byte (idénticos);
- `node simulator/tests/test_experiment_v2.js` comprueba manifiesto, carga estricta y el
  caso de regresión del eslalon, y está enganchado a `Vision System/tools/simulate.ps1`.

Lo que sigue sin fijarse por el repositorio es la cadena de compilación: `wasi-sdk` está en
`simulator/.toolchain` (ignorado por git) y hay que tenerlo para recompilar.
