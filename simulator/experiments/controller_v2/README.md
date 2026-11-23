# Controlador experimental v2

Prototipo **aislado** para comparar asociación cámara–LiDAR y observación activa de
pilares. Reutiliza el resto de módulos de producción: no es un controlador
independiente ni está habilitado en el firmware del P4. No sustituye al controlador de
producción.

## Qué hay aquí

- `local_obstacle_map_v2.c`: asociación con filtro de distancia asimétrico fijo
  (`[r·0,80 − 5, r·1,25 + 8]`) y selección por puntuación (distancia relativa + 0,7 ×
  error de ángulo normalizado) en vez de por distancia mínima. Los umbrales fijos **no**
  son los parámetros configurables de producción.
- `wro_controller_v2.c`: la maniobra de observación. Con un pilar compacto sin color
  delante, dentro de 28–65 cm y con `pass_cm ≥ 35`, corrige el rumbo como mucho 20° fuera
  del carril y baja a 22 cm/s mientras mira.
- `wro_controller_v1.c` y `local_obstacle_map_v1.c`: primera versión de la maniobra, sin
  guardas de rumbo y sin la puerta de avance. **No es el controlador original**: v1 es
  producción + maniobra, y su mapa es byte a byte idéntico a `local_obstacle_map_v2.c`
  (la única diferencia entre v1 y v2 está en el controlador). Se conserva como histórico.
- `controller_v1.wasm`, `controller_v2.wasm` y `controller_v3.wasm`: binarios separados de
  la prueba; no tocan `simulator/web/wro_core.wasm`. Cada uno tiene su
  `<wasm>.manifest.json`. **v3 es v2 con las guardas de parqueo** que cierran los dos
  fallos de ronda: el mismo C de v2 compilado con
  `-DPARK_ENTRY_CHECK_MARGIN_CM=1.5f -DPARK_ACQ_MIN_WALL=65 -DPARK_ACQ_MIN_SCORE=65.0f`
  (el manifiesto anota las definiciones).
- `benchmark.js`, `sweep.ps1`, `report.js`, `trace_ronda.js`, `measure_cost.ps1`,
  `manifest.js`, `loader.js` y `build.ps1`: banco, variantes, resumen estadístico, traza
  de la ronda, coste en el PC, manifiesto, cargador y compilación.

## Estado y reproducibilidad

El estado del simulador con el que se midió está confirmado en el commit
`bf7faf2` (chasis `largo26d` de 28,5 cm, cámara a 71,4 FPS y el límite de 30 cm/s del
diferencial con la emulación del P4). Desde ese árbol el banco reproduce **exactamente**
los 30 resultados guardados en `*.jsonl` (11 + 11 del eslalon y 4 + 4 de las rondas):
misma condición de aprobado, mismos puntos, mismas secciones y mismos tiempos.

Cada binario lleva su manifiesto de fuentes (unidades compiladas + cabeceras visibles).
`benchmark.js` **falla** si el wasm no coincide con su manifiesto y **avisa** si alguna
fuente ha cambiado desde que se compiló; así una medición no queda como si fuera del
árbol actual.

```powershell
.\simulator\experiments\controller_v2\sweep.ps1 -Set verificar   # recompila y compara con los .wasm versionados
node simulator\tests\test_experiment_v2.js                        # manifiesto + carga estricta + caso de regresión
```

Comprobado: recompilar `controller_v1.wasm` y `controller_v2.wasm` da el mismo binario
byte a byte, y compilar producción con este `build.ps1` reproduce `simulator/web/wro_core.wasm`.

## Reproducir una medición

```powershell
.\simulator\experiments\controller_v2\build.ps1                  # controller_v2.wasm + manifiesto
node simulator/experiments/controller_v2/benchmark.js base 6 16 slalom
node simulator/experiments/controller_v2/benchmark.js v2 6 16 slalom
node simulator/experiments/controller_v2/benchmark.js base 21 22 ronda
node simulator/experiments/controller_v2/benchmark.js v2 21 22 ronda
node simulator/experiments/controller_v2/benchmark.js variants/mi_variante.wasm 6 16 slalom   # cualquier binario con manifiesto
```

`benchmark.js` también acepta una ruta a cualquier wasm compilado con `build.ps1`. El
eslalon dura 45 s simulados como máximo; una prueba limpia exige al menos cuatro
secciones, sin contactos ni infracciones (la cantidad de secciones mide además rapidez).
Las rondas usan dos sentidos, cinco pilares, salida en cajón, estacionamiento y
`it_enabled 1`; el éxito es una ronda de 62 puntos con parqueo completo, sin contactos ni
infracciones.

## Banco de variantes

`sweep.ps1` genera cada variante sustituyendo texto exacto en el C (falla si el texto no
aparece), compila y mide; las fuentes, los binarios y los resultados van a `variants/`
(ignorado por git). `report.js` resume cualquier JSONL con comparación **emparejada**
contra producción: McNemar exacto para los aprobados y prueba de signos para el avance.

```powershell
.\sweep.ps1 -Set factorial -First 6 -Last 16 -Kind slalom
.\sweep.ps1 -Set umbrales -Kind slalom        # cuatro anchos del filtro de asociación
.\sweep.ps1 -Set puerta -Kind slalom          # pass_cm 20 / 50 / 0
node report.js
```

El factorial separa los dos cambios: `A` = asociación (A0 producción, A1 variante) y
`M` = maniobra (M0 ninguna, M1 la del experimento); `n` = sin el tope de 22 cm/s.

## Resultados

Eslalon, semillas 6–16 (11 emparejadas):

| variante | aprobadas | avance medio de las aprobadas |
|---|---|---|
| A0M0 producción | 9/11 | 13,22 secciones |
| A1M0 sólo asociación | 6/11 | 12,67 |
| A0M1 sólo maniobra | 9/11 | 12,44 |
| A1M1 las dos (v2) | **11/11** | 11,73 |
| A0M1n maniobra sin tope | 8/11 | 12,88 |
| A1M1n las dos sin tope | 8/11 | 12,75 |

Rondas (semillas 21 y 22, dos sentidos):

| variante | aprobadas | fallo |
|---|---|---|
| A0M0 producción | 4/4 | — |
| A1M0 sólo asociación | 4/4 | — |
| A0M1 sólo maniobra | 3/4 | 22 antihoraria: 44 puntos, sin parqueo |
| A1M1 las dos (v2) | 3/4 | el mismo |
| A0M1n maniobra sin tope | 4/4 | — |
| A1M1n las dos sin tope | 4/4 | — |

Rondas 1–8 (16 pruebas) y 1–8 + 21–22 (20 pruebas) con las guardas de parqueo:

| variante | aprobadas | contactos de pared | fallos |
|---|---|---|---|
| A0M0 producción (0,75 / 50-50) | 16/16 en 1–8 | 0 | — |
| A1M1 v2 (0,75 / 50-50) | 14/16 | 5 | semilla 5 horaria: 44 puntos sin parqueo; semilla 7 antihoraria: los 5 contactos |
| A0M0q producción (65/65) | 20/20 | 0 | — |
| M15 v2 con holgura de arco 1,5 | 18/20 | 0 | sin parqueo en 5 horaria y 22 antihoraria |
| **controller_v3** (holgura 1,5 + 65/65) | **20/20** | **0** | — |
| A0M0m15 producción con holgura 1,5 | 20/20 | 0 | — |

Las dos guardas son de la ruta de parqueo de producción, no del experimento: `PARK_ENTRY_CHECK_MARGIN_CM` (holgura con la que se comprueba cada arco del plan de entrada, `wro_controller.c:1205`) y `PARK_ACQ_MIN_WALL/SCORE` (mínimo del ajuste de la adquisición, `park_localize.c:9`). El binario `controller_v3.wasm` es exactamente el C de v2 con esas tres definiciones; en el eslalon da lo mismo que v2 (11/11, 11,73 secciones), porque ninguna de las dos guardas interviene en pista.

Decisión medida sobre el **controlador de producción**, semillas 21–32 (24 rondas), con `reversals` (repasadas: cambios de sentido por encima de 2 cm/s en `PARKING`, mismo criterio que `simulator/tests/parkentry.js`):

| holgura de arco | umbral de adquisición | completas | repasadas | contactos |
|---|---|---|---|---|
| 0,75 (el que había) | 50/50 (el que había) | 22/24 | 194 (8,08 de media) | 19 (semilla 23 antihoraria) |
| 1,5 | 50/50 | 23/24 | 194 (8,08) | **0** |
| 1,5 | 65/65 | 24/24 | 8–9 por ronda | 0 |

**Aplicado en producción el 22 nov:** `PARK_ENTRY_CHECK_MARGIN_CM` vale 1,5f y `PARK_ACQ_MIN_WALL/SCORE` valen 65/65. El `wro_core.wasm` recompilado hace **40 de 40 rondas** completas y **0 contactos** en las semillas 1–8 y 21–32 (8,07 repasadas de media). Los binarios históricos del experimento (`controller_v1/v2.wasm`) siguen compilándose con las guardas antiguas fijadas con `-D` en `sweep.ps1 -Set verificar`, porque sus JSONL se midieron así; `controller_v3.wasm` fija las nuevas. Las guardas no intervienen en el eslalon, así que los resultados de esta página siguen valiendo.
Conclusiones que sostienen los datos:

1. **La asociación sola es la que empeora el eslalon** (9/11 → 6/11) y **no cambia ninguna
   ronda** (idéntica a producción en las cuatro de 21 y 22). La maniobra sola no cambia el
   número de aprobados del eslalon y **es la única causa de los fallos de ronda**: con la
   maniobra y sin el cambio de asociación falla la semilla 22 antihoraria igual.
2. **El ancho del filtro de asociación y la puerta `pass_cm` no cambian nada** en el
   eslalon bajo v2: cuatro anchos (0,90·r a 1,35·r) y tres puertas (0, 20, 35, 50 cm) dan
   resultados idénticos semilla por semilla a `A1M1`.
3. **El tope de 22 cm/s de la maniobra es necesario para el eslalon** (quitarlo empeora los
   aprobados, 11/11 → 8/11, aunque deje algo más de avance) y, sin embargo, **provoca el
   parqueo fallido**: sin el tope las cuatro rondas de 21 y 22 pasan.
4. **Con 11 semillas la ventaja no se puede afirmar; con 30 sí.** En las 11 semillas de
   referencia v2 pasa 9 → 11 (McNemar p = 0,500). Ampliando a las semillas 6–35 emparejadas
   (30 pruebas) producción pasa 18/30 y v2 28/30, con 11 pares discordantes a favor y 1 en
   contra (**McNemar p = 0,006**); el avance baja 13,00 → 11,68 secciones, menor en 12
   semillas, igual en 3 y mayor en 2 (**signo p = 0,013**). Es decir: **v2 mejora de forma
   medible la tasa de eslalon y también pierde de forma medible avance** (≈1,3 secciones).
   El modo de fallo cambia: producción falla por lado incorrecto en 7 y 9; v2 no comete
   ninguna infracción y pierde avance.
5. **Asociación medida contra la verdad del mundo** (`fusion_diagnostic.js`): en las
   semillas 7, 8, 9 y 13 el original confirma alguna vez el color equivocado (1, 2, 0 y 3
   veces) y v2 ninguna; v2 confirma además muchas más veces (semilla 7: 19 → 204) pero
   introduce asociaciones lejanas (5 en la semilla 7, a más de 15 cm).
6. **Coste en el PC** (`measure_cost.ps1`, mediana de 9 ejecuciones del perfilador de
   producción con la máquina en reposo): el barrido pasa de 5,02 a 5,40 ms p50 (+7,5 %) y de
   5,95 a 7,14 ms p95 (+20 %). Es una cota inferior relativa: el P4 no está medido.
## Límites

Las velocidades y distancias del servo son modelos provisionales; no se ha medido el
coste de cómputo en el P4 (la emulación de tiempos no lo reproduce), ni el enlace I²C, ni
el servo físico con este binario, y la variante no se ha instalado en el vehículo. El
banco mide en el simulador: no demuestra rendimiento real. Ver
[PROBLEMAS.md](PROBLEMAS.md) para los problemas abiertos y su criterio de corrección.
