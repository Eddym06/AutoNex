# Controlador experimental v2

Prototipo aislado para comparar asociación cámara–LiDAR y observación activa de pilares. Conserva los archivos y el binario del controlador original. Reutiliza el resto de módulos de producción: no es un controlador independiente ni está habilitado en el firmware del P4.

- `local_obstacle_map_v2.c`: asociación con filtro de distancia asimétrico y puntuación por distancia y ángulo. Los umbrales de asociación de esta variante son fijos, no los parámetros configurables originales.
- `wro_controller_v2.c`: corrige suavemente el rumbo para observar algunos pilares no identificados y reduce la velocidad en esa maniobra. La versión v1 se conserva para comparación histórica; mostró regresiones y no se recomienda.
- `controller_v2.wasm`: binario separado para la prueba. No modifica `simulator/web/wro_core.wasm`.
- `benchmark.js`: ejecuta el mismo simulador con ambos binarios. El cargador experimental comprueba la ABI pero no el manifiesto de fuentes del cargador normal.

## Reproducir desde la raíz del repositorio

```powershell
.\simulator\experiments\controller_v2\build.ps1
node simulator/experiments/controller_v2/benchmark.js base 6 16 slalom
node simulator/experiments/controller_v2/benchmark.js v2 6 16 slalom
node simulator/experiments/controller_v2/benchmark.js base 21 22 ronda
node simulator/experiments/controller_v2/benchmark.js v2 21 22 ronda
```

Las salidas JSONL guardadas corresponden al chasis `largo26d`, con cámara simulada a 71,4 FPS y emulación P4. El eslalon dura 45 s simulados como máximo; una prueba limpia exige al menos cuatro secciones, ausencia de contactos e infracciones. La cantidad de secciones también importa: la condición de aprobado por sí sola no mide rapidez. Las rondas usan dos sentidos, cinco pilares, salida en cajón, estacionamiento y `it_enabled 1`; se considera éxito una ronda de 62 puntos con parqueo completo, sin contactos ni infracciones.

En las cuatro rondas de las semillas 21 y 22, el original logró 4/4 y v2 3/4: en la semilla 22 antihoraria terminó sin estacionar. En consecuencia, v2 es un experimento y no debe sustituir al original. Las velocidades y distancias del servo son modelos, y no se ha medido el coste de cómputo adicional en el P4: la emulación de tiempos existente no reproduce necesariamente ese coste. Tampoco se ha probado el enlace I²C ni el servo físico con este binario.

Resultado del eslalon: original 9/11 y v2 11/11. Las semillas 7 y 9 terminaron por lado incorrecto con el original; v2 completó la ventana de 45 s sin esas infracciones. En las nueve semillas que pasó el original, este promedió 13,22 secciones; v2 promedió 11,73 entre sus once pruebas limpias, por lo que no se demuestra una mejora de velocidad. Resultados por prueba en `slalom_base_*.jsonl`, `slalom_v2_*.jsonl` y `results_*.jsonl`.

Ver [PROBLEMAS.md](PROBLEMAS.md) para los fallos abiertos, criterios de corrección y limitaciones de reproducibilidad. Las mediciones utilizaron cambios previos sin confirmar del simulador; el commit del experimento por sí solo no fija ese estado.
