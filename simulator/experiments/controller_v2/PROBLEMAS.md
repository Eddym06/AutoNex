# Problemas abiertos del controlador experimental

## 1. El parqueo falla en una ronda completa

- **Reproducción:** `node simulator/experiments/controller_v2/benchmark.js v2 22 22 ronda`, dirección `ccw`.
- **Observado:** termina a los 77,71 s simulados, 24 secciones y 44 puntos, sin contacto ni infracción registrada, con `parking: null`. El original, con la misma semilla y dirección, obtiene 62 puntos y parqueo completo a los 82,71 s.
- **Pendiente:** registrar las transiciones del estado de carrera y parqueo, posición final, trayectoria y detección del cajón para establecer la causa. No está demostrado que la asociación o la maniobra de observación individualmente causen el fallo.
- **Criterio de corrección:** parqueo completo y 62 puntos en este caso sin perjudicar el resto de los casos emparejados ni introducir contactos o infracciones.

## 2. Menor avance en el eslalon

- **Observado:** en 45 s simulados el original pasa 9/11 semillas y v2 11/11. En sus respectivas pruebas exitosas promedian 13,22 y 11,73 secciones; las muestras son distintas. Las semillas 7 y 9 fallan por lado incorrecto con el original, pero no con v2.
- **Pendiente:** medir por separado la influencia del límite de velocidad y de la maniobra de observación, comparando las mismas semillas y contabilizando errores, contactos y avance. El criterio de cuatro secciones del banco permite trayectorias limpias pero lentas.

## 3. Asociación y comportamiento aún provisionales

La asociación v2 utiliza umbrales fijos y una puntuación heurística; los parámetros configurables originales de asociación no controlan esos umbrales. Falta validar errores de distancia, oclusiones, pilares cercanos y falsos positivos con datos reales. La maniobra de observación debe probarse en más pistas y sentidos, y se debe medir su posible interacción con el seguimiento de la pista y el parqueo.

## 4. Brecha con el hardware

El modelo de servo no está calibrado con el SCS0009 físico, no se ha medido el costo adicional del controlador experimental en el P4 y la prueba no valida el enlace I²C real entre S3 y P4. No se ha instalado ni probado esta variante en el vehículo. Los FPS y tiempos de la simulación no demuestran rendimiento físico.

## 5. Reproducibilidad de estas mediciones

Los resultados se obtuvieron sobre el árbol de trabajo existente, que contenía cambios sin confirmar en el simulador. Este commit conserva el experimento y los JSONL, pero no incorpora esos cambios ajenos: por tanto, por sí solo no garantiza reproducir los resultados desde una copia limpia. Las huellas Git de los archivos usados fueron:

- `simulator/web/sim.js`: `11a6326f6c285c3fc8e2aedff8edc8d93e10663d`
- `simulator/web/sensors.js`: `ffa6a7f8cfb933fa6feccda7f58e94049b0fc879`
- `simulator/web/robot.js`: `36b9bb77a5ff8b47d9e8c9354b6b6ed3af8d2d0c`
- `simulator/web/core.js`: `0264707bc66049e7a628d2b8ed0e3d87e99ff3a3`
- `simulator/web/wro_core.wasm`: `223d93cd1b28a53cf0b785f1d9d72b5bea9ac989`

Para una validación independiente, primero hay que conservar o confirmar la configuración del simulador y las dependencias de compilación, y repetir el banco desde ese estado identificado.
