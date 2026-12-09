# Guia de competicion (10-dic-2026)

Firmware del P4 en modo **AUTONOMO** por defecto. Todo lo que decide el carro es el mismo C que corre el simulador
(`orchestrator/lap_mission.c` + `wro_controller.c`); el simulador usa exactamente esa configuracion
(`competition` en `simulator/web/sim.js`, selector "Corrida" en la pagina).

## 1. Que hace el modo autonomo

| Situacion al pulsar START | Lo que decide | Que hace |
|---|---|---|
| Dentro del cajon (pared exterior pegada a un costado y un tope delante o detras) | del cajon al cajon | Sale del cajon, 3 vueltas y vuelve a aparcar |
| En el carril, y durante las vueltas ve el cajon (los dos topes con el LiDAR, o el magenta con la camara) | obstaculos y aparcar | 3 vueltas, busca el cajon y aparca |
| En el carril, ve letreros y no ve cajon | obstaculos sin parqueo | 3 vueltas y para en la seccion de salida |
| En el carril, sin letreros ni cajon | vuelta libre | 3 vueltas y para en la seccion de salida |

Los letreros rojo/verde los trata siempre el planificador; el tipo de corrida solo decide si al final aparca.

**Antes de pulsar START** el log del P4 (consola USB o la pagina) dice cada 0,5 s que ve:
`reposo: DENTRO DEL CAJON (votos=..; pared .. , tope delante .., detras .. cm)` o `reposo: en el carril`.
Si no coincide con la realidad, usar un modo manual (abajo).

## 2. Modos manuales (sin recompilar)

Por la consola USB del P4 (o el banco `banco_p4.html`), con el carro parado: `O <n>` y Enter. Queda guardado en NVS.

| n | Corrida |
|---|---|
| 0 | AUTONOMO (por defecto) |
| 1 | vuelta libre |
| 2 | obstaculos sin parqueo |
| 3 | obstaculos y aparcar (arranca en el carril) |
| 4 | del cajon al cajon |

En compilacion: `CONFIG_WRO_MISSION_MODE` (menuconfig, "WRO - pines y hardware del P4").

## 3. Compilar y flashear

P4 (pines oficiales ya son los valores por defecto del Kconfig; estos fragmentos son los del banco del 9-dic):

```powershell
.\idf55.ps1 "code\LIDAR System\p4_firmware" -B build_comp --define-cache-entry SDKCONFIG=sdkconfig.comp `
  --define-cache-entry "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.test;sdkconfig.remote;sdkconfig.camuart" -p COMx flash
```

S3 (camara por UART, color estandar):

```powershell
$env:IDF_TOOLS_PATH = "$env:USERPROFILE\.espressif"
.\idf55.ps1 "code\S3 Robot" -B build_comp --define-cache-entry SDKCONFIG=sdkconfig.comp `
  --define-cache-entry "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.linkuart;sdkconfig.camstd;sdkconfig.wlog" -p COMy flash
```

(`-D` no se puede usar con `idf55.ps1`: PowerShell lo confunde con `-Dir`; por eso `--define-cache-entry`.)

## 4. Que comprobar en la pista por la manana (en este orden)

1. **Color de la camara** (lo mas importante para el reto con obstaculos). El 9-dic el bloque rojo salia VERDE en la tabla y en
   `/frame.bmp`; con `sdkconfig.camstd` (seccion 8 de `CAMARA_POR_UART.md`) salia rojo. Poner un pilar rojo y uno verde delante y
   mirar en la pagina del S3 (`/api/state`, `/frame.bmp`) que el rojo es color 1 y el verde color 2. Si sale al reves, NO correr
   obstaculos hasta arreglarlo.
2. **La camara llega al P4**: en el log del P4 `camara=N tablas` debe subir (~20 por segundo) con START pulsado.
3. **Deteccion del cajon en reposo**: poner el carro dentro del cajon y leer `reposo: DENTRO DEL CAJON`; ponerlo en el carril y
   leer `en el carril`. Probar tambien con el carro pegado a un tope.
4. **ToF**: montaje real (distancia al eje trasero y altura). El controlador lo supone en el morro (`tof_forward_cm = 22,2`, centrado).
   Con un objeto bajo delante y el carro avanzando, el log debe mostrar `ToF: .. puntos=10`. Si el ToF mira al suelo o al propio carro
   (el 9-dic la lectura no cambiaba al avanzar) el firmware lo descarta solo (`fantasma=1`) y simplemente no ayuda.
5. **Parqueo a velocidad real**: el lazo de velocidad ya no deja ir por debajo de 18 cm/s en el parqueo (28 en el resto). Probar
   "del cajon al cajon" y mirar que la salida no toca los topes.
6. **Volante real**: el 9-dic el servo se quedaba en ~-29,5 / +28,5 grados al pedir -32 / +34. El planificador usa 32. Si en las
   esquinas el carro se abre de mas, medir el giro real de las ruedas.
7. **Una vuelta libre** completa antes de nada (comprueba LiDAR, IMU, encoder, servo y motor juntos).

## 5. Resultados del simulador (chasis real, costes del P4, ToF, suelo de velocidad del firmware)

`node code/simulator/tools/competition_bench.js <escenario> 1-8`: 16 rondas por escenario (8 pistas aleatorias pasables x 2 sentidos),
modo AUTONOMO, chasis real con neumaticos, costes medidos del P4, camara real (foco 192 px, ~45 grados), suelo de velocidad del
firmware (28 cm/s; 18 en el parqueo) y ToF. Una ronda cuenta como correcta solo si decide bien la corrida, hace las 3 vueltas,
termina como pide (parada en la salida o aparcado del todo) y sin ningun contacto ni infraccion.

| Corrida | Correctas | Notas |
|---|---|---|
| Vuelta libre (pasillos de 100 cm) | 16/16 | |
| Vuelta libre con pasillos de 60 cm | 12/16 | las 4 restantes terminan con todos los puntos; solo roces breves de pared en esquinas de la vuelta 1 |
| Obstaculos sin parqueo | 15/16 | 1 letrero mal pasado |
| ToF que ve siempre el suelo (fantasma) | 15/16 | igual que sin el: el filtro funciona |
| Obstaculos y aparcar (arranca en el carril) | 8/16 | fallos: letrero fuera del campo de la camara en la vuelta 1 (5), toque de tope al aparcar (3) |
| Del cajon al cajon | 8/16 (11/16 con los 62 puntos) | 3 terminan con 62 puntos y roces de pared; resto: letrero mal pasado (3), toque de tope (2) |
| Obstaculo bajo (4 cm) en una recta | 3/16 | casi todas terminan las 3 vueltas, pero con roces: el ToF solo ve un cono de 25 grados |

**Medido de nuevo el 9-dic por la tarde, con el tope del parqueo corregido** (`park_margin_cm` 1,5 y el coste de rumbo dentro del cajon, ver `ESTADO.md`):
la tabla de arriba es del firmware anterior. «Del cajon al cajon», semillas 1-4 y 21-24 (16 rondas, comparadas contra el binario anterior en un arbol limpio):
**12/16 correctas (antes 7/16) y cero toques de tope (antes 6)**; las 4 que fallan son un letrero mal pasado, una ronda `stalled` y dos con roces de pared.
Para volver a medirlo: `node code/simulator/tools/competition_bench.js lot 1-4` y `... lot 21-24`.

En todas las rondas el modo autonomo eligio bien la corrida (cajon o carril al arrancar, cajon visto o no en marcha).
El reglamento real no pone obstaculos bajos; esa prueba es para lo que el LiDAR no ve.

**Arreglado esta noche (asociacion camara-LiDAR, `local_obstacle_map.c`):** un letrero cortado por el borde de la imagen tenia el
rumbo desplazado hacia dentro y, con la ventana de alcance de +-50 %, se anclaba al pilar de DETRAS y le daba su color (un rojo
marcado verde se pasaba por el lado contrario). Ahora: ventana de +-25 % cuando la distancia viene del pie del pilar, mas tolerancia
hacia fuera para cajas cortadas, y un solo color por pilar. Prueba: `tests/test_camera_association.c` (el codigo viejo la falla).

**"Mirar antes de pasar" (`peek_enabled`) ya funciona con el volante (Ackermann), pero queda APAGADO:** en el banco empeoro
(obstaculos 13/16 frente a 15/16; cajon a cajon 4/13 frente a 7/14).

**Lo que mas pesa en los fallos con letreros es la camara real (45 grados de campo):** con la camara de 68 grados que suponia el
simulador antes, las mismas pistas daban mas aciertos. Un letrero que queda fuera del campo de la camara se pasa sin saber su color. Mitigacion fisica si hay tiempo: montar la camara
mas atras en el chasis (ahora se supone a 13 cm del eje): un pilar al costado queda dentro de su campo durante mas recorrido.
