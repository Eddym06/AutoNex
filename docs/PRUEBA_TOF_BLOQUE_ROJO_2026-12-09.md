# Prueba de distancia del ToF con el bloque rojo (10 x 5 cm a 16 in)

Fecha: 9-dic-2026. Cerebro ESP32-S3-CAM, `code/LIDAR System/s3_firmware`. Sensor del ToF
(VL53L0X en la placa VL53L0/1XV2) en I2C SDA GPIO13 / SCL GPIO14, corregido con
`CONFIG_WRO_TOF_OFFSET_MM` = 0 (valor por defecto del Kconfig: el 7-dic, objeto a 127 mm
medido con cinta, el sensor marco 125 y 128 mm).

## 1. Que se quiere saber

| Pregunta | Por que importa |
|---|---|
| ¿El ToF mide la distancia real a un objeto plano a 40,64 cm? | Es la unica distancia corta del coche: la frenada de la rampa y la guarda de obstaculo a menos de 20 cm dependen de ella (`app_main.c`, guarda del ToF) |
| ¿Por que el banco del 9-dic dio 371 mm **con** el bloque delante y 412-419 mm **sin** el bloque? | 371 mm es menor que las dos distancias reales posibles; hay algo que no cuadra |
| ¿Por que al avanzar 27,6 cm la lectura no bajo? | Si mide el obstaculo deberia bajar; si mide el suelo o el propio chasis, no |
| ¿Hay dos poblaciones mezcladas (bloque y fondo)? | El cono del VL53L0X es de 25 grados: a 40 cm ve un punto de ~18 cm, mas ancho que el bloque |

## 2. Material y montaje

- El bloque rojo de 10 cm de largo x 5 cm de ancho (el mismo del banco del 9-dic).
- Cinta metrica. Coche quieto, con la bateria puesta, sobre el piso o la mesa donde se va a medir.
- **Distancia nominal: 16 in = 40,64 cm.** Se mide desde la **cara del sensor ToF** (no desde el
  chasis) hasta la **cara del bloque** que mira al coche. Anotar la medida real que da la cinta,
  no la que se pretende: es el numero que entra al analisis (`-n`).
- **Altura:** el bloque tiene que cortar el cono del sensor. Si el ToF va un poco inclinado hacia
  abajo, apoyar el bloque en el punto donde el haz golpea el suelo no siempre es lo mismo que
  ponerlo a la altura del sensor. Por eso la fase **A2** repite la A con el bloque levantado
  hasta la altura del sensor: si A y A2 no coinciden, el problema es de punteria, no del sensor.
- Nada mas dentro de 1 m en el cono (paredes, patas de mesa, mochilas). Luz ambiente normal y
  sin cambios: el VL53L0X se degrada con luz solar directa.
- Antes de empezar, mirar la telemetria y confirmar que el ToF entrega (`tof_ok=1`). Si sale
  `tof_ok=0` en todas las muestras, no es la prueba: es el sensor.

## 3. Fases

| Fase | Que se pone delante | Para que |
|---|---|---|
| **A1, A2, A3** | bloque a 40,64 cm, 20 s cada una, 30 s de pausa entre ellas | la medida del pedido, con repetibilidad |
| **A2-altura** | bloque a 40,64 cm pero elevado a la altura del sensor | descarta que el haz pase por encima o por debajo del bloque |
| **B** | nada (fondo) 20 s | cuanto marca el ToF cuando no hay bloque |
| **C** | bloque a 10 cm y a 20 cm | control: ahi el bloque llena el cono y la lectura **tiene** que seguirlo |

La fase C es la que decide: si a 10 y 20 cm la lectura sigue la distancia y a 40,64 cm no, el
sensor esta bien y lo que falla es la geometria (bloque mas chico que el cono). Si tampoco sigue
a 10 cm, el problema es el sensor o su montaje.

## 4. Como se corre

La fase A son **3 repeticiones de 20 s separadas por 30 s** (para descartar azar), y el script
resume las tres y dice si son repetibles:

```powershell
cd C:\Users\asus\AutoNex

# A: bloque a 16 in, 3 repeticiones con 30 s de pausa
powershell -File docs\bench\tof_bloque_3x.ps1 -Etiqueta "A bloque 16 in" -NominalMm 406.4

# B: fondo, sin bloque (una sola captura basta)
powershell -File docs\bench\captura_t.ps1 -Segundos 20 -Salida docs\bench\tof_B_fondo.jsonl
python -I docs\datos\tof_bloque.py docs\bench\tof_B_fondo.jsonl -n 406.4 -e "B fondo"

# C: control a 10 cm y a 20 cm (ahi el bloque si llena el cono)
powershell -File docs\bench\tof_bloque_3x.ps1 -Etiqueta "C bloque 10 cm" -NominalMm 100 -Prefijo tof_C10
powershell -File docs\bench\tof_bloque_3x.ps1 -Etiqueta "C bloque 20 cm" -NominalMm 200 -Prefijo tof_C20
```

Cada capture deja su JSONL y su `_tof.json` en `docs\bench\`, y `tof_bloque_3x.ps1` escribe la
tabla lista para pegar (`resumen_<prefijo>.md`). Si se quiere una sola medida, a mano:

```powershell
powershell -File docs\bench\captura_t.ps1 -Segundos 20 -Salida docs\bench\tof_x.jsonl
python -I docs\datos\tof_bloque.py docs\bench\tof_x.jsonl -n 406.4 -e "prueba suelta"
```

`captura_t.ps1` deja DTR/RTS en false y no escribe al ESP, pero **abrir el puerto por
USB-Serial-JTAG puede reiniciar la placa**: en la medicion 3x del 10-dic salio
`reset_reason=11 (USB)` al abrir, y en una captura posterior no se reinicio. Si la captura
empieza con lineas de arranque (`esp_psram`, `cpu_start`), descartar las primeras muestras (el
IMU vuelve a calcular el sesgo ~2-3 s despues de arrancar). El analisis tampoco usa el puerto.
**El puerto COM13 no puede estar abierto por la pagina web ni por otro script a la vez:**
con dos lectores, uno de los dos pierde lineas.

## 5. Criterios

| Metrica | Pasa | Dudoso | Falla |
|---|---|---|---|
| Error de la media contra el nominal (fase A) | <= 15 mm | 16-40 mm (sesgo) | > 40 mm |
| Desviacion estandar dentro de una fase | <= 10 mm | 10-25 mm | > 25 mm |
| Lecturas validas | >= 95 % | 90-95 % | < 90 % |
| Repetibilidad (A1 vs A2 vs A3) | medias a <= 10 mm | 10-20 mm | > 20 mm |
| Fase C a 10 y 20 cm | error <= 15 mm en ambas | una sola | ninguna de las dos |

Un sesgo constante se corrige con `CONFIG_WRO_TOF_OFFSET_MM`; un error que cambia con la
distancia no se corrige con un offset.

## 6. El limite fisico que hay que tener en la cabeza

El VL53L0X tiene un cono de **25 grados** (dato del fabricante). A 406 mm eso es un punto de

```
2 * 406 * tan(12,5) = 180 mm de diametro  ->  area 25.400 mm2
bloque de 100 x 50 mm                      ->  area  5.000 mm2  (~20 % del punto)
```

O sea: **el 80 % de la luz que vuelve al sensor viene del fondo**, no del bloque. Con el bloque
a 16 in es normal que la lectura se parezca mas al fondo (415 mm) que a la distancia real
(406 mm), y que aparezcan dos poblaciones. Eso no es un fallo del sensor: es que el bloque es
chico para esa distancia. Lo que la prueba tiene que demostrar es que el sensor responde a la
distancia **cuando el objeto llena el cono** (fase C, 10 cm: punto de 44 mm, el bloque lo llena).

## 7. Interpretacion de los resultados

| A (16 in) | B (fondo) | C (10 y 20 cm) | Que significa |
|---|---|---|---|
| ~406 mm | ~415 mm | sigue la distancia | El sensor esta bien; el bloque a 16 in es chico para el cono. Si se necesita medir un objeto asi, acercar el montaje o usar un objeto que llene el cono |
| ~415 mm (igual que B) | ~415 mm | sigue la distancia | Igual que arriba, pero el bloque casi no aporta luz: a 16 in el ToF no lo distingue del fondo |
| 371 mm (como el banco) | 412-419 mm | sigue la distancia | Hay algo a 371 mm en el cono (¿el piso?, ¿el chasis?): revisar la punteria con la fase A2-altura |
| sin cambio al mover el bloque | 412-419 mm | no sigue la distancia | El sensor no esta midiendo delante: cableado/montaje/punteria, no calibracion |
| cualquiera | cualquiera | error grande y sd alta | Sensor o lectura: repetir con el ToF solo y otro VL53L0X |

## 8. Lo que ya esta medido (baseline del 9-dic)

| Medida | Valor | Fuente |
|---|---|---|
| Bloque delante | 371 mm, sd 3,4 mm, 0 % invalidas | `docs/BANCO_GENERAL_2026-12-09.md` |
| Sin bloque | 412-419 mm, 20-25 % de lecturas en 0 | idem |
| Al avanzar 27,6 cm | 398-437 mm (no bajo) | idem |
| Cerca (127 mm con cinta) | 125 y 128 mm | `Kconfig.projbuild`, 7-dic |

El sensor esta bien de cerca; la duda es a 40 cm y con un objeto chico.

**Ojo, dato del 10-dic (00:05-00:09):** en las tres rondas de medicion el ToF marco **198 mm**
(198,1 / 198,3 mm de media, sd 1,9 mm, 99-100 % de lecturas validas). O sea: ahora mismo hay
**algo a ~19,8 cm** en el cono, no el fondo de 415 mm del banco. Antes de la fase A hay que correr
la fase B y mirar que el fondo sea el esperado; si sigue en ~198 mm con el bloque quitado, hay un
objeto (o el propio chasis) en el haz y la prueba no mide lo que se cree. Que la lectura cambie de
415 a 198 mm es buena senal: el sensor responde a lo que tiene delante.

## 9. Resultados del 10-dic (00:37-00:39, bloque puesto a 16 in)

| Fase | Nominal (mm) | Validas | % validas | Media (mm) | sd (mm) | Error (mm) | Veredicto |
|---|---|---|---|---|---|---|---|
| A1 | 406,4 | 159 | 100 % | **201,5** | 1,8 | **−204,9** | NO COINCIDE |
| A2 | 406,4 | 192 | 100 % | **200,9** | 1,9 | **−205,5** | NO COINCIDE |
| A3 | 406,4 | 190 | 100 % | **200,6** | 2,0 | **−205,8** | NO COINCIDE |
| B (fondo, 00:05, sin bloque) | - | 550 | 100 % | 198,2 | 1,9 | - | - |
| A2-altura | 406,4 | - | - | - | - | - | no se corrio |
| C 10 / 20 cm | 100 / 200 | - | - | - | - | - | no se corrio |

Repetibilidad entre las tres: **0,9 mm** (201,5 / 200,9 / 200,6). El sensor es estable; lo que no
hace es ver el bloque.

### Lo mismo visto con el LiDAR (misma captura `tof_A2.jsonl`, 198 escaneos, 24 529 puntos)

| Zona | Distancia |
|---|---|
| sector frontal 0 ± 20° | **54-59 cm** (mediana 56), 0 escaneos con algo a <= 50 cm |
| franjas a ±5-10° | 81-82 cm |
| franjas a 10-20° | 54-59 cm |
| punto mas cercano de todo el barrido | 26 cm a −51° |

Antes de poner el bloque (captura de las 00:10), el sector frontal marcaba **12-18 cm** (mediana
14), o sea que la escena cambio entre las 00:10 y las 00:37 (se movio el coche o el bloque). Lo
que importa: **ni con el bloque puesto ni sin el hay nada a 40 cm** en el barrido (el LiDAR esta
~14 cm detras del borde delantero, asi que un bloque a 40,64 cm del morro le queda a ~55 cm, que
es justo lo que mide).

### Repeticion del 10-dic 00:58 (se quito un objeto que estorbaba al LiDAR)

| Fase | Nominal (mm) | Validas | Media (mm) | sd (mm) | Error (mm) |
|---|---|---|---|---|---|
| Ar2-1 | 406,4 | 191/191 (100 %) | **208,3** | 1,8 | −198,1 |
| Ar2-2 | 406,4 | 191/191 (100 %) | **204,3** | 2,3 | −202,1 |
| Ar2-3 | 406,4 | 191/191 (100 %) | **202,7** | 1,7 | −203,7 |

Repetibilidad 5,6 mm. **El ToF no cambio al quitar el objeto** (201 ± 1 antes, 205 ± 3 despues): su blanco
no es de la sala. Y el LiDAR si cambio de escena entre capturas: frente 0 ± 20° dio **54-59 cm** en la
primera tanda, 27-44 cm en una captura intermedia (mientras se movia el objeto) y **64-72 cm** en la
repetida, con la izquierda a 24-49 cm y la espalda a 155-312 cm. O sea: el entorno se movio entre
tandas (`el bloque a 16 in` deberia dar ~55 cm en el LiDAR, y en la ultima tanda no habia nada a 55
cm), pero **el ToF siguio clavado en ~205 mm**. Eso cierra el diagnostico: lo que mide el ToF viaja
con el coche (suelo a 20 cm o parte del propio chasis), no es la sala ni el bloque.

### Repeticion del 10-dic 01:09 (todo despejado, solo el bloque a 16 in)

| Fase | Nominal (mm) | Validas | Media (mm) | sd (mm) | Error (mm) |
|---|---|---|---|---|---|
| Ar3-1 | 406,4 | 193/193 (100 %) | **209,5** | 1,9 | −196,9 |
| Ar3-2 | 406,4 | 163/163 (100 %) | **209,6** | 1,8 | −196,8 |
| Ar3-3 | 406,4 | 184/184 (100 %) | **209,1** | 1,9 | −197,3 |

Repetibilidad **0,5 mm**. El ToF esta perfectamente sano y perfectamente sordo al bloque: la misma
lectura de 209 mm en las tres rondas.

El **LiDAR de esa misma captura** si ve una superficie plana y limpia al frente: sector 0 ± 20° =
**67-78 cm** (mediana 68, el 92 % de las muestras entre 60 y 70 cm) y el punto mas cercano del
barrido entero es **68 cm a −1,9°**. Nada a 20 cm, nada a 40 cm. Con el bloque a 40,64 cm del morro,
esos 68 cm implican que **el LiDAR esta a ~27 cm por detras del morro** (o sea, al fondo de los
28,5 cm del chasis), que es coherente con el montaje. O sea: el LiDAR confirma que el bloque esta a
la distancia que dice el usuario, y el ToF no lo ve.

### Repeticion del 10-dic 01:18 (ToF reapuntado: subido y casi horizontal)

| Fase | Nominal (mm) | Validas | Media (mm) | sd (mm) | Error (mm) |
|---|---|---|---|---|---|
| Ar4-1 | 406,4 | 192/192 (100 %) | **208,7** | 2,0 | −197,7 |
| Ar4-2 | 406,4 | 193/193 (100 %) | **208,5** | 1,9 | −197,9 |
| Ar4-3 | 406,4 | 192/192 (100 %) | **208,2** | 1,8 | −198,2 |

Repetibilidad 0,5 mm. **Reapuntar no cambio nada:** antes del cambio 209,1-209,6 mm, despues
208,2-208,7 mm (0,9 mm de diferencia, dentro del ruido). El LiDAR de la misma captura sigue igual
que en la tanda anterior (frente 0 ± 20° = 68-78 cm, punto mas cercano 68 cm a −1,2°), o sea que
la escena no se movio: solo cambio la punteria del ToF, y el ToF no se entero.

Eso descarta el suelo y descarta la inclinacion: el blanco esta **fijo a ~20,8 cm sobre el eje de
la lente** y viaja con el coche. Las causas tipicas de una lectura fija en ese rango son:

- una **ventana o lamina transparente** pegada al sensor (el clasico *crosstalk* del VL53L0X: la
  luz que se refleja dentro de la cubierta vuelve antes que la del blanco real);
- el **borde del soporte impreso, un cable o un tornillo** dentro del cono;
- el propio **morro del chasis** si la lente quedo hundida unos 20 cm por detras del frontal.

### Repeticion del 10-dic 01:28 (bloque a 10 in = 254 mm)

| Fase | Nominal (mm) | Validas | Media (mm) | sd (mm) | Error (mm) |
|---|---|---|---|---|---|
| A10-1 | 254,0 | 192/192 (100 %) | **207,3** | 1,7 | −46,7 |
| A10-2 | 254,0 | 192/192 (100 %) | **207,3** | 1,5 | −46,7 |
| A10-3 | 254,0 | 190/190 (100 %) | **207,4** | 1,5 | −46,6 |

Repetibilidad **0,1 mm**. El bloque paso de 16 in a 10 in (20 cm mas cerca segun el LiDAR) y el ToF
**no se movio**: 208,5 mm de media antes, 207,3 ahora (1,2 mm).

| Distancia real al bloque | ToF (media) | LiDAR frente 0 ± 20° |
|---|---|---|
| 16 in = 406,4 mm | 208,5 mm | 68 cm |
| 10 in = 254,0 mm | 207,3 mm | **48 cm** |

El LiDAR registro el cambio (68 → 48 cm, −20 cm) y el ToF no (208,5 → 207,3, −1,2 mm). Eso cierra
el diagnostico: **el ToF tiene su alcance util cortado en ~207 mm**. Todo lo que este mas lejos que
~20,7 cm le es invisible; devuelve siempre el blanco fijo de 207-209 mm.

Y como ese blanco **tampoco cambio al reapuntar** (tanda del 01:18), tiene que estar solidario al
sensor: el borde del **soporte**, un **cable** o **tornillo** del propio montaje dentro del cono, o
una **reflexion interna de la ventana/cubierta** del modulo (crosstalk del VL53L0X). Si fuera el
suelo, al subir y nivelar el sensor la lectura habria cambiado.

Para la mision esto es grave: con el alcance cortado en 21 cm, la regla de la banda baja (el letrero
de 50 mm a 40 cm) no se puede detectar, y las guardas de la rampa (`app_main.c:666` pide `dist + 12`
cm libres y `app_main.c:684` aborta con `tofm < 200`) trabajan contra un valor falso.

### Diagnostico

1. El ToF lee **200-201 mm con el bloque a 40,64 cm y 198 mm sin el**: 3 mm de diferencia. El
   bloque **no entra en su haz** (si estuviera a medias, saldrian dos poblaciones o un salto
   grande, no 3 mm).
2. El LiDAR **si ve** la zona del bloque (54-59 cm ≈ 40,6 cm del morro) y **no ve nada a 20 cm**:
   lo que mide el ToF esta por debajo de su plano de barrido o dentro del propio montaje.
3. La lectura del ToF **no cambia con la escena** (415 mm en el banco, 198-201 ahora, y no cambio
   al avanzar 27,6 cm): apunta a algo fijo a ~20 cm. Con `DESIGN.md` (ToF "al frente, banda baja,
   altura y angulo sin definir, ligeramente hacia abajo"), lo mas probable es que este apuntando
   al **suelo** a 20 cm (una inclinacion de ~25-35° desde 8-14 cm de altura) o que tenga el
   **propio chasis** delante de la ventana del sensor.
4. `CONFIG_WRO_TOF_OFFSET_MM` **no lo arregla**: un offset suma una constante, y aqui no hay un
   sesgo sobre una distancia real: hay otro blanco. Primero hay que hacer que el haz llegue al
   bloque (mecanica), y despues, con un blanco de verdad, mirar si queda un sesgo constante.
5. **Consecuencia en la mision (importante):** con 200 mm el arranque de la rampa se niega
   (`app_main.c:666`: pide `dist + 12 cm` libres) y el aborto por ToF esta justo en el limite
   (`app_main.c:684`: `tofm < 200`), con lecturas de 195-207 mm: la rampa quedaria bloqueada o se
   abortaria de forma intermitente.

### Prueba que falta (2 minutos, no requiere mover el montaje)

Poner la mano a ~10 cm **de la cara del sensor** y correr una captura de 20 s. Si la lectura baja
a ~100 mm, el haz sale y el problema es solo la punteria/el fantasma; si sigue en 200 mm, algo tapa
la ventana del sensor (chasis, soporte o cable) y hay que moverlo.

Y para saber si hay un objeto real a 20,8 cm: apuntar el coche al techo o poner el morro sobre el
borde de la mesa (nada a menos de 2 m en el cono) y capturar 20 s. Si sigue en ~208 mm, el blanco
lo genera el propio sensor o su soporte (cubierta reflectante / pestaña / cable); si salta a >1 m,
es un objeto fisico que hay que despejar.

### Por que NO se pone `CONFIG_WRO_TOF_OFFSET_MM` = +198 ahora

Un offset suma una constante a **todas** las lecturas. Con +198 el fantasma de 208 pasaria a 406
(que es justo lo que queremos ver una vez) pero:

- un obstaculo real a 20 cm pasaria a leerse como 398 mm, o sea que la guarda `tofm < 200` de
  `app_main.c:684` **nunca** saltaria y el coche chocaria;
- el sensor perderia los primeros 20 cm de su rango util;
- cualquier otra distancia quedaria corrida 198 mm.

El offset solo tiene sentido cuando el sensor mide un blanco de verdad y queda un sesgo constante
(p. ej. 380 mm para 406: offset +26). Hoy el valor correcto sigue siendo **0**.

