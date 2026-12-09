# Banco general del carro, 9-dic-2026

Prueba con el P4 por USB (COM8, firmware de `code/LIDAR System/p4_firmware`, sdkconfig `defaults;test;remote;camuart`) y el S3 por WiFi.
Pines oficiales: servo SCS0009 UART3 TX=20 RX=21, motor DRV8871 PWM en GPIO 32/33, LiDAR UART1 RX=22 a 230400, cámara por UART2 RX=GPIO4 a 921600
(ver `ELECTRONICS.md` y `CAMARA_POR_UART.md`). Datos crudos en `docs/datos/banco_2026-12-09/` (`*.jsonl`, una línea por registro con la hora del PC);
scripts `docs/datos/banco_general.py` (corre las fases) y `docs/datos/analizar_banco.py` (resume una captura).

Comandos nuevos por la consola USB del P4: `A <grados>` mueve el volante (derecha +, tope −32 / +34), `R <cm/s> <cm>` corre la rampa de velocidad,
`X` o `S` la abortan. La rampa NO arranca si el ToF no ve libre el recorrido más 12 cm (25 cm si v > 60) y se aborta sola por obstáculo, motor trabado o 8 s.

## Resultados

| Prueba | Resultado |
|---|---|
| Servo | 5 órdenes alternando −32° y +34° cada 1,25 s durante 5 s y vuelta a 0°. Ahora el firmware **lee la posición real** (`P`, y 600 ms después de cada `A`): ver abajo. |
| Motor + rampa de IT | Corrió con el carro levantado; ver abajo. |
| IMU | Ver tabla de sensores. |
| LiDAR | 9,9 vueltas/s, 4983 puntos/s, 1 trama mala. **Arco ciego de unos 95° al frente** (sin puntos entre −45° y +48°). El bloque rojo del frente no aparece: está por debajo del plano de barrido, que va alto. |
| ToF | Con el bloque delante 371 mm (sd 3,4 mm, 0 % inválidas). Sin el bloque 412–419 mm con 20–25 % de lecturas en 0. **Al avanzar 27,6 cm la lectura no bajó** (398–437 mm): no está midiendo la distancia a un obstáculo fijo delante; pendiente de entender qué ve. |
| Cámara | Enlace UART bien (831 B/s, `cam_ok=1`). **El color sigue mal**: el bloque rojo de 30 cm sale verde en la imagen y en la tabla (color 2, 29–30 px). Ver `CAMARA_POR_UART.md` sección 8 y el historial de hoy: la barra de colores interna del sensor da (255,255,255), (255,85,255), (255,85,255), (189,0,222), (65,255,32), (0,178,0), (0,178,0), (0,4,0), igual con la pared morada y con la pared neutra. |

## Rampa de aceleración y frenado (la misma `it_ramp` de la IT)

La IT completa necesita ubicarse en la arena de 3×3 m y el mapa de la vuelta 1, así que no se puede disparar aquí. Se probó la rampa real
(`wro_controller_it_ramp_bench` llama a `it_ramp`, con `it_accel_cm_s2`=150 y `it_decel_cm_s2`=180) con una orden que salta de golpe a la velocidad pico y vuelve a 0, en recta.
Registros `$R` a 25 Hz. Resumen con `docs/datos/resumen_rampa.py`.

**Antes (lazo de velocidad original, `rampa_it2.jsonl`, 60 cm/s, 25 cm):** la orden cumplía la rampa (6,3 a 44,1 cm/s en 252 ms = 150 cm/s²; bajada 180 cm/s²),
pero el motor NO la seguía. El arranque daba `duty=1,00` hasta llegar al 70 % de la orden y la velocidad llegó a 77 cm/s con la orden en 25-37 (~600 cm/s² reales).
La frenada era un corte (`duty=0`), que además se pasaba 2,6 cm.

**Causa:** el motor no despega por debajo del ~58 % de PWM (medido el 8-dic en `motor_rampa_*.csv`: 59 % da 16 cm/s, 71 % da 66, 88 % da 135, 100 % da 178 cm/s)
y el arranque usaba 100 %, que sin carga lleva a 178 cm/s. Además, con la velocidad por encima de la orden, el piso de PWM seguía empujando.

**Cambio en `shared/speed_loop.h`:** patada de arranque al 70 % (`SPEED_KICK_DUTY`) hasta el 50 % de la orden, en vez de 100 % hasta el 70 %;
si la velocidad pasa 4 cm/s la orden (`SPEED_COAST_MARGIN`) se suelta el motor, con histéresis, y el integrador sigue aprendiendo mientras tanto.
`test_speed_loop.c` se ajustó al motor real (despega al 60 %); no se pudo correr aquí (no hay compilador de PC), falta correrlo.

**Después (carro levantado, `rampa_it4.jsonl`, pico 100 cm/s, 150 cm):**
- Subida: la velocidad real acompaña a la orden (19,7 con orden 19,5; 63 con 58; 98 con 96) en unos 600 ms.
- Crucero: real 102,5 cm/s de media con rizado de 93 a 114 (±10 %).
- Bajada: sigue la orden con ~100 ms de retraso (con la orden en 46,7 el real iba a 69,6; llegó a 29 cuando la orden era 15). Frena sin freno activo (puente en rueda libre): ~180 cm/s² reales.
- Error medio |real − orden| 8,8 cm/s (máx. 26,7, en la frenada). Recorrido 152,8 cm contra 150 pedidos.
- Encoder: 19,6 cuentas/cm; cuenta positiva al avanzar; el rumbo del IMU casi no varía.
- Primera versión del cambio (`rampa_it3.jsonl`): mismo resultado, recorrido 155,5 cm.

Para el simulador: el carro sigue ahora la rampa de 150/180 cm/s² con unos 100 ms de retraso y ±10 % de rizado; arrancando de 0 el primer escalón real es ~16-20 cm/s (el motor no baja de ahí).

## Datos de sensores para el simulador (medidos, carro quieto)

| Sensor | Dato | Valor |
|---|---|---|
| Servo | Límites | −32° (izq.) y +34° (der.), centro SCS 384, izq. 330, der. 432 |
| Giroscopio | Ruido (sd por muestra, 179 Hz) | 0,106 °/s; media 0,015 °/s |
| Giroscopio | Sesgo medido por el firmware | −0,48 °/s (rango −0,557 a −0,712 según el arranque) |
| IMU | Frecuencia de muestreo, errores | 179 Hz, 0 errores |
| Acelerómetro | Gravedad | ax 0,012, ay −0,024, az −1,073 g; \|a\| = 1,073 g (7 % de más); sd 0,003–0,005 g |
| IMU | WHO_AM_I | 0x75 (no es un MPU-6050 puro; responde en 0x68) |
| LiDAR D500 | Frecuencia | 9,9 vueltas/s, ~4983 puntos/s (≈503 por vuelta), 230400 baudios |
| LiDAR | Rebotes propios | se ignoran <6 cm y los de la carrocería; distancias al borde: frente 22,8, der. 5,2, izq. 6,6, atrás 3,0 cm |
| LiDAR | Arco sin retornos | −45° a +48° |
| LiDAR | Ejemplo de barrido (carro quieto) | paredes laterales ~50–60 cm, pared de atrás ~2,4 m, esquinas a 2,6–4,9 m |
| ToF VL53L0X | Ruido y lecturas inválidas | sd 3,4 mm; 0 % inválidas cerca (370 mm), 20–25 % lejos (≈415 mm) |
| Cámara OV3660 | Distancia | `focal_px` 192 (QQVGA), bloque de 5 cm a 30 cm = 32 px |
| Cámara | Tasa | 22–27 tablas/s con el driver estándar (20 MHz); 50 cuadros/s con el PLL parcheado pero imagen corrupta |
| Cámara→P4 | Enlace | 921600 8N1, ~700–830 B/s |
| Motor/encoder | Cuentas | 19,6 cuentas/cm; rueda 65 mm |
| Motor | Arranque | `duty=1` en el primer ciclo de 40 ms; 0→77 cm/s en ~165 ms |

## Servo: posición real (SCS PRESENT_POSITION)

`hw_steering_read()` ya existía en forma de `read_present_pos`, pero solo la usaba la tarea de calibración (cuando faltan los límites); en marcha, `hw_steering_set` solo
comprueba el acuse de la escritura. Ahora se expone y se imprime `$P {goal, pos, deg}`. Resultado (`servo2.jsonl`, 6 lecturas de 0,4 s cada una, estables):

| Orden | Posición pedida | Posición leída | Grados leídos |
|---|---|---|---|
| 0° | 384 | 386 | +1,4° |
| −32° | 330 | 333–336 | −28,4° a −30,2° |
| +34° | 432 | 424–425 | +28,3° a +29,0° |

El servo se detiene 3–7 cuentas antes del tope pedido y se queda ahí (no es lentitud: no se mueve más en 2,5 s). Posible tope mecánico del varillaje o zona muerta del servo. Con esa
calibración el giro real es de unos −29,5° y +28,5°, no −32°/+34°: conviene medirlo en las ruedas antes de usar 32/34 en el simulador.

## Pendiente
- La cámara sigue dando el rojo como verde; sin eso no se puede validar color ni distancia con el bloque rojo.
- Rampa con el carro en el suelo y con carga (el usuario indica que da la misma velocidad que levantado).
- Correr `shared/test_speed_loop.c` en un PC con compilador.
- Entender qué mide el ToF (no cambia al avanzar).
- Arco ciego del LiDAR al frente.
- Medir el giro real de las ruedas contra la posición leída del servo (−29,5° / +28,5°).
