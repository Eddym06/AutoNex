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
| Servo | 5 órdenes alternando −32° y +34° cada 1,25 s durante 5 s y vuelta a 0°. El servo contestó `ready=1` en todas. **No se leyó la posición real** (el firmware no la expone tras `hw_steering_set`): el recorrido físico lo confirma la vista. |
| Motor + rampa de IT | Corrió. Ver abajo. |
| IMU | Ver tabla de sensores. |
| LiDAR | 9,9 vueltas/s, 4983 puntos/s, 1 trama mala. **Arco ciego de unos 95° al frente** (sin puntos entre −45° y +48°). El bloque rojo del frente no aparece: está por debajo del plano de barrido, que va alto. |
| ToF | Con el bloque delante 371 mm (sd 3,4 mm, 0 % inválidas). Sin el bloque 412–419 mm con 20–25 % de lecturas en 0. **Al avanzar 27,6 cm la lectura no bajó** (398–437 mm): no está midiendo la distancia a un obstáculo fijo delante; pendiente de entender qué ve. |
| Cámara | Enlace UART bien (831 B/s, `cam_ok=1`). **El color sigue mal**: el bloque rojo de 30 cm sale verde en la imagen y en la tabla (color 2, 29–30 px). Ver `CAMARA_POR_UART.md` sección 8 y el historial de hoy: la barra de colores interna del sensor da (255,255,255), (255,85,255), (255,85,255), (189,0,222), (65,255,32), (0,178,0), (0,178,0), (0,4,0), igual con la pared morada y con la pared neutra. |

## Rampa de aceleración y frenado (la misma `it_ramp` de la IT)

La IT completa necesita ubicarse en la arena de 3×3 m y el mapa de la vuelta 1, así que no se puede disparar aquí. Se probó la rampa real
(`wro_controller_it_ramp_bench` llama a `it_ramp`, con `it_accel_cm_s2`=150 y `it_decel_cm_s2`=180) con una orden que salta de golpe a 60 cm/s y vuelve a 0, recta, 25 cm.
Registros `$R` a 25 Hz en `rampa_it2.jsonl`.

- **Orden:** subió 6,3→44,1 cm/s en 252 ms (150 cm/s², como se configuró) y bajó 44,1→0 en ~260 ms (180 cm/s²). La rampa de la orden funciona.
- **Velocidad real:** NO sigue a la orden. El lazo de velocidad dio `duty=1,00` en los dos primeros ciclos de 40 ms y la velocidad medida llegó a **77 cm/s con la orden en 25–37**, unos 600 cm/s² de aceleración real contra los 150 pedidos. El pico real fue 77,4 cm/s (el de la orden, 44,1).
- **Frenada:** con la orden en 0 y `duty=0` el carro tardó ~500 ms en parar desde 77 cm/s (sin freno activo en la medición: el duty es 0 de 28,7 cm/s a 0).
- **Recorrido:** 27,6 cm contra 25 pedidos (pasó 2,6 cm).
- **Encoder:** 542 cuentas en 27,6 cm = 19,6 cuentas/cm (≈401 por vuelta de rueda de 65 mm). Cuenta positiva al avanzar. El rumbo del IMU varió 0,03° (recto).
- Consecuencia para el simulador: el carro real acelera mucho más rápido de lo que ordena la IT cuando el lazo de velocidad arranca con `duty=1`; hay que ajustar el arranque del lazo antes de fiarse de los 150 cm/s².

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

## Pendiente
- La cámara sigue dando el rojo como verde; sin eso no se puede validar color ni distancia con el bloque rojo.
- Rampa a velocidad alta (60 cm/s o más) con recorrido de 100 cm: falta espacio libre confirmado.
- Entender qué mide el ToF (no cambia al avanzar).
- Arco ciego del LiDAR al frente y lectura real de posición del servo.
