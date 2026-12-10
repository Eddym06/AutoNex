# Firmware del cerebro en ESP32-S3

El ESP32-P4 se quemó (9-dic-2026). Este proyecto corre **el mismo C del robot y los mismos drivers**
que `../p4_firmware`: no duplica fuentes, las compila desde `../p4_firmware/main`, `../main` y
`../orchestrator`. Lo que cambia es solo el target, los pines, la consola y la cámara.

La CAM delantera (la placa que sí lleva cámara, `code/S3 Robot`) **no se toca**: sigue mandando la
tabla por UART, ahora al UART0 de este cerebro.

## Placa

ESP32-S3-CAM (WROOM-1 **N16R8**) con el conector de cámara **vacío**: 16 MB de flash y 8 MB de PSRAM
octal. Los planeadores del parqueo reservan **5,1 MiB estáticos en PSRAM** (medido en el `.map`:
`park_ackermann` 2,15 MB, `park_planner` 0,90 MB y ~2,3 MB más de controlador/IT), así que la placa
tiene que ser **R8**. Con un módulo R2 (2 MB) hay que recortar tablas antes de que entre.

## Pines (y por qué)

Fuera del mapa quedan 26-32 (flash), **33-37 (PSRAM octal)**, 19/20 (USB nativo), 43/44 (consola),
0/3/45/46 (strapping) y 38-40 (microSD de la placa).

| Función | GPIO | Nota |
|---|---|---|
| LiDAR RX (UART1) | 11 | 230400 8N1 |
| Servo TX / RX (UART2) | 4 / 5 | el P4 lo tenía en UART3, que el S3 no tiene |
| Motor IN1 / IN2 | 6 / 7 | LEDC 1 kHz, sin pin de enable |
| Encoder del eje (canal B) | 8 | un solo canal, como en el P4 |
| IMU SDA / SCL | 41 / 42 | medido: 9/10 no dan ACK I²C y 47/48 se caían a los segundos; 41/42 estable (ACK 0x68, WHO_AM_I 0x75) |
| ToF SDA / SCL | 13 / 14 | bus propio (el P4 usaba 5/6) |
| Cámara RX (UART0) | 17 | el S3 manda la tabla a 921600 |
| START | 21 | |

Todo eso está en `sdkconfig.defaults`; los símbolos son los del `Kconfig.projbuild` del P4 (que se
copia aquí al configurar, para no mantener dos listas).

## Compilar y flashear

```powershell
cd "code\LIDAR System\s3_firmware"
.\build.ps1                 # build (añade el toolchain xtensa 14.2 al PATH y llama a idf55.ps1)
.\build.ps1 fullclean build
.\build.ps1 -p COM5 flash
```

Consola: por el **USB nativo** de la placa (`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`), a 115200. Así
quedan libres las tres UART y no se ocupa el puerto serie de la placa.

## Qué NO se compila

- **Host USB de la cámara** (`hw_camera.c`): en el S3 hay un solo PHY USB y es el de la consola y el
  flasheo. El código de USB quedó encerrado en `#if CONFIG_WRO_CAM_USB` y aquí está apagado; el S3
  se lee por UART. El P4 conserva su camino USB sin cambios.
- **`esp_wifi_remote` / `esp_hosted`**: el S3 tiene WiFi nativo (el P4 salía por el C6). `remote_link.c`
  incluye `esp_wifi.h` genérico y funciona igual.

## Medido en una placa ESP32-S3 (no era la del equipo, pero el chip es el mismo)

Con el banco de rendimiento (`sdkconfig.perf`, ver abajo), por el USB-Serial-JTAG:

| Qué | S3 (160 MHz) | P4 (360 MHz) |
|---|---|---|
| Barrido del controlador (400 puntos) | **600 ms** (p95 624) | 84,5 ms (presupuesto 100) |
| Plan del IT | **11,4 s** | 4,2 s |
| Rebanada de 300 evaluaciones del IT | **231 ms** | 54 ms |
| A* del parqueo | **2,45 s** por 9.631 nodos (3.933 nodos/s) | 11.000 nodos/s |
| `park_localize_track` | **221 ms** por barrido | despreciable |
| `it_track` | 20 us | 8,7 us |

El barrido salió a 160 MHz porque **ese es el defecto de IDF para el ESP32-S3**; el `sdkconfig.defaults`
ya lo sube a 240 MHz (~400 ms esperados, sin medir todavía). Aun así **no cabe en los 10 Hz** del LiDAR:
las palancas son menos puntos por barrido (el coste escala con los puntos), sacar el `trace_map` de la
PSRAM o aceptar 2-3 Hz con el coche más lento.

DRAM muy justa: 104 KB libres (mayor bloque 31 KB). Con una pila de 32 KB para la tarea del banco **no
se creaba y no salía ni un mensaje**; con 16 KB (usa ~6 KB) va bien.

### Banco de rendimiento

```powershell
cd "code\LIDAR System\s3_firmware"
.\build.ps1 -B build_perf --define-cache-entry SDKCONFIG=sdkconfig.perf.s3 --define-cache-entry "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.perf" build
.\build.ps1 -B build_perf -p COM9 flash
```

No arranca el control normal: mide con datos sintéticos y manda líneas `PERF ...`. Para volver al
firmware normal, `.\build.ps1 -p COM9 flash` (usa `build/` y `sdkconfig.s3`).

## Pendiente de medir en la placa definitiva

El barrido a 240 MHz, y que la PSRAM arranque en octal con el módulo N16R8 real.

## Dirección calibrada (10-dic-2026)

Medida con el banco `code/Servo Bench` y el coche en el piso:

| Qué | Valor | Nota |
|---|---|---|
| Centro | SCS **387** | ruedas rectas |
| Tope izquierdo | SCS **338** | 30° de rueda (29,5° reales) |
| Tope derecho | SCS **466** | 29° de rueda (28,5° reales) |
| Desfase izquierda | **3 u** | desde 387 la rueda empieza a girar en 384 |
| Desfase derecha | **2 u** | desde 387 la rueda empieza a girar en 389 |

El varillaje es asimétrico: el recorrido derecho es mucho mayor que el izquierdo, así que cada lado
lleva su propio desfase. `scs_steering_position()` lo descuenta al mandar grados y `hw_steering_read()`
al leer la posición: dentro de la zona muerta la rueda se lee a 0° y fuera de ella el ángulo
corresponde al recorrido real. Los valores reales están en `../p4_firmware/main/steering_cal.h`, que
manda sobre el `sdkconfig`; el `Kconfig.projbuild` y este `sdkconfig.defaults` llevan los mismos como
defecto.
