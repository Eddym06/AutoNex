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
| IMU SDA / SCL | 9 / 10 | |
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

## Pendiente de medir en la placa

El barrido del controlador: **84,5 ms en el P4 a 360 MHz** con presupuesto de 100 ms (LiDAR a 10 Hz).
En el LX7 a 240 MHz se espera **105-150 ms**. Si se pasa, las palancas ya probadas son: menos puntos
de LiDAR por barrido, el IT y el parqueo en el segundo núcleo (como hoy) y el recorte de tablas.
