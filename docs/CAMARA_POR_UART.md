# Camara del S3 por UART: pines del P4 y como activarlo

Fecha: 9 de diciembre de 2026. Rama `Prueba-1`.

**Estado medido en la placa (9-dic-2026):** el S3 transmite por GPIO43 y el P4 lo recibe en **GPIO4** (RX): `cam_ok=1`, ~750 bytes/s, `cam_lost` solo sube porque `app_main` no consume el buffer. En **GPIO26 no llegaba nada** (un escaneo de todos los GPIO del P4 no vio senal ahi). El sentido P4 a S3 (GPIO53 a GPIO44) **no esta medido**: el P4 aun no manda nada al S3, y la placa usa GPIO53 para el amplificador de audio (`docs/ELECTRONICS.md`).

## 1. Por que hace falta

El ESP32-P4 tiene dos controladores I2C de uso general (`I2C_NUM_0` e `I2C_NUM_1`; dato del chip, no medido aqui). Con la configuracion de Prueba-1
(`sdkconfig.defaults` + `sdkconfig.test` + `sdkconfig.remote`, ver `p4_firmware/CMakeLists.txt`) hay tres buses I2C:

| Dispositivo | Controlador | Pines | Donde |
|---|---|---|---|
| IMU (MPU-6050) | 0 | SDA 46, SCL 47 | `hw_imu.c:97` |
| Enlace con el S3 (camara) | **1** | SDA 7, SCL 8 | `hw_camera.c:160` |
| ToF (VL53L0X) | **1** | SDA 5, SCL 6 | `hw_tof.c:313` |

La camara y el ToF piden el mismo controlador con pines distintos: el segundo en llamar a `i2c_new_master_bus` recibe un error. Cambiar los pines de la camara
no lo arregla, porque el limite son los controladores y no los pines. La camara por UART (`UART_NUM_2` en `hw_camera.c:113`) saca la camara del I2C y deja
los tres enlaces independientes: IMU en I2C 0, ToF en I2C 1, camara en UART 2.

## 2. Mapa de pines del P4 en Prueba-1

Sacado de `main/Kconfig.projbuild` y de las configuraciones (`sdkconfig.prueba1`, `sdkconfig.test`):

| GPIO | Uso |
|---|---|
| 5, 6 | ToF SDA, SCL (valor por defecto del Kconfig; no esta en `sdkconfig.test`) |
| 7, 8 | Camara por I2C SDA, SCL (**se liberan** al pasar a UART) |
| 20, 21 | Servo SCS0009 (UART 3): TX 20, RX 21 |
| 22 | LiDAR RX (UART 1) |
| 23 | Encoder del motor, canal B |
| 24, 25 | USB-JTAG (consola y flasheo; `hw_pinscan` tampoco los toca) |
| 27 | Encoder canal A (-1 en `sdkconfig.test`, 27 en `sdkconfig.prueba1`: se cuenta como ocupado) |
| 32, 33 | Motor trasero (DRV8871 IN1, IN2) |
| 46, 47 | IMU SDA, SCL |
| 48 | Boton de arranque (START) |

Sin pin asignado en Prueba-1: `MOTOR_EN`, `MOTOR_IN3/4`, `ENC_LEFT/RIGHT`, `IMU_INT` (todos -1).

**Libres para el proyecto (0 a 54):** 0, 1, 2, 3, 4, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 26, 28, 29, 30, 31, 34 a 45, 49 a 54.

Esa lista es solo lo que el proyecto no usa. **No dice que el pin este disponible en la placa.** Falta comprobar contra el esquema de la placa (Waveshare ESP32-P4 DevKit):

- Evitar, por el chip, los de arranque (strapping) **34 a 38** y los de la ranura SD **39 a 44**. Es lo que recuerdo del P4, sin verificarlo.
- Evitar los que la placa cablea a Ethernet, audio, pantalla o SD. No se pueden saber desde el repositorio.
- Comprobar que el pin sale a una cabecera. El firmware tiene `hw_pinscan` para detectar que pines estan realmente conectados.

## 3. Propuesta

| Enlace | P4 | S3 |
|---|---|---|
| Datos S3 a P4 | **GPIO 4** (RX), verificado | GPIO 43 (TX) |
| Datos P4 a S3 | **GPIO 53** (TX), sin verificar | GPIO 44 (RX) |
| Referencia | GND | GND |

GPIO26 se probo primero y no recibio senal; se paso a GPIO4. Para cambiar de pin: `CONFIG_WRO_CAM_UART_RX_GPIO` / `_TX_GPIO` en `sdkconfig.camuart`.
Los del S3 (43 y 44) estan fijos en `S3 Robot/main/app_main.c:486` (`uart_set_pin(LINK_UART, 43, 44, ...)`).

## 4. Como activarlo

1. P4: `p4_firmware/sdkconfig.camuart` (`WRO_CAM_I2C` desactivado, `WRO_CAM_USB` desactivado, UART en GPIO 4 (RX) y 53 (TX) a 921600 baudios). Se suma a los
   defaults y hay que regenerar el sdkconfig; el comando esta en el propio archivo. Con otro `SDKCONFIG` el `sdkconfig.prueba1` de Yeremy queda intacto.
2. S3: `S3 Robot/sdkconfig.linkuart` (`WRO_LINK_I2C` desactivado y consola al USB-Serial-JTAG).
3. Si no se desactiva la consola UART0 del S3, los logs se mezclan con los datos de la camara a 921600.
4. En una placa S3 con puente USB-UART, GPIO43/44 van al puente: desconectarlo mientras el P4 esta cableado, o comprobar que no empuja las lineas.

## 5. Como saber que funciona

En el arranque del P4 debe salir `S3 por UART: RX GPIO4, TX GPIO53, 921600 8N1` y no deben salir `no se pudo iniciar el enlace I2C con el S3` ni errores de bus
del ToF. Si algo falla, se vuelve a `sdkconfig.prueba1` sin tocar nada mas.

## 6. Pendiente

- Probar en la placa (no se ha flasheado).
- Confirmar con el esquema que los pines 9 y 10 estan libres y que salen a una cabecera.
- Confirmar en la documentacion del chip que son dos los controladores I2C, y que `i2c_new_master_bus` falla con el puerto ocupado.

## 7. S3: latido y logs por WiFi (9-dic-2026)

- **Latido de tablas** (`table_keepalive_task`, `S3 Robot/main/app_main.c`): si la camara pasa 100 ms sin mandar tabla, el S3 repite la ultima marcada `valid=0` (secuencia con el bit 15 en 1). El TX hacia el P4 no se calla.
- **Logs por WiFi** (`S3 Robot/main/wlog.c`): UDP broadcast al puerto 4444 y `GET /api/log`. Receptor: `python "code/S3 Robot/tools/wlog_rx.py"`. Necesita `main/wifi_secrets.h` (ignorado por git) y el fragmento `sdkconfig.wlog`.
- **`/api/state`** ahora incluye en `vis`: `act` (accion), `val` (valida), `seq` y, por objeto, `[color, centro_x, ancho, distancia_mm, flags]`.
- Medidas de bytes: ~680 B/s del S3 (136 tablas de ~20 bytes y 51 tramas de comando cada 5 s).

## 8. Camara del S3: color, orientacion y calibracion (9-dic-2026)

Probado con el S3 por USB y un bloque rojo de 10x5 cm a 30 cm exactos.

- **Color malo (tinte morado/verde, franjas, camiseta azul en verde):** venia de forzar `X_TOTAL_SIZE=1500` y 16 MHz con el driver esp32-camera SIN el parche del PLL (`tools/patch_ov3660_pll.py`). Se desalinean los bytes del RGB565. Solucion: `S3 Robot/sdkconfig.camstd` (`WRO_CAM_LINE_TOTAL=0`, 20 MHz estandar, balance de blancos sin congelar). Cuesta fps: ~22 tablas/s en vez de 71.
- **Balance de blancos:** el S3 congelaba exposicion y balance de blancos a los 90 cuadros (~5 s), antes de que se asentaran. En `sdkconfig.camstd` queda sin congelar.
- **JPEG del sensor:** sale corrupto (bandas) a 20 MHz en todos los tamanos probados; solo RGB565 QQVGA/QVGA sale limpio.
- **Orientacion:** la camara ya entrega la imagen derecha; `CAM_FLIP_Y` pasa a 0 (con 1 salia al reves).
- **Distancia:** `focal_px = 192` (antes 118,6). Con el bloque de 5 cm de ancho a 30 cm midio 32 px; la tabla da 300 mm, color 1 (rojo), accion 2 (derecha).
- `/frame.bmp` (S3): cuadro RGB565 sin compresion tal como lo ve la vision, para juzgar colores. `/api/state` trae `act`, `val`, `seq` y flags.
