# Camara: que significa `cam_ok=0` y como se diagnostica

Fecha: 9-dic-2026 (noche del 9 al 10). Cerebro ESP32-S3-CAM con `code/LIDAR System/s3_firmware`
y placa de camara ESP32-S3-CAM aparte (`code/S3 Robot`).

## 1. Que significa cada numero de la telemetria

| Campo de `$T` | Que es | Como se lee |
|---|---|---|
| `cam_bytes` | bytes recibidos por el cerebro, **acumulado desde el arranque** (`hw_camera.c:42`) | lo util es la **tasa**: `(cam_bytes_final - cam_bytes_inicial) / segundos`. Con el enlace sano son ~680-830 B/s |
| `cam_lost` | bytes que no cupieron en el ring buffer del cerebro (`hw_camera.c:43`) | sube si el consumidor no lee lo bastante rapido; no es un error de cable |
| `cam_ok` | `s_bytes > 0` (`hw_camera.c:281`) | **no es un timeout**: `cam_ok=0` significa que en esa placa **no ha llegado ni un byte desde el arranque** |

Consecuencia: un `cam_ok=0` no se arregla esperando ni reiniciando el consumidor. Es cableado,
alimentacion, pines o baudios.

## 2. Las dos rutas de la camara (no confundirlas)

| Ruta | Extremos | Que prueba | Como se ve |
|---|---|---|---|
| Tabla de sensores por UART | placa camara `UART0` **TX GPIO43** -> cerebro `UART0` **RX GPIO17**, 921600 8N1 (`S3 Robot/main/app_main.c:44-45,533`; `hw_camera.c:198-218`) | que la vision le llega al cerebro (lo que usan la mision y las guardas) | `cam_bytes` subiendo en `$T` |
| Web de la placa de camara | `http://<ip-del-s3>/`, `/api/state`, `/frame.bmp`, `/cam.jpg` por WiFi (`S3 Robot/main/web.c`) | que la camara **encendio**, que la vision corre y como se ve el color | respuesta HTTP y la imagen |

Que la web responda **no** arregla el `cam_ok=0`: son dos caminos independientes. Y al reves:
con `cam_ok=1` la imagen puede seguir viendose mal (el color, ver `CAMARA_POR_UART.md` seccion 8).

El cerebro **no** tiene servidor web ni WiFi: `s3_firmware` solo compila la mision y la consola
(`main/CMakeLists.txt`). Todo lo que es `/api/state` y `/cam.jpg` lo sirve la placa de camara.

## 3. Comprobaciones, en este orden

1. **La placa de camara esta encendida.** LED, consumo, que no este colgada de un cable de datos
   sin alimentar. Es la causa mas comun de `cam_bytes=0`.
2. **GND comun** entre las dos placas. Sin GND la UART no tiene referencia y no entra un byte.
3. **TX de la camara (GPIO43) va al RX del cerebro (GPIO17)**, no al reves ni a otro pin. El
   cerebro tiene su TX deshabilitado (`CONFIG_WRO_CAM_UART_TX_GPIO=-1`), asi que no hay retorno
   que mirar: el enlace es de una sola direccion.
4. **El puente USB-UART de la placa de camara puede empujar GPIO43/44** (`CAMARA_POR_UART.md`
   seccion 4, punto 4): con el cable USB puesto en la placa de camara, el CH340 tambien maneja
   esas lineas. Desconectar el puente o comprobar que no empuja mientras el cerebro esta cableado.
5. **Log de arranque del cerebro**: tiene que salir
   `S3 por UART: RX GPIO17, TX GPIO-1, 921600 8N1`. Si sale `S3 sin GPIO RX asignado`, el
   `sdkconfig.s3` no es el que se flasheo.
6. **Tasa de bytes**: con el enlace sano son ~680-830 B/s y el S3 repite la ultima tabla cada
   100 ms si la camara no manda nada (`table_keepalive_task`).
7. **Lado camara**: con la placa por USB, mirar su log (que la camara inicialice, que el WiFi
   conecte e imprima su IP) y pedir `/api/state` y `/frame.bmp`.

## 4. Como se corre el diagnostico

```powershell
cd C:\Users\asus\AutoNex

# solo el enlace del cerebro (captura 15 s y resume cam_ok / cam_bytes / cam_lost)
powershell -File docs\bench\cam_diag.ps1 -Segundos 15

# enlace + web de la placa de camara (cuando se sepa su IP; la imprime su log al conectar)
powershell -File docs\bench\cam_diag.ps1 -Segundos 10 -Ip 192.168.1.50
```

El script no envia nada al ESP (DTR/RTS en false, no reinicia), guarda la captura en
`docs\bench\cam_diag_*.jsonl` y, con `-Ip`, deja `cam_http_*.txt` (estado), `cam_http_frame.bmp`
(RGB565 crudo, para juzgar color) y `cam_http_cam.jpg` (JPEG del sensor).
**El puerto COM13 no puede estar abierto por la pagina web ni por otro script a la vez.**

Para ver los logs de arranque hay que pulsar **RESET** en el cerebro mientras corre la captura:
los logs no se repiten solos.

## 5. Estado medido

| Fecha | `cam_ok` | `cam_bytes` | Lectura |
|---|---|---|---|
| 9-dic-2026, banco general | 1 | 831 B/s | el enlace UART funcionaba; el color salia mal (rojo -> verde) |
| 9-dic-2026, tras reorganizar el cableado y cambiar la IMU a GPIO41/42 | **0** | **0** | no llego ni un byte desde el arranque |
| 10-dic-2026 00:10, `cam_diag.ps1 -Segundos 10` (97 muestras de `$T`) | **0** | **0** (0 B/s) | confirmado con la placa tal como esta ahora: `cam_bytes` no se mueve. El cerebro si esta vivo y emitiendo (`run=0`, `frente=82`, `rumbo=-21`) |

Con `cam_ok=0` y `cam_bytes=0` en el arranque, lo primero que hay que revisar es la
**alimentacion de la placa de camara** y el **cable GPIO43 -> GPIO17**, en ese orden. Nada de
tocar la vision ni el balance de blancos: sin enlace no hay nada que calibrar.

## 6. Pendiente

- Confirmar con el polimetro continuidad GPIO43 (camara) -> GPIO17 (cerebro) y GND comun.
- Anotar la IP que imprime la placa de camara al conectar el WiFi (no esta en el repo:
  `main/wifi_secrets.h` no existe en este arbol, solo el ejemplo `wifi_secrets.example.h`).
- Cuando el enlace vuelva: `cam_ok=1`, tasa en `$T`, y despues el color con `/frame.bmp`.
