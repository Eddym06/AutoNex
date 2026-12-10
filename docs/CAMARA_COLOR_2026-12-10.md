# Camara del S3: color real medido por USB (10-dic-2026)

Placa de camara ESP32-S3-CAM conectada a la PC por el USB nativo: aparece como **COM17**
(VID 303A:1001). Su firmware de siempre tiene la consola en UART0 (el cable al cerebro) y el log
en nivel WARN, asi que por USB solo se ve el arranque de la ROM. Para medir el color se hizo un
firmware de diagnostico propio: `code/Cam Diag` (ver abajo).

## Que dice la camara

| Prueba | Centro del cuadro (RGB) | Media del cuadro | Veredicto |
|---|---|---|---|
| Con `WRO_CAM_LINE_TOTAL=1500` (16 MHz, sin el parche del PLL) | (165, 130, 178) | (126, 100, 133) | tinte **violeta** sobre una pared y unas sabanas blancas |
| Con `WRO_CAM_LINE_TOTAL=0` (20 MHz estandar) | (131, 143, 131) | (141, 150, 140) | **neutro**, los blancos salen blancos |

Causa: el proyecto ya lo tenia documentado (`docs/CAMARA_POR_UART.md` seccion 8). A 16 MHz hay que
parchear el PLL del OV3660; sin el parche los bytes del RGB565 se desalinean y la imagen sale con
tinte violeta. La configuracion limpia es `sdkconfig.camstd`: `WRO_CAM_LINE_TOTAL=0` y sin congelar
el balance de blancos. **No es un fallo del sensor ni del montaje.**

Las dos capturas estan en `docs/bench/`:
`cam_capture_20261210_0329_rgb565_1.png` (antes, violeta) y
`cam_capture_20261210_0345_rgb565_1.png` (despues, color correcto).

## El objeto a 16 in

En las dos capturas la tabla sale con **`objetos=0`**: la camara, tal como esta puesta (sobre la
mesa, apuntando a la habitacion), no tiene el bloque en el encuadre. Para leer su color y su
distancia hay que apuntarla al bloque. La tabla trae, por objeto, `color` (1 rojo, 2 verde,
3 magenta), `x` (0..159), `ancho` en px y `distancia_mm`, mas los flags de calidad.

## Firmware de diagnostico `code/Cam Diag`

Proyecto aparte que reutiliza las fuentes de `Vision System` sin copiarlas. Consola por el USB
nativo, sin WiFi y sin el cable al cerebro:

- Imprime cada 0,5 s `TABLA ...` y una linea `OBJ` por objeto detectado (color, centro, ancho,
  distancia en mm y flags).
- Comandos por consola: `F` vuelca el cuadro actual en JPEG base64, `R` lo vuelca en RGB565 crudo
  (160x120 = 38400 B) en base64, `T` la tabla codificada en hex, `I` informacion del sensor y de
  los umbrales de color.
- Se compila con `.\idf55.ps1 "code\Cam Diag" build` (con `IDF_PATH` e `IDF_TOOLS_PATH` puestos) y
  se flashea a la placa de la camara:

```powershell
python -m esptool --chip esp32s3 -p COM17 -b 460800 write_flash `
    --flash_mode dio --flash_size 16MB --flash_freq 80m `
    0x0 bootloader\bootloader.bin 0x8000 partition_table\partition-table.bin `
    0xf000 ota_data_initial.bin 0x20000 cam_diag.bin
```

Para bajar la imagen: `docs/bench/cam_dump_decode.py` lee la captura de la consola y saca el
`.jpg` y el `.png` (RGB565 -> RGB) y dice el color del centro.

**Ojo:** al flashear esto se reemplaza el firmware de la placa de camara. El de antes esta
respaldado en `%TEMP%\cam_ota0_backup.bin` (3 MB, los 0x300000 bytes de `ota_0` desde 0x20000); se
restaura con `write_flash 0x20000` de ese archivo, o recompilando `code/S3 Robot`.

## Deteccion del bloque rojo a 16 in (medido el 10-dic a las 04:02)

Con la camara apuntando al bloque rojo de 10x5 cm a 16 in (406 mm, medidos con cinta):

| Campo | Valor |
|---|---|
| `color` | **1 = rojo** |
| `x` (centro) | 87 de 160 (centrado) |
| `ancho` | 21-22 px |
| `distancia_mm` | **436-457 mm** (426-457 en las 12 tablas) |
| `flags` | 0x00 (sin recortes ni oclusion) |

Es decir: **la camara ve el bloque, lo clasifica rojo y lo situa en el centro**. El color real del
bloque en la imagen es (136, 73, 66): rojo dominante, hue ~4-5 grados.

**Error de distancia: +9 % (436-457 mm para 406 mm reales).** Viene del modelo de ancho
(`distancia = focal x ancho_real / ancho_px`): con `focal_px = 192` y 21,5 px sale 446 mm. Para que
el bloque de 50 mm a 406 mm de 406 mm la focal tendria que ser **~175 px**, o el blob mide ~2 px
menos de lo que debiera por los bordes oscuros. Es un sesgo constante y se corrige con
`focal_px` (o midiendo otra vez con el objeto a una distancia conocida).

### Calibracion de `focal_px` (10-dic-2026, sesion de las 08:30)

Metodo: el bloque de 5 cm de ancho a **40,0 cm de la lente** medidos con cinta, se juntan todas
las tablas de la sesion y se toma la **mediana** del ancho del blob (la mediana aguanta el ruido de
bordes y de exposicion mejor que una sola foto):

| Dato | Valor |
|---|---|
| Tablas con el bloque detectado | 58 |
| Ancho mediano | **24 px** |
| Focal resultante | `focal = 400 x 50 / 24` = **192 px** |
| Anchura observada | 20-24 px (una vez 15 con la escena oscura) |

Con `focal_px = 192` y 24 px el modelo da **400 mm**, que es la distancia real. El ruido del ancho
(20-24 px) mueve la lectura entre **400 y 480 mm**, o sea **+-10 %**: es el limite del metodo de
ancho, no de la calibracion. Un valor anterior de 174 salio de una medida a "16 in" que daba 21,4
px; con el conjunto bueno a 40 cm no cuadraba, asi que se descarto.

**Conclusion:** `focal_px` queda en **192** (el valor de siempre, ahora comprobado a 40 cm). Para
mejorar el +-10 % habria que usar el modelo del suelo (altura de la lente y fila del horizonte
medidas) en vez del ancho, que es lo que hace `use_ground_distance = true`.

### Dos fallos que aparecieron por el camino (los dos del banco, ninguno del sensor)

1. **Tinte violeta** con `WRO_CAM_LINE_TOTAL=1500`: es el ya documentado en `CAMARA_POR_UART.md`
   seccion 8. Con `=0` (20 MHz) el color es correcto. Verificado con las dos capturas.
2. **`objetos=0` al principio: era mi firmware de diagnostico, no la camara.** Faltaba llamar a
   `vision_settings_init()`, asi que `vision_settings_current()` devolvia la configuracion **toda a
   cero** (ventanas de color desactivadas, `min_samples=0`): ninguna ventana coincidia y no se
   detectaba nada. Al llamarlo, el bloque aparece como rojo en todas las tablas. La sospecha
   anterior sobre la saturacion (el bloque tiene 44 % y la ventana pide 50 %) **era una pista
   falsa**: con los umbrales por defecto se detecta igual.

## Calibracion de `focal_px` (10-dic-2026) — SUPERADA, ver la seccion de las 08:30

> Esta seccion ponia 174 px a partir de una medida a "16 in"; la sesion buena a 40 cm la desmintio
> (mediana 24 px -> **192 px**). Vale la seccion "Calibracion de `focal_px` (10-dic-2026, sesion de
> las 08:30)". Se deja aqui solo como historial.

## WiFi propio con imagenes (pedido del 10-dic)

El firmware de `code/Cam Diag` levanta **su propia red** y sirve imagenes cuando se las piden, sin
depender del cerebro ni de ninguna red externa:

| Cosa | Valor |
|---|---|
| Red (SoftAP) | **AutoNex-Cam** |
| Clave | `autonexcam` (WPA2; en `cam_diag.c`, `AP_PASS`) |
| IP | **192.168.4.1** (canal 6, hasta 4 clientes) |
| `GET /` | pagina con el boton **"Mandame una imagen"** |
| `GET /camara.jpg` | una captura JPEG nueva |
| `GET /camara.bmp` | el cuadro sin comprimir (RGB565 -> BMP 24 bits), color exacto |
| `GET /estado` | JSON con la tabla de vision: `color`, `nombre`, `x`, `ancho`, `dist_mm`, `flags` |

Ejemplo desde la PC conectada a esa red:

```powershell
curl.exe -o foto.jpg http://192.168.4.1/camara.jpg
curl.exe http://192.168.4.1/estado
```

Al arrancar, por la consola USB imprime `wifi: red propia "AutoNex-Cam" ... IP 192.168.4.1` y
`web: listo en http://192.168.4.1/`. El servidor y el bucle de vision comparten el ultimo cuadro y
la ultima tabla con un mutex, asi que una peticion web nunca pisa una deteccion a medias.

## Enlace con el cerebro (agregado el 10-dic)

## Enlace con el cerebro por ESP-NOW (10-dic-2026)

La tabla de sensores va al ESP32 del cerebro **por ESP-NOW** (WiFi directo entre los dos, sin router
y sin cable). Es lo que reemplaza al enlace por UART0 que usaba `code/S3 Robot`:

| Cosa | Valor |
|---|---|
| Radio | ESP-NOW sobre el WiFi del SoftAP (la placa ya esta en modo AP) |
| Canal | **6** (el del AP: los dos tienen que estar en el mismo) |
| Destino | **broadcast** `FF:FF:FF:FF:FF:FF` (asi el cerebro solo tiene que escuchar, sin saber la MAC) |
| Payload | la misma tabla de `shared/sensor_table_protocol.h` (A5 5A ...), 20-88 bytes |
| Cadencia | una por cuadro, ~28 por segundo |
| Contador en consola | `espnow: enviados=N ok=N fallos=N` cada medio segundo |
| MAC del AP de la camara | se imprime al arrancar: `espnow: listo, MAC AP ..` (la de esta placa, `1C:29:04:31:14:25`) |

**Falta el lado del cerebro**: tiene que llamar a `esp_now_init()`, registrar la recepcion
(`esp_now_register_recv_cb`) y estar en el **canal 6**. Con eso, lo recibido se mete tal cual en el
decodificador de la tabla (`wro_sensor_table_decode`) y el `cam_ok`/`cam_bytes` de `$T` sale solo.
Hasta entonces la camara emite y el cerebro no escucha.

**Ojo con la pila de la tarea `main`:** con 3584 bytes (el valor por defecto de ESP-IDF) el arranque
del AP de WiFi desborda la pila y la placa entra en **bucle de reinicio** con
`A stack overflow in task main has been detected`. Hay que dejarla en **10240**
(`CONFIG_ESP_MAIN_TASK_STACK_SIZE`), como esta en `sdkconfig.defaults` y en el `sdkconfig.camdiag`
generado.



