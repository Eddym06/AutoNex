# Panel AutoNex

Interfaz web local para ver los sensores, ajustar parametros, compilar y flashear, sin tocar la consola.

```powershell
cd code\Panel
.\iniciar.ps1          # o: python panel.py    -> http://127.0.0.1:8765
```

Escucha solo en 127.0.0.1 y rechaza peticiones con otro `Host`/`Origin`. Una sola conexion por placa:
el backend (Python, pyserial) es el dueno del puerto; el navegador habla con el por HTTP/WebSocket.
Elige **Demo (simulado)** en cualquier selector de puerto para probar la interfaz sin hardware.

| Pestana | Que hace |
|---|---|
| **Sensores** | Mapa del LiDAR (reset y alcance), IMU (reset), ToF (calibracion con distancia conocida), encoder (flechas + palanca de potencia) y direccion Ackermann (lado a lado en vaiven suave de ±24° / 8 s, centrar, **Calibracion** abre `banco_direccion.html`) y **boton START** (nivel en vivo, contador y modo prueba). |
| **Camara** | Red de la camara (lista las redes Wi-Fi del PC, conecta a **AutoNex-Cam** y vuelve a la red anterior) y boton **Solicitar imagen** (JPEG o BMP exacto, en vivo, con copia en `capturas/` y la tabla de vision). Ventanas HSV de los 5 colores, registros del sensor, reglas de paso, calibracion del montaje. Por la consola `set/save/dump/defaults` de la placa de camara (Cam Diag las entiende: cada `set` se aplica al instante y la siguiente foto ya lo lleva; hay que activar «Aplicar ajustes del sensor» para los registros del sensor). |
| **Mision** | Corrida (AUTONOMO / manuales), modulos, reglas, parqueo, deteccion del cajon, montaje del robot, ToF y odometria. Por los comandos `K`/`KS`/`KC`/`KG` del firmware. |
| **Simulacion** | El simulador de `code/simulator` (el que recibe las mejoras; el de `simulator/` en la raiz es el antiguo) dentro del panel. El backend lo ensambla con `build_simulator.py` en `.cache/` y lo reensambla solo si cambian sus fuentes; si el WASM no coincide con el C, muestra el motivo. |
| **Compilar y flashear** | `idf.py` por proyecto (ESP32-S3 principal, camara Cam Diag / S3 Robot, banco de vision, Servo Bench; el P4 ya no es parte del panel), variantes, opciones del `sdkconfig`, progreso y consola. Suelta el puerto para flashear y reconecta. |

Solo se exponen los parametros que de verdad se tocan entre rondas o al cambiar el montaje
(`params.py`); los ~150 pesos del planificador, del IT y de la linea de carrera estan optimizados con el
simulador y se dejan fuera a proposito. Los perfiles se guardan en `perfiles/*.json`.

## Interruptor del ToF

La tarjeta ToF (Sensores) tiene un interruptor **ON/OFF**, apagado por defecto. Se guarda en `ajustes.json` y el panel lo escribe en el
`sdkconfig` (`CONFIG_WRO_TOF_ENABLED`) **cada vez que compilas o flasheas** el S3. Apagado, el firmware ni inicializa el ToF ni deja que el
controlador use sus lecturas. Con el robot conectado tambien manda `K tof_enabled` en caliente, y la tarjeta avisa si el firmware conectado
no coincide con el interruptor (hay que flashear).

## Comandos nuevos del firmware de mision (USB)

Ademas de `M`, `S`, `A`, `P`, `O` que ya existian:

| Orden | Efecto |
|---|---|
| `I` | Reset del IMU: vuelve a medir el sesgo (hasta 8 s) y pone el rumbo a 0. Solo con el carro parado. |
| `B 1` / `B 0` | Prueba del botón START: con `B 1` las pulsaciones solo se cuentan (no arrancan ni detienen la corrida); se repite cada 2 s y a los 5 s sin él vuelve solo a lo normal. `$T` lleva `btn` (nivel), `btn_n` (pulsaciones) y `btn_test`. |
| `Z` | Reset del LiDAR: vacia el UART, resincroniza y pone a cero los contadores. |
| `F <mm>` | Correccion del ToF en mm; se guarda en NVS. El panel la calcula con una distancia conocida. |
| `K <clave> <valor>` | Ajuste del controlador (clave de `wro_controller.c`); se aplica al reiniciar la corrida. |
| `KS` / `KC` / `KD` / `KG` | Guardar los ajustes en NVS / borrarlos / listarlos / volcar la configuracion activa completa. |

`$T` lleva ahora `tof_off` (la correccion en vigor).

## Calibracion del volante

**Calibracion** (pestana Sensores) abre `banco_direccion.html` desde el panel y suelta el puerto del cerebro.
La pagina habla con el firmware **Servo Bench**, que reemplaza al de mision mientras mides. Al terminar,
*Exportar → Aplicar al codigo* escribe centro, topes, angulos y desfases en `steering_cal.h` y en
`s3_firmware/sdkconfig.defaults` (rechaza `-1`, rangos imposibles o topes que no rodean al centro). Despues
hay que recompilar y flashear la mision.
