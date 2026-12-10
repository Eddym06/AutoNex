# Banco de dirección (servo SCS0009)

Firmware dedicado del **ESP32-S3** (el cerebro del coche) + página web para medir con el coche
**en el piso**:

- el **cero** (ruedas centradas físicamente),
- el **desfase** del mecanismo (lo que el servo se mueve antes de que la rueda empiece a girar),
- la **carrera** de la rueda hasta el tope,
- la simetría **derecha / izquierda**, y
- la **reproducción** del recorrido grabado, unidad a unidad, en bucle y con velocidad ajustable.

Este firmware **no arranca los motores ni la navegación**: el coche se queda quieto y solo se mueve
el servo. La posición que se mide es la que devuelve el propio servo (registro `PRESENT_POSITION`):
**1024 pasos por vuelta → 1 unidad = 0,3516°**. Ese es el límite de resolución del banco; la página
lo convierte a grados de rueda, radio de giro en mm y desfase en unidades y grados.

El banco del 9-dic dejó pendiente justo esto: *medir el giro real de las ruedas contra la posición
leída del servo* (`docs/BANCO_GENERAL_2026-12-09.md`).

## Archivos

| Archivo | Qué es |
|---|---|
| `main/servo_bench.c` | Firmware: servo + protocolo ASCII por USB |
| `main/Kconfig.projbuild` | Pines, baudios, ID y límites software |
| `sdkconfig.defaults` | Consola USB-Serial-JTAG, 16 MB, 240 MHz |
| `banco_direccion.html` | Interfaz web (Web Serial + visual Ackermann + tabla + play) |
| `build.ps1` | Compila con ESP-IDF 5.5 y **ccache** |

## Cableado (cerebro ESP32-S3-CAM)

| Señal | Pin | Nota |
|---|---|---|
| Servo TX / RX | **GPIO 4 / GPIO 5** (UART2) | 1 Mbaud, ID 1 (el SCS0009 de serie) |
| Alimentación del servo | 5 V de la batería | GND común con la placa |
| Datos y consola | USB nativo (USB-Serial-JTAG) | Es el mismo cable con el que se flashea |

En esta PC la placa aparece como **COM13** (`VID_303A:PID_1001`, serie `28:84:85:4B:55:84`).

## Compilar

```powershell
cd "code\Servo Bench"
.\build.ps1              # build (ccache 4.12.1 de %USERPROFILE%\esp\espressif\tools\ccache)
.\build.ps1 -p COM13 flash
```

El binario queda en `build/servo_bench.bin` (~214 KB; la partición de fábrica es 1 MB).

> **Ojo:** flashear este proyecto **reemplaza el firmware de misión** del cerebro. No lo hagas con
> el coche en movimiento. Para volver al robot:
> `cd "code\LIDAR System\s3_firmware"; .\build.ps1 -p COM13 flash`.

## Abrir la página

1. Abre `banco_direccion.html` en **Chrome o Edge** (Web Serial no existe en Firefox/Safari).
   Si el navegador se queja del contexto seguro, sírvela en local:
   ```powershell
   python -m http.server 8123 --directory "code\Servo Bench"
   ```
   y entra en <http://localhost:8123/banco_direccion.html>.
2. Pulsa **Conectar ESP32 S3**: sale la ventana de puertos del navegador; elige el COM de la placa
   (COM13). No hace falta elegir baudios: el USB-Serial-JTAG los ignora.
3. **Modo demo** simula la placa dentro del navegador (para probar la interfaz sin hardware).

La página guarda medidas y ajustes en el propio navegador (`localStorage`). **Exportar** (arriba, junto
a Conectar) abre un resumen con el cero, los desfases, las carreras, la tabla y un **bloque
`CONFIG_WRO_SERVO_*`** (centro, topes, ángulos y **desfase por lado**) listo para pegar en el
`Kconfig.projbuild` del firmware de misión; se puede copiar o descargar como `.txt`. En *Ajustes*
queda **Exportar tabla (CSV)** para hoja de cálculo. **Empezar de cero** borra el cero, los desfases,
las carreras y las tablas de los dos lados —pide un segundo clic de confirmación— y deja los ajustes
de geometría como estaban.

El firmware de misión ya descuenta ese desfase: `scs_steering_position()` (grados → posición) y
`hw_steering_read()` (posición → grados) usan la zona muerta de cada lado, así que la rueda empieza a
girar donde se midió y la lectura no se adelanta dentro de la zona muerta. Los valores del 10-dic
(centro 387, izq 338, der 466, 30°/29°, desfase 3/2 u) están en
`p4_firmware/main/steering_cal.h`, que es el que manda sobre el `sdkconfig`; el
`Kconfig.projbuild` y `s3_firmware/sdkconfig.defaults` llevan los mismos como defecto.

## Protocolo serie (por si se quiere hablar desde otro programa)

Una orden por línea, ASCII, terminada en `\n`:

| Orden | Efecto |
|---|---|
| `M <pos> [vel]` | Ir a la posición SCS 0…1023 (`vel` en u/s, 0 = máxima) |
| `D <delta> [vel]` | Sumar `delta` unidades al objetivo (lo usan las flechas) |
| `N` | Sincronizar el objetivo con la posición real, sin mover |
| `E <0\|1>` | Par del servo (torque). **Al arrancar queda apagado** para centrar a mano |
| `R <hz>` | Ritmo de las líneas de estado (0…100) |
| `V <vel>` | Velocidad de los próximos movimientos |
| `Q` | Información de la placa y los pines |
| `X` | Emergencia: apaga el par (el servo queda libre) |

Respuestas:

```
S <pos> <objetivo> <vel_real> <carga> <par> <errores>
# <texto>            (arranque, INFO, errores)
```

`pos = -1` significa que el servo no contestó a esa lectura; la página lo muestra como “sin servo”.

## Cómo se mide (el orden que pide la interfaz)

Con el coche en el piso y la batería puesta:

1. **Zero**: mueve las ruedas hasta que estén centradas y pulsa **Zero**. Eso fija el 0,000° en la
   posición real del servo.
2. **Desfase de salida**: pulsa **Desfase del Servo** (se pone azul y graba el punto A). Con las
   flechas ◀ ▶ mueve hasta que **veas** que la rueda empieza a girar y vuelve a pulsar **Desfase**
   (verde 1 s): guarda el punto B y el desfase A→B.
3. **Carrera de la rueda**: pulsa **Posición de Rueda** (azul), sigue con la flecha hasta el **tope**
   y vuelve a pulsar (verde). Guarda el inicio y el tope de la rueda.
4. **Desfase de regreso**: en el tope, pulsa **Desfase** (azul), vuelve hacia el centro hasta que la
   rueda pare y pulsa otra vez (verde). Mide el juego de la vuelta.
5. Cambia a la pestaña **Izquierda** y repite los pasos 2–4 hacia el otro lado (el paso 1, el cero,
   es el mismo para los dos lados).

El sistema **valida el lado por el cero**: una pareja de puntos solo se guarda si no se aleja más de
un **margen configurable** al otro lado del cero (12 unidades por defecto, *Ajustes → Margen del
centro*). Volver desde el tope derecho hacia el centro es una medida del lado derecho y se guarda
aunque el servo se pase un poco del cero, que es lo normal al calibrar; lo que no deja es mezclar una
medida claramente del otro lado (avisa y no guarda). Si en la vuelta usas **Posición de Rueda** en vez
de **Desfase**, se guarda como “Regreso de rueda” y no pisa la carrera ya medida.

La guía de la derecha de la pantalla marca el siguiente paso y lo deja en verde al completarlo.

## Qué sale en la tabla

| Columna | Cómo se calcula |
|---|---|
| **SCS** | Posición real del servo (0…1023) |
| **Δ u** | `pos - cero` |
| **Servo °** | `Δu × 360/1024` |
| **Rueda °** | 0° mientras la rueda no se mueve (desfase) y, desde el inicio medido hasta el tope, reparto lineal hasta el ángulo de tope configurado |
| **R mm** | Radio de giro en el eje trasero: `batalla / tan(rueda)` |

Y en el resumen, por lado: desfase de salida, carrera, desfase de regreso, **juego total**
(ida + vuelta), radio al tope y **cuántos mm de radio cambia 1 unidad**. Por defecto los topes de
rueda son **28,5° derecha / 29,5° izquierda** (lo medido en el banco del 9-dic) y la batalla
**163 mm**; todo se puede cambiar en *Ajustes de medida y geometría*.

La animación dibuja el coche en planta con **Ackermann**: la rueda interior gira más que la exterior
y las dos ruedas delanteras apuntan al mismo centro instantáneo (las líneas de puntos).

## Play / Stop

**Play** recorre los puntos grabados **unidad a unidad** (como clics suaves), se detiene una fracción
de segundo en cada punto y **repite en bucle**; el deslizador de velocidad va de **0,25× a 20×**
(por encima de 4× agrupa varias unidades por paso para poder llegar). **Stop** para y deja el servo
donde está. El botón **Centrar** vuelve al cero.

## Comprobado

- Compila limpio con **ESP-IDF 5.5.6** y **ccache** (`servo_bench.bin` = 0x344A0 bytes).
- La página se probó en Chrome con el **modo demo**: flujo completo de los dos lados, validación de
  dirección, tabla, resumen, reproducción en bucle y parada.
- El firmware no mueve motores: no hay código de motor en el proyecto.

## Pendiente de probar en la placa

- Que el SCS0009 acepte la lectura de 6 bytes (posición + velocidad + carga). Si no, el firmware
  cae solo a la lectura de 2 bytes (posición), que es la que ya usaba `hw_steering`.
- Que el servo de este coche esté efectivamente en GPIO4/5 y a 1 Mbaud/ID 1 (es lo medido en el
  cerebro; si no responde, `Q` y el registro lo dicen).
