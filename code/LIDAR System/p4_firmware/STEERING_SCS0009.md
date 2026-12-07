# Dirección SCS0009 por módulo TTL

El P4 controla el SCS0009 por UART mediante un módulo que convierta TX/RX separados al bus serial TTL del servo. El enlace de soporte de la ficha Wonrabai redirige al manual Waveshare Bus Servo Adapter (A). La implementación espera respuesta del servo a escrituras; verificar los niveles lógicos antes de cablear. No conectar una salida de 5 V al RX del P4 sin adaptación a 3,3 V.

- Las señales UART deben cruzarse eléctricamente: TX del P4 a la entrada del módulo y salida del módulo al RX del P4; GND común. **Las etiquetas dependen del módulo:** el manual enlazado por el vendedor indica RX-RX y TX-TX y jumper A para UART. Verificar que la placa física corresponda a ese manual antes de cablear. Comprobar niveles de ambas señales.
- El Waveshare Adapter (A) no regula el voltaje de alimentación del servo: entrega la tensión de entrada. Con el SCS0009 usar una fuente regulada compatible, por ejemplo 6 V; no conectar directamente la batería 3S de 11,1–12,6 V. Verificar que la placa física corresponda al manual del vendedor.
- En `sdkconfig.local` se asignaron `CONFIG_WRO_SERVO_TX_GPIO=21` y `CONFIG_WRO_SERVO_RX_GPIO=20`, con calibración medida `LEFT=349`, `CENTER=380`, `RIGHT=408`; el S3 necesita nuevos GPIO y queda deshabilitado hasta asignarlos; UART por defecto 3, ID 1 y 1000000 baudios, modificables con `WRO_SERVO_UART_NUM`, `WRO_SERVO_ID` y `WRO_SERVO_BAUD`. UART0 queda reservada, UART1 es LiDAR por defecto y UART2 es cámara si se usa UART.
- Medir con el mecanismo montado `WRO_SERVO_LEFT_POS`, `WRO_SERVO_CENTER_POS`, `WRO_SERVO_RIGHT_POS` (0–1023) y `WRO_SERVO_LEFT_DEG`, `WRO_SERVO_RIGHT_DEG` (ángulos efectivos de rueda). Las posiciones izquierda y derecha pueden estar invertidas, pero el centro debe quedar entre ambas. Los valores desconocidos por defecto bloquean la tracción.
- El planificador del P4 limita su giro simétrico al menor de los ángulos efectivos izquierdo y derecho, y el driver limita cada extremo por separado.
- El firmware hace PING antes de habilitar la dirección y exige respuesta válida sin errores para cada orden. Si falla una respuesta, deshabilita la tracción hasta reiniciar. Esto confirma comunicación, no que el servo haya alcanzado la posición ni detecta todos los fallos mecánicos. Si la respuesta a escrituras está desactivada en el servo o el módulo requiere un pin de dirección adicional, esta implementación no funcionará hasta adaptar el módulo o su configuración.
- La primera puesta en marcha requiere confirmar cableado, ID, tasa, sentido, centro y topes con tracción deshabilitada; después medir velocidad y fuerza con las ruedas apoyadas. `CONFIG_WRO_BENCH_WEB=y` mantiene activo el banco de motores, no el modo de conducción normal.

Protocolo SCSCL y orden de bytes: SDK oficial [SCSCL.cpp](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SCSCL.cpp) y [SCS.cpp](https://github.com/ftservo/FTServo_Arduino/blob/main/src/SCS.cpp).

Referencias: [cableado Waveshare](https://docs.waveshare.com/Bus_Servo_Adapter_A/Product-Wiring-Example) y [preguntas sobre alimentación](https://docs.waveshare.com/Bus_Servo_Adapter_A/FAQ).

Prueba de protocolo y mapeo en PC: `gcc -std=c11 -Wall -Wextra -Werror tests_scs_protocol.c main/scs_protocol.c -lm -o test_scs` y `./test_scs` desde esta carpeta.

Los GPIO37/38 tambien corresponden al UART de descarga y pueden estar conectados al conversor USB-UART integrado. Comprobar la placa exacta y evitar que el conversor y el modulo conduzcan la misma linea simultaneamente. La consola del proyecto usa USB-Serial-JTAG, no ese UART.
