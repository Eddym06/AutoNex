'use strict';
/* Textos de ayuda del panel (boton «?» de cada recuadro). Sin dependencias.
 * Cada entrada: t = titulo, q = que es / que hace, c = como se calibra o se usa,
 * p = [[parametro, explicacion], ...], n = nota o aviso.
 * Los datos medidos salen del firmware y de ESTADO/README del repo (dic-2026). */
const HELP = {
  /* ============================================================ SENSORES */
  lidar: {
    t: 'LiDAR',
    q: 'Sensor láser giratorio (D500/LD19, 230400 baud). Mide la distancia a las paredes y a los pilares en 360°. El robot lo usa para ver el carril, detectar las esquinas, esquivar letreros y localizarse en la pista. En el mapa el robot está en el centro con el morro hacia arriba: 0° es el frente y el ángulo crece hacia la derecha. El color del punto indica la distancia (verde cerca, azul lejos). El barrido anterior se ve tenue y el actual brillante. El cono amarillo es lo que ve el ToF.',
    c: 'El LiDAR no tiene calibración propia: se comprueba. Pon una pared plana a una distancia medida con regla y compara con «Más cercano». Lo único que se mide es dónde va montado: «LiDAR delante del eje trasero» en la pestaña Misión → Montaje del robot.',
    p: [
      ['Alcance', 'Solo cambia cuánto se dibuja (1, 2, 4 o 6 m). No afecta al robot.'],
      ['Reset', 'Descarta lo recibido a medias, vacía el UART y vuelve a sincronizar con el sensor; pone a cero los contadores (comando Z). Úsalo si el mapa se ve cortado o desfasado.'],
      ['Vueltas', 'Revoluciones completas del sensor (unas 10 por segundo). Si no sube, no llegan datos.'],
      ['Paquetes', 'Tramas de 47 bytes recibidas del sensor.'],
      ['Errores', 'Tramas con checksum (CRC) incorrecto. Debe quedarse en 0 o casi: si crece, revisa el cable, la alimentación y que el motor no meta ruido.'],
      ['Puntos / Visibles', 'Puntos recibidos en total y puntos del último barrido que caen dentro del alcance elegido.'],
      ['Más cercano', 'Distancia al punto más próximo del último barrido. Es la cifra para comprobar contra una regla.'],
    ],
  },
  imu: {
    t: 'IMU (giroscopio y acelerómetro)',
    q: 'Chip MPU-6050 que mide el giro (°/s) y la aceleración (g). Integrando el giro se obtiene el rumbo (yaw), que es lo que ata al robot a la pista: cuántos grados ha girado desde el arranque. En este montaje el chip va boca abajo y el firmware ya corrige el signo: giro a la derecha = positivo (horario).',
    c: 'Se autocalibra: con el robot QUIETO el firmware mide el sesgo del giroscopio (lo que marca cuando no gira) y lo resta. «Reset» repite esa medida (hasta 8 s) y pone el rumbo a 0. No muevas ni toques el robot mientras lo hace. Comprobación: gira el robot 90° a la derecha a mano y el rumbo debe marcar cerca de +90° (el 8-dic dio +95,6°). Deriva medida en reposo: unos 0,8°/min.',
    p: [
      ['Giro', 'Velocidad de giro instantánea en °/s. En reposo debe estar cerca de 0.'],
      ['Rumbo', 'Ángulo acumulado desde el último reset, en grados, horario positivo.'],
      ['Sesgo', 'Lo que el giroscopio marca en reposo (°/s) y el firmware resta. Si cambia mucho entre medidas, el robot se movía.'],
      ['Muestras / errores', 'Lecturas I²C recibidas (400 Hz) y fallos de bus. Si aparecen errores, mira el cableado SDA/SCL.'],
      ['AX, AY, AZ', 'Aceleración en g. En reposo AZ debe marcar alrededor de 1 g y AX/AY cerca de 0; si no, el chip está inclinado o mal leído.'],
    ],
    n: 'Haz el Reset siempre con el motor parado y el robot quieto, justo antes de la corrida.',
  },
  tof: {
    t: 'ToF (distancia frontal)',
    q: 'Sensor VL53L0X/L1X de tiempo de vuelo, mirando al frente, con su propio bus I²C (SDA 5, SCL 6, dirección 0x29). Ve objetos bajos que quedan por debajo del plano del LiDAR. El controlador solo da por bueno lo que el LiDAR no explica y que se acerca justo lo que avanza el robot (un objeto fijo); el suelo, el propio robot o una pared rozando el cono se descartan solos.',
    c: 'Interruptor ON/OFF (arriba a la derecha): es de compilación y viene APAGADO. Apagado, el firmware ni inicializa el sensor ni usa sus lecturas. El panel recuerda el valor y lo escribe en el sdkconfig cada vez que compilas o flasheas el S3, así que tras cambiarlo hay que compilar y flashear; la nota bajo la tarjeta avisa si el firmware conectado no coincide con el interruptor. Si el chip dice «desactivado en el firmware», el robot que tienes cargado se compiló con el ToF apagado.\n\nCalibración de un punto: pon un objeto PLANO delante, mide la distancia real con regla (desde la cara del sensor), escríbela en mm (20–1500) y pulsa «Calibrar». El panel promedia 2 s de lecturas (mínimo 8 válidas y estabilidad de ±8 mm), calcula corrección = corrección actual + real − medido (límite ±500 mm) y la envía al robot, que la guarda en su memoria (comando F). Referencia del 7-dic: objeto a 127 mm → el sensor marcó 125 y 128 mm; no hizo falta corregir.',
    p: [
      ['Corrección actual', 'Milímetros que se suman a cada lectura. 0 = sin corrección.'],
      ['con eco / sin eco', 'Si el sensor devuelve una medida válida. Sin eco: nada dentro del alcance o superficie que no refleja (negra, brillante, transparente).'],
      ['Barra', 'Solo visual: llena = lejos (hasta 1,2 m), vacía = pegado.'],
    ],
    n: 'Dónde va montado el sensor (delante del eje, lateral, cono) se pone en Misión → «ToF: montaje». En caliente, el módulo «ToF frontal» de Misión → Módulos lo enciende o apaga sin compilar, pero solo si el firmware se compiló con el ToF activado.',
  },
  enc: {
    t: 'Encoder y motor',
    q: 'Encoder de un solo canal en el eje trasero (pin 23; cuenta los dos flancos). Mide cuánto avanza el robot. Como solo tiene un canal, el sentido no sale del encoder: el firmware lo deduce de la orden al motor, por eso «ADELANTE/ATRÁS» es la orden y no una medida. Medido: 1964 cuentas por metro (rueda de 65 mm). Con ese dato el controlador hace la odometría (distancia recorrida) para parqueo, esquinas y línea de carrera.',
    c: 'Comprobar la distancia: pon el contador a «Cero», empuja o conduce el robot una distancia medida con cinta (por ejemplo 100 cm) y compara con «cm recorridos». Si no coincide, ajusta el «Diámetro de rueda» o las escalas en Misión → Odometría. Si el signo sale invertido, hay una opción «Invertir signo del encoder» en Compilar. «Cero» solo reinicia la cuenta que ves en el panel.',
    p: [
      ['Puntos', 'Cuentas acumuladas del encoder.'],
      ['cm/s', 'Velocidad del robot.'],
      ['Flechas ▲ ▼', 'Mantén pulsado (o las teclas ↑ ↓; Espacio para detener) para mover el motor. Al soltar, se detiene. Si el navegador pierde el foco, también se detiene.'],
      ['Palanca de potencia', 'Porcentaje de potencia del motor (20–100 %). Empieza bajo, con el robot levantado o en una zona libre.'],
    ],
    n: 'El motor solo gira si el firmware se compiló con «Motores habilitados» (pestaña Compilar y flashear).',
  },
  steer: {
    t: 'Dirección Ackermann',
    q: 'Servo SCS0009 (ID 1, 1 Mbaud) que mueve las ruedas delanteras. «Pedido» es el ángulo que se le ordena, «Real» el que informa el servo y «Posición SCS» su valor crudo. El ángulo positivo es hacia la derecha. El dibujo muestra las ruedas con geometría Ackermann (la interior gira más que la exterior) y el centro de giro. «Radio de giro» = distancia entre ejes (16,3 cm) / tan(ángulo). A 29° son unos 29 cm.',
    c: 'Pulsa «Calibración ▸»: abre el banco de dirección, que usa su propio firmware (Servo Bench) y suelta el puerto del cerebro. Allí se mide el centro (ruedas rectas), los topes izquierdo y derecho y el desfase (zona muerta del varillaje, que es distinta a cada lado). «Aplicar al código» escribe esos valores en steering_cal.h y en el sdkconfig, y rechaza valores imposibles. Después hay que volver a compilar y flashear la misión. Valores medidos el 10-dic: centro 387, topes 338 / 466, desfase 3 / 2.',
    p: [
      ['↔ Lado a lado', 'Mueve el volante en un vaivén suave (±24° en un ciclo de 8 s, unos 19°/s como máximo) sin llegar a los topes, para ver que no roza, no vibra ni se atasca. Vuelve a pulsarlo para parar.'],
      ['Centrar', 'Lleva el volante al centro calibrado. Con las ruedas rectas debe quedar a 0°.'],
      ['Deslizador', 'Pide un ángulo (−30 a +29°). Izquierda es negativo, derecha positivo.'],
      ['Chip «servo responde»', 'El servo contestó a la última consulta; si dice «sin respuesta», revisa cable, alimentación o el ID.'],
    ],
    n: 'Servo Bench reemplaza el firmware de misión mientras mides: al terminar flashea de nuevo «Cerebro ESP32-S3 (misión)».',
  },

  startBtn: {
    t: 'Botón START',
    q: 'Pulsador físico del robot (GPIO 48 a GND, con resistencia interna a positivo): suelto lee alto y pulsado lee bajo. En la corrida real, una pulsación arranca la misión (con 1 s de espera) y otra la detiene. Aquí se ve su estado en vivo y cuántas pulsaciones ha contado el robot. Parece una tontería probarlo, pero un cable flojo, un pulsador gastado o un pin mal soldado lo dejan sin responder justo en la competencia.',
    c: 'Pulsa «Probar el botón»: el robot entra en modo prueba y las pulsaciones solo se cuentan, no arrancan ni detienen la corrida (con los motores habilitados, una pulsación normal SÍ haría arrancar el robot). Pulsa el botón físico varias veces: el círculo se enciende y el contador sube; si el mensaje dice «El botón responde», está bien. «Terminar la prueba» lo devuelve a lo normal. Si cierras el panel o se pierde la conexión, el robot sale solo del modo prueba a los 5 s.',
    p: [
      ['SUELTO / PULSADO', 'Nivel del pin en este instante (se actualiza 10 veces por segundo; una pulsación muy corta puede no verse en el círculo pero sí en el contador).'],
      ['Pulsaciones', 'Pulsaciones válidas contadas por el robot desde que arrancó, ya sin rebotes (debe mantenerse cerrado unos 4 ms).'],
      ['atascado', 'Más de 4 s seguido pulsado: pulsador atascado o cable a GND.'],
      ['sin dato', 'El firmware cargado es anterior a esta función: compila y flashea el cerebro.'],
    ],
    n: 'Si al encender el robot el botón ya estaba cerrado, el firmware lo ignora hasta que lo sueltes y lo pulses de nuevo, para que no arranque solo.',
  },

  /* ============================================================ CAMARA */
  camWifi: {
    t: 'Red de la cámara (ESP32-S3 CAM)',
    q: 'La placa de cámara (firmware Cam Diag) levanta su propia red WiFi, AutoNex-Cam (IP 192.168.4.1), sin router. Desde aquí tu PC se conecta a ella para pedirle imágenes. Mientras estés conectado a la cámara, el PC no tiene internet.',
    c: 'Enciende la placa de cámara, pulsa ⟳ para buscar redes, elige «★ AutoNex-Cam», escribe la clave solo si la red es nueva y pulsa «Conectar» (el panel pide confirmación porque tu PC sale de su red actual). Al terminar, «Volver a la red anterior» te devuelve a tu WiFi. Si no aparece la red, la placa no está encendida o no lleva el firmware Cam Diag. Solo se aceptan direcciones locales.',
    p: [
      ['Chip', '«en la red de la cámara», «otra red» o «desconectado», según el WiFi actual del PC.'],
      ['Clave', 'Solo hace falta si la red es nueva para el PC; después Windows la recuerda.'],
    ],
  },
  camShot: {
    t: 'Lo que ve la cámara',
    q: 'Pide una imagen a la cámara y muestra la tabla de objetos que detecta. Sirve para comprobar el encuadre, el horizonte y que los colores se ven bien con la luz de la sala antes de tocar umbrales. No cambia nada del robot.',
    c: 'Con el PC en la red AutoNex-Cam, pulsa «Solicitar imagen» (JPEG, comprimida) o «Color exacto (BMP)», sin compresión, que es la que debes usar para juzgar los colores. «En vivo» repite la petición cada 1,2 s. «Guardar copia» deja la foto en code/Panel/capturas/ (en vivo no guarda). Los ajustes de la pestaña se aplican al instante en la cámara (no hace falta esperar a pedir la foto): los del sensor (exposición, ganancia, blancos…) cambian la imagen; los umbrales de color solo cambian la tabla de objetos, no los píxeles. La tabla muestra, por objeto, color, posición en x, ancho y distancia en mm: compárala con una regla para validar la calibración del montaje.',
    p: [
      ['Dirección (arriba a la derecha)', 'Dirección de la cámara; por defecto http://192.168.4.1. Se recuerda entre sesiones.'],
      ['Cuadros / objetos', 'Cuadros procesados por la cámara y objetos detectados en el último.'],
      ['Chip', 'Formato, tamaño y hora de la última imagen, o «sin respuesta» si la cámara no contesta.'],
    ],
  },
  camTips: {
    t: 'Qué cambiar y cuándo',
    q: 'Guía rápida de qué ajustar según lo que ocurra. Todo lo que cambias se prueba al instante en la cámara, pero se pierde al apagar salvo que pulses «Guardar en la cámara».',
    p: [
      ['Luz distinta', 'Ajusta exposición, ganancia y balance de blancos del grupo «Sensor de imagen», y «Congelar tras N cuadros» para fijarlos.'],
      ['Un color no se detecta o se confunde', 'Ajusta su ventana de tono y los mínimos de saturación y brillo en su recuadro de color.'],
      ['Regla sorpresa', 'Cambia el lado de paso por color en «Reglas del reto».'],
      ['Montaje nuevo', 'Repite la calibración (focal, altura, horizonte) en «Calibración del montaje».'],
    ],
    n: 'Barra superior: «Leer de la cámara» trae los valores actuales; «Guardar» los deja en su memoria; «Valores de fábrica» los borra; los perfiles guardan y cargan un conjunto completo con nombre.',
  },
  hsv: {
    t: 'Detección de color (ventana HSV)',
    q: 'La cámara decide que un píxel «es rojo» (o verde, etc.) si su Tono (H, 0–359° en el círculo de color), su Saturación (S, qué tan vivo es el color) y su Brillo (V) cumplen la ventana. La barra de colores muestra el rango de tono elegido. Rojo y verde son los pilares; magenta marca los topes del cajón de parqueo; naranja y azul son las líneas del piso en las esquinas.',
    c: 'Mira un pilar en la vista previa con la luz de la competencia. Si no se detecta, baja la saturación o el brillo mínimos o ensancha el tono. Si se confunde con otra cosa (madera, sombra, otro color), súbelos o estrecha la ventana. Prueba con el pilar cerca y lejos. Si ya tienes la exposición buena, cambia la ventana lo mínimo. «Detectar este color» apaga el color por completo.',
    p: [
      ['Tono desde / hasta', 'Extremos de la ventana en grados. Si «desde» es mayor que «hasta», la ventana pasa por 0°: el rojo es 335° → 14°.'],
      ['Saturación mín.', 'Por debajo de este porcentaje el píxel se considera gris/blanco y no cuenta. Súbela si detecta paredes o suelo.'],
      ['Brillo mín.', 'Por debajo de este porcentaje el píxel es demasiado oscuro (sombra) y no cuenta.'],
      ['Detectar este color', 'Apagado: el robot no ve ese color.'],
    ],
    n: 'Valores por defecto calibrados para los colores oficiales: rojo 335–14 (S50 V40), verde 80–160 (S40 V35), magenta 280–330 (S40 V35), naranja 16–45 (S60 V50), azul 200–260 (S50 V30).',
  },
  'cam.sensor': {
    t: 'Sensor de imagen',
    q: 'Registros del sensor OV3660: exposición, ganancia, balance de blancos, brillo, contraste y orientación. Determinan cómo llega la imagen antes de buscar colores. Con «Aplicar ajustes del sensor» apagado la cámara no toca nada y usa los valores del driver.',
    c: 'Cada cambio viaja a la cámara al instante (por el USB de la placa, con la cámara conectada arriba) y se escribe en el sensor en ese momento: la siguiente foto que pidas ya lo lleva. Enciende «Aplicar ajustes del sensor». Lo habitual es dejar los controles automáticos, esperar a que converjan y fijarlos con «Congelar tras N cuadros»: así una pared brillante o el parpadeo de una lámpara no mueve los umbrales de color en mitad de la ronda. Si la imagen está muy oscura o quemada, apaga el automático y ajusta el valor manual mirando la vista previa. Guarda cuando quede bien.',
    p: [
      ['Aplicar ajustes del sensor', 'Interruptor general de este grupo.'],
      ['Exposición automática / manual', 'Tiempo que el sensor recoge luz. Manual (0–1200) solo vale con la automática apagada. Nivel de exposición auto (−2…2) la hace más clara u oscura.'],
      ['Ganancia automática / manual', 'Amplificación de la señal (0–30). Más ganancia aclara pero añade ruido.'],
      ['Balance de blancos', 'Auto o fijo (soleado, nublado, oficina, casa) según la luz. Fijarlo evita que los colores se desplacen.'],
      ['Congelar tras N cuadros', 'Deja converger exposición, ganancia y blancos y luego los fija. 0 = nunca. A unos 71 cuadros/s, 90 son ≈ 1,3 s.'],
      ['Brillo, contraste, saturación', 'Retoques de −2 a +2. Cambian lo que ven los umbrales de color.'],
      ['Espejo horizontal / Volteo vertical', 'Corrige la imagen si la cámara va montada al revés. Cuidado: invierte izquierda y derecha en la detección.'],
    ],
  },
  'cam.rules': {
    t: 'Reglas del reto (cámara)',
    q: 'Por qué lado debe pasar el robot cada pilar según su color. Reglamento: rojo → pasa por la derecha del pilar, verde → por la izquierda. Una regla sorpresa o del lugar puede invertirlo.',
    c: 'No se calibra: se configura según el reglamento del día. Cambia el lado de cada color o «sin regla». Con «Exigir el lado por color» apagado, la cámara ignora el color y propone el lado más libre. Estos valores deben coincidir con los de Misión → Reglas del reto.',
    p: [
      ['Lado de paso del rojo / verde', 'Derecha del pilar, izquierda del pilar o sin regla.'],
      ['Exigir el lado por color', 'Encendido: el color manda. Apagado: solo cuenta el espacio libre.'],
    ],
  },
  'cam.calib': {
    t: 'Calibración del montaje (cámara)',
    q: 'Datos geométricos para convertir lo que ve la imagen (160 × 120 píxeles) en distancia en cm. Se miden una vez por montaje: si mueves o inclinas la cámara hay que repetirlos.',
    c: 'Focal: coloca un pilar (o bloque) de ancho conocido a una distancia medida y mide su ancho en píxeles en la imagen. focal = ancho en píxeles × distancia / ancho real. Ejemplo medido: bloque de 5 cm a 30 cm = 32 px → 192. Altura: mide con regla del suelo al eje óptico de la lente. Horizonte: con el pilar a distancia conocida d, la fila de su base está por debajo del horizonte f·h/d filas, así que horizonte ≈ fila de la base − focal × altura / d (solo es necesario con la distancia por la base).',
    p: [
      ['Distancia focal', 'Controla la escala. Si el robot cree que el pilar está más lejos de lo real, la focal es demasiado pequeña.'],
      ['Altura de la cámara', 'Del suelo al centro de la lente, en cm.'],
      ['Fila del horizonte', 'Fila de la imagen donde se ve el horizonte; puede ser negativa si la cámara mira hacia abajo.'],
      ['Ancho / Alto del pilar', 'Medidas reales del pilar (reglamento: unos 5 × 10 cm).'],
      ['Distancia por la base del pilar', 'Calcula la distancia con la fila donde toca el suelo, en lugar de con el ancho. Requiere altura y horizonte bien medidos.'],
    ],
  },
  'cam.det': {
    t: 'Detección (avanzado)',
    q: 'Cómo se buscan los objetos en la imagen: filas que se miran, tamaño mínimo y distancias de reacción. Vienen ajustados; solo tócalos si ves falsos positivos o pilares sin detectar, o si cambia mucho el montaje.',
    c: 'Cambia de uno en uno y comprueba en la vista previa y en los mensajes del robot. Anota el valor original: el botón ↺ de cada fila lo recupera.',
    p: [
      ['Fila inicial / final del pilar', 'Franja vertical de la imagen donde se buscan pilares (descarta techo y suelo cercano).'],
      ['Muestras mínimas / Ancho mínimo', 'Tamaño mínimo de una mancha de color para contarla como objeto. Súbelos si aparecen manchas falsas.'],
      ['Filas y muestras de línea', 'Franja y mínimo con que se detectan las líneas naranja y azul del piso.'],
      ['Objetos máximos', 'Cuántos objetos informa a la vez (hasta 12).'],
      ['Relación de pilares juntos', 'Umbral para decidir que dos pilares pegados son uno solo ensanchado.'],
      ['Distancia de actuación', 'Obstáculos más lejos de esta distancia se ignoran en la propuesta de la cámara.'],
      ['Distancia de giro duro', 'Más cerca que esto, la propuesta es un giro fuerte.'],
    ],
  },

  /* ============================================================ MISION */
  modes: {
    t: 'Corrida',
    q: 'Qué tipo de recorrido hace el robot al pulsar START. AUTÓNOMO decide solo: al arrancar mira si está dentro de un cajón (tope delante, tope detrás y pared exterior a un lado) y durante las vueltas observa si hay letreros y cajón; al terminar aparca si lo vio. Los modos 1 a 4 fijan la corrida a mano.',
    c: 'No se calibra. En competencia lo normal es AUTÓNOMO. Usa un modo manual para probar una parte (por ejemplo «Del cajón al cajón») o si el modo automático se equivoca. El modo se envía al robot y queda guardado.',
    p: [
      ['AUTÓNOMO', 'Decide la corrida y si aparca.'],
      ['Vuelta libre', 'Tres vueltas sin obstáculos.'],
      ['Obstáculos sin parqueo', 'Esquiva letreros y termina en la sección de salida.'],
      ['Obstáculos y aparcar', 'Esquiva letreros y al final busca el cajón y aparca en paralelo.'],
      ['Del cajón al cajón', 'Arranca dentro del cajón, sale, da las vueltas y vuelve a aparcar.'],
    ],
    n: 'Los ajustes de la barra superior se aplican al reiniciar la corrida (al instante si el robot está parado) y se pierden al apagar salvo «Guardar en el robot».',
  },
  'brain.run': {
    t: 'Parámetros de la corrida',
    q: 'Lo básico de la ronda: cuántas vueltas, a qué velocidad y cuánto tiempo como máximo.',
    c: 'Sube la velocidad poco a poco mientras el robot siga esquivando bien; si empieza a rozar pilares o paredes, bájala. La velocidad de crucero es la del planificador reactivo; después de la primera vuelta el optimizador de trayectoria puede ir más rápido en rectas libres. El tiempo límite detiene la corrida si algo se atasca.',
    p: [
      ['Vueltas', 'Vueltas oficiales (1–5). El reglamento pide tres.'],
      ['Velocidad de crucero', 'Velocidad en cm/s del planificador reactivo.'],
      ['Velocidad de maniobra', 'Velocidad al esquivar o maniobrar cerca de obstáculos.'],
      ['Tiempo límite', 'Segundos máximos de corrida; al llegar se detiene.'],
      ['Velocidad máxima del IT', 'Tope de velocidad (cm/s) de la trayectoria óptima. Solo rige tras la primera vuelta y con el módulo IT encendido; en rectas libres el IT llega a ella y en curvas la baja según el agarre.'],
      ['Aceleración del IT', 'Cuánto puede subir la velocidad ordenada por segundo (cm/s²). Más alta = arranca y sale de las curvas más rápido, pero patina más.'],
      ['Rampa de aceleración (%)', 'La misma aceleración expresada como porcentaje de lo que da el motor (350 cm/s² por defecto; 250 → 71 %). Moverla cambia la aceleración y viceversa. Por encima de 100 % el motor no lo cumple.'],
      ['Rampa de frenado del IT', 'Cuánto puede bajar la velocidad por segundo. 0 = sin rampa (frena libre). No limita la frenada de emergencia.'],
      ['Gráfica', 'Velocidad frente al tiempo con los valores actuales: sube con la pendiente de la aceleración hasta la máxima, se mantiene y frena. La línea amarilla es la velocidad de crucero del reactivo para comparar.'],
    ],
  },
  'brain.modules': {
    t: 'Módulos (interruptores de diagnóstico)',
    q: 'Interruptores para encender o apagar partes del cerebro. Sirven para comparar con y sin un módulo y encontrar cuál causa un problema; no es para tocarlos en competencia.',
    c: 'Cambia uno, reinicia la corrida y compara. Si todo anda mejor sin un módulo, dile al equipo antes de dejarlo apagado de forma definitiva.',
    p: [
      ['ToF frontal', 'Usa el sensor ToF para ver obstáculos bajos que el LiDAR no ve.'],
      ['IT (trayectoria óptima)', 'Tras la primera vuelta calcula la trayectoria y velocidad más rápidas con los letreros conocidos.'],
      ['Línea de carrera', 'Referencia lateral y de velocidad para las vueltas 2 y 3, calculada tras la primera.'],
      ['Planificador de trayectoria', 'El que escoge el camino entre los obstáculos con el mapa local del LiDAR y la cámara.'],
      ['Memoria de letreros por vuelta', 'Recuerda cada letrero por sección para las vueltas siguientes.'],
      ['Paso lateral si se atasca', 'Maniobra para salir si el robot no avanza.'],
      ['Odometría', 'Usa el encoder y el giroscopio para saber cuánto avanzó. Apagado: velocidad ordenada × tiempo.'],
      ['Localización en la arena', 'Corrige la posición comparando el LiDAR con las paredes conocidas del campo.'],
    ],
  },
  'brain.rules': {
    t: 'Reglas del reto (misión)',
    q: 'Lado de paso por color y qué hacer en la última vuelta. El último letrero de la segunda vuelta decide: rojo → media vuelta, verde → seguir. Los colores son dato porque una regla sorpresa puede cambiarlos.',
    c: 'No se calibra: se ajusta según el reglamento del evento. Mantén iguales los lados de la pestaña Cámara. «Ninguno» desactiva la media vuelta o la continuación.',
    p: [
      ['Lado de paso del rojo / verde', 'Por qué lado del pilar pasa el planificador. Rojo derecha, verde izquierda por reglamento.'],
      ['Exigir el lado por color', 'Apagado: pasa por el lado con más espacio.'],
      ['Media vuelta tras la 2.ª vuelta', 'Permite la media vuelta antes de la tercera vuelta.'],
      ['Media vuelta si el último letrero es', 'Color que provoca la media vuelta (rojo).'],
      ['Seguir si el último letrero es', 'Color que mantiene el sentido (verde).'],
    ],
  },
  'brain.park': {
    t: 'Parqueo',
    q: 'Maniobra de aparcar en paralelo en el cajón (junto a la pared exterior, entre dos topes magenta). El robot busca el cajón, planifica una ruta con avance y reversa (A*) y entra con holgura. En AUTÓNOMO decide solo si aparca y desde dónde, por eso los tres primeros interruptores quedan bloqueados.',
    c: 'Se afina en el simulador y se comprueba en pista: mide el cajón real y ajusta la holgura. Si toca los topes, sube la holgura; si no cabe, bájala (1,5 cm está validado en simulación; 1,0 toca y 2,0 no cabe). Reduce la velocidad de aproximación si la entrada depende mucho de la pose con que llega.',
    p: [
      ['Buscar el cajón y aparcar', 'Al terminar las vueltas busca los topes y aparca.'],
      ['Arranca dentro del cajón', 'Primero sale a la pista antes de dar las vueltas.'],
      ['Maniobras con reversa', 'Aparca con avance y reversa sin girar en el sitio (necesario en un robot Ackermann).'],
      ['Velocidades', 'Maniobra: al aparcar; búsqueda: mientras recorre buscando el cajón; aproximación: tope en el último tramo.'],
      ['Holgura con topes y pared', 'Margen de seguridad al planificar.'],
      ['Distancia a la pared al buscar', 'A qué distancia de la pared exterior circula mientras busca.'],
      ['Recorrido máximo de búsqueda', 'Si no encuentra el cajón en esta distancia, se detiene como si no hubiera.'],
    ],
  },
  'brain.auto': {
    t: 'Detección del cajón (AUTÓNOMO)',
    q: 'Umbrales con los que el modo AUTÓNOMO decide, al pulsar START, que el robot está dentro del cajón: pared exterior a un lado, tope delante y tope detrás, vistos con el LiDAR en reposo. Solo se usan en modo AUTÓNOMO.',
    c: 'Pon el robot dentro del cajón real, pulsa START y mira los mensajes del robot (se informa el último barrido en reposo: lado, delante, detrás, voto). Ajusta los umbrales para que el robot dentro del cajón lo reconozca y en el carril no. Si da falsos positivos, baja los umbrales; si no lo reconoce, súbelos.',
    p: [
      ['Pared exterior a menos de', 'Distancia máxima lateral a la pared exterior.'],
      ['Tope delantero / trasero a menos de', 'Distancia máxima a cada tope del cajón, medida desde el LiDAR.'],
      ['Refrescos para dar la plaza por vista', 'Cuántas actualizaciones del mapa con la plaza confirmada hacen falta para darla por vista; más = más seguro, menos reacción.'],
    ],
  },
  'brain.body': {
    t: 'Montaje del robot',
    q: 'Medidas físicas del robot. El planificador las usa para saber si cabe por un hueco, cómo gira (Ackermann) y dónde están los sensores respecto al eje trasero, que es la referencia de la posición.',
    c: 'Se miden una sola vez con regla o calibrador, siempre respecto al eje trasero (el motriz). Si cambias la batería, un sensor o el chasis, vuelve a medirlo. Distancia entre ejes: del centro de la rueda trasera al centro de la delantera (16,3 cm medida). Giro máximo: el ángulo que de verdad alcanza el volante (≈ 29°); no pongas más de lo que alcanza el servo.',
    p: [
      ['Ancho / Largo del chasis', 'Contorno que se usa para comprobar choques.'],
      ['Distancia entre ejes', 'Entre ejes; define el radio de giro mínimo.'],
      ['Voladizo trasero', 'Lo que sobresale el chasis por detrás del eje trasero.'],
      ['LiDAR / cámara delante del eje trasero', 'Distancia de cada sensor al eje trasero hacia delante (puede ser negativa).'],
      ['Giro suave / máximo', 'Ángulos de volante que el planificador usa en curvas suaves y en las esquinas.'],
    ],
  },
  'brain.tof': {
    t: 'ToF: montaje',
    q: 'Dónde va el sensor ToF en el robot y qué parte del campo cubre. Solo importa si el módulo «ToF frontal» está encendido.',
    c: 'Mide con regla: cuánto está delante del eje motriz y cuánto a la derecha del centro (negativo = izquierda). El cono completo del VL53L0X es de unos 25°. «Alcance útil» descarta lecturas más lejanas, que no sirven para esquivar. La corrección de distancia no va aquí: se calibra en la tarjeta ToF de Sensores.',
    p: [
      ['Delante del eje motriz', 'Posición adelante del sensor respecto al eje trasero.'],
      ['A la derecha del centro', 'Desplazamiento lateral del sensor (0 = centrado).'],
      ['Cono del sensor', 'Apertura total del haz, en grados.'],
      ['Alcance útil', 'Distancia máxima que se acepta.'],
    ],
  },
  'brain.odom': {
    t: 'Odometría',
    q: 'Convierte las cuentas del encoder en distancia y, junto al giroscopio, en la posición del robot. Con un solo encoder en el eje, lo que de verdad importa es la distancia por cuenta; el giro lo da el IMU.',
    c: 'Calibración de la distancia: avanza una distancia conocida (por ejemplo 100 cm con cinta), compara con lo que mide el encoder y corrige el diámetro de rueda en esa proporción (diámetro nuevo = diámetro × real / medido). Medido: 1964 cuentas por metro con rueda de 65 mm. Las escalas izquierda/derecha y la separación de ruedas solo tienen sentido con dos encoders; con uno, déjalas como están.',
    p: [
      ['Diámetro de rueda', 'Rueda motriz en cm. Define cuántos cm avanza por vuelta.'],
      ['Separación de ruedas', 'Distancia entre ruedas, para el giro calculado con dos encoders.'],
      ['Escala rueda izquierda / derecha', 'Factor 1,000 = exacto. Corrige que una rueda recorra más que la otra.'],
    ],
  },

  /* ============================================================ COMPILAR */
  buildProject: {
    t: 'Proyecto (compilar y flashear)',
    q: 'Elige qué firmware se compila con idf.py (ESP-IDF) y a qué placa se carga: el cerebro ESP32-S3 (misión), la placa de cámara con WiFi propio (Cam Diag), la cámara delantera, el banco de visión o el banco de dirección (Servo Bench). El panel suelta el puerto, flashea y reconecta al terminar.',
    c: 'Elige el proyecto y el puerto de la placa. Para un cambio normal usa «Compilar y flashear». Tras cambiar solo código, «Solo aplicación» es más rápido porque reescribe únicamente la aplicación. Si cambias el sdkconfig o algo raro falla, «Reconfigurar»; «Limpiar» borra todo lo compilado (la siguiente vez tarda mucho más).',
    p: [
      ['Variante', 'Conjunto de opciones de compilación del proyecto (por ejemplo «Competición (UART, color estándar)» en la cámara).'],
      ['Puerto para flashear', 'Puerto USB de la placa destino. Una sola conexión por placa: el panel la cierra para flashear.'],
      ['Reconectar al terminar', 'Vuelve a abrir el puerto cuando acaba.'],
      ['Compilar', 'Solo compila, no escribe en la placa.'],
      ['Compilar y flashear', 'Compila y carga todo.'],
      ['Flashear sin compilar', 'Carga lo último compilado.'],
      ['Detener', 'Aborta la tarea en curso.'],
    ],
    n: 'Servo Bench reemplaza el firmware de misión: el robot solo mueve el servo. Después vuelve a flashear la misión.',
  },
  buildOpts: {
    t: 'Opciones de compilación',
    q: 'Ajustes que se escriben directamente en el sdkconfig del proyecto (el cerebro). Son decisiones de hardware que el firmware toma al compilar, por eso hay que recompilar y flashear para que apliquen. Aparecen cuando existe el sdkconfig (compila una vez).',
    c: 'Cambia lo que necesites, pulsa «Aplicar opciones» y luego compila y flashea. Para comprobar el sentido de las ruedas o del encoder, haz una prueba corta con el robot levantado.',
    p: [
      ['Motores habilitados', 'Apagado: el robot calcula pero no mueve las ruedas (útil para probar sobre la mesa).'],
      ['Corrida por defecto', 'Modo con que arranca; se puede cambiar luego sin compilar en la pestaña Misión.'],
      ['Permitir INICIAR desde la web', 'Deja arrancar la corrida desde la página. En competencia suele ir apagado por reglamento.'],
      ['Invertir rueda izquierda / derecha', 'Si una rueda gira al revés de lo esperado.'],
      ['Invertir signo del encoder', 'Si el contador resta al ir hacia delante.'],
      ['ToF: corrección de fábrica', 'Milímetros que se suman a la lectura del ToF por defecto; la fina se calibra en caliente en Sensores.'],
      ['GPIO del botón START', 'Pin del botón físico (48). −1 = sin botón.'],
    ],
  },
  buildConsole: {
    t: 'Consola',
    q: 'Salida de idf.py en directo: compilación, tamaños y escritura en la placa. Las líneas con error salen en rojo y las advertencias en amarillo. La barra muestra el avance de la compilación.',
    c: 'Si falla, lee las primeras líneas rojas: normalmente la causa está ahí y el resto es consecuencia. Errores típicos: puerto ocupado (otra app lo tiene abierto), placa que no entra en modo descarga (mantén BOOT al conectar) o falta del sdkconfig.',
  },
};
