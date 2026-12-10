/* Calibracion del volante. Esta aqui y no en sdkconfig para que un cambio recompile
 * solo hw_steering.c y app_main.c. Incluir despues de los demas #include.
 * Estos valores mandan sobre sdkconfig; al cambiarlos, actualizar tambien sdkconfig.test y .local.
 *
 * Medido el 10-dic-2026 con code/Servo Bench y el coche en el piso (el varillaje es asimetrico:
 * el recorrido derecho es mucho mayor). El desfase son las unidades que el servo gira antes de
 * que la rueda empiece a moverse; se descuenta en scs_steering_position() y hw_steering_read(). */
#pragma once
#include "sdkconfig.h"
#undef CONFIG_WRO_SERVO_LEFT_POS
#undef CONFIG_WRO_SERVO_CENTER_POS
#undef CONFIG_WRO_SERVO_RIGHT_POS
#undef CONFIG_WRO_SERVO_LEFT_DEG
#undef CONFIG_WRO_SERVO_RIGHT_DEG
#undef CONFIG_WRO_SERVO_LEFT_DEADBAND
#undef CONFIG_WRO_SERVO_RIGHT_DEADBAND
#define CONFIG_WRO_SERVO_LEFT_POS 338
#define CONFIG_WRO_SERVO_CENTER_POS 387
#define CONFIG_WRO_SERVO_RIGHT_POS 466
#define CONFIG_WRO_SERVO_LEFT_DEG 30
#define CONFIG_WRO_SERVO_RIGHT_DEG 29
#define CONFIG_WRO_SERVO_LEFT_DEADBAND 3
#define CONFIG_WRO_SERVO_RIGHT_DEADBAND 2
