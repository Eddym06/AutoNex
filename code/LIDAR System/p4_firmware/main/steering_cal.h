/* Calibracion del volante. Esta aqui y no en sdkconfig para que un cambio recompile
 * solo hw_steering.c y app_main.c. Incluir despues de los demas #include.
 * Estos valores mandan sobre sdkconfig; al cambiarlos, actualizar tambien sdkconfig.test y .local. */
#pragma once
#include "sdkconfig.h"
#undef CONFIG_WRO_SERVO_LEFT_POS
#undef CONFIG_WRO_SERVO_CENTER_POS
#undef CONFIG_WRO_SERVO_RIGHT_POS
#undef CONFIG_WRO_SERVO_LEFT_DEG
#undef CONFIG_WRO_SERVO_RIGHT_DEG
#define CONFIG_WRO_SERVO_LEFT_POS 330
#define CONFIG_WRO_SERVO_CENTER_POS 384
#define CONFIG_WRO_SERVO_RIGHT_POS 432
#define CONFIG_WRO_SERVO_LEFT_DEG 32
#define CONFIG_WRO_SERVO_RIGHT_DEG 34
