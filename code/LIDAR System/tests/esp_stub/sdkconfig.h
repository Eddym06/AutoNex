/* Valores de menuconfig del P4 (Kconfig.projbuild, por defecto) para compilar el firmware en el PC. */
#ifndef SDKCONFIG_H
#define SDKCONFIG_H
#define CONFIG_WRO_MOTOR_IN1_GPIO 1
#define CONFIG_WRO_MOTOR_IN2_GPIO 36
#define CONFIG_WRO_MOTOR_IN3_GPIO 32
#define CONFIG_WRO_MOTOR_IN4_GPIO 33
#define CONFIG_WRO_MOTOR_VMAX_MV 12000
#define CONFIG_WRO_BATT_MV 16800
#define CONFIG_WRO_MOTOR_DROP_MV 2000
#define CONFIG_WRO_MOTOR_MAX_CM_S 40
#define CONFIG_WRO_TRACK_MM 115
#define CONFIG_WRO_MOTOR_INVERT_LEFT 0
#define CONFIG_WRO_MOTOR_INVERT_RIGHT 0
#define CONFIG_WRO_MOTORS_ENABLED 1
#define CONFIG_WRO_ACKERMANN_HW_CONFIGURED 1
/* Anadidos con el firmware actual (hw_motors.c los usa y sin ellos no compila el banco
 * nativo): son los valores por defecto de Kconfig.projbuild. */
#define CONFIG_WRO_MOTOR_EN_GPIO -1
#define CONFIG_WRO_MOTOR_BENCH_TEST 0
#define CONFIG_WRO_MOTOR_GEAR_TEETH 1
#define CONFIG_WRO_DIFF_GEAR_TEETH 1
#define CONFIG_WRO_WHEEL_RADIUS_MM 33
#define CONFIG_WRO_USE_MIC 0
#define CONFIG_WRO_MIC_ENC_PPR 11
#define CONFIG_WRO_MIC_GEAR_REDUCTION 10
#define CONFIG_WRO_MIC_MASS_G 1200
#define CONFIG_WRO_MIC_MOTOR_R_MOHM 2600
#define CONFIG_WRO_MIC_RPM_NOLOAD 800
#endif
