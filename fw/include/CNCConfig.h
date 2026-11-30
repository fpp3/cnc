#ifndef CNC_CONFIG_H
#define CNC_CONFIG_H

#include "stm32f1xx.h"

/*============================================================================
 * ASIGNACIÓN DE PINES
 *===========================================================================*/

/* LED de Estado */
#ifndef INTERNAL_LED_PORT
#define INTERNAL_LED_PORT           GPIOC
#endif
#ifndef INTERNAL_LED_N
#define INTERNAL_LED_N              13
#endif

/* USART1 */
#ifndef CNC_UART
#define CNC_UART                    USART1
#define CNC_UART_BAUDRATE           115200
#define CNC_UART_GPIO_PORT          GPIOA
#define CNC_UART_TX_PIN             9
#define CNC_UART_RX_PIN             10
#endif

/* Eje X (Motor Paso a Paso) */
#ifndef X_STEP_PORT
#define X_STEP_PORT                 GPIOB
#define X_STEP_PIN                  11
#define X_DIR_PORT                  GPIOB
#define X_DIR_PIN                   10
#define X_EN_PORT                   GPIOB
#define X_EN_PIN                    5
#endif

/* Eje Y (Motor Paso a Paso) */
#ifndef Y_STEP_PORT
#define Y_STEP_PORT                 GPIOB
#define Y_STEP_PIN                  8
#define Y_DIR_PORT                  GPIOB
#define Y_DIR_PIN                   9
#define Y_EN_PORT                   GPIOB
#define Y_EN_PIN                    4
#endif

/* Eje Z (Motor Paso a Paso) */
#ifndef Z_STEP_PORT
#define Z_STEP_PORT                 GPIOB
#define Z_STEP_PIN                  6
#define Z_DIR_PORT                  GPIOB
#define Z_DIR_PIN                   7
#define Z_EN_PORT                   GPIOB
#define Z_EN_PIN                    3
#endif

/* Spindle */
#ifndef SPINDLE_PORT
#define SPINDLE_PORT                GPIOB
#define SPINDLE_PIN                 12
#endif

/* Lógica de Control del Spindle */
#ifndef SPINDLE_ACTIVE_LEVEL
#define SPINDLE_ACTIVE_LEVEL        0
#endif

#ifndef SPINDLE_PWM_MAX_S
#define SPINDLE_PWM_MAX_S           1000
#endif

#ifndef SPINDLE_PWM_MIN_S
#define SPINDLE_PWM_MIN_S           0
#endif

/* Finales de Carrera (pull-up) */
#ifndef X_LIMIT_PORT
#define X_LIMIT_PORT                GPIOA
#define X_LIMIT_PIN                 0
#define Y_LIMIT_PORT                GPIOA
#define Y_LIMIT_PIN                 1
#define Z_LIMIT_PORT                GPIOA
#define Z_LIMIT_PIN                 2
#endif

/* Lógica de Habilitación de Motores */
#ifndef STEPPER_ENABLE_ACTIVE_LEVEL
#define STEPPER_ENABLE_ACTIVE_LEVEL 0
#endif

/*============================================================================
 * PARÁMETROS CINEMÁTICOS
 *===========================================================================*/

#ifndef STEPS_PER_MM_X
#define STEPS_PER_MM_X              200.0f
#endif

#ifndef STEPS_PER_MM_Y
#define STEPS_PER_MM_Y              200.0f
#endif

#ifndef STEPS_PER_MM_Z
#define STEPS_PER_MM_Z              200.0f
#endif

#ifndef DEFAULT_FEEDRATE_MM_MIN
#define DEFAULT_FEEDRATE_MM_MIN     200.0f
#endif

#ifndef MAX_FEEDRATE_MM_MIN
#define MAX_FEEDRATE_MM_MIN         300.0f
#endif

#ifndef MIN_FEEDRATE_MM_MIN
#define MIN_FEEDRATE_MM_MIN         30.0f
#endif

/* Frecuencia base del Timer de Steppers en Hz */
#ifndef STEPPER_TIMER_BASE_FREQ
#define STEPPER_TIMER_BASE_FREQ     20000 
#endif

/* Longitud máxima de una línea de comando G-Code */
#ifndef GCODE_LINE_MAX_LEN
#define GCODE_LINE_MAX_LEN          64
#endif

/*============================================================================
 * PARÁMETROS DE HOMING Y ÁREA DE TRABAJO
 *===========================================================================*/

/* Velocidades de búsqueda de home (mm/min) */
#ifndef HOMING_FEEDRATE_XY
#define HOMING_FEEDRATE_XY          200.0f
#endif

#ifndef HOMING_FEEDRATE_Z
#define HOMING_FEEDRATE_Z           200.0f
#endif

/* Distancia de retroceso / liberación tras tocar el fin de carrera (mm) */
#ifndef HOMING_PULLOFF_MM
#define HOMING_PULLOFF_MM           2.0f
#endif

/* Dirección de búsqueda de home (-1: hacia 0 / negativo, +1: hacia positivo) */
#ifndef HOMING_DIR_X
#define HOMING_DIR_X                (-1)
#endif

#ifndef HOMING_DIR_Y
#define HOMING_DIR_Y                (-1)
#endif

#ifndef HOMING_DIR_Z
#define HOMING_DIR_Z                (-1)
#endif

/* Dimensiones del área útil de trabajo (mm) */
#ifndef WORK_AREA_MAX_X
#define WORK_AREA_MAX_X             25.0f
#endif

#ifndef WORK_AREA_MAX_Y
#define WORK_AREA_MAX_Y             25.0f
#endif

#ifndef WORK_AREA_MAX_Z
#define WORK_AREA_MAX_Z             25.0f
#endif

/* Centro de la zona de trabajo donde se realiza el home de Z (mm) */
#ifndef WORK_AREA_CENTER_X
#define WORK_AREA_CENTER_X          (WORK_AREA_MAX_X / 2.0f) /* 35.0 mm */
#endif

#ifndef WORK_AREA_CENTER_Y
#define WORK_AREA_CENTER_Y          (WORK_AREA_MAX_Y / 2.0f) /* 35.0 mm */
#endif

/* Recorrido máximo permitido durante la búsqueda de home antes de dar error */
#ifndef HOMING_MAX_TRAVEL_X
#define HOMING_MAX_TRAVEL_X         (WORK_AREA_MAX_X * 1.5f)
#endif

#ifndef HOMING_MAX_TRAVEL_Y
#define HOMING_MAX_TRAVEL_Y         (WORK_AREA_MAX_Y * 1.5f)
#endif

#ifndef HOMING_MAX_TRAVEL_Z
#define HOMING_MAX_TRAVEL_Z         (WORK_AREA_MAX_Z * 1.5f)
#endif

#endif /* CNC_CONFIG_H */
