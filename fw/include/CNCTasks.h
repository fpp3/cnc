#ifndef CNC_TASKS_H
#define CNC_TASKS_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "CNCConfig.h"

/**
 * @brief Estructura para transferir líneas de texto de G-Code entre tareas.
 */
typedef struct {
    char text[GCODE_LINE_MAX_LEN]; /**< Búfer de caracteres de la línea recibida */
} GCodeLine_t;

/**
 * @brief Tipos de comandos cinemáticos y de control de máquina.
 */
typedef enum {
    MOTION_CMD_NONE = 0,     /**< Comando nulo */
    MOTION_CMD_MOVE_RAPID,   /**< Movimiento rápido (G0) */
    MOTION_CMD_MOVE_LINEAR,  /**< Movimiento lineal interpolado (G1) */
    MOTION_CMD_HOMING,       /**< Ciclo de búsqueda de ceros (G28) */
    MOTION_CMD_SPINDLE,      /**< Control de husillo / herramienta (M3 / M5) */
    MOTION_CMD_MOTORS_ENABLE /**< Habilitación/deshabilitación de motores (M17 / M18 / M84) */
} MotionCmdType_t;

/**
 * @brief Comando procesado por el intérprete para la cinemática.
 */
typedef struct {
    MotionCmdType_t type;    /**< Tipo de comando */
    float x_mm;              /**< Coordenada objetivo X en mm */
    float y_mm;              /**< Coordenada objetivo Y en mm */
    float z_mm;              /**< Coordenada objetivo Z en mm */
    float feedrate_mm_min;   /**< Velocidad de avance en mm/min */
    bool is_relative;        /**< Verdadero si las coordenadas son relativas */
    bool spindle_on;         /**< Estado deseado del husillo */
    uint16_t spindle_speed;  /**< Velocidad / PWM del husillo */
    bool motors_enable;      /**< Estado de habilitación de drivers PaP */
} MotionCommand_t;

#ifndef IO_MSG_MAX_LEN
#define IO_MSG_MAX_LEN 96
#endif

/**
 * @brief Estructura para mensajes serie salientes hacia el IOManager.
 */
typedef struct {
    char text[IO_MSG_MAX_LEN]; /**< Cadena de texto a transmitir */
} IOMsg_t;

/* Colas compartidas entre tareas */
extern QueueHandle_t xGCodeLineQueue;
extern QueueHandle_t xMotionQueue;
extern QueueHandle_t xTxMsgQueue;

/**
 * @brief Envía un mensaje asíncrono al puerto serie a través del IOManager.
 * @param msg Cadena de texto terminada en null.
 */
void ioman_send_msg(const char *msg);

/**
 * @brief Tarea FreeRTOS encargada de la entrada/salida por UART.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (sin uso).
 */
void vIOManager(void *pvParameters);

/**
 * @brief Tarea FreeRTOS que analiza sintácticamente las líneas de G-Code.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (sin uso).
 */
void vGInterpreter(void *pvParameters);

/**
 * @brief Tarea FreeRTOS que gestiona la cinemática y ejecución de movimientos.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (sin uso).
 */
void vKinemManager(void *pvParameters);

/**
 * @brief Tarea FreeRTOS que gestiona eventos asíncronos y alarmas de la máquina.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (sin uso).
 */
void vEventManager(void *pvParameters);

/**
 * @brief Estados operativos de la máquina CNC (estilo Grbl).
 */
typedef enum {
    CNC_STATE_IDLE = 0, /**< En reposo, lista para comandos */
    CNC_STATE_RUN,      /**< Ejecutando movimiento */
    CNC_STATE_HOMING,   /**< Realizando ciclo de homing */
    CNC_STATE_ALARM     /**< Estado de alarma / error crítico */
} CNCState_t;

/**
 * @brief Establece el estado operativo global de la CNC.
 * @param state Nuevo estado de la máquina.
 */
void cnc_set_state(CNCState_t state);

/**
 * @brief Obtiene el estado operativo actual de la CNC.
 * @return Estado actual como valor CNCState_t.
 */
CNCState_t cnc_get_state(void);

/**
 * @brief Obtiene la representación en cadena de texto del estado actual.
 * @return Cadena literal ("Idle", "Run", "Home", "Alarm").
 */
const char *cnc_get_state_str(void);

/**
 * @brief Limpia el estado de alarma si la máquina se encuentra en ALARM.
 */
void cnc_clear_alarm(void);

#endif /* CNC_TASKS_H */
