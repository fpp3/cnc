#ifndef CNC_EVEN_MAN_H
#define CNC_EVEN_MAN_H

#include "CNCTasks.h"

/**
 * @brief Tarea que atiende eventos asíncronos y gestiona alarmas del sistema.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (no implementado).
 */
void vEventManager(void *pvParameters);

/**
 * @brief Establece el estado operativo global de la CNC.
 * @param state Nuevo estado.
 */
void cnc_set_state(CNCState_t state);

/**
 * @brief Obtiene el estado operativo actual de la CNC.
 * @return Estado operativo actual.
 */
CNCState_t cnc_get_state(void);

/**
 * @brief Obtiene el estado operativo como cadena de texto.
 * @return Puntero a cadena literal con el nombre del estado.
 */
const char *cnc_get_state_str(void);

/**
 * @brief Restablece el estado de alarma a reposo.
 */
void cnc_clear_alarm(void);

#endif /* CNC_EVEN_MAN_H */
