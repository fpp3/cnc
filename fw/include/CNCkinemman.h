#ifndef CNC_KINEM_MAN_H
#define CNC_KINEM_MAN_H

#include "CNCTasks.h"

/**
 * @brief Tarea que coordina y ejecuta los comandos cinemáticos y de homing.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (no implementado).
 */
void vKinemManager(void *pvParameters);

#endif /* CNC_KINEM_MAN_H */
