#ifndef CNC_GINTERPRETER_H
#define CNC_GINTERPRETER_H

#include "CNCTasks.h"

/**
 * @brief Tarea que recibe líneas G-Code, las parsea y genera comandos de movimiento.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (no implementado).
 */
void vGInterpreter(void *pvParameters);

/**
 * @brief Actualiza la posición interna del intérprete G-Code.
 * @param x Posición X en mm.
 * @param y Posición Y en mm.
 * @param z Posición Z en mm.
 */
void ginterpreter_set_position(float x, float y, float z);

#endif /* CNC_GINTERPRETER_H */
