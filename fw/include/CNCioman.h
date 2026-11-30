#ifndef CNC_IO_MAN_H
#define CNC_IO_MAN_H

#include "CNCTasks.h"

/**
 * @brief Tarea encargada de la recepción y transmisión por UART.
 * @param pvParameters Parámetro de creación de tarea de FreeRTOS (no implementado).
 */
void vIOManager(void *pvParameters);

#endif /* CNC_IO_MAN_H */
