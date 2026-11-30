#ifndef DRIVER_LIMITS_H
#define DRIVER_LIMITS_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t xEventTaskHandle;

/**
 * @brief Inicializa los finales de carrera.
 */
void limits_init(void);

/**
 * @brief Lee el estado instantáneo de los interruptores de fin de carrera.
 * @return Máscara de bits con los límites activos (bit 0 = X, bit 1 = Y, bit 2 = Z).
 */
uint8_t limits_get_state(void);

/**
 * @brief Habilita o deshabilita el disparo de alarmas ante interrupciones de fin de carrera.
 * @param enabled true para activar disparo de alarma en ISR, false para silenciarlo.
 */
void limits_set_alarm_enabled(bool enabled);

/**
 * @brief Consulta si la generación de alarmas por fin de carrera está activa.
 * @return true si las alarmas están habilitadas, false en caso contrario.
 */
bool limits_is_alarm_enabled(void);

#endif /* DRIVER_LIMITS_H */
