#ifndef DRIVER_SPINDLE_H
#define DRIVER_SPINDLE_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Inicializa el husillo.
 */
void spindle_init(void);

/**
 * @brief Enciende o apaga el husillo y establece la velocidad.
 * @param enable true para encender, false para apagar inmediatamente.
 * @param speed Velocidad en unidades de comando S.
 */
void spindle_set(bool enable, uint16_t speed);

/**
 * @brief Consulta si el husillo se encuentra encendido actualmente.
 * @return true si el husillo está activo, false si está apagado.
 */
bool spindle_is_enabled(void);

/**
 * @brief Obtiene la velocidad configurada actualmente en el husillo.
 * @return Valor de velocidad en unidades de comando S, o 0 si está apagado.
 */
uint16_t spindle_get_speed(void);

#endif /* DRIVER_SPINDLE_H */
