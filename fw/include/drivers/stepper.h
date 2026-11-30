#ifndef DRIVER_STEPPER_H
#define DRIVER_STEPPER_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t xKinemTaskHandle;

/**
 * @brief Inicializa los drivers de los motores paso a paso.
 */
void stepper_init(void);

/**
 * @brief Habilita o deshabilita los drivers paso a paso.
 * @param enable true para habilitar, false para desactivar.
 */
void stepper_enable(bool enable);

/**
 * @brief Inicia un movimiento interpolado de 3 ejes mediante algoritmo DDA Bresenham.
 * @param dx_steps Desplazamiento relativo en pasos para el eje X.
 * @param dy_steps Desplazamiento relativo en pasos para el eje Y.
 * @param dz_steps Desplazamiento relativo en pasos para el eje Z.
 * @param feedrate_mm_min Velocidad de avance deseada en mm/min.
 */
void stepper_start_move(int32_t dx_steps, int32_t dy_steps, int32_t dz_steps, float feedrate_mm_min);

/**
 * @brief Inicia un movimiento de homing con detección de fin de carrera en tiempo real.
 * @param dx_steps Desplazamiento máximo en pasos para el eje X.
 * @param dy_steps Desplazamiento máximo en pasos para el eje Y.
 * @param dz_steps Desplazamiento máximo en pasos para el eje Z.
 * @param feedrate_mm_min Velocidad de avance deseada en mm/min.
 * @param stop_on_limit_mask Máscara de bits (bit0=X, bit1=Y, bit2=Z) para frenado por interruptor.
 */
void stepper_start_homing_move(int32_t dx_steps, int32_t dy_steps, int32_t dz_steps, float feedrate_mm_min, uint8_t stop_on_limit_mask);

/**
 * @brief Detiene inmediatamente la secuencia de movimientos.
 */
void stepper_stop(void);

/**
 * @brief Consulta si se encuentra ejecutando un movimiento.
 * @return true si hay un movimiento en curso, false si el generador está en reposo.
 */
bool stepper_is_busy(void);

/**
 * @brief Obtiene las coordenadas actuales acumuladas de la máquina en milímetros.
 * @param[out] x_mm Puntero donde se almacenará la posición X en mm.
 * @param[out] y_mm Puntero donde se almacenará la posición Y en mm.
 * @param[out] z_mm Puntero donde se almacenará la posición Z en mm.
 */
void stepper_get_position(float *x_mm, float *y_mm, float *z_mm);

/**
 * @brief Establece directamente las coordenadas actuales de la máquina en milímetros.
 * @param x_mm Nueva posición para el eje X en mm.
 * @param y_mm Nueva posición para el eje Y en mm.
 * @param z_mm Nueva posición para el eje Z en mm.
 */
void stepper_set_position(float x_mm, float y_mm, float z_mm);

/**
 * @brief Obtiene la velocidad de avance configurada para el movimiento activo.
 * @return Velocidad en mm/min, o 0.0 si no hay movimiento en ejecución.
 */
float stepper_get_feedrate(void);

#endif /* DRIVER_STEPPER_H */
