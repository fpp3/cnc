#ifndef DRIVER_GPIO_H
#define DRIVER_GPIO_H

#include "stm32f1xx.h"
#include <stdint.h>

/**
 * @brief Modos de configuración para pines GPIO.
 */
typedef enum {
    GPIO_MODE_INPUT_ANALOG,   // Entrada analógica
    GPIO_MODE_INPUT_FLOATING, // Entrada digital flotante (alta impedancia)
    GPIO_MODE_INPUT_PULLUP,   // Entrada digital con resistencia Pull-Up interna
    GPIO_MODE_INPUT_PULLDOWN, // Entrada digital con resistencia Pull-Down interna
    GPIO_MODE_OUTPUT_PP,      // Salida de propósito general Push-Pull
    GPIO_MODE_OUTPUT_OD,      // Salida de propósito general Open-Drain
    GPIO_MODE_AF_PP,          // Salida de función alternativa Push-Pull
    GPIO_MODE_AF_OD           // Salida de función alternativa Open-Drain
} GpioMode_t;

/**
 * @brief Velocidades máximas de conmutación para salidas GPIO.
 */
typedef enum {
    GPIO_SPEED_NONE  = 0,     // Sin velocidad asignada (usado para entradas)
    GPIO_SPEED_10MHZ = 1,     // Frecuencia máxima de 10 MHz
    GPIO_SPEED_2MHZ  = 2,     // Frecuencia máxima de 2 MHz
    GPIO_SPEED_50MHZ = 3      // Frecuencia máxima de 50 MHz
} GpioSpeed_t;

/**
 * @brief Configura un pin GPIO de forma genérica.
 * @param port Puerto GPIO
 * @param pin Número de pin
 * @param mode Modo de operación
 * @param speed Velocidad para modos de salida
 */
void gpio_config_pin(GPIO_TypeDef *port, uint8_t pin, GpioMode_t mode, GpioSpeed_t speed);

#endif /* DRIVER_GPIO_H */
