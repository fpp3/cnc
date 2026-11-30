#ifndef DRIVER_UART_H
#define DRIVER_UART_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "queue.h"

extern QueueHandle_t xUartRxQueue;

/**
 * @brief Inicializa la interfaz USART1.
 */
void uart_init(void);

/**
 * @brief Transmite un único carácter de forma bloqueante por USART1.
 * @param c Carácter a transmitir.
 */
void uart_putc(char c);

/**
 * @brief Transmite una cadena de caracteres terminada en null por USART1.
 * @param str Puntero a la cadena de texto a transmitir.
 */
void uart_puts(const char *str);

/**
 * @brief Obtiene un carácter recibido de la cola de recepción UART.
 * @param c Puntero a la variable donde se almacenará el carácter obtenido.
 * @param xTicksToWait Tiempo máximo en ticks de FreeRTOS para esperar el dato.
 * @return true si se extrajo un carácter exitosamente, false si expiró el timeout o la cola no existe.
 */
bool uart_getc(char *c, TickType_t xTicksToWait);

#endif /* DRIVER_UART_H */
