#include "drivers/uart.h"
#include "drivers/gpio.h"
#include "CNCConfig.h"
#include "stm32f1xx.h"

QueueHandle_t xUartRxQueue = NULL;

void uart_init(void) {
    if (xUartRxQueue == NULL) {
        xUartRxQueue = xQueueCreate(128, sizeof(char));
    }

    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    gpio_config_pin(CNC_UART_GPIO_PORT, CNC_UART_TX_PIN, GPIO_MODE_AF_PP, GPIO_SPEED_50MHZ);
    gpio_config_pin(CNC_UART_GPIO_PORT, CNC_UART_RX_PIN, GPIO_MODE_INPUT_PULLUP, GPIO_SPEED_NONE);

    USART1->BRR = SystemCoreClock / CNC_UART_BAUDRATE;

    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    NVIC_SetPriority(USART1_IRQn, 6);
    NVIC_EnableIRQ(USART1_IRQn);
}

void uart_putc(char c) {
    while ((USART1->SR & USART_SR_TXE) == 0);
    USART1->DR = (uint8_t)c;
}

void uart_puts(const char *str) {
    while (*str) {
        uart_putc(*str++);
    }
}

bool uart_getc(char *c, TickType_t xTicksToWait) {
    if (xUartRxQueue == NULL) return false;
    return (xQueueReceive(xUartRxQueue, c, xTicksToWait) == pdPASS);
}

/**
 * @brief Rutina de interrupción para recepción de datos por USART1.
 */
void USART1_IRQHandler(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (USART1->SR & USART_SR_RXNE) {
        char rx_char = (char)(USART1->DR & 0xFF);
        if (xUartRxQueue != NULL) {
            xQueueSendFromISR(xUartRxQueue, &rx_char, &xHigherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
