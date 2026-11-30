#include "drivers/gpio.h"
#include <stddef.h>

void gpio_config_pin(GPIO_TypeDef *port, uint8_t pin, GpioMode_t mode, GpioSpeed_t speed) {
    if (port == NULL || pin > 15) {
        return;
    }

    if (port == GPIOA) {
        RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    } else if (port == GPIOB) {
        RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    } else if (port == GPIOC) {
        RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    } else if (port == GPIOD) {
        RCC->APB2ENR |= RCC_APB2ENR_IOPDEN;
    }

    uint32_t cnf_mode = 0;

    switch (mode) {
        case GPIO_MODE_INPUT_ANALOG:
            cnf_mode = 0x0;
            break;

        case GPIO_MODE_INPUT_FLOATING:
            cnf_mode = (0x1 << 2) | 0x0;
            break;

        case GPIO_MODE_INPUT_PULLUP:
            cnf_mode = (0x2 << 2) | 0x0;
            port->BSRR = (1U << pin);
            break;

        case GPIO_MODE_INPUT_PULLDOWN:
            cnf_mode = (0x2 << 2) | 0x0;
            port->BSRR = (1U << (pin + 16));
            break;

        case GPIO_MODE_OUTPUT_PP: {
            uint32_t spd = (speed == GPIO_SPEED_NONE) ? GPIO_SPEED_10MHZ : (uint32_t)speed;
            cnf_mode = (0x0 << 2) | (spd & 0x3);
            break;
        }

        case GPIO_MODE_OUTPUT_OD: {
            uint32_t spd = (speed == GPIO_SPEED_NONE) ? GPIO_SPEED_10MHZ : (uint32_t)speed;
            cnf_mode = (0x1 << 2) | (spd & 0x3);
            break;
        }

        case GPIO_MODE_AF_PP: {
            uint32_t spd = (speed == GPIO_SPEED_NONE) ? GPIO_SPEED_10MHZ : (uint32_t)speed;
            cnf_mode = (0x2 << 2) | (spd & 0x3);
            break;
        }

        case GPIO_MODE_AF_OD: {
            uint32_t spd = (speed == GPIO_SPEED_NONE) ? GPIO_SPEED_10MHZ : (uint32_t)speed;
            cnf_mode = (0x3 << 2) | (spd & 0x3);
            break;
        }

        default:
            return;
    }

    volatile uint32_t *cr = (pin < 8) ? &port->CRL : &port->CRH;
    uint32_t shift = (pin % 8) * 4;

    *cr = (*cr & ~(0xFU << shift)) | (cnf_mode << shift);
}
