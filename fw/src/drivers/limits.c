#include "drivers/limits.h"
#include "drivers/gpio.h"
#include "CNCConfig.h"
#include "stm32f1xx.h"

TaskHandle_t xEventTaskHandle = NULL;

/**
 * @brief Notifica al EventManager desde una ISR de interrupción externa sobre un fin de carrera alcanzado.
 * @param ulEventMask Máscara de bits con el eje causante del disparo (bit0=X, bit1=Y, bit2=Z).
 */
static void prvNotifyEventManagerFromISR(uint32_t ulEventMask);

void limits_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;

    gpio_config_pin(X_LIMIT_PORT, X_LIMIT_PIN, GPIO_MODE_INPUT_PULLUP, GPIO_SPEED_NONE);
    gpio_config_pin(Y_LIMIT_PORT, Y_LIMIT_PIN, GPIO_MODE_INPUT_PULLUP, GPIO_SPEED_NONE);
    gpio_config_pin(Z_LIMIT_PORT, Z_LIMIT_PIN, GPIO_MODE_INPUT_PULLUP, GPIO_SPEED_NONE);

    AFIO->EXTICR[0] &= ~(AFIO_EXTICR1_EXTI0 | AFIO_EXTICR1_EXTI1 | AFIO_EXTICR1_EXTI2);

    EXTI->IMR |= ((1 << X_LIMIT_PIN) | (1 << Y_LIMIT_PIN) | (1 << Z_LIMIT_PIN));
    EXTI->FTSR |= ((1 << X_LIMIT_PIN) | (1 << Y_LIMIT_PIN) | (1 << Z_LIMIT_PIN));

    NVIC_SetPriority(EXTI0_IRQn, 5);
    NVIC_EnableIRQ(EXTI0_IRQn);

    NVIC_SetPriority(EXTI1_IRQn, 5);
    NVIC_EnableIRQ(EXTI1_IRQn);

    NVIC_SetPriority(EXTI2_IRQn, 5);
    NVIC_EnableIRQ(EXTI2_IRQn);
}

static volatile bool g_limits_alarm_enabled = false;

void limits_set_alarm_enabled(bool enabled) {
    g_limits_alarm_enabled = enabled;
}

bool limits_is_alarm_enabled(void) {
    return g_limits_alarm_enabled;
}

uint8_t limits_get_state(void) {
    uint8_t state = 0;
    if ((X_LIMIT_PORT->IDR & (1 << X_LIMIT_PIN)) == 0) state |= (1 << 0);
    if ((Y_LIMIT_PORT->IDR & (1 << Y_LIMIT_PIN)) == 0) state |= (1 << 1);
    if ((Z_LIMIT_PORT->IDR & (1 << Z_LIMIT_PIN)) == 0) state |= (1 << 2);
    return state;
}

static void prvNotifyEventManagerFromISR(uint32_t ulEventMask) {
    if (xEventTaskHandle != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xTaskNotifyFromISR(xEventTaskHandle, ulEventMask, eSetBits, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief Rutina de interrupción externa EXTI0 para fin de carrera eje X.
 */
void EXTI0_IRQHandler(void) {
    if (EXTI->PR & (1 << X_LIMIT_PIN)) {
        EXTI->PR = (1 << X_LIMIT_PIN);
        if (g_limits_alarm_enabled) {
            prvNotifyEventManagerFromISR(0x01);
        }
    }
}

/**
 * @brief Rutina de interrupción externa EXTI1 para fin de carrera eje Y.
 */
void EXTI1_IRQHandler(void) {
    if (EXTI->PR & (1 << Y_LIMIT_PIN)) {
        EXTI->PR = (1 << Y_LIMIT_PIN);
        if (g_limits_alarm_enabled) {
            prvNotifyEventManagerFromISR(0x02);
        }
    }
}

/**
 * @brief Rutina de interrupción externa EXTI2 para fin de carrera eje Z.
 */
void EXTI2_IRQHandler(void) {
    if (EXTI->PR & (1 << Z_LIMIT_PIN)) {
        EXTI->PR = (1 << Z_LIMIT_PIN);
        if (g_limits_alarm_enabled) {
            prvNotifyEventManagerFromISR(0x04);
        }
    }
}
