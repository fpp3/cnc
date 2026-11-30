#include "drivers/spindle.h"
#include "drivers/gpio.h"
#include "CNCConfig.h"
#include "stm32f1xx.h"

static volatile uint16_t current_duty = 0;
static volatile bool g_spindle_enabled = false;
static volatile uint16_t g_spindle_speed = 0;

void spindle_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;

    gpio_config_pin(SPINDLE_PORT, SPINDLE_PIN, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);

    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    TIM3->CR1 = 0;
    TIM3->PSC = (SystemCoreClock / 1000000) - 1;
    TIM3->ARR = 1000 - 1;
    TIM3->CCR1 = 0;
    TIM3->CNT = 0;

    TIM3->CCMR1 |= TIM_CCMR1_OC1PE;
    TIM3->CR1 |= TIM_CR1_ARPE;

    TIM3->DIER = TIM_DIER_UIE | TIM_DIER_CC1IE;

    NVIC_SetPriority(TIM3_IRQn, 6);
    NVIC_EnableIRQ(TIM3_IRQn);

    TIM3->CR1 |= TIM_CR1_CEN;

    spindle_set(false, 0);
}

void spindle_set(bool enable, uint16_t speed) {
    if (!enable || speed == 0) {
        g_spindle_enabled = false;
        g_spindle_speed = 0;
        current_duty = 0;
        TIM3->CCR1 = 0;

        SPINDLE_PORT->BSRR = (1 << (SPINDLE_PIN + 16 * SPINDLE_ACTIVE_LEVEL));
        return;
    }

    g_spindle_enabled = true;
    g_spindle_speed = speed;

    /* Escalar speed a rango 0..1000 */
    uint32_t duty = (uint32_t)speed;
#if (SPINDLE_PWM_MAX_S != 1000)
    duty = (duty * 1000) / SPINDLE_PWM_MAX_S;
#endif
    if (duty > 1000) {
        duty = 1000;
    }

    current_duty = (uint16_t)duty;
    TIM3->CCR1 = current_duty;

    if (current_duty >= 1000) {
        SPINDLE_PORT->BSRR = (1 << (SPINDLE_PIN + 16 * !SPINDLE_ACTIVE_LEVEL));
    }
}

/**
 * @brief Rutina de interrupción del temporizador TIM3 para generación de modulación PWM por software.
 */
void TIM3_IRQHandler(void) {
    if (TIM3->SR & TIM_SR_UIF) {
        TIM3->SR &= ~TIM_SR_UIF;

        if (current_duty > 0) {
        SPINDLE_PORT->BSRR = (1 << (SPINDLE_PIN + 16 * !SPINDLE_ACTIVE_LEVEL));
        } else {
        SPINDLE_PORT->BSRR = (1 << (SPINDLE_PIN + 16 * SPINDLE_ACTIVE_LEVEL));
        }
    }

    if (TIM3->SR & TIM_SR_CC1IF) {
        TIM3->SR &= ~TIM_SR_CC1IF;

        if (current_duty < 1000) {
        SPINDLE_PORT->BSRR = (1 << (SPINDLE_PIN + 16 * SPINDLE_ACTIVE_LEVEL));
        }
    }
}

bool spindle_is_enabled(void) {
    return g_spindle_enabled;
}

uint16_t spindle_get_speed(void) {
    return g_spindle_enabled ? g_spindle_speed : 0;
}

