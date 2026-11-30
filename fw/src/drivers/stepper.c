#include "drivers/stepper.h"
#include "drivers/limits.h"
#include "drivers/gpio.h"
#include "CNCConfig.h"
#include "stm32f1xx.h"
#include <stdlib.h>
#include <math.h>

TaskHandle_t xKinemTaskHandle = NULL;

/**
 * @brief Estructura de control para el algoritmo de interpolación DDA Bresenham multi-eje.
 */
typedef struct {
    uint32_t total_steps_x;      // Pasos absolutos totales para el eje X
    uint32_t total_steps_y;      // Pasos absolutos totales para el eje Y
    uint32_t total_steps_z;      // Pasos absolutos totales para el eje Z
    uint32_t max_steps;          // Cantidad máxima de pasos entre los tres ejes (eje guía)
    int32_t accumulator_x;       // Acumulador de error DDA para eje X
    int32_t accumulator_y;       // Acumulador de error DDA para eje Y
    int32_t accumulator_z;       // Acumulador de error DDA para eje Z
    uint32_t steps_remaining;    // Pasos restantes por ejecutar del movimiento
    uint8_t stop_on_limit_mask;  // Máscara de frenado inmediato por switch de fin de carrera
    int8_t dir_x;                // Sentido de avance eje X (+1, -1 o 0)
    int8_t dir_y;                // Sentido de avance eje Y (+1, -1 o 0)
    int8_t dir_z;                // Sentido de avance eje Z (+1, -1 o 0)
    float feedrate;              // Velocidad de avance del movimiento (mm/min)
    volatile bool is_active;     // Bandera que indica si el movimiento está en ejecución
} StepperMovement_t;

static volatile StepperMovement_t current_move = {0};
static volatile int32_t step_pos_x = 0;
static volatile int32_t step_pos_y = 0;
static volatile int32_t step_pos_z = 0;

void stepper_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    // Deshabilita JTAG manteniendo SWD habilitado para liberar PB3 y PB4
    AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;

    gpio_config_pin(X_STEP_PORT, X_STEP_PIN, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(X_DIR_PORT,  X_DIR_PIN,  GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(X_EN_PORT,   X_EN_PIN,   GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);

    gpio_config_pin(Y_STEP_PORT, Y_STEP_PIN, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(Y_DIR_PORT,  Y_DIR_PIN,  GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(Y_EN_PORT,   Y_EN_PIN,   GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);

    gpio_config_pin(Z_STEP_PORT, Z_STEP_PIN, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(Z_DIR_PORT,  Z_DIR_PIN,  GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    gpio_config_pin(Z_EN_PORT,   Z_EN_PIN,   GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);

    stepper_enable(false);

    TIM2->CR1 = 0;
    TIM2->PSC = (SystemCoreClock / 1000000) - 1;
    TIM2->ARR = 1000;
    TIM2->DIER |= TIM_DIER_UIE;

    NVIC_SetPriority(TIM2_IRQn, 5);
    NVIC_EnableIRQ(TIM2_IRQn);
}

void stepper_enable(bool enable) {
    uint32_t active_level = (enable) ? STEPPER_ENABLE_ACTIVE_LEVEL : !STEPPER_ENABLE_ACTIVE_LEVEL;

    if (active_level) {
        X_EN_PORT->BSRR = (1 << X_EN_PIN);
        Y_EN_PORT->BSRR = (1 << Y_EN_PIN);
        Z_EN_PORT->BSRR = (1 << Z_EN_PIN);
    } else {
        X_EN_PORT->BSRR = (1 << (X_EN_PIN + 16));
        Y_EN_PORT->BSRR = (1 << (Y_EN_PIN + 16));
        Z_EN_PORT->BSRR = (1 << (Z_EN_PIN + 16));
    }
}

void stepper_start_homing_move(int32_t dx_steps, int32_t dy_steps, int32_t dz_steps, float feedrate_mm_min, uint8_t stop_on_limit_mask) {
    if (dx_steps == 0 && dy_steps == 0 && dz_steps == 0) {
        if (xKinemTaskHandle != NULL) {
            xTaskNotifyGive(xKinemTaskHandle);
        }
        return;
    }

    if (stop_on_limit_mask != 0 && (limits_get_state() & stop_on_limit_mask)) {
        if (xKinemTaskHandle != NULL) {
            xTaskNotifyGive(xKinemTaskHandle);
        }
        return;
    }

    stepper_enable(true);

    if (dx_steps >= 0) {
        X_DIR_PORT->BSRR = (1 << X_DIR_PIN);
    } else {
        X_DIR_PORT->BSRR = (1 << (X_DIR_PIN + 16));
    }

    if (dy_steps >= 0) {
        Y_DIR_PORT->BSRR = (1 << Y_DIR_PIN);
    } else {
        Y_DIR_PORT->BSRR = (1 << (Y_DIR_PIN + 16));
    }

    if (dz_steps >= 0) {
        Z_DIR_PORT->BSRR = (1 << Z_DIR_PIN);
    } else {
        Z_DIR_PORT->BSRR = (1 << (Z_DIR_PIN + 16));
    }

    uint32_t ax = abs(dx_steps);
    uint32_t ay = abs(dy_steps);
    uint32_t az = abs(dz_steps);

    uint32_t max_s = ax;
    if (ay > max_s) max_s = ay;
    if (az > max_s) max_s = az;

    current_move.total_steps_x = ax;
    current_move.total_steps_y = ay;
    current_move.total_steps_z = az;
    current_move.max_steps = max_s;
    current_move.accumulator_x = max_s / 2;
    current_move.accumulator_y = max_s / 2;
    current_move.accumulator_z = max_s / 2;
    current_move.steps_remaining = max_s;
    current_move.stop_on_limit_mask = stop_on_limit_mask;
    current_move.dir_x = (dx_steps > 0) ? 1 : ((dx_steps < 0) ? -1 : 0);
    current_move.dir_y = (dy_steps > 0) ? 1 : ((dy_steps < 0) ? -1 : 0);
    current_move.dir_z = (dz_steps > 0) ? 1 : ((dz_steps < 0) ? -1 : 0);
    current_move.feedrate = feedrate_mm_min;

    /* Calcular periodo del timer (en microsegundos) */
    if (feedrate_mm_min < MIN_FEEDRATE_MM_MIN) feedrate_mm_min = MIN_FEEDRATE_MM_MIN;
    if (feedrate_mm_min > MAX_FEEDRATE_MM_MIN) feedrate_mm_min = MAX_FEEDRATE_MM_MIN;

    /* Velocidad en pasos por segundo del eje principal */
    float steps_per_unit = STEPS_PER_MM_X;
    if (ay == max_s) steps_per_unit = STEPS_PER_MM_Y;
    else if (az == max_s) steps_per_unit = STEPS_PER_MM_Z;

    float steps_per_sec = (feedrate_mm_min / 60.0f) * steps_per_unit;
    if (steps_per_sec < 10.0f) steps_per_sec = 10.0f;

    uint32_t period_us = (uint32_t)(1000000.0f / steps_per_sec);
    if (period_us < 40) period_us = 40; /* Límite de frecuencia */

    TIM2->ARR = period_us;
    TIM2->CNT = 0;
    current_move.is_active = true;

    TIM2->CR1 |= TIM_CR1_CEN;
}

void stepper_start_move(int32_t dx_steps, int32_t dy_steps, int32_t dz_steps, float feedrate_mm_min) {
    stepper_start_homing_move(dx_steps, dy_steps, dz_steps, feedrate_mm_min, 0);
}

void stepper_stop(void) {
    TIM2->CR1 &= ~TIM_CR1_CEN;
    current_move.is_active = false;
    current_move.steps_remaining = 0;
    current_move.stop_on_limit_mask = 0;

    X_STEP_PORT->BSRR = (1 << (X_STEP_PIN + 16));
    Y_STEP_PORT->BSRR = (1 << (Y_STEP_PIN + 16));
    Z_STEP_PORT->BSRR = (1 << (Z_STEP_PIN + 16));

    if (xKinemTaskHandle != NULL) {
        xTaskNotifyGive(xKinemTaskHandle);
    }
}

bool stepper_is_busy(void) {
    return current_move.is_active;
}

/**
 * @brief Rutina de interrupción del temporizador TIM2 para generación de pulsos STEP (DDA).
 */
void TIM2_IRQHandler(void) {
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR &= ~TIM_SR_UIF;

        if (current_move.is_active && current_move.steps_remaining > 0) {
            /* Chequeo en tiempo real de fin de carrera durante homing */
            if (current_move.stop_on_limit_mask != 0) {
                if (limits_get_state() & current_move.stop_on_limit_mask) {
                    TIM2->CR1 &= ~TIM_CR1_CEN;
                    current_move.is_active = false;
                    current_move.steps_remaining = 0;
                    current_move.stop_on_limit_mask = 0;

                    X_STEP_PORT->BSRR = (1 << (X_STEP_PIN + 16));
                    Y_STEP_PORT->BSRR = (1 << (Y_STEP_PIN + 16));
                    Z_STEP_PORT->BSRR = (1 << (Z_STEP_PIN + 16));

                    if (xKinemTaskHandle != NULL) {
                        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                        vTaskNotifyGiveFromISR(xKinemTaskHandle, &xHigherPriorityTaskWoken);
                        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                    }
                    return;
                }
            }

            bool step_x = false;
            bool step_y = false;
            bool step_z = false;

            /* Algoritmo DDA Bresenham multi-eje */
            current_move.accumulator_x += current_move.total_steps_x;
            if (current_move.accumulator_x >= (int32_t)current_move.max_steps) {
                current_move.accumulator_x -= current_move.max_steps;
                step_x = true;
            }

            current_move.accumulator_y += current_move.total_steps_y;
            if (current_move.accumulator_y >= (int32_t)current_move.max_steps) {
                current_move.accumulator_y -= current_move.max_steps;
                step_y = true;
            }

            current_move.accumulator_z += current_move.total_steps_z;
            if (current_move.accumulator_z >= (int32_t)current_move.max_steps) {
                current_move.accumulator_z -= current_move.max_steps;
                step_z = true;
            }

            /* Generar flanco de subida en los ejes correspondientes y acumular posición */
            if (step_x) {
                X_STEP_PORT->BSRR = (1 << X_STEP_PIN);
                step_pos_x += current_move.dir_x;
            }
            if (step_y) {
                Y_STEP_PORT->BSRR = (1 << Y_STEP_PIN);
                step_pos_y += current_move.dir_y;
            }
            if (step_z) {
                Z_STEP_PORT->BSRR = (1 << Z_STEP_PIN);
                step_pos_z += current_move.dir_z;
            }

            if (step_x || step_y || step_z) {
                /* Breve retardo para ancho de pulso (>1us para drivers A4988) */
                for (volatile int i = 0; i < 8; i++);

                /* Bajar flanco de los pines STEP */
                X_STEP_PORT->BSRR = (1 << (X_STEP_PIN + 16));
                Y_STEP_PORT->BSRR = (1 << (Y_STEP_PIN + 16));
                Z_STEP_PORT->BSRR = (1 << (Z_STEP_PIN + 16));
            }

            current_move.steps_remaining--;

            if (current_move.steps_remaining == 0) {
                TIM2->CR1 &= ~TIM_CR1_CEN;
                current_move.is_active = false;

                if (xKinemTaskHandle != NULL) {
                    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                    vTaskNotifyGiveFromISR(xKinemTaskHandle, &xHigherPriorityTaskWoken);
                    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                }
            }
        }
    }
}

void stepper_get_position(float *x_mm, float *y_mm, float *z_mm) {
    if (x_mm) *x_mm = (float)step_pos_x / STEPS_PER_MM_X;
    if (y_mm) *y_mm = (float)step_pos_y / STEPS_PER_MM_Y;
    if (z_mm) *z_mm = (float)step_pos_z / STEPS_PER_MM_Z;
}

void stepper_set_position(float x_mm, float y_mm, float z_mm) {
    step_pos_x = (int32_t)lroundf(x_mm * STEPS_PER_MM_X);
    step_pos_y = (int32_t)lroundf(y_mm * STEPS_PER_MM_Y);
    step_pos_z = (int32_t)lroundf(z_mm * STEPS_PER_MM_Z);
}

float stepper_get_feedrate(void) {
    if (current_move.is_active) {
        return current_move.feedrate;
    }
    return 0.0f;
}

