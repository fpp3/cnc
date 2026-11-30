#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "CNCConfig.h"
#include "CNCTasks.h"
#include "drivers/uart.h"
#include "drivers/stepper.h"
#include "drivers/limits.h"
#include "drivers/spindle.h"
#include "drivers/gpio.h"

QueueHandle_t xGCodeLineQueue = NULL;
QueueHandle_t xMotionQueue = NULL;
QueueHandle_t xTxMsgQueue = NULL;

/**
 * @brief Indica estado de error.
 *
 * Conmuta el LED a alta frecuencia de forma indefinida.
 */
static void vErrorBlink(void);

int main(void) {
    SystemCoreClockUpdate();

    gpio_config_pin(INTERNAL_LED_PORT, INTERNAL_LED_N, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_10MHZ);
    INTERNAL_LED_PORT->BSRR = (1 << INTERNAL_LED_N);

    uart_init();
    stepper_init();
    limits_init();
    spindle_init();

    xGCodeLineQueue = xQueueCreate(4, sizeof(GCodeLine_t));
    xMotionQueue    = xQueueCreate(4, sizeof(MotionCommand_t));
    xTxMsgQueue     = xQueueCreate(8, sizeof(IOMsg_t));

    if (xGCodeLineQueue == NULL || xMotionQueue == NULL || xTxMsgQueue == NULL) {
        vErrorBlink();
    }

    BaseType_t res;

    res = xTaskCreate(vIOManager,
                      "IO_Manager",
                      512,
                      NULL,
                      2,
                      NULL);
    if (res != pdPASS) vErrorBlink();

    res = xTaskCreate(vGInterpreter,
                      "G_Interpreter",
                      512,
                      NULL,
                      3,
                      NULL);
    if (res != pdPASS) vErrorBlink();

    res = xTaskCreate(vKinemManager,
                      "Kinem_Manager",
                      256,
                      NULL,
                      4,
                      NULL);
    if (res != pdPASS) vErrorBlink();

    res = xTaskCreate(vEventManager,
                      "Event_Manager",
                      128,
                      NULL,
                      5,
                      NULL);
    if (res != pdPASS) vErrorBlink();

    vTaskStartScheduler();

    vErrorBlink();
    return 0;
}

static void vErrorBlink(void) {
    while (1) {
        INTERNAL_LED_PORT->ODR ^= (1 << INTERNAL_LED_N);
        for (volatile int i = 0; i < 100000; i++);
    }
}

void vApplicationIdleHook(void) {
    static TickType_t last_toggle_tick = 0;
    TickType_t now = xTaskGetTickCount();

    if ((now - last_toggle_tick) >= pdMS_TO_TICKS(500)) {
        last_toggle_tick = now;
        INTERNAL_LED_PORT->ODR ^= (1 << INTERNAL_LED_N);
    }
}
