#include "CNCevenman.h"
#include "drivers/stepper.h"
#include "drivers/spindle.h"
#include "drivers/limits.h"

static volatile CNCState_t g_cnc_state = CNC_STATE_IDLE;

void cnc_set_state(CNCState_t state) {
    g_cnc_state = state;
}

CNCState_t cnc_get_state(void) {
    return g_cnc_state;
}

const char *cnc_get_state_str(void) {
    if (g_cnc_state == CNC_STATE_ALARM) {
        return "Alarm";
    }
    if (g_cnc_state == CNC_STATE_HOMING) {
        return "Home";
    }
    if (stepper_is_busy() || g_cnc_state == CNC_STATE_RUN) {
        return "Run";
    }
    return "Idle";
}

void cnc_clear_alarm(void) {
    if (g_cnc_state == CNC_STATE_ALARM) {
        g_cnc_state = CNC_STATE_IDLE;
    }
}

void vEventManager(void *pvParameters) {
    (void)pvParameters;
    uint32_t ulNotifiedValue = 0;

    xEventTaskHandle = xTaskGetCurrentTaskHandle();

    while (1) {
        if (xTaskNotifyWait(0, 0xFFFFFFFF, &ulNotifiedValue, portMAX_DELAY) == pdTRUE) {
            stepper_stop();
            spindle_set(false, 0);
            cnc_set_state(CNC_STATE_ALARM);

            if (ulNotifiedValue & 0x01) {
                ioman_send_msg("ALARM: Limite X alcanzado!\r\n");
            }
            if (ulNotifiedValue & 0x02) {
                ioman_send_msg("ALARM: Limite Y alcanzado!\r\n");
            }
            if (ulNotifiedValue & 0x04) {
                ioman_send_msg("ALARM: Limite Z alcanzado!\r\n");
            }

            for (int i = 0; i < 6; i++) {
                INTERNAL_LED_PORT->ODR ^= (1 << INTERNAL_LED_N);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
        }
    }
}
