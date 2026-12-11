#include "CNCkinemman.h"
#include "CNCginterpreter.h"
#include "drivers/stepper.h"
#include "drivers/spindle.h"
#include "drivers/limits.h"
#include <math.h>

static int32_t current_pos_x = 0;
static int32_t current_pos_y = 0;
static int32_t current_pos_z = 0;

/**
 * @brief Ejecuta el ciclo de homing secuencial.
 */
static void prvExecuteHoming(void);

static void prvExecuteHoming(void) {
    ioman_send_msg("[MSG:Iniciando Homing secuencial...]\r\n");
    cnc_set_state(CNC_STATE_HOMING);

    /* Desactivar alarmas de fin de carrera durante el proceso de homing */
    limits_set_alarm_enabled(false);
    stepper_enable(true);

    /* Limpiar cualquier notificacion previa */
    ulTaskNotifyTake(pdTRUE, 0);

    /* =========================================================================
     * 1. Homing Eje X
     * ========================================================================= */
    ioman_send_msg("[MSG:Homing Eje X...]\r\n");

    /* Si el switch de X ya esta presionado, despegar primero */
    if (limits_get_state() & (1 << 0)) {
        int32_t pre_pulloff_x = (int32_t)lroundf((float)(-HOMING_DIR_X) * HOMING_PULLOFF_MM * STEPS_PER_MM_X);
        stepper_start_move(pre_pulloff_x, 0, 0, HOMING_FEEDRATE_XY);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Mover hacia el fin de carrera X */
    int32_t travel_x = (int32_t)lroundf((float)HOMING_DIR_X * HOMING_MAX_TRAVEL_X * STEPS_PER_MM_X);
    stepper_start_homing_move(travel_x, 0, 0, HOMING_FEEDRATE_XY, (1 << 0));
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Retroceso / Pulloff en X */
    int32_t pulloff_x = (int32_t)lroundf((float)(-HOMING_DIR_X) * HOMING_PULLOFF_MM * STEPS_PER_MM_X);
    stepper_start_move(pulloff_x, 0, 0, HOMING_FEEDRATE_XY);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Establecer posicion conocida en X */
    current_pos_x = (int32_t)lroundf(HOMING_PULLOFF_MM * STEPS_PER_MM_X);
    stepper_set_position(HOMING_PULLOFF_MM, (float)current_pos_y / STEPS_PER_MM_Y, (float)current_pos_z / STEPS_PER_MM_Z);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* =========================================================================
     * 2. Homing Eje Y
     * ========================================================================= */
    ioman_send_msg("[MSG:Homing Eje Y...]\r\n");

    /* Si el switch de Y ya esta presionado, despegar primero */
    if (limits_get_state() & (1 << 1)) {
        int32_t pre_pulloff_y = (int32_t)lroundf((float)(-HOMING_DIR_Y) * HOMING_PULLOFF_MM * STEPS_PER_MM_Y);
        stepper_start_move(0, pre_pulloff_y, 0, HOMING_FEEDRATE_XY);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Mover hacia el fin de carrera Y */
    int32_t travel_y = (int32_t)lroundf((float)HOMING_DIR_Y * HOMING_MAX_TRAVEL_Y * STEPS_PER_MM_Y);
    stepper_start_homing_move(0, travel_y, 0, HOMING_FEEDRATE_XY, (1 << 1));
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Retroceso / Pulloff en Y */
    int32_t pulloff_y = (int32_t)lroundf((float)(-HOMING_DIR_Y) * HOMING_PULLOFF_MM * STEPS_PER_MM_Y);
    stepper_start_move(0, pulloff_y, 0, HOMING_FEEDRATE_XY);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Establecer posicion conocida en Y */
    current_pos_y = (int32_t)lroundf(HOMING_PULLOFF_MM * STEPS_PER_MM_Y);
    stepper_set_position((float)current_pos_x / STEPS_PER_MM_X, HOMING_PULLOFF_MM, (float)current_pos_z / STEPS_PER_MM_Z);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* =========================================================================
     * 3. Mover al centro del area de trabajo (X=35mm, Y=35mm)
     * ========================================================================= */
    ioman_send_msg("[MSG:Moviendo al centro del area de trabajo...]\r\n");
    int32_t center_steps_x = (int32_t)lroundf(WORK_AREA_CENTER_X * STEPS_PER_MM_X);
    int32_t center_steps_y = (int32_t)lroundf(WORK_AREA_CENTER_Y * STEPS_PER_MM_Y);
    int32_t dx = center_steps_x - current_pos_x;
    int32_t dy = center_steps_y - current_pos_y;
    stepper_start_move(dx, dy, 0, HOMING_FEEDRATE_XY);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    current_pos_x = center_steps_x;
    current_pos_y = center_steps_y;
    stepper_set_position(WORK_AREA_CENTER_X, WORK_AREA_CENTER_Y, (float)current_pos_z / STEPS_PER_MM_Z);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* =========================================================================
     * 4. Homing Eje Z (en el centro)
     * ========================================================================= */
    ioman_send_msg("[MSG:Homing Eje Z...]\r\n");

    /* Si el switch de Z ya esta presionado, despegar primero */
    if (limits_get_state() & (1 << 2)) {
        int32_t pre_pulloff_z = (int32_t)lroundf((float)(-HOMING_DIR_Z) * HOMING_PULLOFF_MM * STEPS_PER_MM_Z);
        stepper_start_move(0, 0, pre_pulloff_z, HOMING_FEEDRATE_Z);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Mover hacia el fin de carrera / sensor Z */
    int32_t travel_z = (int32_t)lroundf((float)HOMING_DIR_Z * HOMING_MAX_TRAVEL_Z * STEPS_PER_MM_Z);
    stepper_start_homing_move(0, 0, travel_z, HOMING_FEEDRATE_Z, (1 << 2));
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Retroceso / Pulloff en Z hacia arriba */
    int32_t pulloff_z = (int32_t)lroundf((float)(-HOMING_DIR_Z) * HOMING_PULLOFF_MM * STEPS_PER_MM_Z);
    stepper_start_move(0, 0, pulloff_z, HOMING_FEEDRATE_Z);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    /* Establecer posicion conocida en Z */
    current_pos_z = (int32_t)lroundf(HOMING_PULLOFF_MM * STEPS_PER_MM_Z);
    stepper_set_position(WORK_AREA_CENTER_X, WORK_AREA_CENTER_Y, HOMING_PULLOFF_MM);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* =========================================================================
     * 5. Sincronizar posicion modal con el interprete G-Code
     * ========================================================================= */
    ginterpreter_set_position(WORK_AREA_CENTER_X, WORK_AREA_CENTER_Y, HOMING_PULLOFF_MM);

    /* Reactivar alarmas de limites */
    limits_set_alarm_enabled(true);
    cnc_set_state(CNC_STATE_IDLE);

    ioman_send_msg("[MSG:Homing completado exitosamente]\r\n");
}

void vKinemManager(void *pvParameters) {
    (void)pvParameters;
    MotionCommand_t cmd;

    xKinemTaskHandle = xTaskGetCurrentTaskHandle();
    stepper_set_position(0.0f, 0.0f, 0.0f);

    while (1) {
        if (xMotionQueue != NULL) {
            if (xQueueReceive(xMotionQueue, &cmd, portMAX_DELAY) == pdPASS) {
                if (cmd.type == MOTION_CMD_SPINDLE) {
                    spindle_set(cmd.spindle_on, cmd.spindle_speed);
                } else if (cmd.type == MOTION_CMD_MOTORS_ENABLE) {
                    stepper_enable(cmd.motors_enable);
                } else if (cmd.type == MOTION_CMD_HOMING) {
                    prvExecuteHoming();
                } else if (cmd.type == MOTION_CMD_MOVE_LINEAR || cmd.type == MOTION_CMD_MOVE_RAPID) {
                    int32_t target_steps_x = (int32_t)lroundf(cmd.x_mm * STEPS_PER_MM_X);
                    int32_t target_steps_y = (int32_t)lroundf(cmd.y_mm * STEPS_PER_MM_Y);
                    int32_t target_steps_z = (int32_t)lroundf(cmd.z_mm * STEPS_PER_MM_Z);

                    int32_t dx = target_steps_x - current_pos_x;
                    int32_t dy = target_steps_y - current_pos_y;
                    int32_t dz = target_steps_z - current_pos_z;

                    if (dx != 0 || dy != 0 || dz != 0) {
                        float speed = (cmd.type == MOTION_CMD_MOVE_RAPID) ? MAX_FEEDRATE_MM_MIN : cmd.feedrate_mm_min;
                        if (cnc_get_state() != CNC_STATE_ALARM && cnc_get_state() != CNC_STATE_HOMING) {
                            cnc_set_state(CNC_STATE_RUN);

                            stepper_start_move(dx, dy, dz, speed);

                            /* Bloquearse hasta que la ISR del Timer complete los pulsos */
                            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

                            if (cnc_get_state() == CNC_STATE_RUN) {
                                cnc_set_state(CNC_STATE_IDLE);
                            }

                            float rx = 0.0f, ry = 0.0f, rz = 0.0f;
                            stepper_get_position(&rx, &ry, &rz);
                            current_pos_x = (int32_t)lroundf(rx * STEPS_PER_MM_X);
                            current_pos_y = (int32_t)lroundf(ry * STEPS_PER_MM_Y);
                            current_pos_z = (int32_t)lroundf(rz * STEPS_PER_MM_Z);
                        }
                    }
                }
            }
        }
    }
}
