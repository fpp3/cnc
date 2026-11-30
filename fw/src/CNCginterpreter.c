#include "CNCginterpreter.h"
#include "CNCTasks.h"
#include "drivers/stepper.h"
#include "drivers/limits.h"
#include "drivers/spindle.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include <math.h>

/**
 * @brief Estructura de estado del interprete de G-Code.
 */
typedef struct {
    float x;             // Posición modal actual en X (mm)
    float y;             // Posición modal actual en Y (mm)
    float z;             // Posición modal actual en Z (mm)
    float feedrate;      // Velocidad de avance modal (mm/min)
    float spindle_speed; // Velocidad modal del husillo
    bool spindle_on;     // Estado modal de encendido del husillo
    bool is_relative;    // Modo de coordenadas (false: G90 absoluto, true: G91 relativo)
} GCodeState_t;

/**
 * @brief Envía el reporte de estado en tiempo real al IOManager.
 */
static void prvSendRealtimeStatus(void);

/**
 * @brief Parsea una línea de texto G-Code y genera el comando correspondiente a la cinemática.
 * @param line Cadena con la línea de comandos G-Code a procesar.
 */
static void prvProcessGCodeLine(const char *line);

static GCodeState_t state = {
    .x = 0.0f,
    .y = 0.0f,
    .z = 0.0f,
    .feedrate = DEFAULT_FEEDRATE_MM_MIN,
    .spindle_speed = 1000.0f,
    .spindle_on = false,
    .is_relative = false
};

void ginterpreter_set_position(float x, float y, float z) {
    state.x = x;
    state.y = y;
    state.z = z;
}

static void prvSendRealtimeStatus(void) {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    stepper_get_position(&x, &y, &z);

    int32_t x_int = (int32_t)x;
    int32_t x_dec = (int32_t)(fabsf(x - (float)x_int) * 1000.0f + 0.5f);
    if (x_dec >= 1000) { x_dec = 0; if (x >= 0.0f) x_int++; else x_int--; }

    int32_t y_int = (int32_t)y;
    int32_t y_dec = (int32_t)(fabsf(y - (float)y_int) * 1000.0f + 0.5f);
    if (y_dec >= 1000) { y_dec = 0; if (y >= 0.0f) y_int++; else y_int--; }

    int32_t z_int = (int32_t)z;
    int32_t z_dec = (int32_t)(fabsf(z - (float)z_int) * 1000.0f + 0.5f);
    if (z_dec >= 1000) { z_dec = 0; if (z >= 0.0f) z_int++; else z_int--; }

    uint8_t limits = limits_get_state();
    char pn_buf[8] = "";
    if (limits != 0) {
        int idx = 0;
        pn_buf[idx++] = '|';
        pn_buf[idx++] = 'P';
        pn_buf[idx++] = 'n';
        pn_buf[idx++] = ':';
        if (limits & (1 << 0)) pn_buf[idx++] = 'X';
        if (limits & (1 << 1)) pn_buf[idx++] = 'Y';
        if (limits & (1 << 2)) pn_buf[idx++] = 'Z';
        pn_buf[idx] = '\0';
    }

    char buf[96];
    snprintf(buf, sizeof(buf), "<%s|MPos:%s%ld.%03ld,%s%ld.%03ld,%s%ld.%03ld|FS:%lu,%u%s>\r\n",
             cnc_get_state_str(),
             (x < 0.0f && x_int == 0) ? "-" : "", (long)x_int, (long)x_dec,
             (y < 0.0f && y_int == 0) ? "-" : "", (long)y_int, (long)y_dec,
             (z < 0.0f && z_int == 0) ? "-" : "", (long)z_int, (long)z_dec,
             (unsigned long)(stepper_get_feedrate() + 0.5f),
             (unsigned int)spindle_get_speed(),
             pn_buf);

    ioman_send_msg(buf);
}

static void prvProcessGCodeLine(const char *line) {
    const char *ptr = line;
    MotionCommand_t cmd = {0};
    bool has_motion = false;
    bool is_realtime_query = false;
    float target_x = state.x;
    float target_y = state.y;
    float target_z = state.z;

    while (*ptr != '\0') {
        while (*ptr == ' ' || *ptr == '\t') ptr++;
        if (*ptr == '\0' || *ptr == ';') break; /* Comentario de fin de línea */

        char letter = toupper((unsigned char)*ptr++);
        char *endptr = NULL;
        float value = strtof(ptr, &endptr);
        if (ptr == endptr && letter != 'M' && letter != 'G' && letter != '?' && letter != '$') {
            ptr++;
            continue;
        }
        ptr = endptr;

        switch (letter) {
            case '?': {
                is_realtime_query = true;
                prvSendRealtimeStatus();
                break;
            }

            case 'G': {
                int g_num = (int)value;
                if (g_num == 0) {
                    cmd.type = MOTION_CMD_MOVE_RAPID;
                    has_motion = true;
                } else if (g_num == 1) {
                    cmd.type = MOTION_CMD_MOVE_LINEAR;
                    has_motion = true;
                } else if (g_num == 28) {
                    cmd.type = MOTION_CMD_HOMING;
                    has_motion = true;
                } else if (g_num == 90) {
                    state.is_relative = false;
                } else if (g_num == 91) {
                    state.is_relative = true;
                }
                break;
            }

            case 'M': {
                int m_num = (int)value;
                if (m_num == 3) {
                    cmd.type = MOTION_CMD_SPINDLE;
                    state.spindle_on = true;
                    cmd.spindle_on = true;
                    cmd.spindle_speed = (uint16_t)state.spindle_speed;
                    has_motion = true;
                } else if (m_num == 5) {
                    cmd.type = MOTION_CMD_SPINDLE;
                    state.spindle_on = false;
                    cmd.spindle_on = false;
                    cmd.spindle_speed = 0;
                    has_motion = true;
                } else if (m_num == 18 || m_num == 84) {
                    cmd.type = MOTION_CMD_MOTORS_ENABLE;
                    cmd.motors_enable = false;
                    has_motion = true;
                } else if (m_num == 17) {
                    cmd.type = MOTION_CMD_MOTORS_ENABLE;
                    cmd.motors_enable = true;
                    has_motion = true;
                }
                break;
            }

            case 'S': {
                if (value >= 0.0f) {
                    state.spindle_speed = value;
                    if (cmd.type == MOTION_CMD_SPINDLE || state.spindle_on) {
                        cmd.type = MOTION_CMD_SPINDLE;
                        cmd.spindle_on = state.spindle_on;
                        cmd.spindle_speed = (uint16_t)state.spindle_speed;
                        has_motion = true;
                    }
                }
                break;
            }

            case 'X':
                target_x = state.is_relative ? (state.x + value) : value;
                has_motion = true;
                break;

            case 'Y':
                target_y = state.is_relative ? (state.y + value) : value;
                has_motion = true;
                break;

            case 'Z':
                target_z = state.is_relative ? (state.z + value) : value;
                has_motion = true;
                break;

            case 'F':
                if (value > 0.0f) {
                    state.feedrate = value;
                }
                break;

            default:
                break;
        }
    }

    if (has_motion) {
        if (cmd.type == MOTION_CMD_NONE) {
            cmd.type = MOTION_CMD_MOVE_LINEAR; /* Por defecto G1 */
        }

        cmd.x_mm = target_x;
        cmd.y_mm = target_y;
        cmd.z_mm = target_z;
        cmd.feedrate_mm_min = state.feedrate;
        cmd.is_relative = false;

        if (xMotionQueue != NULL) {
            xQueueSend(xMotionQueue, &cmd, portMAX_DELAY);
        }

        if (cmd.type == MOTION_CMD_MOVE_LINEAR || cmd.type == MOTION_CMD_MOVE_RAPID) {
            state.x = target_x;
            state.y = target_y;
            state.z = target_z;
        }
    }

    if (!is_realtime_query) {
        ioman_send_msg("ok\r\n");
    }
}

void vGInterpreter(void *pvParameters) {
    (void)pvParameters;
    GCodeLine_t line;

    while (1) {
        if (xGCodeLineQueue != NULL) {
            if (xQueueReceive(xGCodeLineQueue, &line, portMAX_DELAY) == pdPASS) {
                prvProcessGCodeLine(line.text);
            }
        }
    }
}
