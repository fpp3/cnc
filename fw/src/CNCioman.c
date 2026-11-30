#include "CNCioman.h"
#include "drivers/uart.h"
#include <string.h>

void ioman_send_msg(const char *msg) {
    if (xTxMsgQueue == NULL || msg == NULL) {
        return;
    }
    IOMsg_t tx;
    strncpy(tx.text, msg, sizeof(tx.text) - 1);
    tx.text[sizeof(tx.text) - 1] = '\0';
    xQueueSend(xTxMsgQueue, &tx, portMAX_DELAY);
}

void vIOManager(void *pvParameters) {
    (void)pvParameters;

    GCodeLine_t incoming_line;
    uint8_t idx = 0;
    char c = 0;
    IOMsg_t tx_msg;

    uart_puts("\r\nBasic GRBL Interpreter\r\n");

    while (1) {
        // Enviar todos los mensajes de la cola
        while (xTxMsgQueue != NULL && xQueueReceive(xTxMsgQueue, &tx_msg, 0) == pdPASS) {
            uart_puts(tx_msg.text);
        }

        if (uart_getc(&c, pdMS_TO_TICKS(2))) {
            if (c == '?') {
                GCodeLine_t rt_cmd;
                rt_cmd.text[0] = '?';
                rt_cmd.text[1] = '\0';
                if (xGCodeLineQueue != NULL) {
                    xQueueSend(xGCodeLineQueue, &rt_cmd, portMAX_DELAY);
                }
            } else if (c == '\r' || c == '\n') {
                if (idx > 0) {
                    incoming_line.text[idx] = '\0';
                    idx = 0;

                    if (xGCodeLineQueue != NULL) {
                        xQueueSend(xGCodeLineQueue, &incoming_line, portMAX_DELAY);
                    }
                }
            } else if (c >= 32 && c <= 126) { // Limita a ascii imprimibles
                if (idx < (GCODE_LINE_MAX_LEN - 1)) {
                    incoming_line.text[idx++] = c;
                }
            }
        }
    }
}
