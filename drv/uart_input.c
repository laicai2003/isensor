#include <stdio.h>
#include "driver/uart.h"
#include "string.h"
#include "inc/imu_config.h"

/* ==================== 等待用户输入 ==================== */
void wait_for_enter(void) {
    uint8_t ch;
    int bytes_read;
    printf(">>> Press ENTER to continue...\n");
    while (1) {
        bytes_read = uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(50));
        if (bytes_read > 0 && (ch == '\r' || ch == '\n')) {
            printf("\n");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ==================== UART 初始化 ==================== */
void uart_init(void) {
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, UART_TXD_PIN, UART_RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}
