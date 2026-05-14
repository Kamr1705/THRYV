#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "UART_TX";

void app_main(void) {
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(UART_NUM_0, &uart_config);
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);

    uint8_t sensor_data[] = {06, 17, 30, 5, 27};
    uint8_t start = 'S';

    while (1) {
        uart_write_bytes(UART_NUM_0, &start, 1);
        uart_write_bytes(UART_NUM_0, (uint8_t *)sensor_data, 5);

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}