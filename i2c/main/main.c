#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SDA_PIN         7
#define SCL_PIN         6
#define I2C_FREQ        100000

#define LSM_ADDR_A      0x6A
#define LSM_ADDR_B      0x6B

#define WHO_AM_I_REG    0x0F
#define WHO_AM_I_VAL    0x6C

static const char *TAG = "LSM_PROBE";

static i2c_master_bus_handle_t bus_handle;

static void i2c_init(void) {
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));
}

static i2c_master_dev_handle_t i2c_add_device(uint8_t addr) {
    i2c_device_config_t dev_cfg = {
        .device_address = addr,
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .scl_speed_hz = I2C_FREQ,
    };
    i2c_master_dev_handle_t dev_handle;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle));
    return dev_handle;
}

static void lsm_probe(uint8_t addr) {
    i2c_master_dev_handle_t dev = i2c_add_device(addr);

    uint8_t reg = WHO_AM_I_REG;
    uint8_t id  = 0;

    esp_err_t ret = i2c_master_transmit_receive(dev, &reg, 1, &id, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Communication failed with 0x%02X", addr);
        return;
    }

    if (id == WHO_AM_I_VAL) {
        ESP_LOGI(TAG, "0x%02X -> WHO_AM_I = 0x%02X OK", addr, id);
    } else {
        ESP_LOGE(TAG, "0x%02X -> Wrong ID: 0x%02X", addr, id);
    }
}


void app_main(void) {
    i2c_init();
    lsm_probe(LSM_ADDR_A);
    lsm_probe(LSM_ADDR_B);
}


/*
    esp_err_t ret = i2c_master_transmit(dev, &reg, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Write failed to 0x%02X", addr);
        return;
    }

    ret = i2c_master_receive(dev, &id, 1, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Read failed from 0x%02X", addr);
        return;
    }

*/

