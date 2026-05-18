#include <stdio.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#define SDA_PIN                 7
#define SCL_PIN                 6
#define I2C_FREQ                100000
#define LSM_ADDR                0x6A
#define WHO_AM_I_VAL            0x6C

#define REG_WHO_AM_I            0x0F
#define REG_CTRL1_XL            0x10
#define REG_CTRL2_G             0x11
#define REG_OUTX_L_G            0x22
#define REG_OUTX_L_A            0x28

#define GYRO_SENSITIVITY        0.061f
#define ACCEL_SENSITIVITY       0.061f

#define SEND_ACCEL_DATA

static const char *TAG = "LSM6DSO";

static i2c_master_bus_handle_t  bus_handle;
static i2c_master_dev_handle_t  dev_handle;
static uint8_t s_read_buf[6];

static float gyro_offset_x = 0.0f, gyro_offset_y = 0.0f, gyro_offset_z = 0.0f;
static float accel_offset_x = 0.0f, accel_offset_y = 0.0f, accel_offset_z = 0.0f;

#if defined SEND_ACCEL_DATA
int test = 0;
#endif




typedef enum {
    ACCEL_ONLY = 1,
    MODE_BOTH = 2
} sensor_mode_t;



sensor_mode_t current_mode = MODE_BOTH;



static esp_err_t i2c_master_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_PIN,
        .scl_io_num = SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = LSM_ADDR,
        .scl_speed_hz = I2C_FREQ,
    };
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
}

static esp_err_t i2c_write_reg(uint8_t reg, uint8_t data) {
    uint8_t write_buf[2] = {reg, data};
    return i2c_master_transmit(dev_handle, write_buf, 2, pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read_reg(uint8_t reg, uint8_t *buf, size_t len) {
    return i2c_master_transmit_receive(dev_handle, &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

static esp_err_t lsm6dso_init(void) {
    uint8_t who_am_i;
    ESP_ERROR_CHECK(i2c_read_reg(REG_WHO_AM_I, &who_am_i, 1));
    if (who_am_i != WHO_AM_I_VAL) return ESP_ERR_NOT_FOUND;

    // 416 Hz ODR
    ESP_ERROR_CHECK(i2c_write_reg(REG_CTRL1_XL, 0x60));
    ESP_ERROR_CHECK(i2c_write_reg(REG_CTRL2_G, 0x60));
    return ESP_OK;
}

static esp_err_t read_gyro(int16_t *x, int16_t *y, int16_t *z) {
    esp_err_t err = i2c_read_reg(REG_OUTX_L_G, s_read_buf, 6);
    if (err == ESP_OK) {
        *x = (int16_t)((s_read_buf[1] << 8) | s_read_buf[0]);
        *y = (int16_t)((s_read_buf[3] << 8) | s_read_buf[2]);
        *z = (int16_t)((s_read_buf[5] << 8) | s_read_buf[4]);
    }
    return err;
}

static esp_err_t read_accel(int16_t *x, int16_t *y, int16_t *z) {
    esp_err_t err = i2c_read_reg(REG_OUTX_L_A, s_read_buf, 6);
    if (err == ESP_OK) {
        *x = (int16_t)((s_read_buf[1] << 8) | s_read_buf[0]);
        *y = (int16_t)((s_read_buf[3] << 8) | s_read_buf[2]);
        *z = (int16_t)((s_read_buf[5] << 8) | s_read_buf[4]);
    }
    return err;
}

static void calibrate_imu(void) {
    int16_t rx, ry, rz;
    float gsum_x = 0, gsum_y = 0, gsum_z = 0, asum_x = 0, asum_y = 0, asum_z = 0;
    int samples = 50;

    ESP_LOGI(TAG, "Calibrating");
    for (int i = 0; i < samples; i++) {
        if (read_gyro(&rx, &ry, &rz) == ESP_OK) {
            gsum_x += (float)rx * GYRO_SENSITIVITY / 1000.0f;
            gsum_y += (float)ry * GYRO_SENSITIVITY / 1000.0f;
            gsum_z += (float)rz * GYRO_SENSITIVITY / 1000.0f;
        }
        if (read_accel(&rx, &ry, &rz) == ESP_OK) {
            asum_x += (float)rx * ACCEL_SENSITIVITY / 1000.0f;
            asum_y += (float)ry * ACCEL_SENSITIVITY / 1000.0f;
            asum_z += (float)rz * ACCEL_SENSITIVITY / 1000.0f;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    gyro_offset_x = gsum_x / samples;
    gyro_offset_y = gsum_y / samples;
    gyro_offset_z = gsum_z / samples;
    accel_offset_x = asum_x / samples;
    accel_offset_y = asum_y / samples;
    accel_offset_z = (asum_z / samples) - 1.0f;
}

void app_main(void) {
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM_0, &uart_config);
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);

    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(lsm6dso_init());
    calibrate_imu();

    uint8_t buf[30];
    int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;

    while (1) {
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);

        if (current_mode == ACCEL_ONLY) {
            if (read_accel(&ax_raw, &ay_raw, &az_raw) == ESP_OK) {
                float ax = (float)ax_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_x;
                float ay = (float)ay_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_y;
                float az = (float)az_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_z;

                ESP_LOGI(TAG, "Mode: ACCEL | T: %lu | X: %.2f Y: %.2f Z: %.2f", now, ax, ay, az);

                buf[0] = 0xA1;
                memcpy(&buf[1], &now, 4);
                memcpy(&buf[5], &ax, 4);
                memcpy(&buf[9], &ay, 4);
                memcpy(&buf[13], &az, 4);
                uart_write_bytes(UART_NUM_0, (const char*)buf, 17);
            }
        } 
        else if (current_mode == MODE_BOTH) {
            if (read_accel(&ax_raw, &ay_raw, &az_raw) == ESP_OK && 
                read_gyro(&gx_raw, &gy_raw, &gz_raw) == ESP_OK) {
                
                float ax = (float)ax_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_x;
                float ay = (float)ay_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_y;
                float az = (float)az_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_z;
                
                float gx = (float)gx_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_x;
                float gy = (float)gy_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_y;
                float gz = (float)gz_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_z;

                ESP_LOGI(TAG, "Mode: BOTH | T: %lu | Accel X: %.2f | Gyro X: %.2f", now, ax, gx);

                buf[0] = 0xA2;
                memcpy(&buf[1],&now,4);
                memcpy(&buf[5],&ax,4);
                memcpy(&buf[9],&ay,4);
                memcpy(&buf[13],&az,4);
                memcpy(&buf[17],&gx,4);
                memcpy(&buf[21],&gy,4);
                memcpy(&buf[25],&gz,4);
                uart_write_bytes(UART_NUM_0, (const char*)buf, 29);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}