#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>        // memcpy
#include "driver/uart.h"   // uart_*
#include "esp_timer.h"     // esp_timer_get_time()

static i2c_master_bus_handle_t  bus_handle;
static i2c_master_dev_handle_t  dev_handle;

#define SDA_PIN                 7
#define SCL_PIN                 6
#define I2C_FREQ                100000

#define LSM_ADDR                0x6A
#define WHO_AM_I_VAL            0x6C

#define REG_WHO_AM_I            0x0F
#define REG_CTRL1_XL            0x10   // Accelerometer control
#define REG_CTRL2_G             0x11   // Gyroscope control
#define REG_OUTX_L_G            0x22   // Gyroscope output
#define REG_OUTX_L_A            0x28   // Accelerometer output

#define GYRO_SENSITIVITY        0.061f   // mdps/LSB for ±250 dps
#define ACCEL_SENSITIVITY       0.061f   // mg/LSB for ±2g

static const char *TAG = "LSM6DSO";

static uint8_t s_write_buf[2];
static uint8_t s_reg_buf;
static uint8_t s_read_buf[6];

// Gyroscope offsets (dps)
static float gyro_offset_x = 0.0f;
static float gyro_offset_y = 0.0f;
static float gyro_offset_z = 0.0f;

// Accelerometer offsets (g)
static float accel_offset_x = 0.0f;
static float accel_offset_y = 0.0f;
static float accel_offset_z = 0.0f;


static esp_err_t i2c_master_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port             = I2C_NUM_0,
        .sda_io_num           = SDA_PIN,
        .scl_io_num           = SCL_PIN,
        .clk_source           = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt    = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle);
    if (err != ESP_OK) return err;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = LSM_ADDR,
        .scl_speed_hz    = I2C_FREQ,
    };
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
}

static esp_err_t i2c_write_reg(uint8_t reg, uint8_t data)
{
    s_write_buf[0] = reg;
    s_write_buf[1] = data;
    return i2c_master_transmit(dev_handle, s_write_buf, 2, pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read_reg(uint8_t reg, uint8_t *buf, size_t len)
{
    s_reg_buf = reg;
    return i2c_master_transmit_receive(dev_handle, &s_reg_buf, 1, buf, len, pdMS_TO_TICKS(100));
}


static esp_err_t lsm6dso_init(void)
{
    esp_err_t err = i2c_read_reg(REG_WHO_AM_I, s_read_buf, 1);
    if (err != ESP_OK) return err;
    if (s_read_buf[0] != WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: 0x%02X", s_read_buf[0]);
        return ESP_ERR_NOT_FOUND;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    // Accelerometer: 416 Hz, ±2g
    err = i2c_write_reg(REG_CTRL1_XL, 0x60);
    if (err != ESP_OK) return err;

    // Gyroscope: 416 Hz, ±250 dps
    err = i2c_write_reg(REG_CTRL2_G, 0x60);
    return err;
}


static esp_err_t read_gyro(int16_t *x, int16_t *y, int16_t *z)
{
    esp_err_t err = i2c_read_reg(REG_OUTX_L_G, s_read_buf, 6);
    if (err != ESP_OK) return err;

    *x = (int16_t)((s_read_buf[1] << 8) | s_read_buf[0]);
    *y = (int16_t)((s_read_buf[3] << 8) | s_read_buf[2]);
    *z = (int16_t)((s_read_buf[5] << 8) | s_read_buf[4]);
    return ESP_OK;
}

static esp_err_t read_accel(int16_t *x, int16_t *y, int16_t *z)
{
    esp_err_t err = i2c_read_reg(REG_OUTX_L_A, s_read_buf, 6);
    if (err != ESP_OK) return err;

    *x = (int16_t)((s_read_buf[1] << 8) | s_read_buf[0]);
    *y = (int16_t)((s_read_buf[3] << 8) | s_read_buf[2]);
    *z = (int16_t)((s_read_buf[5] << 8) | s_read_buf[4]);
    return ESP_OK;
}


static void calibrate_imu(void)
{
    int16_t rx, ry, rz;
    float gsum_x = 0, gsum_y = 0, gsum_z = 0;
    float asum_x = 0, asum_y = 0, asum_z = 0;
    int samples = 50;
    int gcount = 0, acount = 0;

    for (int i = 0; i < 5; i++) {
        read_gyro(&rx, &ry, &rz);
        read_accel(&rx, &ry, &rz);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    ESP_LOGI(TAG, "Calibration");

    for (int i = 0; i < samples; i++) {

        // Gyro
        if (read_gyro(&rx, &ry, &rz) == ESP_OK) {
            gsum_x += (float)rx * GYRO_SENSITIVITY / 1000.0f;
            gsum_y += (float)ry * GYRO_SENSITIVITY / 1000.0f;
            gsum_z += (float)rz * GYRO_SENSITIVITY / 1000.0f;
            gcount++;
        }

        // Accel
        if (read_accel(&rx, &ry, &rz) == ESP_OK) {
            asum_x += (float)rx * ACCEL_SENSITIVITY / 1000.0f;
            asum_y += (float)ry * ACCEL_SENSITIVITY / 1000.0f;
            asum_z += (float)rz * ACCEL_SENSITIVITY / 1000.0f;
            acount++;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (gcount == 0 || acount == 0) {
        ESP_LOGE(TAG, "Calibration failed");
        return;
    }

    gyro_offset_x = gsum_x / gcount;
    gyro_offset_y = gsum_y / gcount;
    gyro_offset_z = gsum_z / gcount;

    accel_offset_x = asum_x / acount;
    accel_offset_y = asum_y / acount;
    accel_offset_z = (asum_z / acount) - 1.0f; 

    ESP_LOGI(TAG, "Gyro  Offsets: X:%.3f Y:%.3f Z:%.3f (dps)",
             gyro_offset_x, gyro_offset_y, gyro_offset_z);
    ESP_LOGI(TAG, "Accel Offsets: X:%.3f Y:%.3f Z:%.3f (g)",
             accel_offset_x, accel_offset_y, accel_offset_z);
}

void app_main(void)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0));

    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(lsm6dso_init());
    calibrate_imu();

    int16_t raw_x, raw_y, raw_z;
    uint8_t buf[30];  
    buf[0]  = 0xAA;  
    int count = 0;

while (1) {
        int16_t ax_raw, ay_raw, az_raw;
        int16_t gx_raw, gy_raw, gz_raw;

        if (read_accel(&ax_raw, &ay_raw, &az_raw) == ESP_OK && 
            read_gyro(&gx_raw, &gy_raw, &gz_raw) == ESP_OK) {
            
            uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
            float ax = (float)ax_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_x;
            float ay = (float)ay_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_y;
            float az = (float)az_raw * ACCEL_SENSITIVITY / 1000.0f - accel_offset_z;
            float gx = (float)gx_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_x;
            float gy = (float)gy_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_y;
            float gz = (float)gz_raw * GYRO_SENSITIVITY / 1000.0f - gyro_offset_z;
            buf[0] = 0xAA; 
            memcpy(&buf[1],  &now, 4);
            memcpy(&buf[5],  &ax,  4);
            memcpy(&buf[9],  &ay,  4);
            memcpy(&buf[13], &az,  4);
            memcpy(&buf[17], &gx,  4);
            memcpy(&buf[21], &gy,  4);
            memcpy(&buf[25], &gz,  4);
            uart_write_bytes(UART_NUM_0, buf, 29);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}