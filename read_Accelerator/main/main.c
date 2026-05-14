#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static i2c_master_bus_handle_t  bus_handle;
static i2c_master_dev_handle_t  dev_handle;

#define SDA_PIN             7
#define SCL_PIN             6
#define I2C_FREQ            100000

#define LSM_ADDR            0x6A
#define WHO_AM_I_VAL        0x6C

#define REG_WHO_AM_I        0x0F
#define REG_CTRL1_XL        0x10
#define REG_OUTX_L_A        0x28

#define SENSITIVITY      0.061f        

static const char *TAG = "LSM6DSO";

static uint8_t s_write_buf[2];    
static uint8_t s_reg_buf;          
static uint8_t s_read_buf[6];       

static float offset_x = 0.0f;
static float offset_y = 0.0f;
static float offset_z = 0.0f;

static esp_err_t i2c_master_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = SDA_PIN,
        .scl_io_num        = SCL_PIN,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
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
    if (s_read_buf[0] != WHO_AM_I_VAL) return ESP_ERR_NOT_FOUND;

    vTaskDelay(pdMS_TO_TICKS(10));    
    err = i2c_write_reg(REG_CTRL1_XL, 0x60); // 416Hz, 2g
    return err;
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

void calibrate_imu(void)
{
    int16_t rx, ry, rz;
    float sum_x = 0, sum_y = 0, sum_z = 0;
    int samples = 50;

    ESP_LOGI(TAG, "Performing calibration, keep still");

    for (int i = 0; i < samples; i++) {
        if (read_accel(&rx, &ry, &rz) == ESP_OK) {
            sum_x += (float)(rx * SENSITIVITY) / 1000.0f;
            sum_y += (float)(ry * SENSITIVITY) / 1000.0f;
            sum_z += (float)(rz * SENSITIVITY) / 1000.0f;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    offset_x = sum_x / samples;      
    offset_y = sum_y / samples;      
    offset_z = (sum_z / samples) - 1.0f; 

    ESP_LOGI(TAG, "Calibration Done! Offsets : X:%.3f Y:%.3f Z:%.3f", offset_x, offset_y, offset_z);
}

void app_main(void)
{
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(lsm6dso_init());

    calibrate_imu();

    int16_t raw_x, raw_y, raw_z;

    while (1) {
        esp_err_t err = read_accel(&raw_x, &raw_y, &raw_z);
        if (err == ESP_OK) {
            float ax = ((float)(raw_x * SENSITIVITY) / 1000.0f) ;
            float ax_f = ax - offset_x;
            float ay = ((float)(raw_y * SENSITIVITY) / 1000.0f);
            float ay_f = ay - offset_y;
            float az = ((float)(raw_z * SENSITIVITY) / 1000.0f);
            float az_f = az - offset_z;

            ESP_LOGI(TAG, "X: %.3f ,  Y: %.3f  Z: %.3f ", ax_f, ay_f, az_f);
        } else {
            ESP_LOGE(TAG, "Read error: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}