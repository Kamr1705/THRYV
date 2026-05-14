#include <stdio.h>
#include "driver/gpio.h"               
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
#define INT1_PIN            4  
#define WHO_AM_I_VAL        0x6C
#define REG_WHO_AM_I        0x0F
#define REG_CTRL1_XL        0x10
#define REG_OUTX_L_A        0x28
#define SENSITIVITY         0.061f

#define REG_TAP_CFG0    0x56
#define VAL_TAP_CFG0    0b00001110  // [7:4] reserved = 0, [4] LIR = 0  (pulse mode), [3] TAP_Z_EN  = 1, [1]TAP_X_EN  = 1, [0]reserved  = 0

#define REG_TAP_CFG1    0x57
#define VAL_TAP_CFG1    0b00001001  // [7:5] TAP_PRIORITY = 000  (X > Y > Z), [4:0] TAP_THS_X = 01001 = 9 ( 9 x 62.5mg = 562.5mg threshold )

#define REG_TAP_CFG2    0x58
#define VAL_TAP_CFG2    0b10001001  // [7] INTERRUPTS_ENABLE = 1 , [6:5] reserved = 00, [4:0] TAP_THS_Y = 01001 = 9 (9 x 62.5mg = 562.5mg )

#define REG_TAP_THS_6D  0x59
#define VAL_TAP_THS_6D  0b00001001  // [4:0] TAP_THS_Z = 01001 = 9 , 9 x 62.5mg = 562.5mg threshold

#define REG_INT_DUR2    0x5A
#define VAL_INT_DUR2    0b00000110  // [7:4] DUR   = 0000  (default 16/ODR = 38.4ms, double-tap only)
                                    // [3:2] QUIET = 01    (1 x 4/ODR = 9.6ms pulse width)
                                    // [1:0] SHOCK = 10    (2 x 8/ODR = 38.5ms max tap duration)

#define REG_WAKE_UP_THS 0x5B
#define VAL_WAKE_UP_THS 0b00000000  // [7]SINGLE_DOUBLE_TAP = 0  (single-tap only)
                                    // [6]SLEEP_ON          = 0  (sleep off)
                                    // [5:0] WK_THS         = 0  (wake-up unused)

#define REG_MD1_CFG     0x5E
#define VAL_MD1_CFG     0b01000000  // [6]   INT1_SINGLE_TAP  = 1  (routed to INT1)

#define REG_TAP_SRC     0x1C        // READ ONLY
                                    // [7]   reserved    = 0
                                    // [6]   TAP_IA      = 1  (any tap detected)
                                    // [5]   SINGLE_TAP  = 1  (single tap detected)
                                    // [4]   DOUBLE_TAP  = 1  (double tap detected)
                                    // [3]   TAP_SIGN    = 0/1 (0=positive, 1=negative)
                                    // [2]   X_TAP       = 1  (tap on X axis)
                                    // [1]   Y_TAP       = 1  (tap on Y axis)
                                    // [0]   Z_TAP       = 1  (tap on Z axis)

#define TAP_IA_MASK         (1 << 6)  
#define SINGLE_TAP_MASK     (1 << 5)  
#define DOUBLE_TAP_MASK     (1 << 4)  
#define TAP_SIGN_MASK       (1 << 3)  
#define X_TAP_MASK          (1 << 2)
#define Y_TAP_MASK          (1 << 1)
#define Z_TAP_MASK          (1 << 0)

static TaskHandle_t tap_handler_task_handle = NULL; // always declre it globally
static TaskHandle_t accel_handle = NULL;

static const char *TAG = "LSM6DSO";

static uint8_t s_write_buf[2];
static uint8_t s_reg_buf;
static uint8_t s_read_buf[6];

static float offset_x = 0.0f;
static float offset_y = 0.0f;
static float offset_z = 0.0f;

//same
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
    return i2c_master_transmit_receive(dev_handle, &s_reg_buf, 1,
                                       buf, len, pdMS_TO_TICKS(100));
}

//same
static esp_err_t lsm6dso_init(void)
{
    esp_err_t err = i2c_read_reg(REG_WHO_AM_I, s_read_buf, 1);
    if (err != ESP_OK) return err;
    if (s_read_buf[0] != WHO_AM_I_VAL) return ESP_ERR_NOT_FOUND;

    vTaskDelay(pdMS_TO_TICKS(10));

    // Bits[7:4]=0111 (833 Hz), Bits[3:2]=00 (±2g)
    return i2c_write_reg(REG_CTRL1_XL, 0x70);
}


static esp_err_t lsm6dso_tap_init(void)
{
    esp_err_t err;
    err = i2c_write_reg(REG_TAP_CFG0, VAL_TAP_CFG0);  
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_TAP_CFG1, VAL_TAP_CFG1);
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_TAP_CFG2, VAL_TAP_CFG2);
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_TAP_THS_6D, VAL_TAP_THS_6D);
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_INT_DUR2, VAL_INT_DUR2);
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_WAKE_UP_THS, VAL_WAKE_UP_THS);
    if (err != ESP_OK) return err;
    err = i2c_write_reg(REG_MD1_CFG, VAL_MD1_CFG);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "Tap detection initialised");
    return ESP_OK;
}


static void tap_isr_handler(void *arg) {
    vTaskGenericNotifyGiveFromISR(tap_handler_task_handle, 0, false);
}  


static void tap_handler_task(void *arg)
{
    uint8_t tap_src;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
/*
pdTRUE  → reset counter to 0 after receiving
pdFALSE → decrement counter by 1 - for double tap check?
portMax_Delay = no timeout, infinite loop
*/       


        if (i2c_read_reg(REG_TAP_SRC, &tap_src, 1) == ESP_OK) {
            if (tap_src & TAP_IA_MASK) {

                const char *tap_type = "UNKNOWN";
                if (tap_src & SINGLE_TAP_MASK) tap_type = "SINGLE";
                else if (tap_src & DOUBLE_TAP_MASK) tap_type = "DOUBLE";

                const char *axis = "?";
                if      (tap_src & X_TAP_MASK) axis = "X";
                else if (tap_src & Y_TAP_MASK) axis = "Y";
                else if (tap_src & Z_TAP_MASK) axis = "Z";

                const char *sign = (tap_src & TAP_SIGN_MASK) ? "negative" : "positive";

                ESP_LOGI(TAG, "%s TAP on %s-axis (%s direction)",
                         tap_type, axis, sign);
            }
        }
    }
}
static void tap_interrupt_init(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << INT1_PIN), 
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, 
        .intr_type    = GPIO_INTR_POSEDGE,   
    };
    gpio_config(&io_cfg);

    gpio_install_isr_service(0);                            
    gpio_isr_handler_add(INT1_PIN, tap_isr_handler, NULL);   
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
    vTaskDelay(pdMS_TO_TICKS(100));
}

static void accel_task(void *arg)
{
    int16_t raw_x, raw_y, raw_z;

    while (1) {
        esp_err_t err = read_accel(&raw_x, &raw_y, &raw_z);
        if (err == ESP_OK) {
            float ax_f = (raw_x * SENSITIVITY / 1000.0f) - offset_x;
            float ay_f = (raw_y * SENSITIVITY / 1000.0f) - offset_y;
            float az_f = (raw_z * SENSITIVITY / 1000.0f) - offset_z;
            ESP_LOGI(TAG, "X: %.3f  Y: %.3f  Z: %.3f", ax_f, ay_f, az_f);
        } else {
            ESP_LOGE(TAG, "Read error: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

}
void app_main(void)
{
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(lsm6dso_init());
    ESP_ERROR_CHECK(lsm6dso_tap_init());

    calibrate_imu();

    xTaskCreate(tap_handler_task, "tap_handler", 2048, NULL, 6, &tap_handler_task_handle);

    tap_interrupt_init();

    xTaskCreate(accel_task, "accel_task", 2048, NULL, 5, &accel_handle);
}