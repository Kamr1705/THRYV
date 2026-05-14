#include <stdio.h>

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

static void tap_detection_task(void *arg)
{
    uint8_t tap_src;
    ESP_LOGI(TAG, "tap!");

    while (1) {
        if (i2c_read_reg(REG_TAP_SRC, &tap_src, 1) == ESP_OK) {

            if (tap_src & TAP_IA_MASK) {

                const char *tap_type = "UNKNOWN";
                if      (tap_src & SINGLE_TAP_MASK) tap_type = "SINGLE";
                else if (tap_src & DOUBLE_TAP_MASK) tap_type = "DOUBLE";

                const char *axis = "?";
                if      (tap_src & X_TAP_MASK) axis = "X";
                else if (tap_src & Y_TAP_MASK) axis = "Y";
                else if (tap_src & Z_TAP_MASK) axis = "Z";

                const char *sign = (tap_src & TAP_SIGN_MASK) ? "negative" : "positive";

                    ESP_LOGI(TAG, " %s TAP on %s-axis (%s direction)",
                         tap_type, axis, sign);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5)); 
    }
}


void app_main(void)
{
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_ERROR_CHECK(lsm6dso_init());     // ODR=833 Hz, FS=±2g
    ESP_ERROR_CHECK(lsm6dso_tap_init()); // configure tap registers

    xTaskCreatePinnedToCore(tap_detection_task, "tap_task",
                        2048, NULL, 5, NULL, 0);  
}