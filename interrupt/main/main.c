#include "sdkconfig.h" 
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#define INPUT_PIN   21        
#define OUTPUT_PIN  22       
#define HIGH_PIN    18        
#define LOW_PIN     19        
#define BOOT_PIN    0     

static void IRAM_ATTR boot_isr_handler(void *arg) {
    int boot  = gpio_get_level(BOOT_PIN);
    int input = gpio_get_level(INPUT_PIN);
    if (boot == 0) {                        
        gpio_set_level(OUTPUT_PIN, !input);
    } else {                               
        gpio_set_level(OUTPUT_PIN, input);
    }
}  
void app_main(void) {

    // input
    gpio_config_t input_conf;
    input_conf.intr_type    = GPIO_INTR_DISABLE;
    input_conf.mode         = GPIO_MODE_INPUT;        
    input_conf.pin_bit_mask = (1ULL << INPUT_PIN);
    input_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;   
    input_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&input_conf);

    // output
    gpio_config_t output_conf;
    output_conf.intr_type    = GPIO_INTR_DISABLE;
    output_conf.mode         = GPIO_MODE_OUTPUT;     
    output_conf.pin_bit_mask = (1ULL << OUTPUT_PIN) | (1ULL << HIGH_PIN) | (1ULL << LOW_PIN);
    output_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    output_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&output_conf);

    // boot
    gpio_config_t boot_conf;
    boot_conf.intr_type    = GPIO_INTR_ANYEDGE;
    boot_conf.mode         = GPIO_MODE_INPUT;
    boot_conf.pin_bit_mask = (1ULL << BOOT_PIN);
    boot_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    boot_conf.pull_up_en   = GPIO_PULLUP_ENABLE;     
    gpio_config(&boot_conf);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(BOOT_PIN, boot_isr_handler, NULL);

    gpio_set_level(HIGH_PIN, 1);
    gpio_set_level(LOW_PIN,  0);

    while (1) {
        if (gpio_get_level(BOOT_PIN) == 1) {        
            gpio_set_level(OUTPUT_PIN, gpio_get_level(INPUT_PIN));
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}