#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "sdkconfig.h" 

#define INPUT_PIN   21        
#define OUTPUT_PIN  22       
#define HIGH_PIN    18       
#define LOW_PIN     19      

void app_main(void) {

    // input config
    gpio_config_t input_conf;
    input_conf.intr_type    = GPIO_INTR_DISABLE;
    input_conf.mode         = GPIO_MODE_INPUT;        
    input_conf.pin_bit_mask = (1ULL << INPUT_PIN);
    input_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;   
    input_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&input_conf);

    // output config
    gpio_config_t output_conf;
    output_conf.intr_type    = GPIO_INTR_DISABLE;
    output_conf.mode         = GPIO_MODE_OUTPUT;     
    output_conf.pin_bit_mask = (1ULL << OUTPUT_PIN) | (1ULL << HIGH_PIN) | (1ULL << LOW_PIN); // ← all 3 output pins
    output_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    output_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&output_conf);

    gpio_set_level(HIGH_PIN, 1);   
    gpio_set_level(LOW_PIN,  0);  

    while (1) {
        int level = gpio_get_level(INPUT_PIN);   
        gpio_set_level(OUTPUT_PIN, level);       
        vTaskDelay(pdMS_TO_TICKS(10));    
    }
}