#define LOG_LOCAL_LEVEL ESP_LOG_VERBOSE
#include "esp_log.h"

static const char* TAG = "MyModule";

void app_main(void) {

    esp_log_level_set("*", ESP_LOG_VERBOSE);

    ESP_LOGE(TAG, "This is error");
    ESP_LOGW(TAG, "This is warning");
    ESP_LOGI(TAG, "This is info");
    ESP_LOGD(TAG, "This is debug");
    ESP_LOGV(TAG, "This is verbose");
    
}