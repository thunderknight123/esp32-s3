#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

void app_main(void)
{
    while(1)
    {
        ESP_LOGI("main", "HelloWorld!\r\n");
        ESP_LOGE("main", "HelloWorld!\r\n");
        printf("HelloWorld!\r\n");
        vTaskDelay(500);
    }
}