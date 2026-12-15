/*
 * Application entry point.
 *
 * All WiFi/HTTP/UDP/OTA logic lives in components/WiFi_OTA.
 * Add your own application tasks after wifi_ota_start().
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "wifi_ota.h"
#include "led.h"

static const char *TAG = "main";

void app_main(void)
{
    led_init();

    esp_err_t err = wifi_ota_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wifi_ota_start failed: %s", esp_err_to_name(err));
        return;
    }


    while(1)
    {
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
        led_toggle();
        vTaskDelay(pdMS_TO_TICKS(500)); 
    }
}
