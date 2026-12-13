#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "LED.h"

void app_main(void)
{
    led_init();

    while(1)
    {
        //返回值也是esp_err_t
        //先选gpio，再选高低电平：0 -> Low, 1 -> High
        gpio_set_level(GPIO_NUM_15, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
        gpio_set_level(GPIO_NUM_15, 1);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}