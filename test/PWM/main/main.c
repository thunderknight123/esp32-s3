#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"
#include "mypwm.h"

/*
    *目的：了解esp32的PWM怎么配置*

*/

void app_main(void)
{
    pwm_init();

    while(1)
    {
        for (int32_t i = 0; i < 1000; i++)
        {
            duty_set(i);
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        for (int32_t i = 1000; i > 0; i--)
        {
            duty_set(i);
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        
    }
}