#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"
#include "mygptimer.h"

/*
    *目的：了解通用定时器如何使用*

    esp32-s3有两个定时器组，每组有两个通用定时器（General Purpose Timer，简称gptimer），一个主系统看门狗定时器（Watchdog Timer，简称WDT）

*/

void app_main(void)
{
    gptimer_init();

    led_init();

    while(1)
    {
        if (flag_timer == 1)
        {
            led_toggle();
            flag_timer = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}