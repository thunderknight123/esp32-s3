#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"
#include "key.h"

void vTaskLED1(void* pvParameters)
{
    for (;;)
    {
        key_check(KEY_1, LED_1);
    }
}

void vTaskLED2(void* pvParameters)
{
    for (;;)
    {
        key_check(KEY_2, LED_2);
    }
}

void app_main(void)
{
    led_init();
    
    key_init();

    xTaskCreate(vTaskLED1, "LED1", 2048, NULL, 1, NULL); //要注意esp32里第三个参数的单位不是字，仅仅是字节
    xTaskCreate(vTaskLED2, "LED1", 2048, NULL, 1, NULL);

    while(1)
    {
        ;
    }

}