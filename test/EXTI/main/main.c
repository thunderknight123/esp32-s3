#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"
#include "exti.h"

/*
    EXTI外部中断，按键控制led

    *重点：中断的如何配置与使用*
        1. 先        "gpio_config"       配置gpio
        2. 再 "gpio_install_isr_service" 向中断矩阵注册中断
        3. 再   "gpio_isr_handler_add"   同时需要自己创建一个对应的中断服务函数Handler
        4. 后     "gpio_intr_enable"     开启中断
    
*/

/*
    补充：1ull 是什么意思？

            1： 数值 “ 1 ”
            u： unsigned
            ll：long long
*/

void app_main(void)
{     
    led_init();

    exti_init();

    while(1)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}