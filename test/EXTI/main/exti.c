#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"

void exti_isr_handler(void *arg)
{
    led_toggle();
}

void exti_init(void)
{
    gpio_config_t gpio_init = {
        .intr_type = GPIO_INTR_NEGEDGE,        //下降沿触发中断
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ull << GPIO_NUM_8,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };

    esp_err_t err = gpio_config(&gpio_init);

    if (err != ESP_OK)
    {
        printf("exti init error!");
    }

    /*
        向中断矩阵注册中断：边沿触发
    */
    gpio_install_isr_service(ESP_INTR_FLAG_EDGE);

    /*
        创建并添加中断服务函数
    */
    gpio_isr_handler_add(GPIO_NUM_8, exti_isr_handler, NULL);

    /*
        开启中断
    */
    gpio_intr_enable(GPIO_NUM_8);
}