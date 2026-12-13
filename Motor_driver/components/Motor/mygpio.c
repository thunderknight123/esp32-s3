#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "mygpio.h"
#include "mypwm.h"

void IN_init(gpio_num_t IN1, gpio_num_t IN2)
{
    gpio_config_t IN_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode  = GPIO_MODE_INPUT_OUTPUT,
        .pin_bit_mask = (1ull << IN1) | (1ull << IN2),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };

    esp_err_t err = gpio_config(&IN_cfg);
    if (err != ESP_OK)
    {
        printf("gpio init error");
    }
}

//设置旋转方向
//direction的值为0 或 1
void revolve_set(gpio_num_t IN1, gpio_num_t IN2, direction_t direction)
{
    if (direction == first_direc)
    {
        gpio_set_level(IN1, 1);
        gpio_set_level(IN2, 0);
    }
    else if (direction == second_direc)
    {
        gpio_set_level(IN1, 0);
        gpio_set_level(IN2, 1);
    }
    
}

