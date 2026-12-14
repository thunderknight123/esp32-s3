#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "mygpio.h"
#include "mypwm.h"

/* ==================== 1. 初始化方向引脚 ==================== */

void IN_init(gpio_num_t IN1, gpio_num_t IN2)
{
    gpio_config_t IN_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode  = GPIO_MODE_INPUT_OUTPUT,   /* 既能读回电平，也能输出 */
        .pin_bit_mask = (1ull << IN1) | (1ull << IN2),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };

    esp_err_t err = gpio_config(&IN_cfg);
    if (err != ESP_OK)
    {
        printf("gpio init error\n");
    }
}

/* ==================== 2. 设置旋转方向 ==================== */

/* direction 只能是 first_direc(0) 或 second_direc(1)，两脚电平互斥 */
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
