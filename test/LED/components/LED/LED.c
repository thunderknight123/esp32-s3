#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

void led_init(void)
{
    gpio_config_t gpio_init; 

    gpio_init.intr_type = GPIO_INTR_DISABLE; //设置gpio中断种类：不中断
    gpio_init.mode = GPIO_MODE_INPUT_OUTPUT; //设置gpio的模式：输入输出模式
    gpio_init.pin_bit_mask = 1ull << GPIO_NUM_15; //表示引脚掩码：在esp32-s3中，对gpio的控制要采用掩码移位的方式
    gpio_init.pull_down_en = GPIO_PULLDOWN_DISABLE; //是否开启下拉：否
    gpio_init.pull_up_en = GPIO_PULLUP_ENABLE; //是否开启上拉：是

    //返回值是esp_err_t，有ESP_OK -> 0，ESP_FAIL -> -1两种
    esp_err_t err = gpio_config(&gpio_init);
    if (err != ESP_OK)
    {
        printf("gpio init error!\r\n");
    }
}
