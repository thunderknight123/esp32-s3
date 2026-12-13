#include "led.h"

void led_init(void)
{
    gpio_config_t gpio_init;
    gpio_init.intr_type = GPIO_INTR_DISABLE;
    gpio_init.mode = GPIO_MODE_INPUT_OUTPUT;
    gpio_init.pin_bit_mask = (1ull << LED_1) | (1ull << LED_2);
    gpio_init.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_init.pull_up_en = GPIO_PULLUP_ENABLE;

    esp_err_t err = gpio_config(&gpio_init);
    //记得这里gpio_config之后会默认把引脚置为低电平0（如果开了输出模式）
    gpio_set_level(LED_1, 1);
    gpio_set_level(LED_2, 1);

    if (err != ESP_OK)
    {
        printf("gpio init error\r\n");
    }
}

void led_toggle(gpio_num_t led)
{
    int gpio_level = gpio_get_level(led);

    if (gpio_level == 0) //0代表低电平，反之1为高电平
    {
        gpio_set_level(led, 1);
    }
    else
    {
        gpio_set_level(led, 0);
    }
}
