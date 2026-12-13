#include "key.h"

void key_init(void)
{
    gpio_config_t gpio_init;
    gpio_init.intr_type = GPIO_INTR_DISABLE;
    gpio_init.mode = GPIO_MODE_INPUT;
    gpio_init.pin_bit_mask = (1ull << KEY_1) | (1ull << KEY_2);
    gpio_init.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_init.pull_up_en = GPIO_PULLUP_ENABLE;

    esp_err_t err = gpio_config(&gpio_init);

    if (err != ESP_OK)
    {
        printf("gpio init error\r\n");
    }
}

void key_check(gpio_num_t key, gpio_num_t led)
{
    uint8_t state = gpio_get_level(key);

    if (state == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(20));

        //等松手
        while(gpio_get_level(key) == 0)
        {
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
        led_toggle(led);
    }
}