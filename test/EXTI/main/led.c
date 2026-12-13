#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"

void led_init(void)
{
    gpio_config_t gpio_init;
    gpio_init.intr_type = GPIO_INTR_DISABLE;
    gpio_init.mode = GPIO_MODE_INPUT_OUTPUT;
    gpio_init.pin_bit_mask = 1ull << LED_1;
    gpio_init.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_init.pull_up_en = GPIO_PULLUP_ENABLE;

    esp_err_t err = gpio_config(&gpio_init);
    gpio_set_level(LED_1, 1);

    if (err != ESP_OK)
    {
        printf("gpio init error!");
    }
}

void led_toggle(void)
{
    uint8_t state = gpio_get_level(LED_1);

    if (state == 0)
    {
        gpio_set_level(LED_1, 1);
    }
    else
    {
        gpio_set_level(LED_1, 0);
    }
}



