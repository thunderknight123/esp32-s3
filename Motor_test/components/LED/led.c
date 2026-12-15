#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"

void led_init(void)
{
    gpio_config_t gpio_cfg = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pin_bit_mask = 1ull << LED_1,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };

    esp_err_t err = gpio_config(&gpio_cfg);

    gpio_set_level(LED_1, 1);

    if (err != ESP_OK)
    {
        printf("gpio init error");
    }
}

void led_toggle(void)
{
    if (gpio_get_level(LED_1) == 1)
    {
        gpio_set_level(LED_1, 0);
    }
    else
    {
        gpio_set_level(LED_1, 1);
    }
}

void led_on(void)
{
    gpio_set_level(LED_1, 0);
}

void led_off(void)
{
    gpio_set_level(LED_1, 1);
}