#ifndef LED_H
#define LED_H

#define LED_1 (GPIO_NUM_6)
#define LED_2 (GPIO_NUM_15)

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

void led_init(void);
void led_toggle(gpio_num_t led);

#endif