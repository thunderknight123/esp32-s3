#ifndef KEY_H
#define KEY_H

#define KEY_1 (GPIO_NUM_8)
#define KEY_2 (GPIO_NUM_9)

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "led.h"

void key_init(void);
void key_check(gpio_num_t key, gpio_num_t led);

#endif
