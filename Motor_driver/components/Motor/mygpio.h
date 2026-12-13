#ifndef MYGPIO_H
#define MYGPIO_H

#define AIN_1 GPIO_NUM_18
#define AIN_2 GPIO_NUM_17

#include <stdint.h>

//方向的枚举变量（变量要在使用前声明）
typedef enum {
    first_direc = 0,
    second_direc,
}direction_t;

void IN_init(gpio_num_t IN1, gpio_num_t IN2);
void revolve_set(gpio_num_t IN1, gpio_num_t IN2, direction_t direction);

#endif
