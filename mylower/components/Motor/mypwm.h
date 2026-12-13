#ifndef MYPWM_H
#define MYPWM_H

#define Motor_1 GPIO_NUM_7

#include <stdint.h>
#include "driver/ledc.h"

void pwm_init(int Motor, ledc_timer_t TIMER, ledc_channel_t CHANNEL);
void motor_speed_set(float speed_percent);

#endif