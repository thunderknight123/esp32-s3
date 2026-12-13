#ifndef MYPWM_H
#define MYPWM_H

/* ==================== 电机 PWM 引脚 ==================== */

#define Motor_1 GPIO_NUM_7   /* TB6612 PWMA */

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"

/* ==================== 对外接口 ==================== */

void pwm_init(int Motor, ledc_timer_t TIMER, ledc_channel_t CHANNEL);   /* 初始化 PWM 定时器与通道 */
void motor_speed_set(ledc_channel_t CHANNEL, float speed_percent);      /* 设置占空比，0~1 */

#endif
