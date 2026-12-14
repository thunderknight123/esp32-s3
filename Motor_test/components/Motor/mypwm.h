#ifndef MYPWM_H
#define MYPWM_H

/* ==================== 电机 PWM 引脚与通道 ==================== */

#define Motor_1 GPIO_NUM_4     /* 电机 1 的 PWM（TB6612 PWMA）*/
#define Motor_2 GPIO_NUM_16    /* 电机 2 的 PWM（TB6612 PWMB）*/

/* 两个通道挂在同一个定时器上，频率一致；通道号必须和 motor_speed_set() 对得上 */
#define MOTOR_1_CHANNEL LEDC_CHANNEL_0
#define MOTOR_2_CHANNEL LEDC_CHANNEL_1

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"

/* ==================== 对外接口 ==================== */

void pwm_init(int Motor, ledc_timer_t TIMER, ledc_channel_t CHANNEL);  /* 初始化 PWM 定时器与通道 */
void motor_speed_set(ledc_channel_t CHANNEL, float speed_percent);     /* 设置占空比，0~1 */

#endif
