#ifndef MYPWM_H
#define MYPWM_H

#define Servo_1 GPIO_NUM_18
#define Servo_2 GPIO_NUM_17

#include <stdint.h>

void pwm_init(void);
void duty_set(uint32_t duty);

#endif