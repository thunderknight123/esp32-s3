#ifndef MYPWM_H
#define MYPWM_H

#include <stdint.h>

void pwm_init(void);
void duty_set(uint32_t duty);

#endif