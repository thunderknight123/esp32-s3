#ifndef MYGPTIM_H
#define MYGPTIM_H

#include <stdint.h>

extern volatile uint8_t flag_timer;
void gptimer_init(void);

#endif