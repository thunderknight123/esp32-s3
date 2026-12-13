#ifndef MYENCODER_H
#define MYENCODER_H

#define ENC_A GPIO_NUM_4
#define ENC_B GPIO_NUM_5

#include <stdint.h>

void encoder_init(void);
int32_t encoder_get_count(void);
void encoder_reset(void);

#endif