#ifndef MYENCODER_H
#define MYENCODER_H

#define E1A GPIO_NUM_38
#define E1B GPIO_NUM_37

extern pcnt_unit_handle_t pcnt_unit_handle;
extern pcnt_channel_handle_t pcnt_channel_handle;

void encoder_init(void);
int32_t encoder_get_count(void);
void encoder_reset(void);

#endif