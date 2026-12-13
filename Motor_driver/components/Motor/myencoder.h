#ifndef MYENCODER_H
#define MYENCODER_H

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

/* ==================== 编码器引脚 ==================== */

#define E1A GPIO_NUM_38   /* A 相：数边沿，决定计不计数 */
#define E1B GPIO_NUM_37   /* B 相：判方向，决定加还是减 */

/* ==================== PCNT 句柄 ==================== */

extern pcnt_unit_handle_t pcnt_unit_handle;
extern pcnt_channel_handle_t pcnt_channel_handle;

/* ==================== 对外接口 ==================== */

void encoder_init(void);          /* 初始化 PCNT 并启动计数 */
int32_t encoder_get_count(void);  /* 读当前计数（不清零） */
void encoder_reset(void);         /* 计数清零 */

#endif
