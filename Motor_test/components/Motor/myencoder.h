#ifndef MYENCODER_H
#define MYENCODER_H

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

/* ==================== 编码器引脚 ==================== */

#define E1A GPIO_NUM_41   /* 电机 1 编码器 A 相 */
#define E1B GPIO_NUM_40   /* 电机 1 编码器 B 相 */
#define E2A GPIO_NUM_39   /* 电机 2 编码器 A 相 */
#define E2B GPIO_NUM_38   /* 电机 2 编码器 B 相 */

/* ==================== 对外接口 ==================== */

typedef enum {
    ENCODER_1 = 0,
    ENCODER_2 = 1,
    ENCODER_COUNT,
} encoder_id_t;

void encoder_init(void);                            /* 初始化两路 PCNT 并启动计数 */
int32_t encoder_get_count(encoder_id_t id);         /* 读当前计数（不清零） */
void encoder_reset(encoder_id_t id);                /* 计数清零 */

#endif
