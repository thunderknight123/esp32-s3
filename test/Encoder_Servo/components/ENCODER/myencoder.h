#ifndef MYENCODER_H
#define MYENCODER_H

#include <stdint.h>
#include "driver/gpio.h"

/*
    旋转编码器（EC11 这类增量式编码器）的正交解码

    接线：
        A 相 --> GPIO4
        B 相 --> GPIO5
        编码器模块的 VCC 接 3.3V（不要接 5V，ESP32 的 IO 不耐 5V）
        编码器模块的 GND 接 GND

    如果转动方向和预期相反，把下面的 ENCODER_DIR 由 (1) 改成 (-1) 即可
*/

#define ENCODER_A_GPIO          GPIO_NUM_4
#define ENCODER_B_GPIO          GPIO_NUM_5

#define ENCODER_DIR             (1)     // 计数方向：1 或 -1

/*
    4 倍频解码：A/B 相差 90°，一个完整的 A/B 周期会被解析成 4 个计数，
    而机械上转过一个"格"（一格手感上的咔哒）正好是一个完整周期，
    所以一个档位 = 4 个计数
*/
#define ENCODER_TICKS_PER_DETENT 4

void encoder_init(void);

/* 读取累计计数（可以为负，正负代表两个转动方向） */
int32_t encoder_get_ticks(void);

/* 读取累计档位（档位 = 计数 / 4） */
int32_t encoder_get_detents(void);

/*
    读取 A/B 两相此刻的原始电平，返回 (A << 1) | B，调试用：
    没有转动时通常是 11；转动时应该能看到 00/01/10/11 来回跳。
    如果转着也是恒定 11，说明编码器这一路根本没接到 GPIO4/5 上。
*/
uint32_t encoder_get_state(void);

/* 强行把计数改成指定值（用来做"转不动了就停住"的软限位） */
void encoder_set_ticks(int32_t ticks);

/* 计数清零 */
void encoder_reset(void);

#endif
