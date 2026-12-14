/*
 * 两路编码器：各用一个 PCNT 单元，配置完全相同，只有引脚不同。
 * 只数 A 相上下沿、用 B 相判方向（不是 ×4 正交解码）。
 */

#include "myencoder.h"

/* ==================== 1. 句柄与引脚 ==================== */

static pcnt_unit_handle_t    s_unit[ENCODER_COUNT];
static pcnt_channel_handle_t s_channel[ENCODER_COUNT];

static const int s_edge_pin[ENCODER_COUNT]  = { E1A, E2A };   /* 数边沿：A 相 */
static const int s_level_pin[ENCODER_COUNT] = { E1B, E2B };   /* 判方向：B 相 */

/* ==================== 2. 初始化单路编码器 ==================== */

static void encoder_setup(encoder_id_t id)
{
    /* 2.1 计数单元：上下限与溢出行为 */
    pcnt_unit_config_t unit_cfg = {
        .flags.accum_count = 0,        /* 0=到达上下限后保持不变；1=继续累积 */
        .high_limit = 30000,           /* 计数上限 */
        .low_limit = -30000,           /* 计数下限 */
        .intr_priority = 0,            /* 中断优先级 1~3；0 表示自动分配 */
    };

    pcnt_new_unit(&unit_cfg, &s_unit[id]);

    /* 2.2 通道：A 相数边沿，B 相判方向 */
    pcnt_chan_config_t chan_cfg = {
        .edge_gpio_num  = s_edge_pin[id],
        .level_gpio_num = s_level_pin[id],
        .flags = {
            .invert_edge_input  = 0,
            .invert_level_input = 0,
            .io_loop_back       = 0,
            .virt_edge_io_level = 0,
            .virt_level_io_level = 0,
        },
    };

    pcnt_new_channel(s_unit[id], &chan_cfg, &s_channel[id]);

    /* 2.3 上升沿 +1，下降沿 -1 */
    pcnt_channel_set_edge_action(s_channel[id],
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE);

    /* 2.4 电平动作：B 高电平反向、低电平保持
     *      组合出：A 升 && B 低 → +1 ；A 升 && B 高 → -1
     *              A 降 && B 高 → +1 ；A 降 && B 低 → -1 */
    pcnt_channel_set_level_action(s_channel[id],
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP);

    /* 2.5 毛刺滤波（必须在 enable 之前） */
    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = 1000,   /* 窄于 1000ns 的脉冲当毛刺滤掉 */
    };
    pcnt_unit_set_glitch_filter(s_unit[id], &filter_cfg);

    /* 2.6 使能并启动 */
    pcnt_unit_enable(s_unit[id]);
    pcnt_unit_clear_count(s_unit[id]);
    pcnt_unit_start(s_unit[id]);
}

/* ==================== 3. 对外接口 ==================== */

void encoder_init(void)
{
    for (int i = 0; i < ENCODER_COUNT; i++)
    {
        encoder_setup((encoder_id_t)i);
    }
}

int32_t encoder_get_count(encoder_id_t id)
{
    int count = 0;
    pcnt_unit_get_count(s_unit[id], &count);
    return (int32_t)count;
}

void encoder_reset(encoder_id_t id)
{
    pcnt_unit_clear_count(s_unit[id]);
}
