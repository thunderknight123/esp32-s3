#include "myencoder.h"

/*
 * ESP32-S3 的编码器外设是 PCNT（Pulse Counter，脉冲计数器）。
 * unit 是计数单元，一个 unit 下挂通道（channel）；这里只用 1 个 unit + 1 个通道，
 * 只数 A 相边沿、用 B 相判方向（不是 ×4 正交解码）。
 */

/* ==================== 1. 句柄 ==================== */

pcnt_unit_handle_t pcnt_unit_handle = NULL;
pcnt_channel_handle_t pcnt_channel_handle = NULL;

/* ==================== 2. 初始化 ==================== */

void encoder_init(void)
{
    /* ---- 2.1 计数单元：上下限与溢出行为 ---- */
    pcnt_unit_config_t pcnt_unit_cfg = {
        .flags.accum_count = 0,        /* 0=到达上下限后保持不变；1=继续累积 */
        .high_limit = 30000,           /* 计数上限 */
        .low_limit = -30000,           /* 计数下限 */
        .intr_priority = 0,            /* 中断优先级 1~3；0 表示自动分配 */
    };

    pcnt_new_unit(&pcnt_unit_cfg, &pcnt_unit_handle);

    /* ---- 2.2 通道：哪路数边沿、哪路判方向 ---- */
    pcnt_chan_config_t pcun_chan_cfg = {
        .edge_gpio_num = E1A,                /* 数边沿的一路：A 相 */
        .level_gpio_num = E1B,               /* 判方向的一路：B 相 */
        .flags = {                           /* 5 个位域开关，全 0 即关闭额外功能 */
            .invert_edge_input = 0,
            .invert_level_input = 0,
            .io_loop_back = 0,
            .virt_edge_io_level = 0,
            .virt_level_io_level = 0,
        },
    };

    pcnt_new_channel(pcnt_unit_handle, &pcun_chan_cfg, &pcnt_channel_handle);

    /* ---- 2.3 边沿动作：上升沿 +1，下降沿 -1 ---- */
    pcnt_channel_edge_action_t pos_act = PCNT_CHANNEL_EDGE_ACTION_INCREASE;  /* 上升沿 */
    pcnt_channel_edge_action_t neg_act = PCNT_CHANNEL_EDGE_ACTION_DECREASE;  /* 下降沿 */
    pcnt_channel_set_edge_action(pcnt_channel_handle, pos_act, neg_act);

    /* ---- 2.4 电平动作：与边沿动作组合后得到下面 4 条规则 ----
     *
     *   A 上升沿 && B 低电平 → 计数 +1    （正转）
     *   A 上升沿 && B 高电平 → 计数 -1
     *   A 下降沿 && B 高电平 → 计数 +1    （正转）
     *   A 下降沿 && B 低电平 → 计数 -1
     */
    pcnt_channel_level_action_t high_act = PCNT_CHANNEL_LEVEL_ACTION_INVERSE;  /* B 高电平：反向 */
    pcnt_channel_level_action_t low_act  = PCNT_CHANNEL_LEVEL_ACTION_KEEP;     /* B 低电平：保持 */
    pcnt_channel_set_level_action(pcnt_channel_handle, high_act, low_act);

    /* ---- 2.5 毛刺滤波（必须在 enable 之前设置） ---- */
    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = 1000,   /* 窄于 1000ns 的脉冲当毛刺滤掉（最大可设 12.8us） */
    };
    pcnt_unit_set_glitch_filter(pcnt_unit_handle, &filter_cfg);

    /* ---- 2.6 使能并启动 ---- */
    pcnt_unit_enable(pcnt_unit_handle);

    pcnt_unit_clear_count(pcnt_unit_handle);

    pcnt_unit_start(pcnt_unit_handle);
}

/* ==================== 3. 读计数 / 清零 ==================== */

int32_t encoder_get_count(void)
{
    int count = 0;
    pcnt_unit_get_count(pcnt_unit_handle, &count);
    return (int32_t)count;
}

void encoder_reset(void)
{
    pcnt_unit_clear_count(pcnt_unit_handle);
}
