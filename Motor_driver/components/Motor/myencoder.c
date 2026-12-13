#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "myencoder.h"

/*
    ESP32-S3 自带的编码器外设叫 PCNT（Pulse Counter，脉冲计数器）

    unit是单元的意思
*/

pcnt_unit_handle_t pcnt_unit_handle = NULL;
pcnt_channel_handle_t pcnt_channel_handle = NULL;

void encoder_init(void)
{
    pcnt_unit_config_t pcnt_uint_cfg = {
        .flags.accum_count = 0,        //一个位域为1的参数，只占1个bit，故其值只能是0或1，用于决定编码器的计数超出的规定的阈值怎么办：0 -> 到阈值了就保持不变；1 -> 超出了就继续累积（最大-32768 ~ 32767）
        .high_limit = 30000,           //上限
        .low_limit = -30000,           //下限
        .intr_priority = 0,            //中断优先级：1~3 ；填0自动分配
    };

    pcnt_new_unit(&pcnt_uint_cfg, &pcnt_unit_handle);

    //=========================================

    pcnt_chan_config_t pcun_chan_cfg = {
        .edge_gpio_num = E1A,                //数边沿的那一路，填 A 相引脚，PCNT 就盯着它的上升/下降沿
        .level_gpio_num = E1B,               //判方向的那一路，填 B 相引脚，每次边沿来的时候看它的电平决定加还是减
        .flags = {                           //flags有5个成员，每一个成员的位域都是 1bit，都是相当于某一个功能的开关，一般填0关闭即可
            .invert_edge_input = 0,                
            .invert_level_input = 0,
            .io_loop_back = 0,
            .virt_edge_io_level = 0,
            .virt_level_io_level = 0,
        },
    };

    pcnt_new_channel(pcnt_unit_handle, &pcun_chan_cfg, &pcnt_channel_handle);

    //=========================================

    pcnt_channel_edge_action_t pos_act = PCNT_CHANNEL_EDGE_ACTION_INCREASE;  //上升沿时的行为
    pcnt_channel_edge_action_t neg_act = PCNT_CHANNEL_EDGE_ACTION_DECREASE;  //下降沿时的行为
    pcnt_channel_set_edge_action(pcnt_channel_handle, pos_act, neg_act);

    //=========================================

    //对应的level检测出是 high/low 电平的行为(要结合edge_action使用)
    //现在我设置的是：A上升沿 && B低电平 == 计数 + 1； -> 正转时
    //               A上升沿 && B高电平 == 计数 - 1；
    //               A下升沿 && B高电平 == 计数 + 1； -> 正转时
    //               A下升沿 && B低电平 == 计数 - 1；

    pcnt_channel_level_action_t high_act = PCNT_CHANNEL_LEVEL_ACTION_INVERSE;            //对应的level检测出是 high 电平的行为
    pcnt_channel_level_action_t low_act  = PCNT_CHANNEL_LEVEL_ACTION_KEEP;               //对应的level检测出是 low  电平的行为
    pcnt_channel_set_level_action(pcnt_channel_handle, high_act, low_act);

    //=========================================

    //毛刺滤波（必须在enable之前）

    pcnt_glitch_filter_config_t fliter_cfg = {
        .max_glitch_ns = 1000,                //小于1000ns的当毛刺滤掉（最大滤12.8us）
    };
    pcnt_unit_set_glitch_filter(pcnt_unit_handle, &fliter_cfg);

    //=========================================

    pcnt_unit_enable(pcnt_unit_handle);

    pcnt_unit_clear_count(pcnt_unit_handle);

    pcnt_unit_start(pcnt_unit_handle);
}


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