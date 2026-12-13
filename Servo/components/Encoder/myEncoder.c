#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "myEncoder.h"

static pcnt_unit_handle_t unit = NULL;

void encoder_init(void)
{
     // 0. 先给 A/B 开上拉（EC11 是开漏输出，不开上拉读不到高电平）
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    // 1. 建单元，设定计数上下限（16 位，留点余量）
    pcnt_unit_config_t unit_cfg = {
        .high_limit = 30000,
        .low_limit  = -30000,
    };
    pcnt_new_unit(&unit_cfg, &unit);

    // 2. 两个通道：A 用自己的边沿、看 B 的电平；B 反之
    pcnt_chan_config_t ch_a_cfg = { .edge_gpio_num = ENC_A, .level_gpio_num = ENC_B };
    pcnt_channel_handle_t ch_a;
    pcnt_new_channel(unit, &ch_a_cfg, &ch_a);

    pcnt_chan_config_t ch_b_cfg = { .edge_gpio_num = ENC_B, .level_gpio_num = ENC_A };
    pcnt_channel_handle_t ch_b;
    pcnt_new_channel(unit, &ch_b_cfg, &ch_b);

    // 3. 4 倍频解码（上升/下降沿都算，方向由另一相电平决定）
    pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    // 4. 毛刺滤波（按你的编码器转速调，单位 ns）
    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 1000 };
    pcnt_unit_set_glitch_filter(unit, &filter_cfg);

    // 5. 启动
    pcnt_unit_enable(unit);
    pcnt_unit_clear_count(unit);
    pcnt_unit_start(unit);
}

int32_t encoder_get_count(void)
{
    int count = 0;
    pcnt_unit_get_count(unit, &count);     // 读硬件计数器
    return count;
}

void encoder_reset(void)
{
    pcnt_unit_clear_count(unit);
}
