#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "myencoder.h"

/*
    原理：正交解码状态机

    A、B 两相在机械上相差 90°，所以两个引脚的电平永远只有 4 种组合：
        00 -> 01 -> 11 -> 10 -> 00        （正转）
        00 -> 10 -> 11 -> 01 -> 00        （反转）

    把"上一次的 AB 电平"和"这一次的 AB 电平"拼成一个 4 位索引
        index = (上一次 AB << 2) | 本次 AB
    就可以查表直接得到这一次跳变的含义：
        +1  正转了一步
        -1  反转了一步
         0  不是合法的相邻跳变（某一相原地抖动，或者两相同时跳）

    这样做有两个好处：
        1. 机械触点抖动只会产生"来回跳"，查表得到 +1、-1 相加正好抵消，天然去抖；
        2. 一个机械周期被拆成 4 步，分辨率是只用单相中断的 4 倍。

    下面这张表的下标就是 (上次AB << 2) | 本次AB，AB 按 (A << 1) | B 编码。
    竖着看是"上一次的状态"，横着看是"这一次的状态"。
*/

//                   本次:  00  01  10  11
static const int8_t ENC_STATE_TABLE[16] DRAM_ATTR = {
    /* 上次 00 */           0, -1,  1,  0,
    /* 上次 01 */           1,  0,  0, -1,
    /* 上次 10 */          -1,  0,  0,  1,
    /* 上次 11 */           0,  1, -1,  0,
};

static volatile uint32_t s_prev_state = 0;   // 上一次的 AB 电平
static volatile int32_t  s_position   = 0;   // 累计计数

static uint32_t encoder_read_state(void)
{
    uint32_t a = (uint32_t)gpio_get_level(ENCODER_A_GPIO);
    uint32_t b = (uint32_t)gpio_get_level(ENCODER_B_GPIO);
    return (a << 1) | b;
}

//IRAM_ATTR 表明中断函数在 IRAM 中运行
static void IRAM_ATTR encoder_isr(void *arg)
{
    uint32_t state = encoder_read_state();

    int32_t delta = ENC_STATE_TABLE[(s_prev_state << 2) | state];

    s_prev_state = state;
    s_position  += delta * ENCODER_DIR;
}

void encoder_init(void)
{
    gpio_config_t gpio_cfg = {
        .intr_type    = GPIO_INTR_ANYEDGE,      // 上升沿和下降沿都要中断
        .mode         = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ull << ENCODER_A_GPIO) | (1ull << ENCODER_B_GPIO),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en   = GPIO_PULLUP_ENABLE,     // 编码器另一头接地，这里开内部上拉
    };

    esp_err_t err = gpio_config(&gpio_cfg);
    if (err != ESP_OK)
    {
        printf("encoder gpio init error: %s\n", esp_err_to_name(err));
        return;
    }

    // 先把当前电平记下来，避免第一下就多算一步
    s_prev_state = encoder_read_state();
    s_position   = 0;

    // 注册 GPIO 中断服务（整个工程安装一次即可）
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        printf("encoder isr service error: %s\n", esp_err_to_name(err));
        return;
    }

    gpio_isr_handler_add(ENCODER_A_GPIO, encoder_isr, NULL);
    gpio_isr_handler_add(ENCODER_B_GPIO, encoder_isr, NULL);

    // 打印一次上电时的电平，方便判断编码器有没有接上
    printf("encoder init done, AB(state) = %u\n", (unsigned)encoder_read_state());
}

int32_t encoder_get_ticks(void)
{
    return s_position;
}

int32_t encoder_get_detents(void)
{
    return s_position / ENCODER_TICKS_PER_DETENT;
}

uint32_t encoder_get_state(void)
{
    return encoder_read_state();
}

void encoder_set_ticks(int32_t ticks)
{
    // 中断里会改 s_position，这里只是覆盖一个 32 位变量，写一次就够了
    s_position = ticks;
}

void encoder_reset(void)
{
    s_position = 0;
}
