#include "driver/ledc.h"
#include "mypwm.h"

/* ==================== 1. 初始化 PWM ==================== */

/*
 * 分两步：先配定时器（决定频率与分辨率），再配通道（把定时器接到某个 GPIO）。
 *
 * 频率与分辨率互相制约：时钟固定时，分辨率越高，能设的最高频率越低。
 * 分辨率决定占空比的挡位数，10 bit 即 1024 挡。
 */
void pwm_init(int Motor, ledc_timer_t TIMER, ledc_channel_t CHANNEL)
{
    /* ---- 1.1 定时器：时钟源、分辨率、频率 ---- */
    ledc_timer_config_t timer_cfg = {
        .clk_cfg = LEDC_AUTO_CLK,
        .duty_resolution = LEDC_TIMER_10_BIT,    /* 10 位占空比 */
        .freq_hz = 20 * 1000,                    /* 20kHz，超出人耳范围，电机不啸叫 */
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = TIMER,
    };

    ledc_timer_config(&timer_cfg);

    /* ---- 1.2 通道：PWM 从哪个引脚输出 ---- */
    ledc_channel_config_t ledc_cfg = {
        .channel = CHANNEL,                  /* PWM 通道，共 8 个 */
        .duty = 0,
        .flags.output_invert = 0,            /* 1 表示输出电平翻转 */
        .gpio_num = Motor,
        .hpoint = 0,
        .intr_type = LEDC_INTR_DISABLE,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = TIMER,                  /* 该通道使用的定时器 */
    };

    ledc_channel_config(&ledc_cfg);
}

/* ==================== 2. 设置占空比 ==================== */

/* CHANNEL 必须与 pwm_init() 用的是同一个通道，否则写不到对应的引脚上。
 * speed_percent 取值范围 0 ~ 1；先 set 再 update 才会生效 */
void motor_speed_set(ledc_channel_t CHANNEL, float speed_percent)
{
    /* 先钳到 0~1：负值转 uint32_t 会变成巨大值，导致电机突然满速 */
    if (speed_percent < 0.0f) speed_percent = 0.0f;
    if (speed_percent > 1.0f) speed_percent = 1.0f;

    uint32_t duty = (uint32_t)((float)1024 * speed_percent);

    /* 10 bit 最大挡位是 1023，钳住防止溢出 */
    if (duty > 1023)
    {
        duty = 1023;
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, CHANNEL, duty);

    ledc_update_duty(LEDC_LOW_SPEED_MODE, CHANNEL);
}
