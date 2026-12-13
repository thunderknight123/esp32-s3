#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "myservo.h"

/*
    LEDC 本来是调 LED 亮度的（LED Control），但它其实就是个通用 PWM 发生器，
    把频率设成 50Hz 就正好能拿来驱动舵机。

    分辨率选 14 位，也就是整个 20ms 周期被分成 16384 份：
        1 份 = 20000us / 16384 ≈ 1.22us
    舵机 0.5ms ~ 2.5ms 的高电平落在计数 410 ~ 2048 之间，精度足够。

    换算关系：
        duty = 脉宽(us) / 周期(us) * 2^分辨率
*/

#define SERVO_LEDC_MODE         LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER        LEDC_TIMER_0
#define SERVO_LEDC_CHANNEL      LEDC_CHANNEL_0
#define SERVO_LEDC_RES          LEDC_TIMER_14_BIT
#define SERVO_LEDC_FREQ_HZ      50

#define SERVO_DUTY_MAX          (1u << SERVO_LEDC_RES)                  // 16384
#define SERVO_PERIOD_US         (1000000u / SERVO_LEDC_FREQ_HZ)         // 20000

/*
    调试打印开关：
      1 = 把外设里真实生效的频率/占空比读回来打印（不是只看代码里的宏）
      调好之后可以改成 0 省点日志
*/
#define SERVO_PRINT_PWM_INFO    1

static uint32_t s_pulse_us = 1500;      // 当前脉宽，上电默认 90°

static uint32_t pulse_us_to_duty(uint32_t pulse_us)
{
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us << SERVO_LEDC_RES) / SERVO_PERIOD_US);

    if (duty > SERVO_DUTY_MAX)
    {
        duty = SERVO_DUTY_MAX;
    }

    return duty;
}

// 把某个通道现在的 duty 换算回脉宽（微秒）
static uint32_t duty_to_pulse_us(uint32_t duty, uint32_t freq_hz)
{
    if (freq_hz == 0)
    {
        return 0;
    }

    uint32_t period_us = 1000000u / freq_hz;

    return (uint32_t)(((uint64_t)duty * period_us) >> SERVO_LEDC_RES);
}

void servo_init(void)
{
    /*
        1. 配置定时器：谁来产生 50Hz
    */
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_RES,
        .timer_num       = SERVO_LEDC_TIMER,
        .freq_hz         = SERVO_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,       // 自动选时钟源
    };

    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK)
    {
        printf("servo ledc timer error: %s\n", esp_err_to_name(err));
        return;
    }

    /*
        2. 配置通道：哪个引脚输出，用哪个定时器
           配置完 PWM 就已经开始输出了，舵机会直接转到 duty 对应的角度
    */
    ledc_channel_config_t channel_cfg = {
        .gpio_num   = SERVO_PWM_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel    = SERVO_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = SERVO_LEDC_TIMER,
        .duty       = pulse_us_to_duty(s_pulse_us),    // 上电先给 90°
        .hpoint     = 0,
    };

    err = ledc_channel_config(&channel_cfg);
    if (err != ESP_OK)
    {
        printf("servo ledc channel error: %s\n", esp_err_to_name(err));
        return;
    }

#if SERVO_PRINT_PWM_INFO
    /*
        3. 把外设里真正生效的参数读回来
           ledc_get_freq / ledc_get_duty 是直接读 LEDC 寄存器算出来的，
           能证明硬件到底跑在多少 Hz，而不是只相信代码里写的宏
    */
    uint32_t freq_hz   = ledc_get_freq(SERVO_LEDC_MODE, SERVO_LEDC_TIMER);
    uint32_t duty_now  = ledc_get_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);
    uint32_t period_us = (freq_hz > 0) ? (1000000u / freq_hz) : 0;

    printf("servo pwm: %lu Hz (period %lu us), %d-bit, duty %lu/%lu -> pulse %lu us\n",
           (unsigned long)freq_hz,
           (unsigned long)period_us,
           (int)SERVO_LEDC_RES,
           (unsigned long)duty_now,
           (unsigned long)SERVO_DUTY_MAX,
           (unsigned long)duty_to_pulse_us(duty_now, freq_hz));
#endif
}

void servo_set_pulse_us(uint32_t pulse_us)
{
    if (pulse_us < SERVO_MIN_PULSE_US)
    {
        pulse_us = SERVO_MIN_PULSE_US;
    }
    else if (pulse_us > SERVO_MAX_PULSE_US)
    {
        pulse_us = SERVO_MAX_PULSE_US;
    }

    s_pulse_us = pulse_us;

    uint32_t duty = pulse_us_to_duty(pulse_us);

    ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty);
    ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL);   // 新的占空比到下一个周期才生效

#if SERVO_PRINT_PWM_INFO
    // 每次角度变化都把真正写进寄存器的值打出来，方便核对脉宽
    printf("servo: pulse = %lu us, duty = %lu\n",
           (unsigned long)pulse_us,
           (unsigned long)ledc_get_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL));
#endif
}

void servo_set_angle(int angle_deg)
{
    if (angle_deg < SERVO_ANGLE_MIN)
    {
        angle_deg = SERVO_ANGLE_MIN;
    }
    else if (angle_deg > SERVO_ANGLE_MAX)
    {
        angle_deg = SERVO_ANGLE_MAX;
    }

    // 角度线性映射成脉宽：0° -> 500us，180° -> 2500us
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
                        ((uint32_t)(angle_deg - SERVO_ANGLE_MIN) *
                         (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) /
                            (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN);

    servo_set_pulse_us(pulse_us);
}
