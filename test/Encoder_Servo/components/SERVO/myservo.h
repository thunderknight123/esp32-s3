#ifndef MYSERVO_H
#define MYSERVO_H

#include <stdint.h>
#include "driver/gpio.h"

/*
    SG90 舵机的 PWM 输出（用 LEDC 外设产生）

    接线：
        舵机信号线（橙/黄）--> GPIO9
        舵机电源（红）      --> 5V（不要接 ESP32 的 3.3V 引脚，功率不够）
        舵机地（棕/黑）      --> GND（必须和 ESP32 共地）

    舵机要的是 50Hz 的 PWM（周期 20ms），靠高电平的宽度表示角度：
        0.5ms -> 0°      1.5ms -> 90°      2.5ms -> 180°
    不同批次 SG90 的实际行程略有差别，如果转到两头时舵机
    "滋滋"响（顶到机械限位了），就把 SERVO_MIN/MAX_PULSE_US 收窄一点，
    比如改成 600 和 2400。
*/

#define SERVO_PWM_GPIO          GPIO_NUM_9

#define SERVO_ANGLE_MIN         0
#define SERVO_ANGLE_MAX         180

#define SERVO_MIN_PULSE_US      500     // 对应 0°
#define SERVO_MAX_PULSE_US      2500    // 对应 180°

void servo_init(void);

/* 按角度输出 PWM，角度会被限制在 SERVO_ANGLE_MIN ~ SERVO_ANGLE_MAX */
void servo_set_angle(int angle_deg);

/* 直接指定高电平宽度（微秒），调试时可以用来找舵机的实际行程 */
void servo_set_pulse_us(uint32_t pulse_us);

#endif
