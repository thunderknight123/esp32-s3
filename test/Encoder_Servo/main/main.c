#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "myencoder.h"
#include "myservo.h"

/*
    *目的：用旋转编码器控制 SG90 舵机跟随转动*

    接线
    ----
      编码器 A 相  ----- GPIO4
      编码器 B 相  ----- GPIO5
      编码器 VCC   ----- 3.3V   （不要接 5V，ESP32 的 IO 不耐 5V）
      编码器 GND   ----- GND
      编码器 按键  ----- 本例不用

      SG90 信号线(橙) -- GPIO9
      SG90 VCC(红)  --- 5V     （不要接 ESP32 的 3.3V 引脚，带不动）
      SG90 GND(棕)  --- GND    （必须和 ESP32 共地）

    思路
    ----
      1. encoder_init() 给 A/B 两相开双边沿中断，中断里查状态表算出转了几"格"；
      2. servo_init() 用 LEDC 在 GPIO9 上产生 50Hz PWM；
      3. 主循环每 10ms 读一次计数，换算成角度，角度变了才去改 PWM。

    调节手感
    --------
      SERVO_DEG_PER_DETENT：编码器转过一格舵机转多少度，数值越大转得越快。
      ENCODER_DIR：方向反了，就在 myencoder.h 里把 (1) 改成 (-1)。

    调试输出（串口 115200）
    ----------------------
      上电先打印一行 "===== encoder -> servo ====="，看到就说明程序跑起来了。
      然后舵机会自己扫一遍 0° -> 180° -> 90°（自检），扫得动说明舵机这一路是通的。
      之后每秒打印一行：
          [dbg] A=1 B=1 ticks=0 angle=90
      转编码器时 A/B 应该在 0/1 之间跳，ticks 和 angle 跟着变；
      如果一直 A=1 B=1、ticks 一直是 0，就是编码器没接到 GPIO4/GPIO5 上。

    关于两头的"软限位"
    ------------------
      舵机只能转 0~180°，但编码器是可以一直拧的。
      所以下面一旦发现算出来的角度越界，就顺手把计数也拉回到边界值，
      效果就是"拧到头就拧不动了，往回拧马上就有反应"。
*/

#define SERVO_CENTER_ANGLE      90      // 上电中位角
#define SERVO_DEG_PER_DETENT    5       // 编码器转一格，舵机转 5°

#define SERVO_SELFTEST_ENABLE   1       // 1 = 上电让舵机扫一遍，用来确认舵机这一路通了
#define DEBUG_PRINT_MS          1000    // 每隔多久打印一次状态

// 软限位对应的计数上限（正负对称），90° 的行程 = 72 个计数
#define ENCODER_LIMIT_TICKS \
    ((SERVO_ANGLE_MAX - SERVO_CENTER_ANGLE) * ENCODER_TICKS_PER_DETENT / SERVO_DEG_PER_DETENT)

// 上电自检：舵机走 0 -> 180 -> 90，走不动就是舵机供电/信号脚的问题，和编码器无关
static void servo_self_test(void)
{
    printf("[selftest] servo 0 -> 180 -> 90 ...\n");

    servo_set_angle(SERVO_ANGLE_MIN);
    vTaskDelay(pdMS_TO_TICKS(700));

    servo_set_angle(SERVO_ANGLE_MAX);
    vTaskDelay(pdMS_TO_TICKS(700));

    servo_set_angle(SERVO_CENTER_ANGLE);
    vTaskDelay(pdMS_TO_TICKS(700));

    printf("[selftest] done\n");
}

void app_main(void)
{
    printf("\n===== encoder -> servo =====\n");
    printf("encoder A = GPIO%d, B = GPIO%d\n", (int)ENCODER_A_GPIO, (int)ENCODER_B_GPIO);
    printf("servo  pwm = GPIO%d\n", (int)SERVO_PWM_GPIO);

    encoder_init();
    servo_init();

#if SERVO_SELFTEST_ENABLE
    servo_self_test();
#else
    servo_set_angle(SERVO_CENTER_ANGLE);        // 上电先回中位
    vTaskDelay(pdMS_TO_TICKS(500));             // 给舵机一点时间转到位
#endif

    int last_angle = SERVO_CENTER_ANGLE;
    uint32_t last_print = xTaskGetTickCount();

    while (1)
    {
        int32_t ticks = encoder_get_ticks();
        int32_t angle = SERVO_CENTER_ANGLE +
                        ticks * SERVO_DEG_PER_DETENT / ENCODER_TICKS_PER_DETENT;

        if (angle < SERVO_ANGLE_MIN)
        {
            angle = SERVO_ANGLE_MIN;
            encoder_set_ticks(-ENCODER_LIMIT_TICKS);    // 软限位
        }
        else if (angle > SERVO_ANGLE_MAX)
        {
            angle = SERVO_ANGLE_MAX;
            encoder_set_ticks(ENCODER_LIMIT_TICKS);     // 软限位
        }

        if (angle != last_angle)
        {
            servo_set_angle((int)angle);
            last_angle = (int)angle;
        }

        // 每秒打印一次原始状态：A/B 电平转着也不变，就说明编码器这一路没接上
        uint32_t now = xTaskGetTickCount();
        if ((now - last_print) >= pdMS_TO_TICKS(DEBUG_PRINT_MS))
        {
            last_print = now;

            uint32_t ab = encoder_get_state();
            printf("[dbg] A=%d B=%d ticks=%ld angle=%d\n",
                   (int)((ab >> 1) & 1u),
                   (int)(ab & 1u),
                   (long)encoder_get_ticks(),
                   last_angle);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
