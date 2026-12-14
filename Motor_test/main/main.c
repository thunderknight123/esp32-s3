/*
 * ============================================================================
 *  Motor_test —— 两轮差速直行 1 米测试
 * ----------------------------------------------------------------------------
 *  上电 → 倒计时 3 秒 → 两个轮子以相同目标转速闭环前进 ≈1 米 → 滑行停车
 *
 *  控制循环（每 10ms 一轮）：
 *      读两路编码器 → 换算 rpm → 中值滤波 → 各自 PID → 各自占空比
 *      同时累加两轮脉冲，两轮平均值达到目标脉冲数就停
 *
 *  "直"靠两个相互独立的速度环实现：两轮目标 rpm 相同，
 *  负载重的一侧 PID 会自己把占空比推高补回来，不需要主从跟随。
 *
 *  距离换算：(目标毫米 / 轮周长) × 每转脉冲数
 *
 *  改距离/轮径/转速看第 1 节；接线与引脚看《工程说明.md》。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "mypwm.h"
#include "mygpio.h"
#include "myencoder.h"
#include "myfilter.h"
#include "PID.h"

/* ==================== 1. 配置宏 ==================== */

#define SAMPLE_MS          10    /* 采样/控制周期(ms)，10ms → 100Hz */

#define ENCODER_PPR        13    /* 编码器电机端每转 A 相脉冲数 */
#define GEAR_RATIO         28    /* 减速比 1:28（直驱填 1） */

/* 输出轴每转 PCNT 计数 = A 相脉冲数 × 2（上下沿）× 减速比 */
#define PULSES_PER_REV     (ENCODER_PPR * 2 * GEAR_RATIO)

#define PI_F               3.14159265f
#define WHEEL_DIAMETER_MM  65.0f    /* 轮子直径；实测后按比例修正 */
#define TARGET_DISTANCE_MM 1000.0f  /* 目标前进距离 */

/* 目标脉冲 = 距离 / 轮周长 × 每转脉冲数 */
#define TARGET_PULSES \
    ((int32_t)(TARGET_DISTANCE_MM * (float)PULSES_PER_REV / (PI_F * WHEEL_DIAMETER_MM)))

/* 编码器计数方向：某个轮子的 rpm 一直显示负数，就把对应符号改成 (-1) */
#define ENCODER_1_SIGN     (+1)
#define ENCODER_2_SIGN     (+1)

#define MAX_RUN_MS         20000    /* 超时保护：20 秒还没到目标就强制停 */
#define START_DELAY_MS     3000     /* 上电倒计时，留出摆车的时间 */

/* ==================== 2. 全局状态 ==================== */

static volatile int32_t s_total[2]   = {0, 0};        /* 两轮累计脉冲 */
static volatile float   s_rpm[2]     = {0.0f, 0.0f};  /* 两轮实测转速(rpm) */
static volatile float   s_elapsed_s  = 0.0f;          /* 已运行时间(s) */
static volatile bool    s_done       = false;         /* 已到达目标 */
static volatile bool    s_aborted    = false;         /* 超时保护已触发 */

static PID_t           s_pid[2];
static median_filter_t s_filter[2];

/* ==================== 3. 工具函数 ==================== */

/* PID 输出 0~100 → 占空比 0~1，两路写法统一在这里 */
static void apply_duty(float duty1, float duty2)
{
    motor_speed_set(MOTOR_1_CHANNEL, duty1 * 0.01f);
    motor_speed_set(MOTOR_2_CHANNEL, duty2 * 0.01f);
}

/* 停车：占空比 0，方向脚保持原电平 → 滑行停止 */
static void stop_motors(void)
{
    motor_speed_set(MOTOR_1_CHANNEL, 0.0f);
    motor_speed_set(MOTOR_2_CHANNEL, 0.0f);
}

/* 结束时的总结：两轮脉冲差直接反映"直不直" */
static void print_summary(const char *tag)
{
    int32_t avg  = (s_total[0] + s_total[1]) / 2;
    int32_t diff = abs((int)(s_total[0] - s_total[1]));
    float   pct  = (avg > 0) ? (100.0f * (float)diff / (float)avg) : 0.0f;

    printf("\n[%s] 用时 %.2f s\n", tag, (double)s_elapsed_s);
    printf("[%s] M1 = %d 脉冲，M2 = %d 脉冲，平均 %d（目标 %d）\n",
           tag, (int)s_total[0], (int)s_total[1], (int)avg, (int)TARGET_PULSES);
    printf("[%s] 两轮差 %d 脉冲 = %.1f%%  %s\n",
           tag, (int)diff, (double)pct, (pct < 2.0f) ? "→ 算直" : "→ 跑偏");
}

/* ==================== 4. 速度闭环任务（100Hz） ==================== */

static void speed_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_us  = esp_timer_get_time();
    int64_t start_us = 0;
    bool    first    = true;

    for (;;)
    {
        /* 固定节拍：每 SAMPLE_MS 唤醒一次 */
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_MS));

        /* 读两路编码器，读完立刻清零 → 读到的就是本窗口增量 */
        int32_t raw1 = encoder_get_count(ENCODER_1) * ENCODER_1_SIGN;
        int32_t raw2 = encoder_get_count(ENCODER_2) * ENCODER_2_SIGN;
        encoder_reset(ENCODER_1);
        encoder_reset(ENCODER_2);

        /* 实测本窗口真实耗时，避免 ±9% 的转速假抖动 */
        int64_t now_us = esp_timer_get_time();
        float   dt_s   = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        if (dt_s <= 0.0f) continue;              /* 时间未前进，跳过 */
        if (first) { first = false; start_us = now_us; continue; }

        s_elapsed_s = (float)(now_us - start_us) / 1000000.0f;

        /* 累加里程 */
        s_total[0] += raw1;
        s_total[1] += raw2;

        /* 换算转速并滤波 */
        s_rpm[0] = median_filter_apply(&s_filter[0],
                     (float)raw1 / ((float)PULSES_PER_REV * dt_s) * 60.0f);
        s_rpm[1] = median_filter_apply(&s_filter[1],
                     (float)raw2 / ((float)PULSES_PER_REV * dt_s) * 60.0f);

        /* 已结束：保持零输出，不再动 */
        if (s_done || s_aborted)
        {
            stop_motors();
            continue;
        }

        /* 超时保护：防止编码器坏掉时电机一直转 */
        if ((now_us - start_us) / 1000 > MAX_RUN_MS)
        {
            s_aborted = true;
            stop_motors();
            print_summary("TIMEOUT");
            continue;
        }

        /* 两轮各自速度闭环，目标 rpm 相同 → 这就是"直走"的来源 */
        float duty1 = pid_calculate(&s_pid[0], TARGET_RPM, s_rpm[0], dt_s);
        float duty2 = pid_calculate(&s_pid[1], TARGET_RPM, s_rpm[1], dt_s);
        apply_duty(duty1, duty2);

        /* 到达目标：两轮平均脉冲够数就停 */
        int32_t avg = (s_total[0] + s_total[1]) / 2;
        if (avg >= TARGET_PULSES)
        {
            s_done = true;
            stop_motors();
            print_summary("ARRIVED");
        }
    }
}

/* ==================== 5. 调试打印任务（2Hz） ==================== */

static void printf_task(void *pvParameters)
{
    for (;;)
    {
        if (!s_done && !s_aborted)
        {
            printf("[%5.2fs] rpm %6.1f / %6.1f | 脉冲 %5d / %5d | 占空比 %3.0f%% / %3.0f%% | 目标 %d\n",
                   (double)s_elapsed_s,
                   (double)s_rpm[0], (double)s_rpm[1],
                   (int)s_total[0], (int)s_total[1],
                   (double)s_pid[0].output, (double)s_pid[1].output,
                   (int)TARGET_PULSES);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ==================== 6. 入口 ==================== */

void app_main(void)
{
    /* 6.1 硬件初始化 */
    pwm_init(Motor_1, LEDC_TIMER_1, MOTOR_1_CHANNEL);
    pwm_init(Motor_2, LEDC_TIMER_1, MOTOR_2_CHANNEL);
    IN_init(AIN_1, AIN_2);
    IN_init(BIN_1, BIN_2);

    /* 先把两路方向定成"向前"，PWM 保持 0 */
    revolve_set(AIN_1, AIN_2, MOTOR_1_FORWARD_DIR);
    revolve_set(BIN_1, BIN_2, MOTOR_2_FORWARD_DIR);
    stop_motors();

    encoder_init();

    for (int i = 0; i < 2; i++)
    {
        pid_init(&s_pid[i], PID_KP, PID_KI, PID_KD, PID_OUT_MIN, PID_OUT_MAX);
        median_filter_reset(&s_filter[i]);
    }

    /* 6.2 把这次要跑的目标打出来，方便对照 */
    printf("\n===== Motor_test：两轮直行 %.0f mm =====\n", (double)TARGET_DISTANCE_MM);
    printf("轮径 %.1f mm，每转 %d 脉冲 → 目标 %d 脉冲，目标转速 %.0f rpm\n",
           (double)WHEEL_DIAMETER_MM, PULSES_PER_REV,
           (int)TARGET_PULSES, (double)TARGET_RPM);
    printf("M1 前向=%s，M2 前向=%s（轮子反向就改 mygpio.h）\n",
           (MOTOR_1_FORWARD_DIR == first_direc) ? "first" : "second",
           (MOTOR_2_FORWARD_DIR == first_direc) ? "first" : "second");

    /* 6.3 倒计时，留出摆车/架空的时间 */
    for (int i = START_DELAY_MS / 1000; i > 0; i--)
    {
        printf("%d 秒后启动...\n", i);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    /* 6.4 开跑 */
    xTaskCreate(speed_task,  "speed",  4096, NULL, 5, NULL);
    xTaskCreate(printf_task, "printf", 4096, NULL, 4, NULL);

    /* app_main 返回后会被删除，保留空转循环喂看门狗 */
    while (1)
    {
        vTaskDelay(1);
    }
}
