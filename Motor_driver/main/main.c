/*
 * ============================================================================
 *  Motor_driver —— 直流减速电机闭环调速
 * ----------------------------------------------------------------------------
 *  硬件链路：ESP32-S3 → TB6612 双路驱动（稳压）→ 直流减速电机 → 霍尔编码器
 *
 *  控制链路（每 10ms 一轮）：
 *      PCNT 读编码器计数 → 换算转速 rpm → 中值滤波 → PID → PWM 占空比 → 电机
 *
 *  引脚分配、各变量含义见项目根目录《工程说明.md》。
 * ============================================================================
 */

#include <stdio.h>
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

#define SAMPLE_MS       10    /* 采样/控制周期(ms)，10ms → 100Hz */
#define ENCODER_PPR     13    /* 编码器电机端每转 A 相脉冲数（查电机手册） */
#define GEAR_RATIO      28    /* 减速比 1:28（直驱填 1） */

/* 输出轴每转 PCNT 计数 = A 相脉冲数 × 2（上下沿）× 减速比 */
#define PULSES_PER_REV  (ENCODER_PPR * 2 * GEAR_RATIO)

/* ==================== 2. 全局状态 ==================== */

float  rpm_measure = 0;   /* 滤波后的实测转速(rpm) */
int    delta       = 0;   /* 本采样窗口内的编码器计数增量 */

PID_t  Motor_1_PID;       /* 电机 1 的 PID 控制器实例 */

/* ==================== 3. 速度闭环任务（100Hz） ==================== */

static void speed_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    bool  first   = true;                    /* 首个样本无参考值，丢弃 */
    int64_t last_us = esp_timer_get_time();  /* 上次采样时刻(us) */

    for (;;)
    {
        /* 固定节拍：每 SAMPLE_MS 唤醒一次 */
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_MS));

        delta = encoder_get_count();  /* PCNT 读后清零，故读到的就是本窗口增量 */
        encoder_reset();              /* 读完立刻清，防止计数撞上下限 */

        /* 实测本窗口真实耗时。唤醒只能对齐到 1ms tick，窗口实际在 9.5~10.5ms
         * 之间跳；若按假设的 10ms 去除，转速会有 ±9% 的假抖动。 */
        int64_t now_us  = esp_timer_get_time();
        int64_t diff_us = now_us - last_us;
        last_us = now_us;
        float   dt_s    = (float)diff_us / 1000000.0f;

        if (dt_s <= 0.0f)  /* 保护：时间未前进则跳过，避免除以 0 */
        {
            continue;
        }

        if (first)  /* 第一次没有参考值，跳过 */
        {
            first = false;
            continue;
        }

        /* 转速换算：每秒脉冲数 = delta / dt_s
         *           每分钟转数 = 每秒脉冲数 / 每转脉冲数 × 60 */
        rpm_measure = (float)delta / ((float)PULSES_PER_REV * dt_s) * 60.0f;

        rpm_measure = rpm_median_filter(rpm_measure);  /* 中值滤波挡野值 */

        out = pid_calculate(&Motor_1_PID, M1_SETPOINT, rpm_measure, dt_s);

        motor_speed_set(LEDC_CHANNEL_0, out * 0.01);  /* PID 输出 0~100 → 占空比 0~1 */

    }
}

/* ==================== 4. 调试打印任务（20Hz） ==================== */

static void printf_task(void *pvParameters)
{
    for (;;)
    {
        /* 格式：编码器计数, 实测rpm, 占空比 */
        printf("%d,%.1f,%.2f\n", delta, rpm_measure, out * 0.01);

        /* 打印太快会拖累系统，20Hz 足够观察 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ==================== 5. 入口 ==================== */

void app_main(void)
{
    /* 初始化：PWM → 方向引脚 → 编码器 → PID */
    pwm_init(Motor_1, LEDC_TIMER_1, LEDC_CHANNEL_0);
    IN_init(AIN_1, AIN_2);
    encoder_init();
    pid_init(&Motor_1_PID, M1_Kp, M1_Ki, M1_Kd, M1_OUT_MIN, M1_OUT_MAX);

    /* 旋转方向：first_direc / second_direc 互为反向 */
    revolve_set(AIN_1, AIN_2, second_direc);

    /* 开环测试用：直接给占空比，不经过 PID */
    //motor_speed_set(LEDC_CHANNEL_0, (float)0.25);

    xTaskCreate(speed_task,  "speed",  4096, NULL, 5, NULL);
    xTaskCreate(printf_task, "printf", 4096, NULL, 5, NULL);

    /* app_main 返回后会被删除，必须留一个空转循环让 IDLE0 按时运行，
     * 否则 5 秒后触发任务看门狗。
     * 也可以换成 vTaskDelete(NULL)，直接删掉 app_main 这个任务，不影响别的任务。 */
    //vTaskDelete(NULL);

    while(1)
    {
        vTaskDelay(1);
    }
}

/* ==================== 附录：开环 PWM 测试（整段已注释） ==================== */
/*
// 不接编码器/PID，只验证驱动板和接线方向：0.75 → 0.5 → 0.25 → 停
// void app_main(void)
// {
//     pwm_init(Motor_1, LEDC_TIMER_1, LEDC_CHANNEL_0);
//     IN_init(AIN_1, AIN_2);
//
//     revolve_set(AIN_1, AIN_2, first_direc);
//
//     motor_speed_set(LEDC_CHANNEL_0, 0.75f);
//     vTaskDelay(pdMS_TO_TICKS(2000));
//     motor_speed_set(LEDC_CHANNEL_0, 0.5f);
//     vTaskDelay(pdMS_TO_TICKS(2000));
//     motor_speed_set(LEDC_CHANNEL_0, 0.25f);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//     motor_speed_set(LEDC_CHANNEL_0, 0.0f);
//
//     while(1)
//     {
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
// }
*/
