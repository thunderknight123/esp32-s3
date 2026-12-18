/*
 * ============================================================================
 *  Motor_test —— 两轮差速：直行 1 米 + 原地转 180°
 * ----------------------------------------------------------------------------
 *  上电 → 倒计时 3 秒 → 两轮闭环直行 1 米 → 停稳 300ms
 *       → 电机2 反转（电机1 正转）原地转 180° → 滑行停车
 *
 *  控制循环（每 10ms 一轮）：
 *      读两路编码器 → 换算 rpm → 中值滤波 → 各自 PID → 各自占空比
 *
 *  直行：两轮目标 rpm 相同，累加带符号脉冲，平均到 TARGET_PULSES 停
 *  旋转：电机2 方向脚翻转，两轮都看 |rpm| 闭环，累加绝对值脉冲，到 TURN_PULSES 停
 *
 *  距离换算：(目标毫米 / 轮周长) × 每转脉冲数
 *  角度换算：轮距 / 轮径 × 每转脉冲数 × (角度/360)
 *
 *  改距离/轮径/轮距/转速看第 1 节；接线与引脚看《工程说明.md》。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "mypwm.h"
#include "mygpio.h"
#include "myencoder.h"
#include "myfilter.h"
#include "PID.h"
#include "led.h"
#include "wifi_ota.h"
#include "hc05.h"


/* ==================== 1. 配置宏 ==================== */

#define SAMPLE_MS          10    /* 采样/控制周期(ms)，10ms → 100Hz */

#define ENCODER_PPR        13    /* 编码器电机端每转 A 相脉冲数 */
#define GEAR_RATIO         28    /* 减速比 1:28（直驱填 1） */

/* 输出轴每转 PCNT 计数 = A 相脉冲数 × 2（上下沿）× 减速比 */
#define PULSES_PER_REV     (ENCODER_PPR * 2 * GEAR_RATIO)

#define PI_F               3.14159265f
#define WHEEL_DIAMETER_MM  63.7f      /* 轮子直径；实测后按比例修正 */
#define WHEEL_CIRCUMFERENCE_MM 200.0f /* 轮子周长，约等于 200mm */
#define TARGET_DISTANCE_MM 1000.0f    /* 目标前进距离 */

/* 目标脉冲 = 距离 / 轮周长 × 每转脉冲数 */
#define TARGET_PULSES \
    ((int32_t)(TARGET_DISTANCE_MM * (float)PULSES_PER_REV / (WHEEL_CIRCUMFERENCE_MM)))

/* 编码器计数方向：某个轮子的 rpm 一直显示负数，就把对应符号改成 (-1) */
#define ENCODER_1_SIGN     (+1)
#define ENCODER_2_SIGN     (-1)

#define MAX_RUN_MS         20000    /* 超时保护：20 秒还没跑完就强制停 */
#define START_DELAY_MS     3000     /* 上电倒计时，留出摆车的时间 */

/* ==================== 1.1 原地旋转参数 ==================== */

#define TRACK_WIDTH_MM     98.0f    /* 轮距标定值：实测转 180° 会多转 11.7°，
                                      原 106 按 106×180/191.7 修正，修正后还是不行，我干脆直接一个一个试
                                      这是含打滑的有效轮距，不必等于实测轮距 */
#define TURN_ANGLE_DEG     180.0f   /* 原地旋转角度 */

/* 每个轮子的目标脉冲 = 轮距/轮径 × 每转脉冲数 × 角度/360
 * （π 被约掉：每轮弧长 = π×轮距×角度/360，除以轮周长 π×轮径） */
#define TURN_PULSES \
    ((int32_t)(TRACK_WIDTH_MM / WHEEL_DIAMETER_MM * (float)PULSES_PER_REV \
               * (TURN_ANGLE_DEG / 360.0f)))

#define ROTATE_RPM         30.0f    /* 旋转时每个轮子的目标转速 */
#define ROTATE_PAUSE_MS    300      /* 直行停稳后再翻转方向，避免带着惯性反打 */

/* ==================== 1.1 串口输出模式 ====================
 *
 * 1 = VOFA+ 波形模式：串口**只**输出一帧四列数字，供 FireWater 协议解析
 *         每帧格式："rpm1,rpm2,duty1,duty2\n"
 *         帧内不允许出现任何非数字字符，否则 VOFA 解析失败
 * 0 = 人类可读日志模式：原来的中文日志、自检、总结全部恢复
 */
#define VOFA_WAVEFORM_MODE 1

#define LOG_INTERVAL_MS    20       /* 波形刷新周期(ms)：20ms = 50Hz */

/* ==================== 2. 全局状态 ==================== */

// /* 状态机：流程阶段 */
// typedef enum {
//     PHASE_STRAIGHT = 0,   /* 直行 1 米 */
//     PHASE_PAUSE,          /* 停稳，等待翻转方向 */
//     PHASE_ROTATE,         /* 原地旋转 */
//     PHASE_DONE            /* 全部完成 */
// } phase_t;

static volatile int32_t s_total[2]     = {0, 0};        /* 直行累计脉冲（带符号） */
static volatile int32_t s_rot_total[2] = {0, 0};        /* 旋转累计脉冲（绝对值） */
static volatile float   s_rpm[2]       = {0.0f, 0.0f};  /* 两轮实测转速(rpm) */
static volatile float   s_elapsed_s    = 0.0f;          /* 已运行时间(s) */
static volatile bool    s_aborted      = false;         /* 出故障/超时，已停车 */
static volatile bool s_rotate_started = false;
static volatile phase_t s_phase        = PHASE_PAUSE;
static int64_t          s_pause_until_us = 0;

static PID_t           s_pid[2];
static median_filter_t s_filter[2];

static int  s_sat_cycles[2] = {0, 0};         /* 连续饱和的周期数 */
static bool s_sat_warned[2] = {false, false}; /* 饱和警告是否已打过 */

static int s_neg_cycles[2] = {0, 0};          /* 连续读到负转速的周期数 */

/* 运行状态，作为 VOFA 的第 5 通道输出：
 *   0 = 直行中（含停稳等待）
 *   1 = 直行阶段 电机1 rpm 为负（故障），已停车
 *   2 = 直行阶段 电机2 rpm 为负（故障），已停车
 *   3 = 原地旋转中
 *   4 = 全部完成
 *   5 = 超时保护
 */
static volatile int s_state = 0;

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
#if !VOFA_WAVEFORM_MODE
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

/* 旋转完成时的总结 */
static void print_turn_summary(const char *tag)
{
    int32_t avg = (s_rot_total[0] + s_rot_total[1]) / 2;
    printf("\n[%s] 原地旋转完成：M1 = %d 脉冲，M2 = %d 脉冲，平均 %d（目标 %d）\n",
           tag, (int)s_rot_total[0], (int)s_rot_total[1], (int)avg, (int)TURN_PULSES);
}
#endif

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

        /* 时间过了多久*/
        s_elapsed_s = (float)(now_us - start_us) / 1000000.0f;

        /* 累加里程：直行用带符号值（两轮同向），旋转用绝对值（两轮反向），abs是取绝对值 */
        if (s_phase == PHASE_ROTATE)
        {
            s_rot_total[0] += abs((int)raw1);
            s_rot_total[1] += abs((int)raw2);
        }
        else
        {
            s_total[0] += raw1;
            s_total[1] += raw2;
        }

        /* 换算转速并滤波 */
        s_rpm[0] = median_filter_apply(&s_filter[0],
                     (float)raw1 / ((float)PULSES_PER_REV * dt_s) * 60.0f);
        s_rpm[1] = median_filter_apply(&s_filter[1],
                     (float)raw2 / ((float)PULSES_PER_REV * dt_s) * 60.0f);

        /* 全部结束：保持零输出，不再动 */
        if (s_phase == PHASE_DONE || s_aborted)
        {
            stop_motors();
            s_pid[0].output = 0.0f;   /* 让波形里的占空比也归零，而不是停在最后的值 */
            s_pid[1].output = 0.0f;
            continue;
        }

//         /* 超时保护：覆盖直行 + 旋转全程 */
//         if ((now_us - start_us) / 1000 > MAX_RUN_MS)
//         {
//             s_aborted = true;
//             s_state = 5;
//             stop_motors();
// #if !VOFA_WAVEFORM_MODE
//             print_summary("TIMEOUT");
// #endif
//             continue;
//         }

        if (s_phase == PHASE_STRAIGHT)
        {
            // 直行时，两轮同向
            revolve_set(AIN_1, AIN_2, MOTOR_1_FORWARD_DIR);
            revolve_set(BIN_1, BIN_2, MOTOR_2_FORWARD_DIR);

            /* 反转保护：只在直行阶段判断。
             * 旋转时电机2 本来就反着转，rpm 为负是正常的，不能当成故障。 */
            for (int i = 0; i < 2; i++)
            {
                if (s_rpm[i] < -5.0f) 
                    s_neg_cycles[i]++;
                else
                    s_neg_cycles[i] = 0;

                if (s_state == 0 && s_neg_cycles[i] >= 20)   /* 连续 200ms */
                {
                    s_state = 1 + i;      /* 1 = 电机1，2 = 电机2 */
                    //s_aborted = true;
                    stop_motors();
                }
            }
            //if (s_aborted) continue;

            /* 两轮各自速度闭环，目标 rpm 相同 → 这就是"直走"的来源 */
            float duty1 = pid_calculate(&s_pid[0], TARGET_RPM, s_rpm[0], dt_s);
            float duty2 = pid_calculate(&s_pid[1], TARGET_RPM, s_rpm[1], dt_s);
            apply_duty(duty1, duty2);

            /* 饱和检测：某一路长期顶在 100% 说明它带不动，或该路编码器读数偏低
             * （闭环把"测到的 60"当成真 60，实际可能只有一半） */
            for (int i = 0; i < 2; i++)
            {
                if (s_pid[i].output >= PID_OUT_MAX - 0.5f) 
                    s_sat_cycles[i]++;
                else
                    s_sat_cycles[i] = 0;

                if (!s_sat_warned[i] && s_sat_cycles[i] >= 100)   /* 100×10ms = 1s */
                {
                    s_sat_warned[i] = true;
#if !VOFA_WAVEFORM_MODE
                    printf("\n[WARN] 电机%d 占空比顶到 100%% 超过 1 秒，rpm 只有 %.1f（目标 %.0f）\n",
                           i + 1, (double)s_rpm[i], (double)TARGET_RPM);
                    printf("[WARN] 常见原因：该轮拖滞 / 供电不足 / 该轮编码器少计数\n");
#endif
                }
            }

            /* 到达 1 米 → 停车，进入停稳等待 */
            int32_t avg = (s_total[0] + s_total[1]) / 2;
            if (avg >= TARGET_PULSES)
            {
                stop_motors();
#if !VOFA_WAVEFORM_MODE
                print_summary("ARRIVED");
#endif
                s_phase = PHASE_PAUSE;
                //s_pause_until_us = now_us + (int64_t)ROTATE_PAUSE_MS * 1000;

                s_total[0] = 0;
                s_total[1] = 0;
            }
        }
        else if (s_phase == PHASE_PAUSE)
        {
            stop_motors();
            // if (now_us >= s_pause_until_us)
            // {
            //     /* 电机2 方向翻成反向；电机1 保持向前 → 原地旋转 */
            //     direction_t rev = (MOTOR_2_FORWARD_DIR == first_direc)  ? second_direc : first_direc;
                                
            //     revolve_set(BIN_1, BIN_2, rev);

            //     /* 换了方向、也换了目标转速，控制器和滤波器都重来 */
            //     pid_reset(&s_pid[0]);
            //     pid_reset(&s_pid[1]);
            //     median_filter_reset(&s_filter[0]);
            //     median_filter_reset(&s_filter[1]);
            //     s_rot_total[0] = 0;
            //     s_rot_total[1] = 0;

            //     s_phase = PHASE_ROTATE;
            //     s_state = 3;
            // }
        }
        else  if (s_phase == PHASE_ROTATE)  /* PHASE_ROTATE */
        {
            if (!s_rotate_started)
            {
                s_rotate_started = true;

                /* 电机2 方向翻成反向；电机1 保持向前 → 原地旋转 */
                direction_t rev = (MOTOR_2_FORWARD_DIR == first_direc)  ? second_direc : first_direc;
                                
                revolve_set(BIN_1, BIN_2, rev);

                /* 换了方向、也换了目标转速，控制器和滤波器都重来，但是注意：不能在旋转中重置，也就是不能不能跟着100hz的循环重置 */
                pid_reset(&s_pid[0]);
                pid_reset(&s_pid[1]);
                median_filter_reset(&s_filter[0]);
                median_filter_reset(&s_filter[1]);
                s_rot_total[0] = 0;
                s_rot_total[1] = 0;
                s_state = 3;
                
                s_rotate_started = true;
            }

            /* 两轮反向，速度环只看绝对值，目标 ROTATE_RPM */
            float duty1 = pid_calculate(&s_pid[0], ROTATE_RPM, fabsf(s_rpm[0]), dt_s);
            float duty2 = pid_calculate(&s_pid[1], ROTATE_RPM, fabsf(s_rpm[1]), dt_s);
            apply_duty(duty1, duty2);  

            int32_t avg = (s_rot_total[0] + s_rot_total[1]) / 2;
            if (avg >= TURN_PULSES)
            {
                stop_motors();
#if !VOFA_WAVEFORM_MODE
                print_turn_summary("TURNED");
#endif
                s_phase = PHASE_PAUSE;
                s_state = 4;

                s_rot_total[0] = 0;
                s_rot_total[1] = 0;

                s_rotate_started = false;
            }
        }
    }
}

/* ==================== 5. 串口输出任务 ==================== */

static void printf_task(void *pvParameters)
{
    for (;;)
    {
#if VOFA_WAVEFORM_MODE
        /* VOFA+ 选 "FireWater" 协议，波特率 115200，五通道顺序固定：
         *   ch0 = 电机1 转速(rpm)
         *   ch1 = 电机2 转速(rpm)
         *   ch2 = 电机1 占空比(0~1)
         *   ch3 = 电机2 占空比(0~1)
         *   ch4 = 状态（0 直行 / 1,2 直行故障 / 3 旋转中 / 4 全部完成 / 5 超时）
         * 帧内只有数字、逗号、换行 —— 不要加空格/单位/百分号！ */
        printf("%.1f,%.1f,%.3f,%.3f,%d\n",
               (double)s_rpm[0], (double)s_rpm[1],
               (double)s_pid[0].output * 0.01, (double)s_pid[1].output * 0.01,
               s_state);
#else
        if (s_phase != PHASE_DONE && !s_aborted)
        {
            printf("[%5.2fs] rpm %6.1f / %6.1f | 脉冲 %5d / %5d | 占空比 %3.0f%% / %3.0f%% | 目标 %d\n",
                   (double)s_elapsed_s,
                   (double)s_rpm[0], (double)s_rpm[1],
                   (int)s_total[0], (int)s_total[1],
                   (double)s_pid[0].output, (double)s_pid[1].output,
                   (int)TARGET_PULSES);
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(LOG_INTERVAL_MS));
    }
}

/* ==================== 6. 接收HC05数据任务 ==================== */
static void hc05_rx_task(void *pvParameters)
{
    uint8_t buf[64];          // 一次最多从 UART 读 64 个字节
    uart_event_t event;       // 用来保存“发生了什么事件”
    size_t line_len = 0;      // 当前这一行已经攒了多少字节
    bool overflow = false;    // 当前这一行是否已经超长
    bool head = false;        // 是否检测到包头

    for (;;)
    {
        // 1. 等待事件；没有事件就睡眠，不占 CPU
        xQueueReceive(s_uart_evt_queue, &event, portMAX_DELAY);

        if (event.type == UART_DATA) 
        {
            // 2. 只要缓冲区里还有数据，就分批读出来
            //uart_get_buffered_data_len 用来获取 UART 驱动的接收（RX）环形缓冲区里目前有多少字节已经收到，但还没有被你的程序读走
            size_t buffered = 0;
            while (uart_get_buffered_data_len(HC05_UART_NUM, &buffered) == ESP_OK && buffered > 0)  
            {
                uint32_t length = (buffered > sizeof(buf) ? sizeof(buf) : buffered);
                int len = hc05_read(buf, length);
                                
                // 3. 检测到包头后，一个字节一个字节交给处理函数，没有超长就把字节存进s_line数组，检测到/n就发送s_line数组的内容
                // 但是注意，串口是字节流，一个字节一个字节收发的，所以一个完整的数据可能会被分割在多个帧里面
                for (int i = 0; i < len; i++) 
                {
                    if (!head)
                    {
                        if (buf[i] == 'F')
                        {
                            head = true;
                        }
                        continue;
                    }
                    else if (head)
                    {
                        hc05_handle_byte((char)buf[i], &line_len, &overflow, &s_phase);

                        //检查发过来的数据是不是指令，是就改变状态机
                        
                        if (buf[i] == '\n')
                        {
                            head = false;
                        }
                    }
                }
            }
        } 
        else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL)
        {
            // 4. 数据太多导致溢出：清空输入，重新开始攒行
            uart_flush_input(HC05_UART_NUM);
            xQueueReset(s_uart_evt_queue);
            line_len = 0;
            overflow = false;
        }
    }
}

/* ==================== 6. 上电点动自检 ==================== */

/* 分别给两个电机固定占空比点动一下，打印各自的编码器增量。
 *
 * 判读方法：
 *   增量 = 0    → 该轮编码器没计数（查接线/引脚）
 *   增量 > 0    → 方向和编码器都正常
 *   增量 < 0    → 看轮子：轮子朝前但读数为负 → 改 ENCODER_x_SIGN 为 (-1)
 *                        轮子朝后           → 改 MOTOR_x_FORWARD_DIR
 */
#define STARTUP_CHECK_ENABLED 0
#define CHECK_DUTY            0.20f    /* 点动占空比 20% */
#define CHECK_MS              600      /* 每路点动时长 */
#define CHECK_GAP_MS          400      /* 两路之间的停顿，让轮子停稳 */

#if STARTUP_CHECK_ENABLED
static void startup_motor_check(void)
{
    printf("\n[CHECK] 电机 1 点动 %.0f%% / %d ms ...\n",
           (double)(CHECK_DUTY * 100.0f), CHECK_MS);
    encoder_reset(ENCODER_1);
    motor_speed_set(MOTOR_1_CHANNEL, CHECK_DUTY);
    vTaskDelay(pdMS_TO_TICKS(CHECK_MS));
    int32_t c1 = encoder_get_count(ENCODER_1);   /* 停之前读，避免把滑行算进来 */
    motor_speed_set(MOTOR_1_CHANNEL, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(CHECK_GAP_MS));

    printf("[CHECK] 电机 2 点动 %.0f%% / %d ms ...\n",
           (double)(CHECK_DUTY * 100.0f), CHECK_MS);
    encoder_reset(ENCODER_2);
    motor_speed_set(MOTOR_2_CHANNEL, CHECK_DUTY);
    vTaskDelay(pdMS_TO_TICKS(CHECK_MS));
    int32_t c2 = encoder_get_count(ENCODER_2);   /* 停之前读，避免把滑行算进来 */
    motor_speed_set(MOTOR_2_CHANNEL, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(CHECK_GAP_MS));

    /* 同样占空比下各自的转速：差异大说明两侧机械 / 电气 / 编码器不一致 */
    float sec     = (float)CHECK_MS / 1000.0f;
    float rpm1    = (float)c1 * 60.0f / ((float)PULSES_PER_REV * sec);
    float rpm2    = (float)c2 * 60.0f / ((float)PULSES_PER_REV * sec);
    float gap     = rpm1 - rpm2;
    float avg_rpm = (rpm1 + rpm2) / 2.0f;
    if (gap < 0.0f) gap = -gap;
    float gap_pct = (avg_rpm > 0.1f) ? (100.0f * gap / avg_rpm) : 0.0f;

    printf("[CHECK] 同一 %.0f%% 占空比：电机1 = %d 脉冲 (%.1f rpm)，电机2 = %d 脉冲 (%.1f rpm)\n",
           (double)(CHECK_DUTY * 100.0f), (int)c1, (double)rpm1, (int)c2, (double)rpm2);
    printf("[CHECK] 两轮转速差 %.0f%%\n", (double)gap_pct);

    printf("[CHECK] 编码器增量：电机1 = %d，电机2 = %d\n", (int)c1, (int)c2);
    printf("[CHECK] 0=不计数  正数=正常  负数=方向或编码器符号要改\n");

    /* 点动走过的路程不算进里程，清掉 */
    encoder_reset(ENCODER_1);
    encoder_reset(ENCODER_2);
}
#endif

/* ==================== 7. 入口 ==================== */

void app_main(void)
{
    /* 初始化 wifi 以无线烧录 */
    wifi_ota_start();
    /* 7.1 硬件初始化 */
    pwm_init(Motor_1, LEDC_TIMER_1, MOTOR_1_CHANNEL);
    pwm_init(Motor_2, LEDC_TIMER_1, MOTOR_2_CHANNEL);
    IN_init(AIN_1, AIN_2);
    IN_init(BIN_1, BIN_2);
    led_init();                                       // wifi 状态灯：连接状态为闪烁；连上则常亮

    /* 先把两路方向定成"向前"，PWM 保持 0 */
    revolve_set(AIN_1, AIN_2, MOTOR_1_FORWARD_DIR);
    revolve_set(BIN_1, BIN_2, MOTOR_2_FORWARD_DIR);

    encoder_init();

    hc05_init();

    /* 初始化两个Motor的各自的 PID 参数 */
    for (int i = 0; i < 2; i++)
    {
        pid_init(&s_pid[i], PID_KP, PID_KI, PID_KD, PID_FF_PER_RPM,
                 PID_OUT_MIN, PID_OUT_MAX);
        median_filter_reset(&s_filter[i]);
    }

    /* 7.2 把这次要跑的目标打出来，方便对照（波形模式下关闭） */
#if !VOFA_WAVEFORM_MODE
    printf("\n===== Motor_test: 直行 %.0f mm + 原地转 %.0f 度 =====\n",
           (double)TARGET_DISTANCE_MM, (double)TURN_ANGLE_DEG);
    printf("轮径 %.1f mm, 每转 %d 脉冲 → 直行目标 %d 脉冲，目标转速 %.0f rpm\n",
           (double)WHEEL_DIAMETER_MM, PULSES_PER_REV,
           (int)TARGET_PULSES, (double)TARGET_RPM);
    printf("轮距 %.1f mm → 旋转目标 %d 脉冲/轮，旋转转速 %.0f rpm\n",
           (double)TRACK_WIDTH_MM, (int)TURN_PULSES, (double)ROTATE_RPM);
    printf("M1 前向=%s, M2 前向=%s (轮子反向就改 mygpio.h) \n",
           (MOTOR_1_FORWARD_DIR == first_direc) ? "first" : "second",
           (MOTOR_2_FORWARD_DIR == first_direc) ? "first" : "second");
#endif

    /* 7.3 点动自检：分别转一下两个轮子，看方向和编码器是否正常 */
#if STARTUP_CHECK_ENABLED
    startup_motor_check();
#endif

    /* 7.4 倒计时，留出摆车/架空的时间 */
    for (int i = START_DELAY_MS / 1000; i > 0; i--)
    {
#if !VOFA_WAVEFORM_MODE
        printf("%d 秒后启动...\n", i);
#endif
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    /* 7.5 开跑 */
    xTaskCreate(speed_task,  "speed",  4096, NULL, 5, NULL);
    xTaskCreate(hc05_rx_task, "hc05", 4096, NULL, 5, NULL);
    xTaskCreate(printf_task, "printf", 4096, NULL, 4, NULL);

    /* app_main 返回后会被删除，保留空转循环喂看门狗 */
    while (1)
    {
        vTaskDelay(1);
    }
}
