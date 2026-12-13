#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "led.h"
#include "mypwm.h"
#include "mygpio.h"
#include "myencoder.h"
#include "PID.h"

/*
    *目的：驱动直流减速电机*

    先经过TB6612双路驱动稳压模块，再输出到直流减速电机

*/

/*定义宏*/
/*START*/

//SAMPLE_MS       Sample ms采样窗口（ms）
//ENCODER_PPR     Pulses Per Revolution 编码器每转脉冲数（电机端每转一圈输出多少脉冲（单相 A 的上升沿个数），看电机手册）
//GEAR_RATIO      Gear Ratio 齿轮比/减速比（看电机手册，如1：28代表输出端转一圈，电机端转28圈，直驱填 1）
//PULSES_PER_REV  Pulses Per Revolution 输出轴转一圈，PCNT 会计多少个计数
#define SAMPLE_MS 10
#define ENCODER_PPR 13
#define GEAR_RATIO 28
#define PULSES_PER_REV   (ENCODER_PPR * 2 * GEAR_RATIO)

#define DUTY_PRESENT 0.25

/*END*/


/*定义全局变量*/
/*START*/

float rpm_measure = 0;
int delta = 0;

PID_t Motor_1_PID;
/*END*/


/*==================== 中值滤波（新增） ====================*/
/*START*/
/*
    作用
    ----
    把"最近 N 次算出来的 rpm"存进一个窗口，排序后取中间的那个输出。
    这样偶发的野值（比如计数撞上限造成的 247000、或者某次采样被拖慢造成的 180）
    排序后会被扔到两端，影响不到"中间值"，输出就稳了。

    和"滑动平均"的区别
    ------------------
    滑动平均：窗口里所有值相加再除以 N → 一个野值会把整体拉偏
    中值滤波：排序后直接取中间        → 野值排到两端，直接被忽略
    所以测速这种"偶尔蹦出一个离谱值"的场合，中值比平均更合适。

    参数说明
    --------
    RPM_MEDIAN_N : 窗口大小，也就是"看最近几次采样"。
                   必须是奇数（3 / 5 / 7 ...），奇数才有唯一的"中间那个"。
                   N = 5 表示看最近 5 次采样（5 × SAMPLE_MS = 50ms）。

    代价
    ----
    N 越大越平滑，但响应越慢，延迟约为 (N/2) × SAMPLE_MS。
    N = 5、SAMPLE_MS = 10ms 时，延迟约 25ms，对转速环完全够用。

    如果还想更平滑：把 RPM_MEDIAN_N 改成 7（延迟 35ms）；
    如果嫌响应慢：改成 3（延迟 15ms，但只能挡掉 1 个野值）。
*/
#define RPM_MEDIAN_N    5

static float rpm_median_buf[RPM_MEDIAN_N];   // 窗口：保存最近 N 个 rpm 值
static int   rpm_median_idx   = 0;           // 写入位置（环形：0→1→…→N-1→0）
static bool  rpm_median_ready = false;       // 窗口是否已经用第一个值填满过

/*
    中值滤波：传入本次采到的值，返回窗口内的中值
*/
static float rpm_median_filter(float sample)
{
    /*
        第 1 步：第一次调用时，用这个值把整个窗口填满。
                不填的话，窗口里初始的 0 会参与排序，
                前 N-1 次的输出会被 0 拉低。
    */
    if (!rpm_median_ready)
    {
        for (int i = 0; i < RPM_MEDIAN_N; i++)
        {
            rpm_median_buf[i] = sample;
        }
        rpm_median_ready = true;
    }

    /*
        第 2 步：把本次值放进窗口，游标环形前进。
                "环形"的含义：写到最后一个位置之后回到 0 继续写，
                这样窗口里永远保留最新的 N 个值，不需要挪动数组。
    */
    rpm_median_buf[rpm_median_idx] = sample;
    rpm_median_idx = (rpm_median_idx + 1) % RPM_MEDIAN_N;

    /*
        第 3 步：复制一份再排序。
                不能直接排 rpm_median_buf —— 它是环形窗口，
                一旦打乱就分不清哪个是"最新"的了，下一轮的覆盖位置就错了。
    */
    float tmp[RPM_MEDIAN_N];
    for (int i = 0; i < RPM_MEDIAN_N; i++)
    {
        tmp[i] = rpm_median_buf[i];
    }

    /*
        第 4 步：冒泡排序（N 只有 5，最多 10 次比较，CPU 开销可以忽略）。
                排完之后 tmp[0] 最小，tmp[N-1] 最大。
    */
    for (int i = 0; i < RPM_MEDIAN_N - 1; i++)
    {
        for (int j = 0; j < RPM_MEDIAN_N - 1 - i; j++)
        {
            if (tmp[j] > tmp[j + 1])
            {
                float t    = tmp[j];
                tmp[j]     = tmp[j + 1];
                tmp[j + 1] = t;
            }
        }
    }

    /*
        第 5 步：返回中间那个。
                N = 5 时返回 tmp[2]，也就是"第 3 小"的那个值，
                上下各有 2 个值被丢掉 —— 这就是它能挡住野值的原因。
    */
    return tmp[RPM_MEDIAN_N / 2];
}
/*END*/


/*定义FreeRTOS的任务*/
/*START*/
static void speed_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    bool first = true;
    int64_t last_us = esp_timer_get_time();      // 【新增】上一次采样的时刻，单位：微秒（开机起算）

    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_MS));   // ← 固定节拍，这个很重要，它计算下一次醒来的时间 = last_wake + SAMPLE_MS，它决定了每 SAMPLE_MS 采样一次

        delta = encoder_get_count();  //因为每次都清零，得到的值就是变化的
        encoder_reset();           //读完立刻清，防止达到上下限

        /* ======== 【新增】实测这一次采样真正花了多少时间（不再假设刚好 10ms） ========
           为什么加：vTaskDelayUntil 的唤醒只能对齐到 1ms 的 tick，
                     实际窗口会是 9.5~10.5ms 之间跳；
                     用假设的 10ms 去除，转速就会有 ±9% 的假抖动。
                     这里直接量出真实耗时，除的时候用真值，抖动就消失了。
           ====================================================================== */
        int64_t now_us = esp_timer_get_time();                  // 本次采样时刻（微秒），读的是 ESP32 内部微秒计时器
        int64_t diff_us = now_us - last_us;                     // 与上次采样的间隔（微秒）＝ 这次窗口的真实长度
        last_us = now_us;                                       // 存下来，给下一次做差用
        float   dt_s = (float)diff_us / 1000000.0f;             // 换算成秒（1e6 微秒 = 1 秒）

        if (dt_s <= 0.0f)                                       // 极端保护：万一时间没前进，跳过这次，避免除以 0
        {
            continue;
        }

        if (first)                 // 第一次没有参考值，跳过
        {
            first = false;
            continue;
        }
        

        // delta 个脉冲 / dt_s 秒
        // → 每秒脉冲数 = delta / dt_s
        // → 每分钟转数 = 每秒脉冲数 / 每转脉冲数 × 60
        //rpm是：Revolutions Per Minutes 每分钟多少转
        rpm_measure = (float)delta / ((float)PULSES_PER_REV * dt_s) * 60.0f;

        rpm_measure = rpm_median_filter(rpm_measure);   // 【新增】中值滤波：这次算出的 rpm 先过滤再输出

        out = pid_calculate(&Motor_1_PID, M1_SETPOINT, rpm_measure, dt_s);

        motor_speed_set(out * 0.01);

    }
}
/*END*/

static void printf_task(void *pvParameters)
{
    for (;;)
    {
        printf("%d,%.1f,%.2f\n", delta, rpm_measure, out * 0.01);  
        vTaskDelay(pdMS_TO_TICKS(50));                    //这个vTaskDelay是必要的，不然太快了有问题，20Hz的打印频率就够了
    }
}

//电机测试

// void app_main(void)
// {
//     pwm_init(Motor_1, LEDC_TIMER_1, LEDC_CHANNEL_0);
//     IN_init(AIN_1, AIN_2);

//     revolve_set(AIN_1, AIN_2, first_direc);

//     motor_speed_set(0.75f);
//     vTaskDelay(pdMS_TO_TICKS(2000));
//     motor_speed_set(0.5f);
//     vTaskDelay(pdMS_TO_TICKS(2000));
//     motor_speed_set(0.25f);
//     vTaskDelay(pdMS_TO_TICKS(1000));
//     motor_speed_set(0.0f);

//     while(1)
//     {
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
// }


void app_main(void)
{
    //初始化
    pwm_init(Motor_1, LEDC_TIMER_1, LEDC_CHANNEL_0);
    IN_init(AIN_1, AIN_2);
    encoder_init();
    pid_init(&Motor_1_PID, M1_Kp, M1_Ki, M1_Kd, M1_OUT_MIN, M1_OUT_MAX);

    //设置旋转方向
    revolve_set(AIN_1, AIN_2, second_direc);

    //motor_speed_set((float)0.25);
    
    xTaskCreate(speed_task, "speed", 4096, NULL, 5, NULL);
    xTaskCreate(printf_task, "printf", 4096, NULL, 5, NULL);
    //vTaskDelete(NULL);

    while(1)
    {
        vTaskDelay(1);  //看门狗就盯着 IDLE0 有没有按时运行，5 秒没运行就报，除了Delay，vTaskDelete(NULL);也可以，它是直接删掉main.c，任务函数 ≠ app_main，不影响运行
    }
}
