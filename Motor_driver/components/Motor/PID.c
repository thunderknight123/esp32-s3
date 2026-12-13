#include "PID.h"

/* ==================== 1. 全局输出 ==================== */

float out = 0.0f;

/* ==================== 2. 初始化 ==================== */

void pid_init(PID_t *p, float kp, float ki, float kd,
              float out_min, float out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;

    p->out_min = out_min;
    p->out_max = out_max;

    /* 积分限幅取输出限幅的一半，防止积分项单独顶满输出 */
    p->integ_min = out_min * 0.5f;
    p->integ_max = out_max * 0.5f;
    p->deadband = 0.0f;

    pid_reset(p);
}

/* ==================== 3. 复位 ==================== */

void pid_reset(PID_t *p)
{
    p->integral = 0.0f;
    p->prev_measure = 0.0f;
    p->prev_d = 0.0f;
}

/* ==================== 4. 计算 ==================== */

/* PID 不关心量纲：中间换算全被 kp/ki/kd 吸收了，
 * 所以输入输出可以是任意单位（这里输入 rpm、输出 0~100 的占空比）。 */
float pid_calculate(PID_t *p, float setpoint, float measure, float dt)
{
    /* 防止除 0 */
    if (dt <= 0.0f) return 0.0f;

    float error = setpoint - measure;

    /* 死区：误差很小时不动作，防止静态抖动 */
    if ( (error > -(p->deadband)) && (error < (p->deadband)) ) error = 0.0f;

    /* 旧写法（已停用，仅留作对照）：无条件积分 + 事后限幅
    //p->integral += error * dt;
    // if (p->integral > p->integ_max) p->integral = p->integ_max;
    // if (p->integral < p->integ_min) p->integral = p->integ_min;
    */

    /* 条件积分（抗饱和）：只有输出没顶到限幅时才继续累积 */
    if (error > 0.0f)
    {
        if (out < p->out_max)
        {
            p->integral += error * dt;
        }
    }
    else if(error < 0.0f)
    {
        if (out > p->out_min)
        {
            p->integral += error * dt;
        }
    }

    /* 微分：用测量值的变化率而非误差变化率，避免设定值突变产生冲击。
     * d_raw 取负号，使"转速上升越快，它越大"，从而在接近目标时把输出往下拉，抑制超调。 */
    float d_raw = -(measure - p->prev_measure) / dt;
    p->prev_measure = measure;

    /* 微分一阶低通，抑制噪声 */
    float alpha = 0.7f;
    p->prev_d = alpha * p->prev_d + (1.0f - alpha) * d_raw;

    out = p->kp * error
        + p->ki * p->integral
        + p->kd * p->prev_d;

    /* 输出限幅 */
    if (out > p->out_max) out = p->out_max;
    if (out < p->out_min) out = p->out_min;

    return out;
}
