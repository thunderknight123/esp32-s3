#include "PID.h"

/* ==================== 1. 初始化 ==================== */

void pid_init(PID_t *p, float kp, float ki, float kd, float ff,
              float out_min, float out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->ff = ff;

    p->out_min = out_min;
    p->out_max = out_max;

    /* 积分限幅取输出限幅的一半，且正负对称——超调时允许积分回退 */
    p->integ_min = -out_max * 0.5f;
    p->integ_max =  out_max * 0.5f;
    p->deadband = 0.0f;

    p->output = 0.0f;

    pid_reset(p);
}

/* ==================== 2. 复位 ==================== */

void pid_reset(PID_t *p)
{
    p->integral = 0.0f;
    p->prev_measure = 0.0f;
    p->prev_d = 0.0f;
}

/* ==================== 3. 计算 ==================== */

float pid_calculate(PID_t *p, float setpoint, float measure, float dt)
{
    /* 防止除 0 */
    if (dt <= 0.0f) return p->output;

    float error = setpoint - measure;

    /* 死区：误差很小时不动作，防止静态抖动 */
    if ( (error > -(p->deadband)) && (error < (p->deadband)) ) error = 0.0f;

    /* 条件积分（抗饱和）：只有输出没顶到限幅时才继续累积 */
    if (error > 0.0f)
    {
        if (p->output < p->out_max) p->integral += error * dt;
    }
    else if (error < 0.0f)
    {
        if (p->output > p->out_min) p->integral += error * dt;
    }

    /* 积分限幅（防止长时间堵转把积分喂爆） */
    if (p->integral > p->integ_max) p->integral = p->integ_max;
    if (p->integral < p->integ_min) p->integral = p->integ_min;

    /* 微分：用测量值的变化率而非误差变化率，避免设定值突变产生冲击 */
    float d_raw = -(measure - p->prev_measure) / dt;
    p->prev_measure = measure;

    /* 微分一阶低通，抑制噪声 */
    float alpha = 0.7f;
    p->prev_d = alpha * p->prev_d + (1.0f - alpha) * d_raw;

    /* 前馈 + PID：前馈让电机第一拍就有扭矩，不用等误差慢慢积累 */
    float out = p->ff * setpoint
              + p->kp * error
              + p->ki * p->integral
              + p->kd * p->prev_d;

    /* 输出限幅 */
    if (out > p->out_max) out = p->out_max;
    if (out < p->out_min) out = p->out_min;

    p->output = out;
    return out;
}
