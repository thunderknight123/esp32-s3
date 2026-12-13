#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "PID.h"

float out = 0.0f;

 /* 初始化PID控制器 */
void pid_init(PID_t *p, float kp, float ki, float kd,                    
               float out_min, float out_max)  
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;

    p->out_min = out_min;
    p->out_max = out_max;

    p->integ_min = out_min * 0.5f;
    p->integ_max = out_max * 0.5f;
    p->deadband = 0.0f;

    pid_reset(p);
}

/* 重置PID控制器 */
void  pid_reset(PID_t *p)
{
    p->integral = 0.0f;
    p->prev_measure = 0.0f;
    p->prev_d = 0.0f;
}

/* 
    计算PID输出：PID 不关心量纲（单位是任意的，把out的控制当作是“根据error的值‘尝试’换一种输出”），本质是：中间的换算全被增益（kp，ki，kd）吸收了
*/
float pid_calculate(PID_t *p, float setpoint, float measure, float dt)
{
    /* 防止除0 */
    if (dt <= 0.0f) return 0.0f;

    float error = setpoint - measure;

    /* 死区：误差很小时不动作（-deadband ~ deadband时，输出0），防止抖动 */
    if ( (error > -(p->deadband)) && (error < (p->deadband)) ) error = 0.0f;

    /* 积分（带限幅，防积分饱和） */
    //p->integral += error * dt;
    // if (p->integral > p->integ_max) p->integral = p->integ_max;
    // if (p->integral < p->integ_min) p->integral = p->integ_min;

    /* 我写的条件积分：只有输出没饱和时才积分 */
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

    /* 微分：用"测量值的变化率"而不是误差变化率，避免设定值突变产生冲击 */
    /* d_raw 是负的导数（负斜率）；因为目的是为了防止out-t图像“钻过”设定值而超调，因此需要一个数，它能随着斜率的增大而增大，那么当斜率大到要钻过去时，减去“kd * 它”，从而防止超调，斜率刚好就就满足这个数*/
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