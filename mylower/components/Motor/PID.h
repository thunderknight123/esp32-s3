#ifndef PID_H
#define PID_H

/* 定义Motor的PID的成员的值，以及目标rpm*/
#define M1_Kp 0.08f
#define M1_Ki 0.005f
#define M1_Kd 0.0f
#define M1_OUT_MIN 0.0f
#define M1_OUT_MAX 100.0f
#define M1_SETPOINT 90.0f

/* 定义变量*/
extern float out;

typedef struct {
    float kp, ki, kd;

    float integral;         /* 积分累加项 */
    float prev_measure;     /* 上次测量值（微分用） */
    float prev_d;           /* 上次微分（低通滤波用） */

    float out_min, out_max; /* 输出限幅 */
    float integ_min, integ_max; /* 积分限幅（抗饱和） */
    float deadband;         /* 死区 */
}PID_t;

/* 函数声明 */
void  pid_init(PID_t *p, float kp, float ki, float kd,                     /* 初始化PID控制器 */
               float out_min, float out_max);  
void  pid_reset(PID_t *p);                                                 /* 重置PID控制器 */
void  pid_set_gains(PID_t *p, float kp, float ki, float kd);               /* 设置PID增益 */                                                
float pid_calculate(PID_t *p, float setpoint, float measure, float dt);    /* 计算PID输出 */

#endif