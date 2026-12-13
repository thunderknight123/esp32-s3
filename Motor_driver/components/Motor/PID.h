#ifndef PID_H
#define PID_H

/* ==================== 1. 电机 1 的 PID 参数 ==================== */

#define M1_Kp        0.08f    /* 比例系数 */
#define M1_Ki        0.005f   /* 积分系数 */
#define M1_Kd        0.0f     /* 微分系数（本工程未启用） */
#define M1_OUT_MIN   0.0f     /* 输出下限，对应占空比 0% */
#define M1_OUT_MAX   100.0f   /* 输出上限，对应占空比 100% */
#define M1_SETPOINT  90.0f    /* 目标转速(rpm) */

/* ==================== 2. 控制器结构体 ==================== */

typedef struct {
    float kp, ki, kd;

    float integral;              /* 积分累加项 */
    float prev_measure;          /* 上次测量值（微分用） */
    float prev_d;                /* 上次微分（一阶低通后的值） */

    float out_min, out_max;      /* 输出限幅 */
    float integ_min, integ_max;  /* 积分限幅（抗饱和） */
    float deadband;              /* 死区：|误差| < deadband 时按 0 处理 */
} PID_t;

/* ==================== 3. 全局输出 ==================== */

extern float out;   /* PID 最近一次输出，范围 0~100 */

/* ==================== 4. 对外接口 ==================== */

/* 初始化：设定增益与输出限幅，并复位内部状态 */
void pid_init(PID_t *p, float kp, float ki, float kd,
              float out_min, float out_max);

/* 复位：清空积分、微分历史 */
void pid_reset(PID_t *p);

/* 设置增益（本工程未实现、未调用） */
void pid_set_gains(PID_t *p, float kp, float ki, float kd);

/* 计算一次 PID 输出，dt 为本次与上次计算的间隔（秒） */
float pid_calculate(PID_t *p, float setpoint, float measure, float dt);

#endif
