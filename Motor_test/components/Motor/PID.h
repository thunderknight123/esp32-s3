#ifndef PID_H
#define PID_H

/* ==================== 速度环参数（两轮共用） ==================== */

#define PID_KP        0.08f    /* 比例系数 */
#define PID_KI        0.005f   /* 积分系数 */
#define PID_KD        0.0f     /* 微分系数（本工程未启用） */
#define PID_OUT_MIN   0.0f     /* 输出下限，对应占空比 0% */
#define PID_OUT_MAX   100.0f   /* 输出上限，对应占空比 100% */

#define TARGET_RPM    60.0f    /* 两个轮子的共同目标转速(rpm) */

/* ==================== 控制器结构体 ==================== */

typedef struct {
    float kp, ki, kd;

    float integral;              /* 积分累加项 */
    float prev_measure;          /* 上次测量值（微分用） */
    float prev_d;                /* 上次微分（一阶低通后的值） */

    float out_min, out_max;      /* 输出限幅 */
    float integ_min, integ_max;  /* 积分限幅（抗饱和） */
    float deadband;              /* 死区：|误差| < deadband 时按 0 处理 */

    float output;                /* 最近一次输出，条件积分据此判断是否饱和 */
} PID_t;

/* ==================== 对外接口 ==================== */

/* 初始化：设定增益与输出限幅，并复位内部状态 */
void pid_init(PID_t *p, float kp, float ki, float kd,
              float out_min, float out_max);

/* 复位：清空积分、微分历史 */
void pid_reset(PID_t *p);

/* 计算一次 PID 输出，dt 为本次与上次计算的间隔（秒） */
float pid_calculate(PID_t *p, float setpoint, float measure, float dt);

#endif
