#ifndef PID_H
#define PID_H

/* ==================== 速度环参数（两轮共用） ====================
 *
 * 量纲说明：误差单位是 rpm，输出单位是"百分比占空比 0~100"。
 * 这三个增益必须按这个量纲配，否则输出会小到推不动电机。
 *
 * 上电第一拍 rpm=0、误差 60 时：
 *   前馈 = FF_PER_RPM × 60 = 18%
 *   P    = KP × 60        = 15%
 *   合计 ≈ 33% → 足够克服静摩擦直接起步
 * 稳态时误差趋零，由前馈和积分支住占空比。
 */
#define PID_FF_PER_RPM 0.30f   /* 前馈：每 1 rpm 对应多少 % 占空比 */
#define PID_KP         0.25f   /* 比例：每 1 rpm 误差补多少 % */
#define PID_KI         0.60f   /* 积分：误差(rpm·s) → % 占空比 */
#define PID_KD         0.03f   /* 微分：抑制超调 */

#define PID_OUT_MIN    0.0f    /* 输出下限，对应占空比 0% */
#define PID_OUT_MAX  100.0f    /* 输出上限，对应占空比 100% */

#define TARGET_RPM    60.0f    /* 两个轮子的共同目标转速(rpm) */

/* ==================== 控制器结构体 ==================== */

typedef struct {
    float kp, ki, kd;

    float integral;              /* 积分累加项（单位 rpm·s） */
    float prev_measure;          /* 上次测量值（微分用） */
    float prev_d;                /* 上次微分（一阶低通后的值） */

    float out_min, out_max;      /* 输出限幅 */
    float integ_min, integ_max;  /* 积分限幅（抗饱和） */
    float deadband;              /* 死区：|误差| < deadband 时按 0 处理 */

    float ff;                    /* 前馈系数：% 占空比 / rpm */
    float output;                /* 最近一次输出，条件积分据此判断是否饱和 */
} PID_t;

/* ==================== 状态机：流程阶段 ==================== */
typedef enum {
    PHASE_STRAIGHT = 0,   /* 直行 1 米 */
    PHASE_PAUSE,          /* 停稳，等待翻转方向 */
    PHASE_ROTATE,         /* 原地旋转 */
    PHASE_DONE            /* 全部完成 */
} phase_t;

/* ==================== 对外接口 ==================== */

/* 初始化：设定增益、前馈系数与输出限幅，并复位内部状态 */
void pid_init(PID_t *p, float kp, float ki, float kd, float ff,
              float out_min, float out_max);

/* 复位：清空积分、微分历史 */
void pid_reset(PID_t *p);

/* 计算一次 PID 输出（含前馈），dt 为本次与上次计算的间隔（秒） */
float pid_calculate(PID_t *p, float setpoint, float measure, float dt);

#endif
