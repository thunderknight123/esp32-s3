#ifndef MYGPIO_H
#define MYGPIO_H

/* ==================== 方向引脚 ==================== */

#define AIN_1 GPIO_NUM_6     /* 电机 1 方向脚 1（TB6612 AIN1）*/
#define AIN_2 GPIO_NUM_5     /* 电机 1 方向脚 2（TB6612 AIN2）*/
#define BIN_1 GPIO_NUM_7     /* 电机 2 方向脚 1（TB6612 BIN1）*/
#define BIN_2 GPIO_NUM_15    /* 电机 2 方向脚 2（TB6612 BIN2）*/

#include <stdint.h>

/* ==================== 旋转方向 ==================== */

/* 两个方向互为反向：IN1=1/IN2=0 或 IN1=0/IN2=1 */
typedef enum {
    first_direc = 0,    /* IN1=1, IN2=0 */
    second_direc,       /* IN1=0, IN2=1 */
}direction_t;

/* ==================== 每个电机"向前"的方向 ====================
 *
 * 判断规则（看轮子实际转向）：
 *   两个轮子都朝前        → 保持现在这两个值
 *   只有一个轮子反了      → 只改那一个
 *   两个都反了            → 两个一起改
 *
 * 当前取值依据：电机 1 沿用 Motor_driver 里已验证过的 second_direc；
 * 电机 2 最初按"镜像安装"猜成 first_direc，实测两轮转向相反，
 * 说明这辆车不是镜像安装，故改为与电机 1 相同。
 */
#define MOTOR_1_FORWARD_DIR  second_direc
#define MOTOR_2_FORWARD_DIR  second_direc

/* ==================== 对外接口 ==================== */

void IN_init(gpio_num_t IN1, gpio_num_t IN2);                              /* 初始化方向引脚 */
void revolve_set(gpio_num_t IN1, gpio_num_t IN2, direction_t direction);   /* 设置旋转方向 */

#endif
