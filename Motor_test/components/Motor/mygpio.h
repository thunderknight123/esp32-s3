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
 * 差速车上两个电机是镜像安装的，所以"都向前"往往对应相反的 IN 电平。
 *
 * 架空试跑时看两个轮子：都朝前 → 不用动；
 * 哪一个反转了，就把对应那一行改成另一个值。
 */
#define MOTOR_1_FORWARD_DIR  second_direc
#define MOTOR_2_FORWARD_DIR  first_direc

/* ==================== 对外接口 ==================== */

void IN_init(gpio_num_t IN1, gpio_num_t IN2);                              /* 初始化方向引脚 */
void revolve_set(gpio_num_t IN1, gpio_num_t IN2, direction_t direction);   /* 设置旋转方向 */

#endif
