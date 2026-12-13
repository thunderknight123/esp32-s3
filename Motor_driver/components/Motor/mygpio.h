#ifndef MYGPIO_H
#define MYGPIO_H

/* ==================== 方向引脚 ==================== */

#define AIN_1 GPIO_NUM_18   /* TB6612 AIN1 */
#define AIN_2 GPIO_NUM_17   /* TB6612 AIN2 */

#include <stdint.h>

/* ==================== 旋转方向 ==================== */

/* 两个方向互为反向：AIN1/AIN2 = 1/0 或 0/1 */
typedef enum {
    first_direc = 0,    /* AIN1=1, AIN2=0 */
    second_direc,       /* AIN1=0, AIN2=1 */
}direction_t;

/* ==================== 对外接口 ==================== */

void IN_init(gpio_num_t IN1, gpio_num_t IN2);                              /* 初始化方向引脚 */
void revolve_set(gpio_num_t IN1, gpio_num_t IN2, direction_t direction);   /* 设置旋转方向 */

#endif
