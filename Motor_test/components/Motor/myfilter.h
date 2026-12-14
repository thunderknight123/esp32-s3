#ifndef MYFILTER_H
#define MYFILTER_H

#include <stdbool.h>

/* ==================== 中值滤波配置 ==================== */

/* 窗口长度，必须是奇数（3 / 5 / 7 ...），奇数才有唯一的中间值。
 * 窗口越大越平滑、但响应越慢，延迟约 (N/2) × SAMPLE_MS；N=5 时约 25ms。 */
#define RPM_MEDIAN_N 5

/* ==================== 滤波器实例 ==================== */

/* 每路电机各持有一个实例，互不影响 */
typedef struct {
    float buf[RPM_MEDIAN_N];   /* 环形窗口：最近 N 个样本 */
    int   idx;                 /* 下一个写入位置 */
    bool  ready;               /* 是否已用首个样本填满窗口 */
} median_filter_t;

/* ==================== 对外接口 ==================== */

void  median_filter_reset(median_filter_t *f);                 /* 清空窗口状态 */
float median_filter_apply(median_filter_t *f, float sample);   /* 传入新样本，返回中值 */

#endif
