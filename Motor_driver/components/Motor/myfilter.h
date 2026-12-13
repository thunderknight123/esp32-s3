#ifndef MYFILTER_H
#define MYFILTER_H

/* ==================== 中值滤波配置 ==================== */

/* 窗口长度，必须是奇数（3 / 5 / 7 ...），奇数才有唯一的中间值。
 * 窗口越大越平滑、但响应越慢，延迟约 (N/2) × SAMPLE_MS；N=5 时约 25ms。 */
#define RPM_MEDIAN_N 5

/* ==================== 对外接口 ==================== */

/* 对本次转速采样做中值滤波，返回窗口内的中值 */
float rpm_median_filter(float sample);

#endif
