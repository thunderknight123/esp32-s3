/*
 * 中值滤波：把最近 N 次样本排序后取中间值。
 *
 * 与滑动平均的区别：平均会被一个野值拉偏，中值把野值排到两端后直接忽略，
 * 更适合"偶尔蹦出一个离谱值"的测速场合。N=5 时上下各丢 2 个值。
 */

#include "myfilter.h"

/* ==================== 复位 ==================== */

void median_filter_reset(median_filter_t *f)
{
    f->idx = 0;
    f->ready = false;
    for (int i = 0; i < RPM_MEDIAN_N; i++)
    {
        f->buf[i] = 0.0f;
    }
}

/* ==================== 滤波 ==================== */

float median_filter_apply(median_filter_t *f, float sample)
{
    /* 1. 首次调用先用本样本填满整个窗口；
     *    否则初始的 0 会参与排序，前 N-1 次输出被拉低。 */
    if (!f->ready)
    {
        for (int i = 0; i < RPM_MEDIAN_N; i++)
        {
            f->buf[i] = sample;
        }
        f->ready = true;
    }

    /* 2. 写入本次样本，游标环形前进；
     *    覆盖最旧的那个，窗口内始终是最新的 N 个值，不必搬动数组。 */
    f->buf[f->idx] = sample;
    f->idx = (f->idx + 1) % RPM_MEDIAN_N;

    /* 3. 复制一份再排序：原数组是环形窗口，直接打乱就找不到最新位置了。 */
    float tmp[RPM_MEDIAN_N];
    for (int i = 0; i < RPM_MEDIAN_N; i++)
    {
        tmp[i] = f->buf[i];
    }

    /* 4. 冒泡排序升序；N=5 最多 10 次比较，开销可忽略。 */
    for (int i = 0; i < RPM_MEDIAN_N - 1; i++)
    {
        for (int j = 0; j < RPM_MEDIAN_N - 1 - i; j++)
        {
            if (tmp[j] > tmp[j + 1])
            {
                float t    = tmp[j];
                tmp[j]     = tmp[j + 1];
                tmp[j + 1] = t;
            }
        }
    }

    /* 5. 取中间值：N=5 返回"第 3 小"，两端各 2 个野值被丢弃。 */
    return tmp[RPM_MEDIAN_N / 2];
}
