#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "HC05.h"
#include "wifi_ota.h"
#include "icm20948.h"
#include "icm20948_i2c.h"
#include "icm_bus.h"

#define DMP_PERIOD_MS 20          // 主循环间隔（ms）
#define QUAT_SCALE 1073741824.0   // DMP 四元数定点比例：2^30

// 初始化 DMP，并启用 Quat9 四元数输出
static void dmp_init(icm20948_device_t *icm)
{
    icm20948_init_dmp_sensor_with_defaults(icm);
    inv_icm20948_enable_dmp_sensor(icm, INV_ICM20948_SENSOR_ORIENTATION, 1);
    inv_icm20948_set_dmp_sensor_period(icm, DMP_ODR_Reg_Quat9, 0);
    icm20948_enable_fifo(icm, true);
    icm20948_enable_dmp(icm, true);
    icm20948_reset_dmp(icm);
    icm20948_reset_fifo(icm);
}

void app_main(void)
{
    wifi_ota_start();                 // 启动 WiFi/OTA
    hc05_init();                      // 初始化 HC-05 串口

    icm_bus_init();                   // 初始化 I2C 总线（GPIO39/40）
    icm0948_config_i2c_t cfg = {
        .i2c_port = ICM_BUS_I2C_PORT,
        .i2c_addr = ICM_20948_I2C_ADDR_AD0,
    };
    icm20948_device_t icm;            // ICM-20948 驱动对象
    icm20948_init_i2c(&icm, &cfg);    // 绑定 I2C 驱动

    icm20948_sw_reset(&icm);          // 软件复位
    vTaskDelay(pdMS_TO_TICKS(250));   // 等待复位完成

    icm20948_internal_sensor_id_bm sensors =
        (icm20948_internal_sensor_id_bm)(ICM_20948_INTERNAL_ACC | ICM_20948_INTERNAL_GYR); // 加速度计+陀螺仪
    icm20948_set_sample_mode(&icm, sensors, SAMPLE_MODE_CONTINUOUS); // 连续采样

    icm20948_fss_t fss = { .a = GPM_2, .g = DPS_250 }; // 量程：±2g、±250°/s
    icm20948_set_full_scale(&icm, sensors, fss);        // 写入量程
    icm20948_sleep(&icm, false);                        // 唤醒
    icm20948_low_power(&icm, false);                    // 退出低功耗

    dmp_init(&icm);                   // 启动 DMP

    while (1)
    {
        icm_20948_DMP_data_t data;    // 一帧 DMP 数据
        icm20948_status_e status = inv_icm20948_read_dmp_data(&icm, &data);

        if ((status == ICM_20948_STAT_OK || status == ICM_20948_STAT_FIFO_MORE_DATA_AVAIL) &&  (data.header & DMP_header_bitmap_Quat9))
        {
            double q1 = (double)data.Quat9.Data.Q1 / QUAT_SCALE; // q1
            double q2 = (double)data.Quat9.Data.Q2 / QUAT_SCALE; // q2
            double q3 = (double)data.Quat9.Data.Q3 / QUAT_SCALE; // q3
            double q0 = sqrt(fmax(0.0, 1.0 - q1 * q1 - q2 * q2 - q3 * q3)); // q0
            double yaw = atan2(2.0 * (q0 * q3 + q1 * q2),
                               1.0 - 2.0 * (q2 * q2 + q3 * q3)) * 57.29577951308232; // 偏航角（度）

            char msg[128];
            int n = snprintf(msg, sizeof(msg),
                             "q0:%.4f,q1:%.4f,q2:%.4f,q3:%.4f,yaw:%.2f\r\n",
                             q0, q1, q2, q3, yaw);
            hc05_write(msg, (size_t)n);
        }

        vTaskDelay(pdMS_TO_TICKS(DMP_PERIOD_MS)); // 控制输出节奏
    }
}
