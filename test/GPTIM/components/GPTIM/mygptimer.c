#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"

/*
    1. 用 gptimer_handle_t 给定时器起名（定义定时器句柄）
       
    这个其实是结构体指针gptimer_t *的重命名
*/

gptimer_handle_t gptim; 
volatile uint8_t flag_timer = 0;

//IRAM_ATTR 表明中断函数在IRAM中运行
//多久执行一次中断由 计数器频率 与 设定值 共同决定
bool IRAM_ATTR TimerCallback(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    flag_timer = 1;
    return 0;
}

void gptimer_init(void)
{
    /*
        2. 定义结构体，用gptimer_new_timer配置时钟源，计数器，优先级
    */

    gptimer_config_t gptimer_cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,  //默认时钟源APB2
        .direction = GPTIMER_COUNT_UP,       //向上计数
        .flags.intr_shared = 0,              //0 -> 每一个定时器不共享一个中断函数
        .intr_priority = 0,                  //0 -> 优先级自动分配
        .resolution_hz = 1000000,            //计数的频率，周期为频率的倒数，这里是1us
    };

    gptimer_new_timer(&gptimer_cfg, &gptim);

    /*
        3. 配置比较器（比较计数值与设定值）的动作，gptimer_set_alarm_action（alarm：报警）
    */
    
    gptimer_alarm_config_t gptimer_alarm_cfg = {
        .alarm_count = 500 * 1000,         //设置设定值    
        .flags.auto_reload_on_alarm = 1,    //是否开启自动重装
        .reload_count = 0,                  //自动重装后counter的起始值      
    };

    gptimer_set_alarm_action(gptim, &gptimer_alarm_cfg);

    /*
        4. 用 gptimer_register_event_callbacks 配置报警事件
    */ 

    gptimer_event_callbacks_t event_cfg = {
        .on_alarm = TimerCallback,
    };

    gptimer_register_event_callbacks(gptim, &event_cfg, NULL);

    /*
        5. 用 gptimer_enable 使能通用定时器
    */

    gptimer_enable(gptim);

    /*
        6. 用 gptimer_start 开启通用定时器

        外设的状态可分为：init -> enable -> run
        init -> enable用 gptimer_enable
        enable -> run用 gptimer_start

        enable <- run用 gptimer_stop
        init <- enzble用 gptimer_disable
    */

    gptimer_start(gptim);


}