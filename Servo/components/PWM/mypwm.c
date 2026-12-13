#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "mypwm.h"



void pwm_init(void)
{
    /*
        1. ledc_timer_config() 配置时钟源，定时器参数

            相同时钟下，分辨率越高，相应的 “最高能设置的频率” 越低，二者不可随意搭配

            分辨率以比特位的形式呈现，占空比（duty / 2^分辨率）的挡位由分辨率决定：如8bit -> 占空比有256（2^8）挡
    */

    ledc_timer_config_t timer_cfg = {
        .clk_cfg = LEDC_AUTO_CLK,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = 50,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_1,
    };

    ledc_timer_config(&timer_cfg);

    /*
        2. ledc_channel_config() 配置PWM控制器参数
    */

    ledc_channel_config_t ledc_cfg = {
        .channel = LEDC_CHANNEL_0,          //选择PWM通道，共8个
        .duty = 512,
        .flags.output_invert = 0,           //输出电平是否翻转
        .gpio_num = Servo_1,
        .hpoint = 0,
        .intr_type = LEDC_INTR_DISABLE,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_1,          //选择PWM通道连接的定时器
    };

    ledc_channel_config(&ledc_cfg);
}

void duty_set(uint32_t duty)
{
    /*
        3. 设置占空比需要先set在update

            ledc_set_duty()
            ledc_update_duty()
    */
   
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

