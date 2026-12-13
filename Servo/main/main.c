#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "led.h"
#include "mypwm.h"
#include "Servo.h"
#include "myEncoder.h"

/*
    *目的：用旋转编码器控制舵机*

*/

void app_main(void)
{
    pwm_init();

    encoder_init();

    set_angle(0);
    vTaskDelay(pdMS_TO_TICKS(500));
    set_angle(180);
    vTaskDelay(pdMS_TO_TICKS(500));
    set_angle(90);
    vTaskDelay(pdMS_TO_TICKS(500));


    int angle = 90;
    set_angle(angle);

    int32_t last_count = encoder_get_count();

    while(1)
    {
       int32_t count = encoder_get_count();
       int32_t delta = count - last_count;

       if (delta != 0)
       {
        last_count = count;

        angle += delta;
        if (angle > 180){angle = 180;}
        if (angle < 0){angle = 0;}

        set_angle(angle);
        printf("count=%ld angle=%d\n", (long)count, angle);
       }

       vTaskDelay(pdMS_TO_TICKS(10));
        
    }
}