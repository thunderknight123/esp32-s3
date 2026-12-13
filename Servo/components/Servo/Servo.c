#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "mypwm.h"

void set_angle(uint8_t angle)
{
    if (angle > 180)
    {
        angle = 180;
    }

    uint32_t duty = ((float)angle / 1800 + 0.025) * 1024;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
