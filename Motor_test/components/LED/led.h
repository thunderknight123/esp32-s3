#ifndef LED_H
#define LED_H

#define LED_1 GPIO_NUM_17

void led_init(void);
void led_toggle(void);
void led_on(void);
void led_off(void);

#endif