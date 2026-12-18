#ifndef __HC05_H__
#define __HC05_H__

#define HC05_UART_NUM       UART_NUM_1
#define HC05_TX_GPIO        GPIO_NUM_17
#define HC05_RX_GPIO        GPIO_NUM_18
#define HC05_BAUDRATE       115200
#define HC05_LINE_MAX       128
#define HC05_RX_BUF_SIZE    1024
#define HC05_TX_BUF_SIZE    512
#define HC05_EVT_QUEUE_LEN  20

#include "PID.h"

extern QueueHandle_t s_uart_evt_queue;
extern char str_line[HC05_LINE_MAX + 1];

void hc05_init(void);
void hc05_write(const char *data, size_t len);
int hc05_read(uint8_t *buf, size_t len);
void hc05_handle_byte(char c, size_t *line_len, bool *overflow, volatile phase_t *phase);  //定义的phase是volatile，那定义函数的时候也要在参数前面加volatile

#endif
