#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_err.h"
#include "HC05.h"
#include "PID.h"

QueueHandle_t s_uart_evt_queue = NULL;
char str_line[HC05_LINE_MAX + 1];      // 用于存储接收的每一行数据，大小能有多大由你设置的HC05_RX_BUF_SIZE决定

void hc05_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = HC05_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,           //校验位
        .source_clk = UART_SCLK_DEFAULT,         //波特率发生器所用的时钟源
        .stop_bits = UART_STOP_BITS_1,           //停止位
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,   //硬件流控
        .rx_flow_ctrl_thresh = 0,                //硬件流控触发阈值
    };
    uart_param_config(HC05_UART_NUM, &uart_cfg);

    uart_set_pin(HC05_UART_NUM, HC05_TX_GPIO, HC05_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    //安装驱动：它把“裸 UART 外设”变成“带中断、带缓冲区、能阻塞等待的串口驱动
    uart_driver_install(HC05_UART_NUM, HC05_RX_BUF_SIZE, HC05_TX_BUF_SIZE, HC05_EVT_QUEUE_LEN, &s_uart_evt_queue, 0);

    // 清空接收缓冲区
    uart_flush_input(HC05_UART_NUM);
                                    
}                           

//写数据: 参数data是指向要发送的数据的指针, 参数len是数据长度
void hc05_write(const char *data, size_t len)
{
    uart_write_bytes(HC05_UART_NUM, data, len);
}

//读数据: 参数buf是指向存放接收数据地区的指针, 参数len是数据长度，同时返回实际读取的字节数
int hc05_read(uint8_t *buf, size_t len)
{
    return uart_read_bytes(HC05_UART_NUM, buf, len, portMAX_DELAY);
}

// 处理一个字节：第二个参数line_len是指向 当前这一行已经处理的字节数 + 1 的指针
void hc05_handle_byte(char c, size_t *line_len, bool *overflow, volatile phase_t *phase)
{
    static const char err_line[] = "ERR:LINE_TOO_LONG\r\n";

    // 1. 回车符 '\r' 直接忽略（因为一般是/r/n结尾才算数，所以/n才算一行结束）
    if (c == '\r') {return;} 

    // 2. 遇到换行符 '\n'，说明一行结束
    if (c == '\n') 
    {
        if (*overflow) 
        {
            // 这一行超长了，回一条错误（overflow是true时，代表超长）
            hc05_write(err_line, sizeof(err_line) - 1);
            *overflow = false;
            *line_len = 0;
            return;
        }

        if (*line_len > 0) 
        {
            // 把这一行原样发回去，再补 \r\n
            hc05_write(str_line, *line_len);
            hc05_write("\r\n", 2);

            // 检查发过来的是不是指令，是就改变状态机状态
            if (strncmp(str_line, "straight", 8) == 0)
            {
                *phase = PHASE_STRAIGHT;
            }
            else if (strncmp(str_line, "pause", 5) == 0)
            {
                *phase = PHASE_PAUSE;
            }
            else if (strncmp(str_line, "rotate", 6) == 0)
            {
                *phase = PHASE_ROTATE;
            }
        }

        // 一行结束，计数清零
        *line_len = 0;
        return;
    }

    // 3. 已经超长了，后面的字符全部丢掉，直到遇到 '\n'
    if (*overflow) {return;} 

    // 4. 存字符
    if (*line_len < HC05_LINE_MAX) 
    {
        str_line[(*line_len)++] = c;
    } 
    else 
    {
        // 超过 128 字节，标记为超长，后面的字符全部丢掉，直到遇到 '\n'
        *overflow = true;
    }
}