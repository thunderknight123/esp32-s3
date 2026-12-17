/*
 * Application entry point.
 *
 * All WiFi/HTTP/UDP/OTA logic lives in components/WiFi_OTA.
 * Add your own application tasks after wifi_ota_start().
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "wifi_ota.h"
#include "HC05.h"

//const char *TAG = "main"; //日志标签：给日志函数的第一个参数使用

static void hc05_rx_task(void *pvParameters)
{
    uint8_t buf[64];          // 一次最多从 UART 读 64 个字节
    uart_event_t event;       // 用来保存“发生了什么事件”
    size_t line_len = 0;      // 当前这一行已经攒了多少字节
    bool overflow = false;    // 当前这一行是否已经超长

    for (;;)
    {
         // 1. 等待事件；没有事件就睡眠，不占 CPU
        xQueueReceive(s_uart_evt_queue, &event, portMAX_DELAY);

        if (event.type == UART_DATA) 
        {
            // 2. 只要缓冲区里还有数据，就分批读出来
            // uart_get_buffered_data_len 用来获取 UART 驱动的接收（RX）环形缓冲区里目前有多少字节已经收到，但还没有被你的程序读走
            size_t buffered = 0;
            while (uart_get_buffered_data_len(HC05_UART_NUM, &buffered) == ESP_OK && buffered > 0)  
            {
                uint32_t length = (buffered > sizeof(buf) ? sizeof(buf) : buffered);
                int len = hc05_read(buf, length);
                                
                // 3. 一个字节一个字节交给处理函数，没有超长就把字节存进s_line数组，检测到/n就发送s_line数组的内容
                for (int i = 0; i < len; i++) 
                {
                    hc05_handle_byte((char)buf[i], &line_len, &overflow);
                }
            }
        } 
        else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL)
        {
            // 4. 数据太多导致溢出：清空输入，重新开始攒行
            uart_flush_input(HC05_UART_NUM);
            xQueueReset(s_uart_evt_queue);
            line_len = 0;
            overflow = false;
        }
    }
}


void app_main(void)
{
    wifi_ota_start();
    hc05_init();

    xTaskCreate(hc05_rx_task, "hc05", 4096, NULL, 5, NULL);

    while(1)
    {
        vTaskDelay(10);
    }
}
