#include "driver/gpio.h"
#include "driver/i2c.h"
#include "icm_bus.h"


// 跟UART一样，先config，再install driver
esp_err_t icm_bus_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = ICM_BUS_I2C_SDA,
        .scl_io_num = ICM_BUS_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = ICM_BUS_I2C_FREQ_HZ,
        .clk_flags = 0,
    };

    esp_err_t err = i2c_param_config(ICM_BUS_I2C_PORT, &conf);
    if (err != ESP_OK)
    {
        return err;
    }

    return i2c_driver_install(ICM_BUS_I2C_PORT, conf.mode, 0, 0, 0);
}
