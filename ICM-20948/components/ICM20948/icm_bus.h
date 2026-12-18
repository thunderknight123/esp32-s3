#ifndef ICM_BUS_H
#define ICM_BUS_H

#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c.h"

#define ICM_BUS_I2C_PORT     I2C_NUM_0
#define ICM_BUS_I2C_SCL      GPIO_NUM_39
#define ICM_BUS_I2C_SDA      GPIO_NUM_40
#define ICM_BUS_I2C_FREQ_HZ  400000

esp_err_t icm_bus_init(void);

#endif
