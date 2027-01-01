#pragma once
#include <cstdint>
#include "driver/gpio.h"
#include "esp_err.h"
typedef int i2c_port_t;
#define I2C_NUM_0 0
#define I2C_NUM_1 1
typedef struct
{
    i2c_port_t port;
    uint16_t addr;
    void *dev_handle;
    int sda_pin;
    int scl_pin;
    uint32_t timeout_ticks;
} i2c_dev_t;
esp_err_t i2cdev_init(void);
