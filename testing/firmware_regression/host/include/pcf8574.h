#pragma once
#include "i2cdev.h"
esp_err_t pcf8574_init_desc(i2c_dev_t *dev, uint8_t addr, i2c_port_t port, gpio_num_t sda_gpio, gpio_num_t scl_gpio);
esp_err_t pcf8574_free_desc(i2c_dev_t *dev);
esp_err_t pcf8574_port_read(i2c_dev_t *dev, uint8_t *val);
esp_err_t pcf8574_port_write(i2c_dev_t *dev, uint8_t value);
