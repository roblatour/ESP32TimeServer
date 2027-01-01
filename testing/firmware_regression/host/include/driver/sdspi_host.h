#pragma once
#include "sdmmc_cmd.h"
#include "driver/spi_common.h"
#define SDSPI_DEFAULT_DMA SPI_DMA_CH_AUTO
typedef struct
{
    spi_host_device_t host_id;
    int gpio_cs;
    int gpio_cd;
    int gpio_wp;
    int gpio_int;
} sdspi_device_config_t;
#define SDSPI_HOST_DEFAULT() sdmmc_host_t{0, SPI2_HOST, 20000, nullptr}
#define SDSPI_DEVICE_CONFIG_DEFAULT() sdspi_device_config_t{SPI2_HOST, -1, -1, -1, -1}
