#pragma once
#include <cstdint>
#include "esp_err.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
typedef struct
{
    uint32_t flags;
    int slot;
    int max_freq_khz;
    sd_pwr_ctrl_handle_t pwr_ctrl_handle;
} sdmmc_host_t;
typedef struct
{
    sdmmc_host_t host;
    uint32_t max_freq_khz;
} sdmmc_card_t;
