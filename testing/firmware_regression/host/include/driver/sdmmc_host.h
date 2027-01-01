#pragma once
#include "sdmmc_cmd.h"
#define SDMMC_HOST_SLOT_0 0
#define SDMMC_HOST_SLOT_1 1
#define SDMMC_SLOT_FLAG_INTERNAL_PULLUP (1 << 0)
typedef struct
{
    int clk, cmd, d0, d1, d2, d3, d4, d5, d6, d7;
    int cd, wp;
    uint8_t width;
    uint32_t flags;
} sdmmc_slot_config_t;
#define SDMMC_HOST_DEFAULT() sdmmc_host_t{0, SDMMC_HOST_SLOT_1, 20000, nullptr}
#define SDMMC_SLOT_CONFIG_DEFAULT() sdmmc_slot_config_t{-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 0, 0}
