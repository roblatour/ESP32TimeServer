#pragma once
#include <cstddef>
#include "esp_err.h"
esp_err_t esp_psram_init(void);
bool esp_psram_is_initialized(void);
size_t esp_psram_get_size(void);
