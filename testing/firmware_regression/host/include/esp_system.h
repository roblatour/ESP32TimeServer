#pragma once
#include <cstdint>
#include "esp_err.h"
#include "esp_random.h"
#include "esp_mac.h"
[[noreturn]] void esp_restart(void);
uint32_t esp_get_free_heap_size(void);
uint32_t esp_get_minimum_free_heap_size(void);
