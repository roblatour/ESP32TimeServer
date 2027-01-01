// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Board pin map and chip/feature configuration validation.
#pragma once

#include <atomic>

uint32_t validate_board_configuration();

int check_feature_settings(bool webui_ready_to_start);
