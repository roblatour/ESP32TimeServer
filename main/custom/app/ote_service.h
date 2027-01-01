// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Over-the-Ethernet firmware update listener and progress display.
#pragma once

#include "custom/ntp_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

extern SemaphoreHandle_t s_ote_mutex;
void OTE_update_listener_callback();

bool render_ote_display();

void setup_for_ote_updates();
