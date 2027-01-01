// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Status and data providers for the WebUI.
#pragma once

#include <atomic>
#include <ctime>
#include "custom/ntp_cache.h"
#include "freertos/FreeRTOS.h"

extern std::atomic<bool> s_webui_ethernet_initialized;
extern std::atomic<int32_t> s_webui_satellite_count;
extern std::atomic<bool> s_webui_satellite_details_enabled;
extern std::atomic<std::time_t> s_webui_initial_gnss_utc_epoch;
extern std::atomic<int64_t> s_webui_initial_gnss_sample_us;
extern std::atomic<TickType_t> s_webui_next_mqtt_report_tick;
extern std::atomic<bool> s_webui_mqtt_report_scheduled;
bool get_webui_ready_to_start(bool nvs_initialized);

void start_webui(bool webui_ready_to_start);
