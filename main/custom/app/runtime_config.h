// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// WebUI runtime setting application and NTP/PTP settings validation.
#pragma once

#include "custom/webui/timing_settings.h"

extern webui::TimingSettings s_webui_timing;
void apply_webui_time_service_settings();

void apply_webui_feature_settings();

void check_NTP_and_PTP_settings();
