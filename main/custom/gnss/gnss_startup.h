// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS startup qualification and receiver setup.
#pragma once

#include <atomic>

extern std::atomic<bool> s_gnss_pps_startup_qualification_in_progress;
void setup_gnss();
