// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Socket NTP server task and NTP service setup.
#pragma once

#include <atomic>

extern std::atomic<bool> s_ntp_server_ready;
void setup_ntp_server();
