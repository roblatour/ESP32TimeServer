// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Ethernet transport fault detection and recovery.
#pragma once

#include <atomic>

enum class ntp_transport_health_t : uint8_t
{
    link_down,
    no_ip,
    idle,
    healthy,
    stalled
};

extern std::atomic<ntp_transport_health_t> s_ntp_transport_health;
void setup_recovery_task();
