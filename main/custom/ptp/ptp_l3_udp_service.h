// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP Layer 3 UDP (IPv4/IPv6 multicast) master service.
#pragma once

#include <atomic>
#include "esp_eth_clock.h"

extern std::atomic<bool> s_ptp_l3_udp_worker_ready;
extern std::atomic<bool> s_ptp_l3_udp_timestamp_fault;
bool ptp_l3_udp_receive_frame(const uint8_t *frame, uint32_t length, const eth_mac_time_t *timestamp);

bool start_ptp_l3_udp_service();
