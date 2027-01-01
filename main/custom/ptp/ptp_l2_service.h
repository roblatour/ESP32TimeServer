// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP Layer 2 (IEEE 802.3) master service.
#pragma once

#include <atomic>
#include "esp_eth_clock.h"

inline constexpr uint8_t PTP_L2_MULTICAST_MAC[6] = {0x01, 0x1b, 0x19, 0x00, 0x00, 0x00};
extern std::atomic<bool> s_ptp_l2_tx_healthy;
extern std::atomic<bool> s_ptp_l2_rx_healthy;
extern std::atomic<bool> s_ptp_l2_worker_ready;
bool ptp_l2_receive_frame(const uint8_t *frame, uint32_t length, const eth_mac_time_t *timestamp);

bool start_ptp_l2_service();
