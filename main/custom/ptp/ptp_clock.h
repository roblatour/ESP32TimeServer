// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP hardware clock setup, PPS capture/loopback and hardware timestamp configuration.
#pragma once

#include "esp_eth_clock.h"
#include "custom/ptp/ptp_servo.h"

#if PTP_FREE_RUNNING
extern esp_eth_mac_t *s_ptp_mac;
extern std::atomic<uint32_t> s_ptp_epoch;
extern std::atomic<bool> s_ptp_addend_reset;
// PTP PPS loopback (see PTPPPSLoopbackPin): MCPWM capture ticks of the last PTP pulses, written by the interrupt
static constexpr uint32_t ptp_pps_capture_ring_size = 4;

extern std::atomic<uint32_t> s_ptp_pps_captures[ptp_pps_capture_ring_size];
extern std::atomic<uint32_t> s_ptp_pps_capture_head;
extern std::atomic<bool> s_ptp_loopback_active;
#endif
void synchronize_hardware_clock(int64_t step_seconds = 0);

#if PTP_FREE_RUNNING
void setup_ptp_pps_capture();

void setup_ptp_pps_loopback(esp_eth_mac_t *mac);

#endif
bool configure_hardware_timestamps();
