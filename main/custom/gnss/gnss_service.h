// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS UART access, receiver probing, baud rate management, output configuration and leap data.
#pragma once

#include "custom/gnss_receiver.h"
#include "custom/leap_seconds.h"
#include "custom/gnss/gnss_nvs.h"

extern gnss::Receiver s_gnss;
extern gnss::TimeSolution s_gnss_time_solution;
extern uint32_t s_detected_gnss_baud;
extern std::atomic<bool> s_saved_gnss_baud_communication_failed;
extern bool s_gnss_required_assume_success;
bool reopen_gnss_uart(uint32_t baud);

bool read_gnss_uart_byte(uint8_t *value, bool *has_data);

extern std::atomic<bool> s_use_nmea_fallback;
extern bool s_gnss_is_max_m10s;
extern uint32_t s_gnss_target_baud;
bool wait_for_gnss_pvt(uint16_t timeout_ms);

bool publish_leap_information(int64_t utc, bool second_60,
                                     const timescale::LeapSeconds &observed = {},
                                     int16_t reported_offset = 0);

bool refresh_leap_information(const gnss::TimeSolution &input);

bool current_gnss_timing_is_valid();

bool confirm_saved_gnss_baud_rate(uint32_t baud);

bool find_initial_gnss_baud_rate(int max_attempts, gnss_identity_t *working_baud_identity = nullptr);

bool change_gnss_baud_rate(uint32_t from_baud, uint32_t to_baud);

bool set_gnss_baud_rate(int max_attempts, gnss_identity_t *working_baud_identity = nullptr, uint32_t *initial_baud = nullptr);

bool configure_gnss_outputs(bool *uart1_output_set_result);

void enable_webui_satellite_diagnostics();
