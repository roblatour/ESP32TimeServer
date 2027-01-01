// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PHC write and frequency servo disciplined from PPS.
#pragma once

#include <atomic>

// ---- PTP clock operating mode ----
// 1 = free-running PTP clock (recommended). The PTP clock is set once and then never written again. Its rate is
//     corrected through the frequency adjustment of the EMAC (fine update addend), so it runs at the GNSS rate.
//     Once per second the offset of the PTP clock against the PPS is measured (by software readings, or in hardware
//     with the PTP PPS loopback, see PTPPPSLoopbackPin in ESP32TimeServerSettings.h). A filter estimates offset and
//     rate from these measurements, a servo steers the frequency, and the hardware time stamps are converted with
//     the estimate (continuous piecewise linear mapping, so time stamps taken before an update convert correctly).
//     No clock steps every second, no write latency, no time stamp that straddles a write.
// 0 = previous behaviour: the PTP clock is written from the PPS model every second (see PTP_OFFSET_MEASUREMENT)
#ifndef PTP_FREE_RUNNING
#define PTP_FREE_RUNNING 1
#endif

#if !PTP_FREE_RUNNING
void set_hardware_clock_from_pps(int64_t pps_second, double edge_local_us);

#else
void ptp_servo_update(int64_t edge_sec, double edge_local_us, uint32_t gnss_cap_ticks, bool rate_valid);

void ptp_servo_holdover();

[[maybe_unused]] void ptp_servo_log_status();

#endif
