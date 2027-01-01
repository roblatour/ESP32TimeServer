// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP PHC write latency calibration and its NVS storage.
#pragma once

#include "custom/ptp/ptp_servo.h"
#include "freertos/FreeRTOS.h"

// ---- PTP write latency: calibrated at run time and stored in NVS ----
// Latency between the local time reading taken just before clock_settime(CLOCK_PTP_SYSTEM) and the instant the new
// time is latched by the EMAC (the PTP clock lags by about this much unless it is compensated).
// 1 = if no stored value exists for this configuration, the latency is measured at run time (10 min warm-up after
//     the PPS lock, then 30 to 40 min of measurement), applied immediately and stored in NVS. At every later start
//     the stored value is used and no calibration is done. Until a stored or calibrated value exists,
//     PTP_WRITE_LATENCY_DEFAULT_NS is used.
// 0 = always use PTP_WRITE_LATENCY_DEFAULT_NS
// Post-write offset measurement removes the remaining write error in legacy mode.
#define PTP_LATENCY_AUTO 0

#if PTP_FREE_RUNNING
// The free-running PTP clock is not written every second, so there are no samples for the calibration. Its rare
// clock steps (only for offsets above 100 us) use PTP_WRITE_LATENCY_DEFAULT_NS; the servo removes the rest.
#undef PTP_LATENCY_AUTO

#define PTP_LATENCY_AUTO 0
#endif
extern std::atomic<int32_t> s_ptp_write_latency_ns;
#if PTP_LATENCY_AUTO
static constexpr int ptp_cal_block_samples = 600;  // one sample per PPS second: 10 minutes per block
extern std::atomic<bool> s_ptp_cal_collect;
extern std::atomic<int> s_ptp_cal_count;
extern int32_t *s_ptp_cal_buf;
extern bool s_ptp_cal_required;
extern portMUX_TYPE s_ptp_cal_mux;
// Called by the PPS task with the measured write latency (ns) of the first write of each second.
// Samples are only collected after the warm-up and while the calibration task has room in the block.
static inline void ptp_latency_calibration_add_sample(int64_t latency_ns)
{
    if (latency_ns < 0 || latency_ns > 100000) // implausible reading
        return;
    portENTER_CRITICAL(&s_ptp_cal_mux);
    const int n = s_ptp_cal_count.load(std::memory_order_relaxed);
    if (s_ptp_cal_collect.load(std::memory_order_relaxed) && s_ptp_cal_buf != nullptr && n < ptp_cal_block_samples)
    {
        s_ptp_cal_buf[n] = static_cast<int32_t>(latency_ns);
        s_ptp_cal_count.store(n + 1, std::memory_order_release);
    }
    portEXIT_CRITICAL(&s_ptp_cal_mux);
}

void load_ptp_write_latency_from_nvs();

void ptp_latency_calibration_task(void *);

#endif
