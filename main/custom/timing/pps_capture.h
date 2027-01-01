// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PPS input capture ISR, ISR latency measurement and calibration storage.
#pragma once

#include "sdkconfig.h"
#include "custom/ntp_cache.h"
#include "driver/mcpwm_cap.h"
#include "custom/ptp/ptp_latency_calibration.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

struct PpsCaptureEvent
{
    uint32_t cap_ticks;          // raw MCPWM capture ticks
    int64_t approximate_edge_us; // absolute edge time in microseconds (esp_timer_get_time scale)
    int64_t isr_local_ns;        // the same instant on the fine local timebase in ns (see local_now_ns)
};

extern SemaphoreHandle_t s_pps_semaphore;
extern QueueHandle_t s_pps_timestamp_queue;
extern QueueHandle_t s_pps_sync_timestamp_queue;
extern mcpwm_cap_timer_handle_t s_pps_capture_timer;
extern uint32_t s_pps_capture_hz;
extern std::atomic<int32_t> s_pps_isr_latency_ns;
// ---- PPS interrupt latency: measured once per chip / configuration and stored in NVS ----
// 1 = at the first start (and whenever the IDF version, CPU frequency, chip revision or
//     PPS_ISR_LATENCY_CODE_VERSION change) the interrupt latency of the PPS capture path is measured with a
//     software triggered capture event (about 110 s after the start), applied immediately and stored in NVS.
//     At every other start the stored value is used. Until the measurement is done, and if it fails,
//     PPS_ISR_LATENCY_DEFAULT_US is used.
// 0 = always use PPS_ISR_LATENCY_DEFAULT_US
#define PPS_ISR_LATENCY_AUTO 1

#if PPS_ISR_LATENCY_AUTO
extern BaseType_t s_pps_isr_core;
extern bool s_pps_isr_latency_known;
#endif
void setup_pps_input();

#if PPS_ISR_LATENCY_AUTO || PTP_LATENCY_AUTO
// Compiler optimization level: it changes the code timing of the interrupt and PTP paths, so it is part of the
// configuration fingerprints (a change triggers a new measurement)
constexpr uint32_t compiler_optimization_id()
{
#if defined(CONFIG_COMPILER_OPTIMIZATION_DEBUG)
    return 1u;
#elif defined(CONFIG_COMPILER_OPTIMIZATION_SIZE)
    return 2u;
#elif defined(CONFIG_COMPILER_OPTIMIZATION_PERF)
    return 3u;
#elif defined(CONFIG_COMPILER_OPTIMIZATION_NONE)
    return 4u;
#else
    return 0u;
#endif
}

uint32_t fnv1a_words(const uint32_t *items, size_t count);

bool load_latency_calibration(const char *name, uint32_t fingerprint, int32_t min_ns, int32_t max_ns, int32_t &ns);

bool save_latency_calibration(const char *name, uint32_t fingerprint, int32_t ns);

#endif
#if PPS_ISR_LATENCY_AUTO
void load_pps_isr_latency_from_nvs();

void measure_pps_isr_latency_task(void *);

#endif
void clear_pps_events();

bool wait_for_pps_capture_event(PpsCaptureEvent *event, TickType_t timeout);
