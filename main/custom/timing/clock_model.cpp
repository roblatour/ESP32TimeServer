// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Local fine timebase, PPS clock model and PHC-to-TAI mapping (seqlock readers used on the hot path).
#include "custom/timing/clock_model.h"
#include "custom/ptp/ptp_servo.h"
#include <algorithm>
#include "custom/ntp_cache.h"
#include "esp_timer.h"

std::atomic<bool> s_clock_comp_valid{false}; // system clock drift compensation is valid

std::atomic<int64_t> s_clock_anchor_us{0};   // esp_timer time at which the system clock was exact

std::atomic<bool> s_ptp_comp_valid{false};   // PTP clock drift compensation is valid

std::atomic<int32_t> s_clock_ppb{0};         // oscillator error in ppb, >0 = clock runs fast

// Do not let an NTP reader preempt a writer while its publication sequence is odd.
static portMUX_TYPE s_clock_publish_mux = portMUX_INITIALIZER_UNLOCKED;

#if !PTP_FREE_RUNNING
std::atomic<uint32_t> s_ptp_comp_seq{0};

std::atomic<int64_t> s_ptp_anchor_ns{0};                      // second of the last PPS edge in ns

std::atomic<int64_t> s_ptp_offset_ns{0};                      // PTP clock minus model clock, measured after the last write

[[maybe_unused]] std::atomic<int32_t> s_ptp_offset_dbg_ns{0}; // last measured offset (debug output only)

[[maybe_unused]] std::atomic<int32_t> s_ptp_offset_dbg_n{0};  // number of read-backs used for it

void ptp_comp_publish(int64_t anchor_ns, int64_t offset_ns)
{
    portENTER_CRITICAL(&s_clock_publish_mux);
    const uint32_t s = s_ptp_comp_seq.load(std::memory_order_relaxed);
    s_ptp_comp_seq.store(s + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    s_ptp_anchor_ns.store(anchor_ns, std::memory_order_relaxed);
    s_ptp_offset_ns.store(offset_ns, std::memory_order_relaxed);
    s_ptp_comp_seq.store(s + 2, std::memory_order_release);
    portEXIT_CRITICAL(&s_clock_publish_mux);
}

#endif
#if PTP_FREE_RUNNING
// ---- PTP mapping, PTP_FREE_RUNNING 1 (seqlock, the PPS task is the only writer) ----
// offset(raw) = raw PTP time - true time, piecewise linear around a reference point:
//   offset(raw) = ref_offset + rate * (raw - ref_raw)   with rate = rate_new for raw >= ref_raw, rate_old before
//   true = raw - offset(raw)
// The rates are in milli-ppb (1e-12). The reference point is the instant of the last frequency update, so the two
// segments are the offset rates before and after that update and the mapping is continuous.
std::atomic<uint32_t> s_ptpmap_seq{0};

std::atomic<int64_t> s_ptpmap_ref_raw_ns{0};

std::atomic<int64_t> s_ptpmap_ref_offset_ns{0};

std::atomic<int64_t> s_ptpmap_rate_old_mppb{0};

std::atomic<int64_t> s_ptpmap_rate_new_mppb{0};

static constexpr int64_t ptpmap_max_rate_mppb = 500000000LL; // +-500 ppm (plausibility limit)

void ptp_map_publish(int64_t ref_raw_ns, int64_t ref_offset_ns, int64_t rate_old_mppb, int64_t rate_new_mppb)
{
    rate_old_mppb = std::clamp(rate_old_mppb, -ptpmap_max_rate_mppb, ptpmap_max_rate_mppb);
    rate_new_mppb = std::clamp(rate_new_mppb, -ptpmap_max_rate_mppb, ptpmap_max_rate_mppb);
    portENTER_CRITICAL(&s_clock_publish_mux);
    const uint32_t s = s_ptpmap_seq.load(std::memory_order_relaxed);
    s_ptpmap_seq.store(s + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    s_ptpmap_ref_raw_ns.store(ref_raw_ns, std::memory_order_relaxed);
    s_ptpmap_ref_offset_ns.store(ref_offset_ns, std::memory_order_relaxed);
    s_ptpmap_rate_old_mppb.store(rate_old_mppb, std::memory_order_relaxed);
    s_ptpmap_rate_new_mppb.store(rate_new_mppb, std::memory_order_relaxed);
    s_ptpmap_seq.store(s + 2, std::memory_order_release);
    portEXIT_CRITICAL(&s_clock_publish_mux);
}

#endif
// ---- Model clock: replaces gettimeofday() for NTP time stamps ----
// true time = second of the last PPS edge + time since that edge (fine local timebase), corrected by the measured ppb.
std::atomic<uint32_t> s_model_seq{0};

std::atomic<bool> s_model_valid{false};

std::atomic<bool> s_model_rate_valid{false};

std::atomic<int64_t> s_model_sec{0};     // Unix second of the last PPS edge

std::atomic<int64_t> s_model_edge_ns{0}; // local time of that edge in ns (local_now_ns scale)

std::atomic<int32_t> s_model_ppb{0};     // >0 = local clock runs fast

// The PPS task is the only writer (seqlock, so readers never see mixed values)
void model_publish(int64_t unix_sec, int64_t edge_ns, int32_t ppb)
{
    portENTER_CRITICAL(&s_clock_publish_mux);
    const uint32_t s = s_model_seq.load(std::memory_order_relaxed);
    s_model_seq.store(s + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    s_model_sec.store(unix_sec, std::memory_order_relaxed);
    s_model_edge_ns.store(edge_ns, std::memory_order_relaxed);
    s_model_ppb.store(ppb, std::memory_order_relaxed);
    s_model_seq.store(s + 2, std::memory_order_release);
    s_model_valid.store(true, std::memory_order_release);
    portEXIT_CRITICAL(&s_clock_publish_mux);
}

void model_invalidate()
{
    s_model_valid.store(false, std::memory_order_release);
    s_model_rate_valid.store(false, std::memory_order_release);
}
