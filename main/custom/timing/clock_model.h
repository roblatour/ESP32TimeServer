// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Local fine timebase, PPS clock model and PHC-to-TAI mapping (seqlock readers used on the hot path).
#pragma once

#include "sdkconfig.h"
#include "custom/ptp/ptp_servo.h"
#include "esp_timer.h"

extern std::atomic<bool> s_clock_comp_valid;
extern std::atomic<int64_t> s_clock_anchor_us;
extern std::atomic<bool> s_ptp_comp_valid;
extern std::atomic<int32_t> s_clock_ppb;
#if !PTP_FREE_RUNNING
// ---- PTP clock compensation, PTP_FREE_RUNNING 0 (seqlock, the PPS task is the only writer) ----
// A raw EMAC time stamp ts (ns) is converted to true time like the model clock:
//   el = ts - offset - anchor;  true = anchor + el - el * ppb / 1e9
// anchor = second of the last PPS edge in ns, offset = measured difference between the PTP clock and the model clock
// right after the PTP clock was written (mean of several bracketed read-backs, see set_hardware_clock_from_pps).
// The offset removes the error of the individual write (write latency jitter, esp_timer quantization).
// 1 = measure the offset after every write (recommended), 0 = assume the write was exact (offset 0)
#define PTP_OFFSET_MEASUREMENT 1

extern std::atomic<uint32_t> s_ptp_comp_seq;
extern std::atomic<int64_t> s_ptp_anchor_ns;
extern std::atomic<int64_t> s_ptp_offset_ns;
extern std::atomic<int32_t> s_ptp_offset_dbg_ns;
extern std::atomic<int32_t> s_ptp_offset_dbg_n;
void ptp_comp_publish(int64_t anchor_ns, int64_t offset_ns);

static inline bool ptp_comp_read(int64_t &anchor_ns, int64_t &offset_ns)
{
    uint32_t s1, s2;
    for (size_t attempt = 0; attempt < 3; ++attempt)
    {
        s1 = s_ptp_comp_seq.load(std::memory_order_acquire);
        if (s1 & 1u)
            continue;
        anchor_ns = s_ptp_anchor_ns.load(std::memory_order_relaxed);
        offset_ns = s_ptp_offset_ns.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        s2 = s_ptp_comp_seq.load(std::memory_order_relaxed);
        if (s1 == s2)
            return true;
    }
    return false;
}

#endif
#if PTP_FREE_RUNNING
extern std::atomic<uint32_t> s_ptpmap_seq;
extern std::atomic<int64_t> s_ptpmap_ref_raw_ns;
extern std::atomic<int64_t> s_ptpmap_ref_offset_ns;
extern std::atomic<int64_t> s_ptpmap_rate_old_mppb;
extern std::atomic<int64_t> s_ptpmap_rate_new_mppb;
static constexpr int64_t ptpmap_max_age_ns = (3600LL * 1000000LL + 3500000LL) * 1000LL;
void ptp_map_publish(int64_t ref_raw_ns, int64_t ref_offset_ns, int64_t rate_old_mppb, int64_t rate_new_mppb);

// Offset of the PTP clock (raw - true, ns) at the raw PTP time raw_ns. Returns false if raw_ns is too far from the
// reference point. The caller checks s_ptp_comp_valid first.
static inline bool ptp_map_offset_at(int64_t raw_ns, int64_t &offset_ns)
{
    int64_t ref_raw = 0, ref_offset = 0, rate_old = 0, rate_new = 0;
    uint32_t s1, s2;
    bool consistent = false;
    for (size_t attempt = 0; attempt < 3; ++attempt)
    {
        s1 = s_ptpmap_seq.load(std::memory_order_acquire);
        if (s1 & 1u)
            continue;
        ref_raw = s_ptpmap_ref_raw_ns.load(std::memory_order_relaxed);
        ref_offset = s_ptpmap_ref_offset_ns.load(std::memory_order_relaxed);
        rate_old = s_ptpmap_rate_old_mppb.load(std::memory_order_relaxed);
        rate_new = s_ptpmap_rate_new_mppb.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        s2 = s_ptpmap_seq.load(std::memory_order_relaxed);
        if (s1 == s2)
        {
            consistent = true;
            break;
        }
    }
    if (!consistent)
        return false;

    const int64_t d = raw_ns - ref_raw;
    if (d < -ptpmap_max_age_ns || d > ptpmap_max_age_ns)
        return false;
    const int64_t rate = (d >= 0) ? rate_new : rate_old;
    // rate [1e-12] * d [ns] in two parts, so the product cannot overflow: whole seconds and the rest
    const int64_t d_s = d / 1000000000LL;
    const int64_t d_r = d % 1000000000LL;
    offset_ns = ref_offset + (d_s * rate) / 1000LL + (d_r * rate) / 1000000000000LL;
    return true;
}

#endif
// ---- Fine local timebase ----
// esp_timer_get_time() returns whole microseconds: the 16 MHz P4/S31 systimer counter divided by 16 and
// truncated. All time critical readings (PPS interrupt, model clock reads, PTP offset measurements, interrupt latency
// test) use the counter itself instead, so the 1 us truncation (0.29 us RMS per reading) no longer enters the
// software time stamps and the PTP measurements. Resolution: 62.5 ns. esp_timer_get_time() is still used for
// timeouts and statistics, where 1 us does not matter.
// 1 = raw systimer counter (recommended), 0 = esp_timer_get_time() (1 us, previous behaviour)
#define FINE_LOCAL_TIMEBASE 1

#if FINE_LOCAL_TIMEBASE && (CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31)
// Counter behind esp_timer_get_time() (esp_timer/src/esp_timer_impl_systimer.c, placed in IRAM like esp_timer_get_time).
// It is declared in a private esp_timer header, therefore the declaration is repeated here.
extern "C" uint64_t esp_timer_impl_get_counter_reg(void);

static constexpr uint32_t LOCAL_TICKS_PER_US = 16; // P4/S31 systimer: 16 MHz from the 40 MHz crystal
static inline __attribute__((always_inline)) uint64_t local_ticks() { return esp_timer_impl_get_counter_reg(); }

static inline __attribute__((always_inline)) int64_t local_ticks_to_ns(uint64_t ticks) { return static_cast<int64_t>((ticks * 125u) >> 1); } // 62.5 ns per tick

static constexpr int8_t LOCAL_TIMEBASE_PRECISION_EXPONENT = -24;                                                                             // 2^-24 s = 60 ns
#else
static constexpr uint32_t LOCAL_TICKS_PER_US = 1; // 1 tick = 1 us
static inline __attribute__((always_inline)) uint64_t local_ticks() { return static_cast<uint64_t>(esp_timer_get_time()); }

static inline __attribute__((always_inline)) int64_t local_ticks_to_ns(uint64_t ticks) { return static_cast<int64_t>(ticks) * 1000LL; }

static constexpr int8_t LOCAL_TIMEBASE_PRECISION_EXPONENT = -20; // 2^-20 s = 0.95 us
#endif
// Local time in ns since boot on the fine timebase (same zero point as esp_timer_get_time).
// always_inline: these are also used by the PPS capture interrupt (IRAM)
static inline __attribute__((always_inline)) int64_t local_now_ns() { return local_ticks_to_ns(local_ticks()); }

// The same instant on the esp_timer_get_time() scale (whole microseconds, truncated like esp_timer)
static inline __attribute__((always_inline)) int64_t local_ticks_to_esp_us(uint64_t ticks) { return static_cast<int64_t>(ticks / LOCAL_TICKS_PER_US); }

extern std::atomic<uint32_t> s_model_seq;
extern std::atomic<bool> s_model_valid;
extern std::atomic<bool> s_model_rate_valid;
extern std::atomic<int64_t> s_model_sec;
extern std::atomic<int64_t> s_model_edge_ns;
extern std::atomic<int32_t> s_model_ppb;
void model_publish(int64_t unix_sec, int64_t edge_ns, int32_t ppb);

void model_invalidate();

// Model time (Unix ns) for a local time in ns (local_now_ns scale). Returns false if the model is not usable.
static inline bool model_ns_at(int64_t esp_ns, int64_t &unix_ns)
{
    if (!s_model_valid.load(std::memory_order_acquire))
        return false;

    int64_t sec = 0, edge_ns = 0;
    int32_t ppb = 0;
    uint32_t s1, s2;
    // A higher-priority reader can preempt the writer on the same core.
    bool consistent = false;
    for (size_t attempt = 0; attempt < 3; ++attempt)
    {
        s1 = s_model_seq.load(std::memory_order_acquire);
        if (s1 & 1u)
            continue;
        sec = s_model_sec.load(std::memory_order_relaxed);
        edge_ns = s_model_edge_ns.load(std::memory_order_relaxed);
        ppb = s_model_ppb.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        s2 = s_model_seq.load(std::memory_order_relaxed);
        if (s1 == s2)
        {
            consistent = true;
            break;
        }
    }
    if (!consistent)
        return false;

    const int64_t el = esp_ns - edge_ns;
    if (el < -1000000000LL || el > 3603500000000LL)
        return false;

    unix_ns = sec * 1000000000LL + el - (el * static_cast<int64_t>(ppb)) / 1000000000LL;
    return true;
}
