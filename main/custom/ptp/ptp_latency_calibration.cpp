// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP PHC write latency calibration and its NVS storage.
#include "custom/ptp/ptp_latency_calibration.h"
#include "sdkconfig.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include <algorithm>
#include <cmath>
#include "esp_chip_info.h"
#include "esp_log.h"
#include "esp_timer.h"


[[maybe_unused]] static const char *TAG = "main_cpp";

// 1 = ignore the stored value and calibrate again at the next start (set back to 0 afterwards)
#define PTP_LATENCY_FORCE_RECALIBRATION 0

static constexpr int32_t PTP_WRITE_LATENCY_DEFAULT_NS = 3850; // measured on the development hardware

// Value in use in nanoseconds (lock-free atomic so it can be changed at run time)
std::atomic<int32_t> s_ptp_write_latency_ns{PTP_WRITE_LATENCY_DEFAULT_NS};

#if PTP_LATENCY_AUTO
std::atomic<bool> s_ptp_cal_collect{false}; // the PPS task may append samples

std::atomic<int> s_ptp_cal_count{0};        // samples in the current block

int32_t *s_ptp_cal_buf = nullptr;           // block buffer, allocated while a calibration is needed

bool s_ptp_cal_required = true;             // cleared when a stored value for this configuration was loaded

portMUX_TYPE s_ptp_cal_mux = portMUX_INITIALIZER_UNLOCKED;

static void ptp_latency_calibration_reset(bool collect)
{
    portENTER_CRITICAL(&s_ptp_cal_mux);
    s_ptp_cal_collect.store(collect, std::memory_order_relaxed);
    s_ptp_cal_count.store(0, std::memory_order_relaxed);
    portEXIT_CRITICAL(&s_ptp_cal_mux);
}

static constexpr char ptp_lat_NVS_NAMESPACE[] = "ptp_latency";

static constexpr int32_t ptp_lat_MIN_NS = 500; // plausible range of the latency

static constexpr int32_t ptp_lat_MAX_NS = 20000;

// Increase this number when the way the PTP clock is written changes, to trigger a new calibration
// (2: the reference reading is taken on the fine local timebase; with FINE_LOCAL_TIMEBASE 0 the version stays 1)
static constexpr uint32_t PTP_LATENCY_CODE_VERSION = (LOCAL_TICKS_PER_US > 1) ? 2 : 1;

// Hash of everything that can change the PTP write latency of this build and chip
static uint32_t ptp_write_latency_fingerprint()
{
    esp_chip_info_t chip_info{};
    esp_chip_info(&chip_info);

    const uint32_t items[] = {
        0x50545031u, // "PTP1": keeps this fingerprint apart from the one of the interrupt latency
        PTP_LATENCY_CODE_VERSION,
        compiler_optimization_id(),
        static_cast<uint32_t>(ESP_IDF_VERSION_MAJOR),
        static_cast<uint32_t>(ESP_IDF_VERSION_MINOR),
        static_cast<uint32_t>(ESP_IDF_VERSION_PATCH),
#ifdef CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ
        static_cast<uint32_t>(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ),
#else
        0u,
#endif
        static_cast<uint32_t>(chip_info.model),
        static_cast<uint32_t>(chip_info.revision),
        static_cast<uint32_t>(chip_info.cores)};

    return fnv1a_words(items, sizeof(items) / sizeof(items[0]));
}

// Loads the stored latency if it belongs to this configuration. Call after the NVS was initialised.
void load_ptp_write_latency_from_nvs()
{
    s_ptp_cal_required = true;

#if !PTP_LATENCY_FORCE_RECALIBRATION
    int32_t ns = 0;
    if (load_latency_calibration(ptp_lat_NVS_NAMESPACE, ptp_write_latency_fingerprint(), ptp_lat_MIN_NS, ptp_lat_MAX_NS, ns))
    {
        s_ptp_write_latency_ns.store(ns, std::memory_order_relaxed);
        s_ptp_cal_required = false;
        TIMING_LOGI(TAG, "PTP write latency: %d ns read from NVS (calibration skipped)", static_cast<int>(ns));
        return;
    }
    TIMING_LOGI(TAG, "PTP write latency: no stored value for this configuration, using the default %d ns until the calibration has finished "
                     "(it starts once the PPS is locked: 10 min warm-up, then 30 to 40 min of measurement)",
                static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
#else
    TIMING_LOGI(TAG, "PTP write latency: recalibration forced, using %d ns until the calibration has finished",
                static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
#endif
}

static bool save_ptp_write_latency_to_nvs(int32_t ns)
{
    return save_latency_calibration(ptp_lat_NVS_NAMESPACE, ptp_write_latency_fingerprint(), ns);
}

// Statistics of one block of samples: trimmed mean and standard deviation over the central 80 % of the samples.
// The buffer is sorted in place.
static void ptp_cal_block_stats(int32_t *v, int n, double &mean, double &stddev, int32_t &vmin, int32_t &vmax)
{
    std::sort(v, v + n);
    vmin = v[0];
    vmax = v[n - 1];

    const int cut = n / 10;
    double sum = 0.0;
    int m = 0;
    for (int i = cut; i < n - cut; ++i)
    {
        sum += v[i];
        ++m;
    }
    mean = sum / m;

    double var = 0.0;
    for (int i = cut; i < n - cut; ++i)
    {
        const double d = v[i] - mean;
        var += d * d;
    }
    stddev = std::sqrt(var / m);
}

// Measures the PTP write latency during normal operation. The PPS task delivers one sample per second (the read-back
// of the first write, see set_hardware_clock_from_pps). After a warm-up of 10 minutes, samples are collected in blocks
// of 10 minutes. Per block the trimmed mean is calculated. As soon as the means of the last three blocks agree within
// max_spread_ns the result is accepted (after 30 minutes at the earliest). If this has not happened after four blocks
// (40 minutes) the calibration is given up and tried again at the next start. Loss of the PPS lock restarts everything.
// The result is applied immediately and stored in NVS.
void ptp_latency_calibration_task(void *)
{
    static constexpr int64_t warmup_us = 600LL * 1000000LL; // warm-up after the PPS lock
    static constexpr int min_blocks = 3;                    // three blocks of 10 minutes
    static constexpr int max_blocks = 4;                    // four blocks (40 minutes) at most
    static constexpr double max_spread_ns = 250.0;          // block means have to agree within this range

    double block_mean[max_blocks] = {};
    int blocks = 0;
    bool warming_up = true;
    bool warmup_running = false;
    int64_t warmup_start_us = 0;
    [[maybe_unused]] int64_t last_progress_us = 0;
    bool failed = false;
    double result_ns = 0.0;

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
        const int64_t now_us = esp_timer_get_time();

        const bool locked = s_pps_discipline_active.load() && s_time_has_been_set.load() &&
                            s_model_valid.load(std::memory_order_acquire);
        if (!locked)
        {
            if (debugEnabled)
            {
                if (warmup_running)
                    ESP_LOGI(TAG, "PTP write latency calibration: PPS lock lost, starting again");
            }
            ptp_latency_calibration_reset(false);
            blocks = 0;
            warming_up = true;
            warmup_running = false;
            continue;
        }

        if (warming_up)
        {
            if (!warmup_running)
            {
                warmup_running = true;
                warmup_start_us = now_us;
                TIMING_LOGI(TAG, "PTP write latency calibration: PPS locked, warm-up started (%d min)",
                            static_cast<int>(warmup_us / 60000000LL));
                continue;
            }
            if (now_us - warmup_start_us < warmup_us)
                continue;

            warming_up = false;
            ptp_latency_calibration_reset(true);
            if (debugEnabled)
            {
                last_progress_us = now_us;
            }
            TIMING_LOGI(TAG, "PTP write latency calibration: warm-up done, measuring (about 30 to 40 min)");
            continue;
        }

        const int n = s_ptp_cal_count.load(std::memory_order_acquire);
        if (n < ptp_cal_block_samples)
        {
            if (debugEnabled)
            {
                if (now_us - last_progress_us >= 120LL * 1000000LL)
                {
                    last_progress_us = now_us;
                    ESP_LOGI(TAG, "PTP write latency calibration: block %d of at least %d, %d of %d samples",
                             blocks + 1, min_blocks, n, ptp_cal_block_samples);
                }
            }
            continue;
        }

        // The block is full (the PPS task does not append any more until the count is reset)
        double mean = 0.0;
        double stddev = 0.0;
        int32_t vmin = 0;
        int32_t vmax = 0;
        ptp_cal_block_stats(s_ptp_cal_buf, n, mean, stddev, vmin, vmax);
        block_mean[blocks++] = mean;
        s_ptp_cal_count.store(0, std::memory_order_release);
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "PTP write latency calibration: block %d finished: %d samples, trimmed mean %.0f ns, std %.0f ns, min %d ns, max %d ns",
                     blocks, n, mean, stddev, static_cast<int>(vmin), static_cast<int>(vmax));
        }

        if (blocks >= min_blocks)
        {
            double lo = block_mean[blocks - min_blocks];
            double hi = lo;
            double sum = 0.0;
            for (int i = blocks - min_blocks; i < blocks; ++i)
            {
                lo = std::min(lo, block_mean[i]);
                hi = std::max(hi, block_mean[i]);
                sum += block_mean[i];
            }
            if (debugEnabled)
            {
                ESP_LOGI(TAG, "PTP write latency calibration: spread of the last %d blocks %.0f ns (limit %.0f ns)",
                         min_blocks, hi - lo, max_spread_ns);
            }
            if (hi - lo <= max_spread_ns)
            {
                result_ns = sum / min_blocks;
                break;
            }
            if (blocks >= max_blocks)
            {
                failed = true;
                break;
            }
        }
    }

    portENTER_CRITICAL(&s_ptp_cal_mux);
    s_ptp_cal_collect.store(false, std::memory_order_relaxed);
    int32_t *buffer = s_ptp_cal_buf;
    s_ptp_cal_buf = nullptr;
    portEXIT_CRITICAL(&s_ptp_cal_mux);
    free(buffer);

    const int32_t ns = static_cast<int32_t>(llround(result_ns));
    if (!failed && ns >= ptp_lat_MIN_NS && ns <= ptp_lat_MAX_NS)
    {
        const int32_t previous = s_ptp_write_latency_ns.exchange(ns, std::memory_order_relaxed);
        const bool saved = save_ptp_write_latency_to_nvs(ns);
        s_ptp_cal_required = false;
        TIMING_LOGI(TAG, "PTP write latency calibration finished: %d ns (default was %d ns)%s",
                    static_cast<int>(ns), static_cast<int>(previous),
                    saved ? ", stored in NVS" : ", NVS is not available: the value is used until the next restart");
    }
    else if (failed)
    {
        TIMING_LOGW(TAG, "PTP write latency calibration failed: the readings were not stable, keeping %d ns; it will be tried again at the next start",
                    static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
    }
    else
    {
        TIMING_LOGW(TAG, "PTP write latency calibration: result %d ns is outside %d..%d ns and ignored, keeping %d ns; it will be tried again at the next start",
                    static_cast<int>(ns), static_cast<int>(ptp_lat_MIN_NS), static_cast<int>(ptp_lat_MAX_NS),
                    static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
    }

    vTaskDelete(nullptr);
}

#endif
