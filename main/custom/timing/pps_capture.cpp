// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PPS input capture ISR, ISR latency measurement and calibration storage.
#include "custom/timing/pps_capture.h"
#include "sdkconfig.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/ptp/ptp_clock.h"
#include "custom/ptp/ptp_latency_calibration.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include <cmath>
#include "ESP32TimeServerSettings.h"
#include "esp_chip_info.h"
#include "esp_timer.h"
#if TIME_SERVER_BOARD_HAS_TF_CARD
#include "esp_vfs_fat.h"
#endif
#include "nvs.h"
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr uint32_t PPS_CAPTURE_RESOLUTION_HZ = 80000000;

SemaphoreHandle_t s_pps_semaphore = nullptr;

QueueHandle_t s_pps_timestamp_queue = nullptr;

QueueHandle_t s_pps_sync_timestamp_queue = nullptr;

mcpwm_cap_timer_handle_t s_pps_capture_timer = nullptr;

static mcpwm_cap_channel_handle_t s_pps_capture_channel = nullptr;

// ---- PPS / clock compensation ----
// Actual tick rate of the MCPWM capture timer (queried in setup_pps_input()).
uint32_t s_pps_capture_hz = PPS_CAPTURE_RESOLUTION_HZ;

// Default for the interrupt latency between the PPS edge and the capture callback. It is the central value of the latency
// (mean of the lowest 75 % of the samples). The first measurement on the development board gave 2.5 us as minimum and as median.
// With PPS_ISR_LATENCY_AUTO the latency is measured once per chip / configuration, stored in NVS and used from there;
// the default applies until then.
static constexpr double PPS_ISR_LATENCY_DEFAULT_US = 2.6;

// Value in use in nanoseconds (lock-free atomic so it can be changed at run time)
std::atomic<int32_t> s_pps_isr_latency_ns{static_cast<int32_t>(PPS_ISR_LATENCY_DEFAULT_US * 1000.0 + 0.5)};

// 1 = ignore the stored value and measure again at the next start (set back to 0 afterwards)
#define PPS_ISR_LATENCY_FORCE_REMEASURE 0

#if PPS_ISR_LATENCY_AUTO
// Increase this number when the PPS interrupt path (pps_capture_callback) changes, to trigger a new measurement
// (2: the stored value is the central value, mean of the lowest 75 % of the samples; version 1 stored an expected minimum)
// (3: test triggers keep away from real PPS edges; the compiler optimization level is part of the fingerprint)
// (4: measured on the fine local timebase; with FINE_LOCAL_TIMEBASE 0 the version stays 3)
static constexpr uint32_t PPS_ISR_LATENCY_CODE_VERSION = (LOCAL_TICKS_PER_US > 1) ? 4 : 3;

static std::atomic<uint32_t> s_isr_latency_test_armed{0};

static std::atomic<uint32_t> s_isr_latency_test_fired{0};

static volatile int64_t s_isr_latency_test_cb_ns = 0; // local time (ns) of the test callback

BaseType_t s_pps_isr_core = tskNO_AFFINITY;    // core on which the PPS interrupt was allocated

bool s_pps_isr_latency_known = false;          // a stored value for this configuration was loaded

static std::atomic<uint32_t> s_last_pps_isr_us32{0};  // low 32 bits of the esp_timer time of the last real PPS edge

#endif
static bool IRAM_ATTR pps_capture_callback(mcpwm_cap_channel_handle_t,
                                           const mcpwm_capture_event_data_t *edata,
                                           void *)
{
    PpsCaptureEvent event{};

    // Local time of the callback (fine timebase) and the same instant in whole microseconds
    const uint64_t isr_ticks = local_ticks();
    event.isr_local_ns = local_ticks_to_ns(isr_ticks);
    event.approximate_edge_us = local_ticks_to_esp_us(isr_ticks);

    // Raw MCPWM capture ticks at the PPS edge (0 if no capture data, should not normally happen)
    event.cap_ticks = (edata != nullptr) ? edata->cap_value : 0;

#if PPS_ISR_LATENCY_AUTO
    // Software-triggered test event (see measure_pps_isr_latency_task): record the time and do not
    // pass it on as a PPS pulse
    if (s_isr_latency_test_armed.load(std::memory_order_relaxed) != 0)
    {
        s_isr_latency_test_cb_ns = event.isr_local_ns;
        s_isr_latency_test_armed.store(0, std::memory_order_relaxed);
        s_isr_latency_test_fired.store(1, std::memory_order_release);
        return false;
    }
    s_last_pps_isr_us32.store(static_cast<uint32_t>(event.approximate_edge_us), std::memory_order_relaxed);
#endif

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (s_pps_semaphore != nullptr)
        xSemaphoreGiveFromISR(s_pps_semaphore, &higher_priority_task_woken);
    if (s_pps_timestamp_queue != nullptr)
        xQueueOverwriteFromISR(s_pps_timestamp_queue, &event, &higher_priority_task_woken);
    if (s_pps_sync_timestamp_queue != nullptr)
        xQueueOverwriteFromISR(s_pps_sync_timestamp_queue, &event, &higher_priority_task_woken);

    return higher_priority_task_woken == pdTRUE;
}

void setup_pps_input()
{
    mcpwm_capture_timer_config_t timer_config{};
    timer_config.group_id = 0;
    timer_config.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
    timer_config.resolution_hz = PPS_CAPTURE_RESOLUTION_HZ;
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timer_config, &s_pps_capture_timer));

    // Query the actual resolution: the driver may differ from the requested value
    uint32_t actual_hz = 0;
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(s_pps_capture_timer, &actual_hz));
    ESP_ERROR_CHECK(actual_hz != 0 ? ESP_OK : ESP_ERR_INVALID_STATE);
    s_pps_capture_hz = actual_hz;
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "PPS capture timer resolution: %lu Hz (requested %lu Hz)",
                 static_cast<unsigned long>(actual_hz), static_cast<unsigned long>(PPS_CAPTURE_RESOLUTION_HZ));
    }

    mcpwm_capture_channel_config_t channel_config{};
    channel_config.gpio_num = PPSPin;
    channel_config.prescale = 1;
    channel_config.flags.pos_edge = true;
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(s_pps_capture_timer, &channel_config, &s_pps_capture_channel));
    // Pull down the PPS input so a disconnected line cannot generate false edges.
    ESP_ERROR_CHECK(gpio_set_pull_mode(static_cast<gpio_num_t>(PPSPin), GPIO_PULLDOWN_ONLY));

    mcpwm_capture_event_callbacks_t callbacks{};
    callbacks.on_cap = pps_capture_callback;
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(s_pps_capture_channel, &callbacks, nullptr));
#if PTP_FREE_RUNNING
    setup_ptp_pps_capture();
#endif
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(s_pps_capture_channel));
    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(s_pps_capture_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(s_pps_capture_timer));
#if PPS_ISR_LATENCY_AUTO
    s_pps_isr_core = static_cast<BaseType_t>(xPortGetCoreID());
#endif
}

#if PPS_ISR_LATENCY_AUTO || PTP_LATENCY_AUTO
// FNV-1a hash over 32 bit words (configuration fingerprints that are stored together with the latencies)
uint32_t fnv1a_words(const uint32_t *items, size_t count)
{
    uint32_t hash = 2166136261u;
    for (size_t k = 0; k < count; ++k)
        for (int i = 0; i < 4; ++i)
        {
            hash ^= (items[k] >> (8 * i)) & 0xFFu;
            hash *= 16777619u;
        }
    return hash;
}

struct latency_calibration_t
{
    uint32_t fingerprint;
    int32_t ns;
};

bool load_latency_calibration(const char *name, uint32_t fingerprint, int32_t min_ns, int32_t max_ns, int32_t &ns)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(name, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        return false;
    if (err != ESP_OK)
    {
        TIMING_LOGW(TAG, "%s: NVS open failed: %s", name, esp_err_to_name(err));
        return false;
    }
    latency_calibration_t calibration{};
    size_t length = sizeof(calibration);
    err = nvs_get_blob(handle, "cal", &calibration, &length);
    nvs_close(handle);
    if (err != ESP_OK)
    {
        if (err != ESP_ERR_NVS_NOT_FOUND)
            TIMING_LOGW(TAG, "%s: NVS read failed: %s", name, esp_err_to_name(err));
        return false;
    }
    if (length != sizeof(calibration) || calibration.fingerprint != fingerprint ||
        calibration.ns < min_ns || calibration.ns > max_ns)
        return false;
    ns = calibration.ns;
    return true;
}

bool save_latency_calibration(const char *name, uint32_t fingerprint, int32_t ns)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(name, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        TIMING_LOGW(TAG, "%s: NVS open failed: %s", name, esp_err_to_name(err));
        return false;
    }
    const latency_calibration_t calibration{fingerprint, ns};
    latency_calibration_t previous{};
    size_t length = sizeof(previous);
    err = nvs_get_blob(handle, "cal", &previous, &length);
    if (err == ESP_OK && length == sizeof(previous) &&
        previous.fingerprint == fingerprint && previous.ns == ns)
    {
        nvs_close(handle);
        return true;
    }
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND && err != ESP_ERR_NVS_INVALID_LENGTH)
    {
        nvs_close(handle);
        TIMING_LOGW(TAG, "%s: NVS read before save failed: %s", name, esp_err_to_name(err));
        return false;
    }
    err = nvs_set_blob(handle, "cal", &calibration, sizeof(calibration));
    if (err == ESP_OK)
        err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK)
        TIMING_LOGW(TAG, "%s: NVS save failed: %s; using calibration in RAM", name, esp_err_to_name(err));
    return err == ESP_OK;
}

#endif
#if PPS_ISR_LATENCY_AUTO
static constexpr char isr_lat_NVS_NAMESPACE[] = "isr_latency";

static constexpr int32_t isr_lat_MIN_NS = 500; // plausible range of the measured latency

static constexpr int32_t isr_lat_MAX_NS = 20000;

// Hash (FNV-1a) of everything that can change the interrupt latency of this build and chip
static uint32_t pps_isr_latency_fingerprint()
{
    esp_chip_info_t chip_info{};
    esp_chip_info(&chip_info);

    const uint32_t items[] = {
        PPS_ISR_LATENCY_CODE_VERSION,
        static_cast<uint32_t>(ESP_IDF_VERSION_MAJOR),
        static_cast<uint32_t>(ESP_IDF_VERSION_MINOR),
        static_cast<uint32_t>(ESP_IDF_VERSION_PATCH),
#ifdef CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ
        static_cast<uint32_t>(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ),
#else
        0u,
#endif
#if defined(CONFIG_MCPWM_ISR_IRAM_SAFE) || defined(CONFIG_MCPWM_ISR_CACHE_SAFE)
        1u,
#else
        0u,
#endif
#ifdef CONFIG_MCPWM_ISR_HANDLER_IN_IRAM
        1u,
#else
        0u,
#endif
        compiler_optimization_id(),
        static_cast<uint32_t>(chip_info.model),
        static_cast<uint32_t>(chip_info.revision),
        static_cast<uint32_t>(chip_info.cores)};

    return fnv1a_words(items, sizeof(items) / sizeof(items[0]));
}

// Loads the stored latency if it belongs to this configuration. Call after the NVS was initialised.
void load_pps_isr_latency_from_nvs()
{
    s_pps_isr_latency_known = false;

#if !PPS_ISR_LATENCY_FORCE_REMEASURE
    int32_t ns = 0;
    if (load_latency_calibration(isr_lat_NVS_NAMESPACE, pps_isr_latency_fingerprint(), isr_lat_MIN_NS, isr_lat_MAX_NS, ns))
    {
        s_pps_isr_latency_ns.store(ns, std::memory_order_relaxed);
        s_pps_isr_latency_known = true;
        TIMING_LOGI(TAG, "PPS ISR latency: using the stored value %.2f us", static_cast<double>(ns) / 1000.0);
        return;
    }
#endif

    TIMING_LOGI(TAG, "PPS ISR latency: no stored value for this configuration, using %.2f us until it is measured",
                static_cast<double>(s_pps_isr_latency_ns.load(std::memory_order_relaxed)) / 1000.0);
}

static bool save_pps_isr_latency_to_nvs(int32_t ns)
{
    return save_latency_calibration(isr_lat_NVS_NAMESPACE, pps_isr_latency_fingerprint(), ns);
}

// One-time measurement of the interrupt latency of the PPS capture path, without external equipment.
// The MCPWM capture channel is triggered by software. The time from the trigger until the callback reads
// esp_timer is the same path a real PPS edge takes (capture latch -> interrupt -> driver ISR ->
// pps_capture_callback). The result is applied immediately and stored in NVS (see PPS_ISR_LATENCY_AUTO).
void measure_pps_isr_latency_task(void *)
{
    static constexpr int trials = 160;      // number of trigger attempts
    static constexpr int spacing_ms = 500;  // spacing between attempts
    static constexpr int64_t maxGapUs = 5;  // reject attempts that were interrupted between the two clock reads
    static constexpr int64_t waitUs = 2000; // give up waiting for the callback after 2 ms

    double *lat = static_cast<double *>(malloc(sizeof(double) * trials * 2));
    if (lat == nullptr)
    {
        TIMING_LOGW(TAG, "PPS ISR latency measurement: out of memory, using %.2f us",
                    static_cast<double>(s_pps_isr_latency_ns.load(std::memory_order_relaxed)) / 1000.0);
        vTaskDelete(nullptr);
        return;
    }
    double *sorted = lat + trials;
    int valid = 0;
    int tried = 0;
    bool trigger_failed = false;

    vTaskDelay(pdMS_TO_TICKS(30000)); // let the system settle (NTP server running, normal load)
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "PPS ISR latency measurement started (about %d s); PPS interrupt on core %d, measuring on core %d",
                 trials * spacing_ms / 1000, static_cast<int>(s_pps_isr_core), static_cast<int>(xPortGetCoreID()));
    }

    for (int i = 0; i < trials; ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(spacing_ms));

        // Stay away from real PPS edges: an edge that arrives while a test is armed would be taken for the test
        // event (wrong sample) and would be lost for the PPS task. Trigger only between 50 ms and 950 ms after the
        // last edge (the PPS phase is checked with the low 32 bits of esp_timer, enough for this purpose).
        bool safe_phase = false;
        for (int wait = 0; wait < 20; ++wait)
        {
            const uint32_t last_edge = s_last_pps_isr_us32.load(std::memory_order_relaxed);
            const uint32_t phase_us = static_cast<uint32_t>(esp_timer_get_time()) - last_edge;
            if (last_edge != 0 && s_pps_discipline_active.load() && phase_us >= 50000u && phase_us <= 950000u)
            {
                safe_phase = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        if (!safe_phase)
            continue;

        s_isr_latency_test_fired.store(0, std::memory_order_relaxed);
        s_isr_latency_test_armed.store(1, std::memory_order_release);

        const int64_t t0 = local_now_ns();
        const esp_err_t err = mcpwm_capture_channel_trigger_soft_catch(s_pps_capture_channel);
        const int64_t t1 = local_now_ns();

        if (err != ESP_OK)
        {
            s_isr_latency_test_armed.store(0, std::memory_order_relaxed);
            TIMING_LOGE(TAG, "PPS ISR latency measurement: soft trigger failed: %s", esp_err_to_name(err));
            trigger_failed = true;
            break;
        }

        while (s_isr_latency_test_fired.load(std::memory_order_acquire) == 0 &&
               (local_now_ns() - t0) < waitUs * 1000LL)
        {
        }

        const bool fired = s_isr_latency_test_fired.load(std::memory_order_acquire) != 0;
        s_isr_latency_test_armed.store(0, std::memory_order_relaxed); // disarm in any case
        ++tried;
        if (!fired)
            continue;

        // The trigger happened somewhere between the two clock reads: use the middle (result in us)
        const double latency = (static_cast<double>(s_isr_latency_test_cb_ns) -
                                0.5 * (static_cast<double>(t0) + static_cast<double>(t1))) /
                               1000.0;
        if ((t1 - t0) <= maxGapUs * 1000LL && latency >= 0.0 && latency <= 500.0)
            lat[valid++] = latency;
    }

    if (!trigger_failed && valid >= 32)
    {
        for (int i = 0; i < valid; ++i)
            sorted[i] = lat[i];
        for (int i = 1; i < valid; ++i) // insertion sort
        {
            const double v = sorted[i];
            int j = i - 1;
            while (j >= 0 && sorted[j] > v)
            {
                sorted[j + 1] = sorted[j];
                --j;
            }
            sorted[j + 1] = v;
        }
        double sum = 0.0;
        for (int i = 0; i < valid; ++i)
            sum += lat[i];
        const double median = (valid % 2 == 1) ? sorted[valid / 2] : 0.5 * (sorted[valid / 2 - 1] + sorted[valid / 2]);

        // The value to use is the central value of the interrupt latency in the same sense as in pps_discipline_task:
        // the mean of the lowest 75 % of the samples (late outliers are dropped)
        const int keep = std::max(1, (valid * 3) / 4);
        double keep_sum = 0.0;
        for (int i = 0; i < keep; ++i)
            keep_sum += sorted[i];
        const double recommended = keep_sum / keep;

        TIMING_LOGI(TAG, "PPS ISR latency: %d of %d valid | min=%.2f median=%.2f mean=%.2f p90=%.2f max=%.2f us",
                    valid, tried, sorted[0], median, sum / valid, sorted[(valid * 9) / 10], sorted[valid - 1]);
        TIMING_LOGI(TAG, "PPS ISR latency: central value (mean of the lowest 75 %%) = %.2f us", recommended);

        const int32_t ns = static_cast<int32_t>(llround(recommended * 1000.0));
        if (ns >= isr_lat_MIN_NS && ns <= isr_lat_MAX_NS)
        {
            const int32_t previous = s_pps_isr_latency_ns.exchange(ns, std::memory_order_relaxed);
            const bool saved = save_pps_isr_latency_to_nvs(ns);
            s_pps_isr_latency_known = true;
            TIMING_LOGI(TAG, "PPS ISR latency: %.2f us applied (was %.2f us)%s",
                        static_cast<double>(ns) / 1000.0, static_cast<double>(previous) / 1000.0,
                        saved ? " and stored in NVS" : ", NVS is not available: the value is used until the next restart");
        }
        else
        {
            TIMING_LOGW(TAG, "PPS ISR latency: %.2f us is outside %.1f..%.1f us, ignored; %.2f us stays in use",
                        recommended, isr_lat_MIN_NS / 1000.0, isr_lat_MAX_NS / 1000.0,
                        static_cast<double>(s_pps_isr_latency_ns.load(std::memory_order_relaxed)) / 1000.0);
        }
    }
    else if (!trigger_failed)
    {
        TIMING_LOGW(TAG, "PPS ISR latency measurement: only %d of %d attempts valid, %.2f us stays in use (retry at the next start)",
                    valid, tried, static_cast<double>(s_pps_isr_latency_ns.load(std::memory_order_relaxed)) / 1000.0);
    }

    free(lat);
    vTaskDelete(nullptr);
}

#endif
void clear_pps_events()
{
    while (xSemaphoreTake(s_pps_semaphore, 0) == pdTRUE)
    {
    }

    PpsCaptureEvent event{};
    while (xQueueReceive(s_pps_sync_timestamp_queue, &event, 0) == pdTRUE)
    {
    }
}

bool wait_for_pps_capture_event(PpsCaptureEvent *event, TickType_t timeout)
{
    return xQueueReceive(s_pps_sync_timestamp_queue, event, timeout) == pdTRUE;
}
