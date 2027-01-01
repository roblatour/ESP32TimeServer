// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP hardware clock setup, PPS capture/loopback and hardware timestamp configuration.
#include "custom/ptp/ptp_clock.h"
#include "ESP32TimeServerSettings.h"
#include "sdkconfig.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/net/ethernet.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include "esp_chip_info.h"
#if TIME_SERVER_BOARD_HAS_TF_CARD
#include "esp_vfs_fat.h"
#endif
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

#if PTP_FREE_RUNNING
// Ethernet MAC of the PTP clock (set when the PTP clock is enabled; frequency commands and direct reads)
esp_eth_mac_t *s_ptp_mac = nullptr;

// Incremented whenever the PTP clock is set or re-initialised: the servo starts its estimate again
std::atomic<uint32_t> s_ptp_epoch{0};

// Set when the EMAC PTP block was initialised again (Ethernet recovery): the frequency command is back at 0
std::atomic<bool> s_ptp_addend_reset{false};

std::atomic<uint32_t> s_ptp_pps_captures[ptp_pps_capture_ring_size]{};

std::atomic<uint32_t> s_ptp_pps_capture_head{0};

std::atomic<bool> s_ptp_loopback_active{false};

static mcpwm_cap_channel_handle_t s_ptp_pps_capture_channel = nullptr;

static bool s_ptp_pps_capture_enabled = false;

static bool s_ptp_pps_output_configured = false;

#endif
void synchronize_hardware_clock(int64_t step_seconds)
{
    if (!s_ptp_clock_ready.load(std::memory_order_acquire))
        return;

    // This path sets no clean anchor, so the PTP drift compensation is switched off until the next PPS
    s_ptp_comp_valid.store(false, std::memory_order_release);
    ESP_LOGW(TAG, "PTP clock synchronized after a %+lld s system-clock step; PTP compensation invalidated",
             static_cast<long long>(step_seconds));

    struct timeval now{};
    gettimeofday(&now, nullptr);
    const struct timespec clock_time{
        now.tv_sec,
        static_cast<long>(now.tv_usec) * 1000L};
    TIMING_LOGI(TAG, "Setting PTP clock to %lld.%06ld.",
                static_cast<long long>(now.tv_sec), static_cast<long>(now.tv_usec));
    if (clock_settime(CLOCK_PTP_SYSTEM, &clock_time) != 0)
    {
        TIMING_LOGE(TAG, "Setting PTP clock failed (errno=%d).", errno);
        return;
    }
    TIMING_LOGI(TAG, "PTP clock set.");
    ptp_invalidate_service();
#if PTP_FREE_RUNNING
    s_ptp_epoch.fetch_add(1, std::memory_order_acq_rel); // the servo starts its estimate again
#endif
}

#if PTP_FREE_RUNNING
static bool ptp_pps_output_available(const esp_chip_info_t &chip_info)
{
#if CONFIG_IDF_TARGET_ESP32P4 && defined(CONFIG_ESP32P4_REV_MIN_FULL)
    // The P4 signal mapping is compiled out when the selected minimum is below v3.0.
    return chip_info.model == CHIP_ESP32P4 && chip_info.revision >= 300 &&
           CONFIG_ESP32P4_REV_MIN_FULL >= 300;
#elif CONFIG_IDF_TARGET_ESP32S31
    return chip_info.model == CHIP_ESP32S31;
#else
    (void)chip_info;
    return false;
#endif
}

// Capture of the EMAC PTP pulse (PTP PPS loopback): only the capture ticks are stored, the PPS task pairs them
// with the GNSS PPS edges
static bool IRAM_ATTR ptp_pps_capture_callback(mcpwm_cap_channel_handle_t,
                                               const mcpwm_capture_event_data_t *edata,
                                               void *)
{
    if (edata != nullptr)
    {
        const uint32_t head = s_ptp_pps_capture_head.load(std::memory_order_relaxed);
        s_ptp_pps_captures[head % ptp_pps_capture_ring_size].store(edata->cap_value, std::memory_order_relaxed);
        s_ptp_pps_capture_head.store(head + 1, std::memory_order_release);
    }
    return false;
}

// Register both MCPWM capture interrupts on the same core before starting Ethernet tasks.
void setup_ptp_pps_capture()
{
    if (PTPPPSLoopbackPin < 0)
        return;

    esp_chip_info_t chip_info{};
    esp_chip_info(&chip_info);
    if (!ptp_pps_output_available(chip_info))
    {
        TIMING_LOGW(TAG, "PTP PPS loopback is unavailable for this chip/build (model %d, revision %u.%u); software measurement is used",
                    static_cast<int>(chip_info.model),
                    static_cast<unsigned>(chip_info.revision / 100),
                    static_cast<unsigned>(chip_info.revision % 100));
        return;
    }

    if (PTPPPSLoopbackPin == PPSPin || s_pps_capture_timer == nullptr)
    {
        TIMING_LOGW(TAG, "PTP PPS loopback: GPIO %d cannot be used (it must not be the PPS pin)", PTPPPSLoopbackPin);
        return;
    }

    mcpwm_capture_channel_config_t channel_config{};
    channel_config.gpio_num = PTPPPSLoopbackPin;
    channel_config.prescale = 1;
    channel_config.flags.pos_edge = true;
    mcpwm_cap_channel_handle_t channel = nullptr;
    esp_err_t err = mcpwm_new_capture_channel(s_pps_capture_timer, &channel_config, &channel);
    if (err == ESP_OK)
    {
        mcpwm_capture_event_callbacks_t callbacks{};
        callbacks.on_cap = ptp_pps_capture_callback;
        err = mcpwm_capture_channel_register_event_callbacks(channel, &callbacks, nullptr);
    }
    if (err != ESP_OK)
    {
        TIMING_LOGW(TAG, "PTP PPS loopback: capture channel on GPIO %d failed (%s), software measurement is used",
                    PTPPPSLoopbackPin, esp_err_to_name(err));
        if (channel != nullptr)
        {
            const esp_err_t cleanup_err = mcpwm_del_capture_channel(channel);
            if (cleanup_err != ESP_OK)
                TIMING_LOGE(TAG, "PTP PPS loopback: capture channel cleanup failed (%s)", esp_err_to_name(cleanup_err));
        }
        return;
    }
    s_ptp_pps_capture_channel = channel;
}

// The EMAC outputs PPS and the preallocated capture channel reads the same pad back; no wire is needed.
void setup_ptp_pps_loopback(esp_eth_mac_t *mac)
{
    if (s_ptp_pps_capture_channel == nullptr)
        return;

    esp_err_t err = ESP_OK;
    if (!s_ptp_pps_output_configured)
    {
        err = esp_eth_mac_set_pps_out_gpio(mac, PTPPPSLoopbackPin);
        if (err == ESP_OK)
            s_ptp_pps_output_configured = true;
    }
    if (err == ESP_OK)
        err = esp_eth_mac_set_pps_out_freq(mac, 0);
    // Keep pad input enabled alongside the EMAC output for internal loopback.
    if (err == ESP_OK)
        err = gpio_input_enable(static_cast<gpio_num_t>(PTPPPSLoopbackPin));
    if (err == ESP_OK && !s_ptp_pps_capture_enabled)
    {
        err = mcpwm_capture_channel_enable(s_ptp_pps_capture_channel);
        if (err == ESP_OK)
            s_ptp_pps_capture_enabled = true;
    }
    if (err != ESP_OK)
    {
        s_ptp_loopback_active.store(false, std::memory_order_release);
        TIMING_LOGW(TAG, "PTP PPS loopback: activation on GPIO %d failed (%s), software measurement is used",
                    PTPPPSLoopbackPin, esp_err_to_name(err));
        return;
    }
    if (s_ptp_loopback_active.load(std::memory_order_acquire))
        return;

    s_ptp_loopback_active.store(true, std::memory_order_release);
    TIMING_LOGI(TAG, "PTP PPS loopback on GPIO %d: the PTP clock is measured against the PPS in hardware", PTPPPSLoopbackPin);
}

#endif
bool configure_hardware_timestamps()
{
    const esp_eth_handle_t handle = s_eth_handle;
    if (handle == nullptr)
        return false;

    const esp_eth_clock_cfg_t clock_config{CLOCK_PTP_SYSTEM};
    if (esp_eth_clock_init(handle, &clock_config) != ESP_OK)
        return false;

    esp_eth_mac_t *mac = nullptr;
    if (esp_eth_get_mac_instance(handle, &mac) != ESP_OK ||
        esp_eth_mac_enable_ts4all(mac, true) != ESP_OK)
        return false;

#if PTP_FREE_RUNNING
    s_ptp_mac = mac;
#endif
    if (xSemaphoreTake(s_time_mutex, portMAX_DELAY) != pdTRUE)
        return false;
    s_ptp_clock_ready.store(true, std::memory_order_release);
    synchronize_hardware_clock();
#if PTP_FREE_RUNNING
    setup_ptp_pps_loopback(mac);
    if (!s_ptp_loopback_active.load(std::memory_order_acquire))
        TIMING_LOGI(TAG, "PTP clock: free-running and frequency disciplined, measured against the PPS by software readings");
#endif
    xSemaphoreGive(s_time_mutex);

    const bool input_path_updated = esp_eth_update_input_path_info(handle, ntp_ethernet_input, s_eth_netif) == ESP_OK;
    s_hardware_ntp_accepting.store(input_path_updated, std::memory_order_release);
    return input_path_updated;
}
