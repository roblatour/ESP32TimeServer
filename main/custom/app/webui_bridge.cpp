// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Status and data providers for the WebUI.
#include "custom/app/webui_bridge.h"
#include "custom/app/ote_service.h"
#include "custom/app/runtime_config.h"
#include "custom/app/startup.h"
#include "custom/core/board.h"
#include "custom/core/sync_state.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_service.h"
#include "custom/gnss/nmea.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/ui/status_display.h"
#include "custom/webui/webui.h"
#include "custom/webui/device_settings.h"
#include "esp_timer.h"

std::atomic<bool> s_webui_ethernet_initialized{false};

std::atomic<int32_t> s_webui_satellite_count{-1};

std::atomic<bool> s_webui_satellite_details_enabled{false};

std::atomic<std::time_t> s_webui_initial_gnss_utc_epoch{0};

std::atomic<int64_t> s_webui_initial_gnss_sample_us{0};

std::atomic<TickType_t> s_webui_next_mqtt_report_tick{0};

std::atomic<bool> s_webui_mqtt_report_scheduled{false};

static esp_netif_t *webui_ready_ethernet()
{
    if (!s_webui_ethernet_initialized.load(std::memory_order_acquire) || L2_ONLY)
        return nullptr;
    const EventBits_t ready = xEventGroupGetBits(s_net_event_group);
    return (ready & ETH_CONNECTED_BIT) != 0 && has_usable_network_address(ready) ? s_eth_netif : nullptr;
}

static void webui_format_date_time(std::time_t utc_time, char *output, size_t size, bool date_first)
{
    char date[16];
    char clock[24];
    format_local_date_time(utc_time, date, sizeof(date), clock, sizeof(clock));
    snprintf(output, size, "%s %s", date_first ? date : clock, date_first ? clock : date);
}

static void populate_webui_satellite_details(webui::Status &status)
{
    if (s_use_nmea_fallback.load(std::memory_order_relaxed))
    {
        status.satellite_details_enabled = true;
        status.satellite_details_reported = s_nmea_satellite_snapshots.read(status.satellite_details) &&
                                            status.satellite_details.generation != 0;
    }
    else
    {
        status.satellite_details_reported = s_gnss.satellite_snapshot(status.satellite_details);
        status.satellite_details_enabled = status.satellite_details_reported ||
                                           s_webui_satellite_details_enabled.load(std::memory_order_acquire);
    }
}

static webui::Status webui_status()
{
    webui::Status result;
    result.show_date_before_time = webui::effective_show_date_before_time();
    const std::time_t initial_gnss_utc = s_webui_initial_gnss_utc_epoch.load(std::memory_order_acquire);
    result.gnss_initially_synchronized = initial_gnss_utc != 0;
    result.pps_initially_disciplined = s_open_for_business_message_written.load(std::memory_order_acquire);
    const auto locked = get_timing_reference_status(0);
    result.synchronized = locked.stratum == 1;
    result.pps_state = result.synchronized ? "Locked" : time_service_holdover_active() ? "Holdover"
                                                                                       : "Free-run / withdrawn";
    if (result.gnss_initially_synchronized)
    {
        // Before clock synchronization, advance the first GNSS fix without changing the timing servo.
        result.utc_epoch = s_time_has_been_set.load(std::memory_order_acquire) ? utc_now()
                                                                               : initial_gnss_utc + static_cast<std::time_t>(
                                                                                                        (esp_timer_get_time() - s_webui_initial_gnss_sample_us.load(std::memory_order_relaxed)) / 1000000);
        if (result.utc_epoch != 0)
            webui_format_date_time(result.utc_epoch, result.date_time, sizeof(result.date_time), result.show_date_before_time);
    }
    const auto service_timing = [](const ntp_reply_status_t &status, int64_t duration)
    {
        if (!status.holdover)
            return webui::ServiceTiming{status.stratum == 1 ? "Locked" : "Free-run / withdrawn", -1};
        const int64_t pps = s_ntp_last_pps_seen_us.load(std::memory_order_relaxed);
        const int64_t elapsed = std::max<int64_t>(0, esp_timer_get_time() - pps - Gnss_Validity_Timeout_Us);
        const int64_t remaining = std::max<int64_t>(0, duration - elapsed);
        return webui::ServiceTiming{"Holdover", static_cast<int32_t>((remaining + 999999) / 1000000)};
    };
    if (ntpServerEnabled)
        result.ntp = service_timing(get_ntp_reply_status(), ntpHoldoverDurationUs);
    if (ptpL2ServerEnabled && (s_ptp_service_active.load(std::memory_order_relaxed) & 1u) != 0 &&
        ptp_time_qualified(ptpL2HoldoverDurationUs))
        result.ptp_l2 = service_timing(get_timing_reference_status(ptpL2HoldoverDurationUs), ptpL2HoldoverDurationUs);
    if (ptpL3ServerEnabled && (s_ptp_service_active.load(std::memory_order_relaxed) & 2u) != 0 &&
        ptp_time_qualified(ptpL3UdpHoldoverDurationUs))
        result.ptp_l3 = service_timing(get_timing_reference_status(ptpL3UdpHoldoverDurationUs), ptpL3UdpHoldoverDurationUs);
    result.ntp_rate = webui::last_ntp_rate();
    if (mqttEnabled)
    {
        result.satellites = s_satellite_count.load(std::memory_order_relaxed);
        if (s_mqtt_queue_fallback_status.load(std::memory_order_relaxed) == 0)
            result.mqtt_queued = s_mqtt_queued_messages_count.load(std::memory_order_relaxed);
        if (s_webui_mqtt_report_scheduled.load(std::memory_order_acquire))
        {
            result.mqtt_state = s_mqtt_connected.load(std::memory_order_relaxed) ? "Connected" : "Disconnected / queued";
            const TickType_t deadline = s_webui_next_mqtt_report_tick.load(std::memory_order_relaxed);
            const auto ticks = static_cast<std::make_signed_t<TickType_t>>(deadline - xTaskGetTickCount());
            result.mqtt_next_seconds = ticks <= 0 ? 0 : (static_cast<uint64_t>(ticks) + configTICK_RATE_HZ - 1) / configTICK_RATE_HZ;
        }
    }
    else
    {
        result.satellites = s_webui_satellite_count.load(std::memory_order_relaxed);
    }
    populate_webui_satellite_details(result);
    return result;
}

static size_t webui_followers(int64_t &sample_us, ptp::ActiveFollower *out, size_t limit)
{
    if (portTRY_ENTER_CRITICAL(&s_ptp_followers_mux, 0) != pdPASS)
        return SIZE_MAX;
    sample_us = esp_timer_get_time();
    const size_t count = s_ptp_followers.copy_active(sample_us, out, limit);
    portEXIT_CRITICAL(&s_ptp_followers_mux);
    return count;
}

bool get_webui_ready_to_start(bool nvs_initialized)
{

    webui::enable_entropy();

    bool webui_ready_to_start = webui::load_boot_settings(nvs_initialized);

    const auto ip_mode = webui::effective_ip_mode();
    L2_ONLY = ip_mode == 7;
    IPV4_ENABLED = !L2_ONLY && ip_mode != 2;
    IPV6_ENABLED = !L2_ONLY && ip_mode != 1;
    s_webui_timing = webui::effective_timing();
    webuiRgbLedBrightnessPercent.store(s_webui_timing.rgb_led_brightness_percent, std::memory_order_release);
    webuiButtonRestartHoldSeconds.store(s_webui_timing.button_restart_hold_seconds, std::memory_order_release);
    webuiButtonUptimeDisplaySeconds.store(s_webui_timing.button_uptime_display_seconds, std::memory_order_release);
    apply_webui_time_service_settings();
    apply_webui_feature_settings();

    check_NTP_and_PTP_settings(); // after the WebUI settings are applied and before any time-service task starts

    webui::set_ptp_holdover_supported(PTP_FREE_RUNNING);

    return webui_ready_to_start;
}

void start_webui(bool webui_ready_to_start)
{

    webui::set_ote_service_callback(OTE_update_listener_callback);

    const int webui_switch_gpio = check_feature_settings(webui_ready_to_start);
    const uint32_t chip_revision = validate_board_configuration();
    webui::start(webui_ready_to_start, webui_switch_gpio, webui_ready_ethernet, webui_status, utc_now, webui_followers,
                 webui_format_date_time, chip_revision, controlled_restart);
}
