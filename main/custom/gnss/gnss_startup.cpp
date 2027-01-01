// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS startup qualification and receiver setup.
#include "custom/gnss/gnss_startup.h"
#include "custom/app/runtime_config.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_nvs.h"
#include "custom/gnss/gnss_service.h"
#include "custom/gnss/nmea.h"
#include "custom/timing/pps_capture.h"
#include "custom/ui/lcd.h"
#include "custom/ui/status_display.h"
#include "ESP32TimeServerSettings.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

std::atomic<bool> s_gnss_pps_startup_qualification_in_progress{false};

static constexpr uint32_t gnss_Startup_Qualification_Duration_Ms = 15000UL;

static constexpr uint32_t gnss_Startup_Qualification_PPS_Edges = 10;

static constexpr int64_t gnss_Startup_Min_PPS_Interval_Us = 800000LL;

static constexpr int64_t gnss_Startup_Max_PPS_Interval_Us = 1200000LL;

static bool wait_for_gnss_startup_qualification()
{
    int64_t valid_started_us = 0;
    int64_t last_pps_us = 0;
    uint32_t stable_pps_edges = 0;

    clear_pps_events();

    s_gnss_pps_startup_qualification_in_progress.store(true, std::memory_order_release);

    if (debugEnabled)
    {
        ESP_LOGI(TAG, "Qualifying GNSS and PPS stability before startup.");
    }

    for (;;)
    {
        int64_t now_us = esp_timer_get_time();
        if (valid_started_us > 0 &&
            now_us - valid_started_us >= static_cast<int64_t>(gnss_Startup_Qualification_Duration_Ms) * 1000LL - 1000000LL)
        {
            display_line(1, "Checking GNSS");
            display_line(2, "Confirming startup");
        }

        if (!current_gnss_timing_is_valid())
        {
            if (valid_started_us > 0)
                TIMING_LOGW(TAG, "GNSS startup qualification restarted: GNSS timing is invalid.");
            valid_started_us = 0;
            last_pps_us = 0;
            stable_pps_edges = 0;
            clear_pps_events();
            display_line(1, "Waiting for GNSS");
            display_line(2, "Timing invalid");
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        now_us = esp_timer_get_time();
        if (valid_started_us == 0)
        {
            valid_started_us = now_us;
            display_line(1, "GNSS Time Valid");
            display_line(2, "Qualifying PPS");
        }

        int64_t qualification_deadline_us = valid_started_us +
                                            static_cast<int64_t>(gnss_Startup_Qualification_Duration_Ms) * 1000LL;
        PpsCaptureEvent event{};
        if (wait_for_pps_capture_event(&event, 0))
        {
            // UBX polling can delay this task; qualify the captured edges, not the polling intervals.
            const int64_t edge_us = event.approximate_edge_us;
            if (last_pps_us == 0 ||
                ((edge_us - last_pps_us) >= gnss_Startup_Min_PPS_Interval_Us &&
                 (edge_us - last_pps_us) <= gnss_Startup_Max_PPS_Interval_Us))
            {
                stable_pps_edges++;
            }
            else
            {
                stable_pps_edges = 1;
            }
            last_pps_us = edge_us;
        }

        if (last_pps_us > 0 && now_us - last_pps_us > gnss_Startup_Max_PPS_Interval_Us)
        {
            last_pps_us = 0;
            stable_pps_edges = 0;
        }

        if (now_us >= qualification_deadline_us)
        {
            if (stable_pps_edges >= gnss_Startup_Qualification_PPS_Edges)
            {
                TIMING_LOGI(TAG, "GNSS and PPS startup qualification complete after %lu stable PPS edges.",
                            static_cast<unsigned long>(stable_pps_edges));
                s_gnss_pps_startup_qualification_in_progress.store(false, std::memory_order_release);
                return true;
            }

            TIMING_LOGW(TAG, "GNSS startup qualification restarted: only %lu stable PPS edges.",
                        static_cast<unsigned long>(stable_pps_edges));
            valid_started_us = now_us;
            last_pps_us = 0;
            stable_pps_edges = 0;
            clear_pps_events();
        }

        display_line(1, "PPS Stabilizing");
        if (stable_pps_edges >= gnss_Startup_Qualification_PPS_Edges)
        {
            now_us = esp_timer_get_time();
            int64_t remaining_us = qualification_deadline_us - now_us;
            if (remaining_us > 0)
            {
                char dwell_line[lcdColumns + 1];
                snprintf(dwell_line,
                         sizeof(dwell_line),
                         "Dwelling for %u secs",
                         static_cast<unsigned int>(std::min<int64_t>((remaining_us + 999999LL) / 1000000LL, 99)));
                display_line(2, dwell_line);
            }
        }
        else
        {
            char pps_edges_line[lcdColumns + 1];
            snprintf(pps_edges_line,
                     sizeof(pps_edges_line),
                     "Edges %u of %u",
                     static_cast<unsigned int>(std::min<uint32_t>(stable_pps_edges, 999u)),
                     static_cast<unsigned int>(std::min<uint32_t>(gnss_Startup_Qualification_PPS_Edges, 999u)));
            display_line(2, pps_edges_line);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void setup_gnss()
{
    if (ubloxCompliantGnssReceiverEnabled)
    {
        static constexpr int maxAttemptsToInitializeGNSS = 10;
        gnss_nvs_data_t stored_gnss_data{};
        bool gnss_nvs_load_ok = load_gnss_nvs_data(&stored_gnss_data);
        bool has_complete_gnss_nvs_data = gnss_nvs_load_ok && stored_gnss_data.has_id_type &&
                                          stored_gnss_data.id_value[0] != '\0' && stored_gnss_data.max_baud > 0;
        bool first_time_initial_setup = !has_complete_gnss_nvs_data;
        if (first_time_initial_setup && (!gnss_nvs_load_ok || stored_gnss_data.has_stored_data))
        {
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "Stored GNSS startup data could not be retrieved completely; clearing it and performing first-time setup.");
            }
            clear_gnss_nvs_data();
        }
        bool gnss_nvs_should_be_saved = first_time_initial_setup;
        uint32_t highest_candidate_baud = get_highest_candidate_gnss_baud();
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "Startup mode: %s", first_time_initial_setup ? "First time initial setup" : "Not first time initial setup");
        }

        uint32_t startup_target_baud = highest_candidate_baud;

        if (has_complete_gnss_nvs_data)
            startup_target_baud = stored_gnss_data.max_baud;

        bool known_module_fast_path = has_complete_gnss_nvs_data;
        if (debugEnabled)
        {
            ESP_LOGI(TAG,
                     "GNSS startup path: %s (target baud=%lu)",
                     known_module_fast_path ? "known module fast path" : "first-time scan path",
                     static_cast<unsigned long>(startup_target_baud));
        }

        bool gnss_communication_confirmed = false;
        uint32_t initial_working_baud = 0;
        gnss_identity_t current_identity{};
        if (known_module_fast_path)
        {
            s_gnss_target_baud = startup_target_baud;
            gnss_communication_confirmed = confirm_saved_gnss_baud_rate(s_gnss_target_baud);
            if (!gnss_communication_confirmed)
            {
                if (debugEnabled)
                {
                    ESP_LOGW(TAG, "GNSS communication failed at the saved highest baud rate of %lu; attempting recovery using the initial baud rate.", static_cast<unsigned long>(s_gnss_target_baud));
                }
                initial_working_baud = stored_gnss_data.initial_baud;
                if (initial_working_baud == 0)
                {
                    if (debugEnabled)
                    {
                        ESP_LOGI(TAG, "Saved GNSS data has no initial baud rate; scanning to recover it.");
                    }
                    if (find_initial_gnss_baud_rate(maxAttemptsToInitializeGNSS, &current_identity))
                    {
                        initial_working_baud = s_detected_gnss_baud;
                        if (save_gnss_nvs_initial_baud(initial_working_baud))
                            stored_gnss_data.initial_baud = initial_working_baud;
                        else
                            ESP_LOGE(TAG, "Could not save recovered GNSS initial baud rate %lu to non-volatile storage.", static_cast<unsigned long>(initial_working_baud));
                    }
                }

                bool initial_baud_confirmed = initial_working_baud > 0 &&
                                              (s_detected_gnss_baud == initial_working_baud ||
                                               confirm_saved_gnss_baud_rate(initial_working_baud));
                if (initial_baud_confirmed)
                {
                    gnss_communication_confirmed = change_gnss_baud_rate(initial_working_baud, s_gnss_target_baud);
                    if (gnss_communication_confirmed)
                    {
                        if (debugEnabled)
                        {
                            ESP_LOGI(TAG, "GNSS baud recovery succeeded at saved highest baud rate %lu.", static_cast<unsigned long>(s_gnss_target_baud));
                        }
                    }
                }

                if (!gnss_communication_confirmed)
                {
                    if (debugEnabled)
                    {
                        ESP_LOGW(TAG, "GNSS baud recovery to %lu failed; scanning for a newly supported highest baud rate.", static_cast<unsigned long>(s_gnss_target_baud));
                    }
                    s_gnss_target_baud = highest_candidate_baud;
                    if (!set_gnss_baud_rate(maxAttemptsToInitializeGNSS, &current_identity, &initial_working_baud))
                    {
                        if (debugEnabled)
                        {
                            ESP_LOGE(TAG, "GNSS comms failed - check TX/RX + power");
                        }
                        halt_with_display("GNSS comms failed", "Check TX/RX + power", "See serial log");
                    }
                    gnss_communication_confirmed = true;
                    gnss_nvs_should_be_saved = true;
                    known_module_fast_path = false;
                }
            }
        }

        if (!gnss_communication_confirmed)
        {
            s_gnss_target_baud = highest_candidate_baud;
            if (!set_gnss_baud_rate(maxAttemptsToInitializeGNSS, &current_identity, &initial_working_baud))
            {
                if (debugEnabled)
                {
                    ESP_LOGE(TAG, "GNSS comms failed - check TX/RX + power");
                }
                halt_with_display("GNSS comms failed", "Check TX/RX + power", "See serial log");
            }
            gnss_communication_confirmed = true;
        }

        if (!current_identity.valid)
            current_identity = query_gnss_identity();

        if (known_module_fast_path && stored_gnss_data.max_baud < highest_candidate_baud &&
            !gnss_identity_matches(stored_gnss_data, current_identity))
        {
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "Stored GNSS identity does not match the connected receiver; clearing GNSS startup data and performing first-time setup.");
            }
            clear_gnss_nvs_data();
            first_time_initial_setup = true;
            gnss_nvs_should_be_saved = true;
            s_gnss_target_baud = highest_candidate_baud;
            if (!set_gnss_baud_rate(maxAttemptsToInitializeGNSS, &current_identity, &initial_working_baud))
            {
                ESP_LOGE(TAG, "GNSS comms failed after receiver identity mismatch");
                halt_with_display("GNSS comms failed", "Check TX/RX + power", "See serial log");
            }
            current_identity = query_gnss_identity();
        }

        s_gnss_is_max_m10s = strstr(current_identity.value, "MAX-M10S") != nullptr;

        if (gnss_nvs_should_be_saved && s_detected_gnss_baud > 0)
        {
            [[maybe_unused]] const bool save_ok = save_gnss_nvs_data(current_identity, initial_working_baud, s_detected_gnss_baud);
            if (debugEnabled)
            {
                ESP_LOGI(TAG,
                         "GNSS identity persistence: type=%s, value=%s, initial_baud=%lu, max_baud=%lu, save=%s",
                         current_identity.type,
                         current_identity.value,
                         static_cast<unsigned long>(initial_working_baud),
                         static_cast<unsigned long>(s_detected_gnss_baud),
                         save_ok ? "ok" : "failed");
            }
        }
    }
    else
    {
        s_gnss_target_baud = baudRateForUbloxNonCompliantGNSSReceiver;
        s_detected_gnss_baud = s_gnss_target_baud;
        s_gnss_is_max_m10s = false;
        s_gnss_required_assume_success = false;
        s_use_nmea_fallback = true;
        uint32_t baud = s_gnss_target_baud;
        static constexpr uint16_t gnssBeginMaxWaitMs = 2500;

        if (!reopen_gnss_uart(baud))
            halt_with_display("GNSS UART failed", "Check TX/RX pins", "See serial log");
        vTaskDelay(pdMS_TO_TICKS(150));

        const gnss::Status begin_result = s_gnss.probe(gnssBeginMaxWaitMs);
        if (begin_result == gnss::Status::transport_error)
            halt_with_display("GNSS UART failed", "Check TX/RX pins", "See serial log");
        if (debugEnabled)
        {
            ESP_LOGI(TAG,
                     "GNSS begin at %lu baud with assume_success=%s -> %s",
                     static_cast<unsigned long>(baud),
                     "false",
                     begin_result == gnss::Status::ok ? "success" : "failed");
        }
    }

    if (debugEnabled)
    {
        ESP_LOGI(TAG, "GNSS module profile: %s", s_gnss_is_max_m10s ? "MAX-M10S" : "generic/fallback");

        ESP_LOGI(TAG, "GNSS startup mode: baud=%lu, initialization=%s",
                 static_cast<unsigned long>(s_detected_gnss_baud),
                 s_gnss_required_assume_success ? "assume_success" : "confirmed");
    }

    bool uart1_output_set = false;
    configure_gnss_outputs(&uart1_output_set);

    if (debugEnabled)
    {
        if (!uart1_output_set)
            ESP_LOGW(TAG, "GNSS timing output configuration failed. Continuing with the module's current output settings.");
    }

    s_use_nmea_fallback = !ubloxCompliantGnssReceiverEnabled || s_gnss_required_assume_success || !uart1_output_set;

    const bool allowFallbackProcessing = s_webui_timing.allow_gnss_fallback != 0;
    if (s_use_nmea_fallback && !allowFallbackProcessing)
    {
        ESP_LOGE(TAG, "NMEA fallback processing is required but not allowed - check the ESP32TimeServerSetting.h file.");
        halt_with_display("GNSS fallback required", "Fallback not allowed", "Check settings");
    }
    if (debugEnabled)
    {
        if (s_use_nmea_fallback)
            ESP_LOGW(TAG, "NMEA fallback mode enabled for GNSS fix/time acquisition.");
    }

    display_line(1, "Waiting for GNSS fix");
    display_line(2, "");

    static constexpr uint32_t gnssFixEscalationToNmeaFallbackMs = 120000UL;

    bool nmea_fallback_enabled = s_use_nmea_fallback;
    uint32_t wait_start_ms = uptime_ms();
    uint32_t last_status_log_ms = 0;
    uint32_t last_long_wait_warning_ms = 0;

    for (;;)
    {
        uint8_t fix_type = 0;
        bool gnss_fix_ok = false;
        uint8_t satellites_used = 0;
        bool date_valid = false;
        bool time_valid = false;
        bool ubx_fix_ready = false;
        bool nmea_fix_ready = false;

        if (!s_use_nmea_fallback)
        {
            if (wait_for_gnss_pvt(1500))
            {
                const gnss::TimeSolution pvt = s_gnss_time_solution;
                fix_type = pvt.fix_type;
                gnss_fix_ok = pvt.fix_ok;
                satellites_used = pvt.satellites;
                date_valid = pvt.date_valid;
                time_valid = pvt.time_valid;
            }
            ubx_fix_ready = (fix_type == 3 || fix_type == 4 || fix_type == 5) && gnss_fix_ok && date_valid && time_valid;

            if ((fix_type == 3 || fix_type == 4) && satellites_used >= 4 && !gnss_fix_ok)
            {
                display_line(1, "3D Fix Detected");
                display_line(2, "Verifying GNSS");
            }
            else if (ubx_fix_ready)
            {
                display_line(1, "GNSS Time Valid");
                display_line(2, "Qualifying PPS");
            }
            else
            {
                char satellites_line[lcdColumns + 1];
                snprintf(satellites_line, sizeof(satellites_line), "Satellites %u of 4", static_cast<unsigned int>(satellites_used));
                display_line(1, "Acquiring GNSS");
                display_line(2, satellites_line);
            }
        }

        uint32_t now_ms = uptime_ms();
        if (!ubx_fix_ready && !nmea_fallback_enabled && allowFallbackProcessing && (now_ms - wait_start_ms) >= gnssFixEscalationToNmeaFallbackMs)
        {
            nmea_fallback_enabled = true;
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "No UBX fix after %lu ms. Enabling NMEA fallback for additional acquisition path.", static_cast<unsigned long>(now_ms - wait_start_ms));
            }
        }

        nmea_rmc_time_t nmea_time{};
        if (!ubx_fix_ready && nmea_fallback_enabled)
        {
            nmea_fix_ready = wait_for_nmea_rmc_time(&nmea_time, 1200UL);
        }

        if (ubx_fix_ready || nmea_fix_ready)
        {
            if (s_webui_initial_gnss_utc_epoch.load(std::memory_order_relaxed) == 0)
            {
                const auto &pvt = s_gnss_time_solution;
                const std::time_t initial_utc = nmea_fix_ready
                                                    ? epoch_from_utc(nmea_time.year, nmea_time.month, nmea_time.day,
                                                                     nmea_time.hour, nmea_time.minute, nmea_time.second)
                                                    : epoch_from_utc(pvt.year, pvt.month, pvt.day, pvt.hour, pvt.minute, pvt.second);
                s_webui_initial_gnss_sample_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                s_webui_initial_gnss_utc_epoch.store(initial_utc, std::memory_order_release);
            }
            if (nmea_fix_ready)
                s_use_nmea_fallback = true;

            if (debugEnabled)
            {
                if (ubx_fix_ready)
                    ESP_LOGI(TAG, "GNSS fix obtained after %lu ms: fix_type=%u (%s)",
                             static_cast<unsigned long>(uptime_ms() - wait_start_ms),
                             static_cast<unsigned int>(fix_type),
                             fix_type_to_text(fix_type));
                else
                    ESP_LOGI(TAG, "GNSS fix obtained after %lu ms via NMEA fallback.",
                             static_cast<unsigned long>(uptime_ms() - wait_start_ms));
            }

            if (wait_for_gnss_startup_qualification())
                return;
        }

        if (last_status_log_ms == 0 || (now_ms - last_status_log_ms) >= 5000UL)
        {
            if (debugEnabled)
            {

                if (s_use_nmea_fallback)

                    ESP_LOGI(TAG, "Waiting for GNSS fix: elapsed=%lu ms, NMEA fallback active",
                             static_cast<unsigned long>(now_ms - wait_start_ms));
                else
                    ESP_LOGI(TAG, "Waiting for GNSS fix: elapsed=%lu ms, fix_type=%u (%s), gnss_fix_ok=%s, date_valid=%s, time_valid=%s, SIV=%u",
                             static_cast<unsigned long>(now_ms - wait_start_ms),
                             static_cast<unsigned int>(fix_type),
                             fix_type_to_text(fix_type),
                             gnss_fix_ok ? "true" : "false",
                             date_valid ? "true" : "false",
                             time_valid ? "true" : "false",
                             static_cast<unsigned int>(satellites_used));
            }
            last_status_log_ms = now_ms;
        }

        if ((now_ms - wait_start_ms) >= 60000UL && (last_long_wait_warning_ms == 0 || (now_ms - last_long_wait_warning_ms) >= 60000UL))
        {
            // output a warning if GNSS has not produced a usable fix within the expected time frame
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "GNSS has not produced a usable fix yet. Check antenna placement, sky view, and module compatibility.");
            }
            last_long_wait_warning_ms = now_ms;
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
