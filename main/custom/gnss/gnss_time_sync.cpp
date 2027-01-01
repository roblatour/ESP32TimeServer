// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS time synchronization task and runtime recovery.
#include "custom/gnss/gnss_time_sync.h"
#include "custom/app/runtime_config.h"
#include "custom/core/sync_state.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/gnss/gnss_service.h"
#include "custom/gnss/gnss_startup.h"
#include "custom/gnss/nmea.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_clock.h"
#include "custom/ptp/ptp_latency_calibration.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include "custom/timing/pps_discipline.h"
#include "custom/ui/lcd.h"
#include <cmath>
#include <string>
#include "custom/determine_stack_sizes.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static std::atomic<bool> s_gnss_recovery_in_progress{false};

static std::atomic<int64_t> s_last_gnss_recovery_us{0};

static constexpr int64_t Sync_Reboot_After_Us = 30LL * 60LL * 1000000LL;

static constexpr int64_t Max_Sync_Attempt_Us = 10000000LL;

static constexpr int64_t Gnss_Invalid_Reacquisition_After_Us = 30LL * 1000000LL;

static constexpr int64_t Runtime_gnss_Recovery_Min_Interval_Us = 5LL * 60LL * 1000000LL;

static constexpr uint32_t Sync_Failures_Before_Runtime_Recovery = 20;

static constexpr uint32_t Sanity_Failures_Before_Fault = 2;

// Reads the GNSS date and time together with the PPS edge it belongs to.
// The candidate time is the TAI second of the PPS edge at pps_release_time_us. The UTC label is taken only from data that
// was received after this edge and well before the next one, so it cannot belong to another second:
//  - NMEA: the serial receive buffer is emptied right after the edge, then the first valid RMC sentence is used
//    (the sentences of a second follow its time pulse; old sentences in the buffer could describe an earlier second)
//  - UBX: pre-edge data is drained at the edge, then automatic NAV-PVT output is collected.
//    The receiver may service an on-demand poll only at its next navigation update, so polling
//    300 ms after the edge does not reliably label that edge.
// Data that is complete later than labelDeadlineUs after the edge is rejected.
static bool acquire_sync_candidate(sync_candidate_t *candidate)
{
    static constexpr int64_t labelDeadlineUs = 950000;
    static constexpr uint16_t ubxPvtTimeoutMs = 1500;

    if (candidate == nullptr)
        return false;

    *candidate = sync_candidate_t{};
    candidate->used_nmea_fallback = s_use_nmea_fallback;
    const int64_t attempt_start_us = esp_timer_get_time();
    const bool initial_sync = !s_time_has_been_set.load();

    if (initial_sync)
    {
        display_line(1, "Getting date & time");
        display_line(2, "Waiting for PPS");
    }
    TIMING_LOGI(TAG, "GNSS sync: waiting for a new PPS edge (%s).", s_use_nmea_fallback ? "NMEA" : "UBX");
    clear_pps_events();
    PpsCaptureEvent capture_event{};
    if (!wait_for_pps_capture_event(&capture_event, pdMS_TO_TICKS(1500)))
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "%s mode is running without PPS.", s_use_nmea_fallback ? "NMEA fallback" : "UBX");
        }
        candidate->failures.pps_missing = true;
        if (initial_sync)
            display_line(2, "PPS wait timed out");
        return false;
    }
    const int64_t edge_us = capture_event.approximate_edge_us;
    if (!s_use_nmea_fallback)
    {
        // Drain pre-edge data before logging/display work can delay collection of the new solution.
        const gnss::Status drain_result = s_gnss.discard_pending_pvt();
        if (drain_result != gnss::Status::ok)
        {
            TIMING_LOGE(TAG, "GNSS pre-PPS data drain failed: %s", gnss::status_name(drain_result));
            candidate->failures.gnss_invalid = true;
            return false;
        }
    }
    TIMING_LOGI(TAG, "GNSS sync: PPS captured at %lld us; age %lld us.",
                static_cast<long long>(edge_us),
                static_cast<long long>(esp_timer_get_time() - edge_us));

    if (initial_sync)
        display_line(2, "Reading GNSS time");
    if (s_use_nmea_fallback)
    {
        // Discard what was received before the edge
        for (int discarded = 0; discarded < 4096; ++discarded)
        {
            uint8_t value = 0;
            bool has_data = false;
            if (!read_gnss_uart_byte(&value, &has_data))
            {
                candidate->failures.gnss_invalid = true;
                return false;
            }
            if (!has_data)
                break;
        }

        nmea_rmc_time_t nmea_time{};
        const int64_t remaining_us = labelDeadlineUs - (esp_timer_get_time() - edge_us);
        if (remaining_us <= 20000 || !wait_for_nmea_rmc_time(&nmea_time, static_cast<uint32_t>(remaining_us / 1000), false) ||
            (esp_timer_get_time() - edge_us) > labelDeadlineUs)
        {
            candidate->failures.gnss_invalid = true;
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "GNSS invalid - no RMC sentence in time after the PPS edge.");
            }
            return false;
        }

        const int64_t utc = epoch_from_utc(nmea_time.year, nmea_time.month, nmea_time.day,
                                           nmea_time.hour, nmea_time.minute, nmea_time.second);
        int64_t tai = 0;
        if (!publish_leap_information(utc, nmea_time.second == 60) ||
            !s_leap_state.read().from_utc(utc, nmea_time.second == 60, tai))
        {
            candidate->failures.gnss_invalid = true;
            TIMING_LOGW(TAG, "NMEA UTC label has no qualified authoritative TAI/leap conversion.");
            return false;
        }
        candidate->candidate_time = static_cast<time_t>(tai);
    }
    else
    {
        const int64_t pvt_started_us = esp_timer_get_time();
        if (!wait_for_gnss_pvt(ubxPvtTimeoutMs))
        {
            candidate->failures.gnss_invalid = true;
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "GNSS invalid - Position - Velocity - Time");
            }
            TIMING_LOGW(TAG, "GNSS PVT wait failed after %lld us (limit %u ms); PPS age %lld us.",
                        static_cast<long long>(esp_timer_get_time() - pvt_started_us),
                        static_cast<unsigned int>(ubxPvtTimeoutMs),
                        static_cast<long long>(esp_timer_get_time() - edge_us));
            if (initial_sync)
                display_line(2, "GNSS PVT timeout");
            return false;
        }
        TIMING_LOGI(TAG, "GNSS sync: UBX PVT wait took %lld us; PPS age %lld us.",
                    static_cast<long long>(esp_timer_get_time() - pvt_started_us),
                    static_cast<long long>(esp_timer_get_time() - edge_us));

        const gnss::TimeSolution pvt = s_gnss_time_solution;
        TIMING_LOGI(TAG, "GNSS sync: PVT iTOW=%lu ms, calendar second=%u, nano=%ld.",
                    static_cast<unsigned long>(pvt.itow), static_cast<unsigned int>(pvt.second),
                    static_cast<long>(pvt.nano));
        const uint8_t fix_type = pvt.fix_type;
        if ((fix_type != 3 && fix_type != 4 && fix_type != 5) ||
            !pvt.fix_ok || !pvt.date_valid || !pvt.time_valid || !pvt.fully_resolved)
        {
            candidate->failures.gnss_invalid = true;
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "GNSS invalid - Fix type.");
            }
            return false;
        }

        int year = pvt.year;
        int month = pvt.month;
        int day = pvt.day;
        int hour = pvt.hour;
        int minute = pvt.minute;
        int second = pvt.second;

        if (year <= 2025 || month < 1 || month > 12 || day < 1 || day > 31 || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 60 ||
            pvt.nano < -1000000000 || pvt.nano > 1000000000)
        {
            candidate->failures.gnss_invalid = true;
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "GNSS invalid - bad date or time.");
            }
            return false;
        }

        if ((esp_timer_get_time() - edge_us) > labelDeadlineUs)
        {
            candidate->failures.gnss_invalid = true;
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "GNSS invalid - navigation solution arrived too late after the PPS edge.");
            }
            return false;
        }

        const time_t utc_second = epoch_from_utc(year, month, day, hour, minute, second);
        int64_t tai_second = 0;
        if (!refresh_leap_information(pvt) ||
            !s_leap_state.read().from_utc(utc_second, second == 60, tai_second))
        {
            candidate->failures.gnss_invalid = true;
            TIMING_LOGW(TAG, "GNSS UTC label has no qualified TAI/leap conversion.");
            return false;
        }
        candidate->candidate_time = static_cast<time_t>(tai_second);
        // NAV-PVT UTC is the calendar second plus signed nano, which can straddle a second boundary.
        candidate->candidate_time += (pvt.nano > 500000000) - (pvt.nano < -500000000);
    }

    candidate->pps_release_time_us = edge_us;
    candidate->use_pps_alignment = true;

    if ((esp_timer_get_time() - attempt_start_us) > Max_Sync_Attempt_Us)
    {
        candidate->failures.gnss_invalid = true;
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "GNSS invalid checkpoint 2.");
        }
        return false;
    }

    candidate->used_nmea_fallback = s_use_nmea_fallback;
    TIMING_LOGI(TAG, "GNSS sync: candidate TAI=%lld, PPS=%lld us, age=%lld us.",
                static_cast<long long>(candidate->candidate_time),
                static_cast<long long>(candidate->pps_release_time_us),
                static_cast<long long>(esp_timer_get_time() - edge_us));
    return true;
}

// Whole-second offset of the system clock at the PPS edge of a candidate: system time at the edge minus the GNSS
// second of the edge, rounded to whole seconds (0 = the clock shows the right second)
static time_t system_clock_second_offset(const sync_candidate_t &candidate)
{
    struct timeval now{};
    const int64_t before_us = esp_timer_get_time();
    gettimeofday(&now, nullptr);
    const int64_t after_us = esp_timer_get_time();
    const int64_t since_edge_us = (before_us + after_us) / 2 - candidate.pps_release_time_us;
    const double system_at_edge = static_cast<double>(now.tv_sec) + static_cast<double>(now.tv_usec) * 1e-6 -
                                  static_cast<double>(since_edge_us) * 1e-6;
    return static_cast<time_t>(llround(system_at_edge - static_cast<double>(candidate.candidate_time)));
}

static void gnss_runtime_recovery_task(void *parameter)
{
    TaskHandle_t sync_task_handle = reinterpret_cast<TaskHandle_t>(parameter);

    setup_gnss();

    if (calculateStackSizesEnabled)
        report_current_task_stack_usage(GNSS_Recovery);

    s_gnss_recovery_in_progress.store(false);
    xTaskNotifyGive(sync_task_handle);
    vTaskDelete(nullptr);
}

static void handle_runtime_sync_failure(const sync_faults_t &faults, time_t update_delta, uint32_t retry_delay_ms)
{
    uint32_t failure_count = sync_state_note_failure(faults, update_delta);
    sync_state_t snapshot = get_sync_state_snapshot();
    TIMING_LOGW(TAG, "GNSS sync failed (attempt %lu): PPS=%d, GNSS=%d, sanity=%d, stale=%d; retry in %lu ms.",
                static_cast<unsigned long>(failure_count),
                faults.pps_missing, faults.gnss_invalid, faults.sanity_mismatch, faults.sync_stale,
                static_cast<unsigned long>(retry_delay_ms));

    s_time_setting_in_progress.store(false);

    if (failure_count >= Sync_Failures_Before_Runtime_Recovery && (failure_count % Sync_Failures_Before_Runtime_Recovery) == 0)
    {
        int64_t now_us = esp_timer_get_time();
        int64_t last_recovery_us = s_last_gnss_recovery_us.load();
        bool recovery_due = last_recovery_us == 0 || (now_us - last_recovery_us) >= Runtime_gnss_Recovery_Min_Interval_Us;

        if (recovery_due && !s_gnss_recovery_in_progress.exchange(true))
        {
            ESP_LOGW(TAG, "Runtime GNSS recovery attempt after %lu consecutive sync failures.", static_cast<unsigned long>(failure_count));
            s_last_gnss_recovery_us.store(now_us);
            TaskHandle_t sync_task_handle = xTaskGetCurrentTaskHandle();
            BaseType_t created = xTaskCreatePinnedToCore(gnss_runtime_recovery_task,
                                                         "gnss_recovery",
                                                         GNSS_Recovery_Task_Stack_Size,
                                                         sync_task_handle,
                                                         15,
                                                         nullptr,
                                                         tskNO_AFFINITY);
            if (created == pdPASS)
            {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                sync_state_reset_failure_counters();
            }
            else
            {
                s_gnss_recovery_in_progress.store(false);
                if (debugEnabled)
                {
                    ESP_LOGE(TAG, "Unable to create the GNSS recovery task.");
                }
            }
        }
    }

    if (snapshot.last_successful_sync_us > 0 && (esp_timer_get_time() - snapshot.last_successful_sync_us) > Sync_Reboot_After_Us)
        controlled_restart(("more_than_" + std::to_string(Sync_Failures_Before_Runtime_Recovery) + "_consecutive_time_sync_failures").c_str());

    vTaskDelay(pdMS_TO_TICKS(retry_delay_ms));
}

// Runs once a synchronisation has succeeded: after the first one the receiver is switched to stationary mode.
static void configure_stationary_mode_after_first_sync(bool &first_sync)
{
    if (ubloxCompliantGnssReceiverEnabled && first_sync)
    {
        // Keep UART access in this task while PPS discipline proceeds independently.
        const gnss::Status set_result = s_gnss.set_stationary_model(1500);
        if (set_result != gnss::Status::ok)
            ESP_LOGW(TAG, "GNSS receiver did not acknowledge the stationary-mode command: %s",
                     gnss::status_name(set_result));

        uint8_t dynamic_model = 0;
        const gnss::Status read_result = s_gnss.read_dynamic_model(dynamic_model, 1500);
        if (read_result != gnss::Status::ok)
            ESP_LOGW(TAG, "GNSS receiver dynamic-model readback failed (%s); stationary mode is unconfirmed",
                     gnss::status_name(read_result));
        else if (dynamic_model == 2)
            ESP_LOGI(TAG, "GNSS receiver stationary mode confirmed by RAM readback (dynamic model=%u)",
                     static_cast<unsigned>(dynamic_model));
        else
            ESP_LOGW(TAG, "GNSS receiver is not in stationary mode: RAM readback dynamic model=%u (expected %u)",
                     static_cast<unsigned>(dynamic_model), 2U);
        enable_webui_satellite_diagnostics();
    }
    first_sync = false;
}

static void gnss_time_sync_task(void *parameter)
{
    const bool rebootIfSanityCheckFails = s_webui_timing.reboot_on_gnss_sanity_failure != 0;
    (void)parameter;
    bool first_sync = true;
    time_t pending_step_delta = 0; // a whole-second difference seen once; it has to be confirmed before the clock is stepped

    for (;;)
    {
        // During the first synchronisation the time is not valid yet. Afterwards the flag is set only while the
        // clock is really stepped: the periodic GNSS check must not switch the responses to stratum 16 (that is
        // what get_ntp_reply_status does while a time setting is in progress).
        if (first_sync)
            s_time_setting_in_progress.store(true);
        sync_state_note_attempt();

        sync_candidate_t candidate{};
        if (!acquire_sync_candidate(&candidate))
        {
            handle_runtime_sync_failure(candidate.failures, 0, 1000);
            continue;
        }

        if (first_sync)
        {
            TIMING_LOGI(TAG, "GNSS initial sync: acquiring confirmation candidate.");
            sync_candidate_t confirmation_candidate{};
            if (!acquire_sync_candidate(&confirmation_candidate))
            {
                handle_runtime_sync_failure(confirmation_candidate.failures, 0, 1000);
                continue;
            }

            if (!first_sync_candidates_are_plausible(candidate, confirmation_candidate))
            {
                TIMING_LOGW(TAG, "GNSS initial sync: labels disagree: UTC delta=%lld s, PPS delta=%lld us.",
                            static_cast<long long>(confirmation_candidate.candidate_time - candidate.candidate_time),
                            static_cast<long long>(confirmation_candidate.pps_release_time_us - candidate.pps_release_time_us));
                display_line(2, "GNSS label mismatch");
                handle_runtime_sync_failure({false, true, false, false}, 0, 1000);
                continue;
            }

            candidate = confirmation_candidate;
        }

        time_t update_delta = 0;
        bool step_clock = true;
        if (!first_sync)
        {
            update_delta = system_clock_second_offset(candidate);
            const auto safeguardThresholdInSeconds = static_cast<time_t>(s_webui_timing.gnss_safeguard_seconds);
            bool sanity_check_passed = (update_delta >= -safeguardThresholdInSeconds) && (update_delta <= safeguardThresholdInSeconds);
            if (!sanity_check_passed)
            {
                pending_step_delta = 0;
                uint32_t sanity_failure_count = sync_state_note_sanity_retry(update_delta);
                s_time_setting_in_progress.store(false);

                if (debugEnabled)
                {
                    ESP_LOGE(TAG, "Sanity check failed with delta %lld on attempt %lu.", static_cast<long long>(update_delta), static_cast<unsigned long>(sanity_failure_count));
                }

                if (sanity_failure_count < Sanity_Failures_Before_Fault)
                {
                    vTaskDelay(pdMS_TO_TICKS(250));
                    continue;
                }

                sync_state_note_failure({false, false, true, false}, update_delta);

                if (rebootIfSanityCheckFails)
                    controlled_restart("time_sync_failed_sanity_check");

                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            if (update_delta == 0)
            {
                pending_step_delta = 0;
                // The clock already shows the right second. While the PPS discipline is running a step would only
                // disturb it (model clock and PTP compensation are invalid until the next PPS edge), so skip it.
                step_clock = !(s_pps_discipline_active.load(std::memory_order_acquire) &&
                               s_model_valid.load(std::memory_order_acquire));
            }
            else if (update_delta != pending_step_delta)
            {
                // A whole second of difference: confirm it with a new reading before the clock is stepped
                pending_step_delta = update_delta;
                if (debugEnabled)
                {
                    ESP_LOGW(TAG, "GNSS second differs from the clock by %lld s; confirming before the clock is stepped.",
                             static_cast<long long>(update_delta));
                }
                vTaskDelay(pdMS_TO_TICKS(250));
                continue;
            }
            else
            {
                pending_step_delta = 0; // confirmed: step
            }
        }

        sync_state_clear_sanity_failures();

        if (step_clock)
        {
            s_time_setting_in_progress.store(true);
            if (first_sync)
                display_line(2, "Setting clocks");
            TIMING_LOGI(TAG, "GNSS sync: waiting for the time mutex.");
            if (xSemaphoreTake(s_time_mutex, portMAX_DELAY) == pdTRUE)
            {
                TIMING_LOGI(TAG, "GNSS sync: time mutex acquired.");
                int64_t elapsed_us = candidate.use_pps_alignment ? (esp_timer_get_time() - candidate.pps_release_time_us) : 0;
                if (elapsed_us < 0)
                    elapsed_us = 0;

                struct timeval tv{};
                tv.tv_sec = candidate.candidate_time + static_cast<time_t>(elapsed_us / 1000000LL);
                tv.tv_usec = static_cast<suseconds_t>(elapsed_us % 1000000LL);
                if (settimeofday(&tv, nullptr) != 0)
                {
                    const int error = errno;
                    xSemaphoreGive(s_time_mutex);
                    TIMING_LOGE(TAG, "GNSS sync: setting system time failed (errno=%d).", error);
                    if (first_sync)
                        display_line(2, "Clock setting failed");
                    handle_runtime_sync_failure({false, true, false, false}, 0, 1000);
                    continue;
                }
                TIMING_LOGI(TAG, "GNSS sync: system clock set.");
                ESP_LOGW(TAG, "GNSS clock step %+lld s; model and PTP compensation invalidated",
                         static_cast<long long>(update_delta));
                s_clock_comp_valid.store(false, std::memory_order_release);
                model_invalidate();
                synchronize_hardware_clock(static_cast<int64_t>(update_delta));
                s_ntp_reference_time_64 = get_current_time_in_ntp64_format();
                s_ntp_reference_valid = true;

                xSemaphoreGive(s_time_mutex);
                TIMING_LOGI(TAG, "GNSS sync: clocks set and time mutex released.");
            }
        }

        s_time_setting_in_progress.store(false);
        s_time_has_been_set.store(true);
        sync_state_note_success(update_delta);
        s_timescale_requalification_required.store(false, std::memory_order_release);

        configure_stationary_mode_after_first_sync(first_sync);

        if (debugEnabled)
        {
            char date_string[16] = "";
            char time_string[24] = "";
            time_t now_utc = utc_now();
            format_local_date_time(now_utc, date_string, sizeof(date_string), time_string, sizeof(time_string));

            if (candidate.used_nmea_fallback)
                ESP_LOGI(TAG, "GNSS time sync ( using NMEA fallback with PPS alignment ) on %s at %s%s", date_string, time_string,
                         step_clock ? "" : " (clock already correct, not stepped)");
            else
                ESP_LOGI(TAG, "GNSS time sync on %s at %s%s", date_string, time_string,
                         step_clock ? "" : " (clock already correct, not stepped)");
        }

        uint32_t refresh_start_ms = uptime_ms();
        int64_t invalid_started_us = 0;

        // The refresh interval is live: a WebUI change applies to the wait already in progress.
        while ((uptime_ms() - refresh_start_ms) < periodicGNSSRefreshEveryThisNumberOfMinutes * 60UL * 1000UL)
        {
            bool gnss_valid = current_gnss_timing_is_valid();

            if (gnss_valid)
            {
                invalid_started_us = 0;
                sync_state_note_gnss_validity(true);
            }
            else
            {
                if (invalid_started_us == 0)
                    invalid_started_us = esp_timer_get_time();

                if ((esp_timer_get_time() - invalid_started_us) >= Gnss_Invalid_Reacquisition_After_Us)
                {
                    sync_state_note_gnss_validity(false);

                    if (debugEnabled)
                    {
                        ESP_LOGW(TAG,
                                 "GNSS timing invalid for more than %lu seconds; starting reacquisition.",
                                 static_cast<unsigned long>(Gnss_Invalid_Reacquisition_After_Us / 1000000LL));
                    }

                    break;
                }
            }

            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(GNSS_Time_Sync);
    }
}

void setup_the_gnss()
{

    display_line(1, "GNSS setup underway");
    display_line(2, "");

    setup_gnss();

    display_line(1, "Getting date & time");
    display_line(2, "");

    xTaskCreatePinnedToCore(gnss_time_sync_task, "gnss_time_sync", GNSS_Time_Sync_Task_Stack_Size, nullptr, 15, nullptr, tskNO_AFFINITY);

    xTaskCreatePinnedToCore(pps_discipline_task, "pps_discipline", PPS_Discipline_Task_Stack_Size, nullptr, 14, nullptr, tskNO_AFFINITY);

#if PPS_ISR_LATENCY_AUTO
    if (!s_pps_isr_latency_known)
    {
        // Run the measurement on the other core than the PPS interrupt, like a real PPS edge arrives
        const BaseType_t measure_core = (configNUM_CORES > 1 && s_pps_isr_core != tskNO_AFFINITY)
                                            ? static_cast<BaseType_t>(s_pps_isr_core == 0 ? 1 : 0)
                                            : static_cast<BaseType_t>(tskNO_AFFINITY);
        if (xTaskCreatePinnedToCore(measure_pps_isr_latency_task, "pps_isr_latency", 6144, nullptr, 21, nullptr, measure_core) != pdPASS)
            TIMING_LOGW(TAG, "PPS ISR latency measurement: task could not be started; using default latency");
    }
#endif

#if PTP_LATENCY_AUTO
    if (s_ptp_cal_required)
    {
        // Calibrate the PTP write latency during normal operation (low priority, it only looks at the samples
        // delivered by the PPS task once per second)
        s_ptp_cal_buf = static_cast<int32_t *>(malloc(sizeof(int32_t) * ptp_cal_block_samples));
        if (s_ptp_cal_buf != nullptr)
        {
            if (xTaskCreatePinnedToCore(ptp_latency_calibration_task, "ptp_lat_cal", 6144, nullptr, 5, nullptr, tskNO_AFFINITY) != pdPASS)
            {
                free(s_ptp_cal_buf);
                s_ptp_cal_buf = nullptr;
                TIMING_LOGW(TAG, "PTP write latency calibration: task could not be started, using %d ns",
                            static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
            }
        }
        else
            TIMING_LOGW(TAG, "PTP write latency calibration: out of memory, using %d ns",
                        static_cast<int>(s_ptp_write_latency_ns.load(std::memory_order_relaxed)));
    }
#endif

    while (!s_time_has_been_set.load())
        vTaskDelay(pdMS_TO_TICKS(100));

    while (!s_pps_discipline_active.load(std::memory_order_acquire))
        vTaskDelay(pdMS_TO_TICKS(100));

    display_line(1, "Time Synchronized");
    display_line(2, "PPS Disciplined");
}
