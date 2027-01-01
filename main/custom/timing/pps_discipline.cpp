// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PPS edge filtering and system clock discipline task.
#include "custom/timing/pps_discipline.h"
#include "custom/core/sync_state.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include <cmath>
#include <algorithm>
#include "custom/determine_stack_sizes.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

struct pps_edge_filter_t
{
    static constexpr double SPIKE_LIMIT_US = 50.0;
    static constexpr int MAX_SPIKES = 3;
    static constexpr int REACQUIRE_EDGES = 3;

    int spike_count = 0;
    int candidate_count = 0;
    int64_t candidate_us = 0;
    uint32_t candidate_ticks = 0;
    bool reacquiring = false;
};

struct pps_edge_decision_t
{
    bool restart = false;
    const char *rejection = nullptr;
};

static pps_edge_decision_t classify_pps_edge(pps_edge_filter_t &filter, int64_t accepted_age_us,
                                             double interval_s, bool rate_valid, bool gnss_valid,
                                             int64_t edge_us, uint32_t ticks, double expected_hz)
{
    const auto interval_consistent = [](double seconds)
    {
        const double whole_seconds = std::round(seconds);
        return whole_seconds >= 1.0 && whole_seconds <= 3.0 &&
               fabs(seconds - whole_seconds) * 1e6 <= pps_edge_filter_t::SPIKE_LIMIT_US;
    };
    if (accepted_age_us > Gnss_Validity_Timeout_Us || interval_s < 0.5 || interval_s >= 3.5)
        filter.reacquiring = true;

    if (filter.reacquiring)
    {
        filter.spike_count = 0;
        if (!gnss_valid)
        {
            filter.candidate_count = 0;
            return {false, "reacquire_no_gnss"};
        }

        // The first candidate establishes a baseline; a bad interval starts a new streak.
        const int64_t gap_us = edge_us - filter.candidate_us;
        if (filter.candidate_count == 0 || gap_us <= 0 || gap_us > Gnss_Validity_Timeout_Us ||
            !interval_consistent(static_cast<double>(ticks - filter.candidate_ticks) / expected_hz))
            filter.candidate_count = 1;
        else
            ++filter.candidate_count;
        filter.candidate_us = edge_us;
        filter.candidate_ticks = ticks;
        if (filter.candidate_count < pps_edge_filter_t::REACQUIRE_EDGES)
            return {false, "reacquire_inconsistent"};
        return {true};
    }

    if (rate_valid && !interval_consistent(interval_s))
    {
        if (filter.spike_count < pps_edge_filter_t::MAX_SPIKES)
            ++filter.spike_count;
        else if (gnss_valid)
            return {true};
        return {false, "spike"};
    }
    return {};
}

static bool pps_phase_correction_allowed(double phase_us, bool restarting)
{
    static constexpr double MAX_LOCKED_PHASE_US = 1000.0;
    static constexpr double MAX_RESTART_PHASE_US = 250000.0;
    return fabs(phase_us) <= (restarting ? MAX_RESTART_PHASE_US : MAX_LOCKED_PHASE_US);
}

void pps_discipline_task(void *parameter)
{
    static constexpr int64_t minAppliedCorrectionUs = 1;
    static constexpr double settledPhaseUs = 200.0; // below this the clock counts as settled
    static constexpr int freqCap = 17;              // frequency window: at most 16 s
    static constexpr int freqMinSeconds = 4;        // first estimate after 4 s
    static constexpr int anchorWindow = 64;         // edges used for the central value of the interrupt latency
    static constexpr double maxPlausiblePpm = 200.0;

    struct TickSample
    {
        int64_t seq;
        uint64_t ticks;
    };
    TickSample hist[freqCap]{};
    int hist_count = 0;
    static double anchor_d[anchorWindow]; // static: the PPS task has little stack
    static double anchor_sorted[anchorWindow];
    int anchor_count = 0;
    int anchor_head = 0;

    bool have_last = false;
    uint32_t last_ticks = 0;
    uint64_t unwrapped = 0;
    int64_t seq = 0;
    double carry_us = 0.0;
    double est_ppm = 0.0;
    (void)est_ppm;          // only read by the debug log
    bool est_valid = false; // a frequency estimate exists (it is kept as holdover value when the PPS is lost)
    pps_edge_filter_t edge_filter;
    int64_t last_pps_us = 0;
    bool logged_active = false;
    uint32_t rejected_edges = 0;
    int64_t last_rejection_log_us = -1000000;
    int64_t last_rejection_total_us = 0;
    const auto log_rejection = [&](const char *reason, double interval_s, double phase_us)
    {
        if constexpr (!debugEnabled)
            return;
        const int64_t now_us = esp_timer_get_time();
        ++rejected_edges;
        if (now_us - last_rejection_log_us >= 1000000)
        {
            ESP_LOGW(TAG, "PPS edge rejected: reason=%s interval=%.6f s phase=%.2f us", reason, interval_s, phase_us);
            last_rejection_log_us = now_us;
        }
        if (last_rejection_total_us == 0)
            last_rejection_total_us = now_us;
        else if (now_us - last_rejection_total_us >= 60000000)
        {
            ESP_LOGW(TAG, "PPS edges rejected cumulative: %" PRIu32, rejected_edges);
            last_rejection_total_us = now_us;
        }
    };
    [[maybe_unused]] uint32_t log_counter = 0;

    for (;;)
    {
        PpsCaptureEvent capture_event{};
        const bool captured = xQueueReceive(s_pps_timestamp_queue, &capture_event, pdMS_TO_TICKS(1000)) == pdTRUE;
        const int64_t now_us = captured ? capture_event.approximate_edge_us : esp_timer_get_time();
        if (logged_active && now_us - last_pps_us > Gnss_Validity_Timeout_Us)
        {
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "PPS discipline inactive (PPS signal unavailable).");
            }
#if PTP_FREE_RUNNING
            if (xSemaphoreTake(s_time_mutex, pdMS_TO_TICKS(20)) == pdTRUE)
            {
                ptp_servo_holdover();
                xSemaphoreGive(s_time_mutex);
            }
#endif
            logged_active = false;
            s_pps_discipline_active.store(false);
            sync_state_note_pps_timeout(now_us);
        }
        if (captured)
        {
            const int64_t edge_us = capture_event.approximate_edge_us;                      // ISR time (noisy), whole microseconds
            const double isr_us = static_cast<double>(capture_event.isr_local_ns) / 1000.0; // the same, fine timebase
            const uint32_t ticks = capture_event.cap_ticks;                                 // hardware ticks (exact)
            const double hz = static_cast<double>(s_pps_capture_hz);

            const uint32_t interval_ticks = ticks - last_ticks; // modulo arithmetic handles the 32-bit wrap
            const double expected_hz = hz * (1.0 + est_ppm * 1e-6);
            const double interval_s = have_last ? static_cast<double>(interval_ticks) / expected_hz : 0.0;
            const pps_edge_decision_t decision = have_last
                                                     ? classify_pps_edge(edge_filter, edge_us - last_pps_us, interval_s, est_valid,
                                                                         gnss_timing_currently_valid(), edge_us, ticks, expected_hz)
                                                     : pps_edge_decision_t{true};
            if (decision.rejection != nullptr)
            {
                log_rejection(decision.rejection, interval_s, 0.0);
                continue;
            }

            const int64_t gap_seconds = llround(interval_s);
            const bool restart = decision.restart || fabs(interval_s - static_cast<double>(gap_seconds)) >= 0.2;
            const uint64_t next_unwrapped = restart ? 0 : unwrapped + interval_ticks;
            const double d = isr_us - static_cast<double>(next_unwrapped) * 1e6 / hz;

            // Preview the new anchor without changing the estimator until the phase gate passes.
            int sample_count = 0;
            if (!restart)
            {
                for (int i = 0; i < anchor_count; ++i)
                    if (anchor_count < anchorWindow || i != anchor_head)
                        anchor_sorted[sample_count++] = anchor_d[i];
            }
            anchor_sorted[sample_count++] = d;
            std::sort(anchor_sorted, anchor_sorted + sample_count);
            const int anchor_keep = std::max(1, (sample_count * 3) / 4);
            double anchor_sum = 0.0;
            for (int i = 0; i < anchor_keep; ++i)
                anchor_sum += anchor_sorted[i];
            const double d_central = anchor_sum / anchor_keep;
            const double excess_us = d - d_central;
            const double edge_local_us = isr_us - excess_us -
                                         static_cast<double>(s_pps_isr_latency_ns.load(std::memory_order_relaxed)) / 1000.0;

            const bool check_phase = s_time_has_been_set.load() && !s_time_setting_in_progress.load();
            int64_t edge_sec = 0;
            double phase_error_us = 0.0;
            int64_t best_gap = INT64_MAX;
            bool phase_acquisition = restart;
            if (check_phase)
            {
                if (xSemaphoreTake(s_time_mutex, pdMS_TO_TICKS(20)) != pdTRUE)
                    continue;
                phase_acquisition = restart || !s_model_valid.load(std::memory_order_acquire);
                // Use the shortest bracket to minimize uncertainty in the system-clock sample.
                double edge_sys_us = 0.0;
                for (int i = 0; i < 4; ++i)
                {
                    struct timeval tv{};
                    const int64_t a = local_now_ns();
                    gettimeofday(&tv, nullptr);
                    const int64_t b = local_now_ns();
                    if (b - a < best_gap)
                    {
                        best_gap = b - a;
                        edge_sys_us = static_cast<double>(tv.tv_sec) * 1e6 + static_cast<double>(tv.tv_usec) -
                                      (0.5e-3 * static_cast<double>(a + b) - edge_local_us);
                    }
                }
                edge_sec = static_cast<int64_t>(floor(edge_sys_us / 1e6 + 0.5));
                phase_error_us = edge_sys_us - static_cast<double>(edge_sec) * 1e6;
                if (!phase_acquisition && !pps_phase_correction_allowed(phase_error_us, false))
                {
                    xSemaphoreGive(s_time_mutex);
                    log_rejection("phase_too_large", interval_s, phase_error_us);
                    continue;
                }
            }
            edge_filter = {};

            last_pps_us = edge_us;
            s_pps_discipline_active.store(true);
            if (mqttEnabled)
            {
                s_pps_pulses.fetch_add(1);
            }
            sync_state_note_pps_edge(edge_us);
            finish_ntp_request_rate_second();

            if (!logged_active)
            {
                if (debugEnabled)
                {
                    ESP_LOGI(TAG, "PPS discipline active.");
                }
                logged_active = true;
            }

            // ---- 1. Tick bookkeeping ----
            unwrapped = next_unwrapped;
            if (restart)
            {
                seq = 0;
                hist_count = 0;
                anchor_count = 0;
                anchor_head = 0;
            }
            else
                seq += gap_seconds;
            last_ticks = ticks;
            have_last = true;

            // ---- 2. Frequency estimate: sliding window of hardware ticks ----
            if (hist_count == freqCap)
            {
                memmove(&hist[0], &hist[1], sizeof(TickSample) * (freqCap - 1));
                hist_count--;
            }
            hist[hist_count++] = {seq, unwrapped};
            if (hist_count >= 2)
            {
                const TickSample &o = hist[0];
                const TickSample &nw = hist[hist_count - 1];
                const int64_t dseq = nw.seq - o.seq;
                if (dseq >= freqMinSeconds)
                {
                    const double ppm = (static_cast<double>(nw.ticks - o.ticks) /
                                            (static_cast<double>(dseq) * hz) -
                                        1.0) *
                                       1e6;
                    if (fabs(ppm) <= maxPlausiblePpm)
                    {
                        est_ppm = ppm; // >0 = oscillator / local clock runs TOO FAST
                        est_valid = true;
                        s_clock_ppb.store(static_cast<int32_t>(llround(ppm * 1000.0)), std::memory_order_relaxed);
                    }
                }
            }

            // Commit the anchor sample. The mean of the lowest 75% matches the ISR latency calibration.
            anchor_d[anchor_head] = d;
            anchor_head = (anchor_head + 1) % anchorWindow;
            if (anchor_count < anchorWindow)
                anchor_count++;
            // ---- 4. Phase correction ----
            if (!check_phase)
                continue;

            // Residual error after drift compensation (the actual quality figure)
            double resid_us = phase_error_us;
            if (s_clock_comp_valid.load(std::memory_order_acquire))
                resid_us -= static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed)) * 1e-9 *
                            (edge_local_us - static_cast<double>(s_clock_anchor_us.load(std::memory_order_relaxed)));

            bool ok = false;
            if (pps_phase_correction_allowed(phase_error_us, phase_acquisition))
            {
                const double total_us = -phase_error_us + carry_us;
                const int64_t apply_us = llround(total_us);
                ok = true;
                if (llabs(apply_us) >= minAppliedCorrectionUs)
                {
                    struct timeval delta{};
                    delta.tv_sec = static_cast<time_t>(apply_us / 1000000LL);
                    delta.tv_usec = static_cast<suseconds_t>(apply_us % 1000000LL);
                    if (delta.tv_usec < 0)
                    {
                        delta.tv_usec += 1000000;
                        delta.tv_sec -= 1;
                    }
                    ok = (adjtime(&delta, nullptr) == 0);
                }
                if (ok)
                {
                    carry_us = total_us - static_cast<double>(apply_us);
                    if (fabs(carry_us) > 2.0)
                        carry_us = 0.0;
                }
            }

            if (ok)
            {
                // Model clock: second of the edge + exact esp_timer time of the edge (hardware ticks)
                model_publish(edge_sec, llround(edge_local_us * 1000.0),
                              s_clock_ppb.load(std::memory_order_relaxed));
                s_model_rate_valid.store(est_valid, std::memory_order_release);

                // Set the system clock anchor only when the clock has settled
                if (fabs(phase_error_us) <= settledPhaseUs)
                {
                    s_clock_anchor_us.store(llround(edge_local_us), std::memory_order_relaxed);
                    s_clock_comp_valid.store(true, std::memory_order_release);
                }
                else
                {
                    s_clock_comp_valid.store(false, std::memory_order_release);
                }

#if PTP_FREE_RUNNING
                // Measure the PTP clock against this edge and steer its frequency (the clock is not written)
                ptp_servo_update(edge_sec, edge_local_us, ticks, est_valid);
#else
                // Set the PTP clock from the PPS second (not from the system clock, whose slew is still pending)
                set_hardware_clock_from_pps(edge_sec, edge_local_us);
#endif
                s_ntp_reference_time_64 = get_current_time_in_ntp64_format();
                s_ntp_reference_valid = true;
            }
            else
            {
                s_clock_comp_valid.store(false, std::memory_order_release);
            }

            xSemaphoreGive(s_time_mutex);

            if (debugEnabled)
            {
                if ((log_counter++ % 16) == 0)
                {
                    ESP_LOGI(TAG, "PPS: ppm=%.4f raw_phase=%.2f us resid=%.2f us jitter_excess=%.2f us d_central=%.2f gap=%lld us",
                             est_ppm, phase_error_us, resid_us, excess_us, d_central, static_cast<long long>(best_gap / 1000));
#if PTP_FREE_RUNNING
                    ptp_servo_log_status();
#else
                    ESP_LOGI(TAG, "PTP: offset after write %d ns (%d reads)",
                             static_cast<int>(s_ptp_offset_dbg_ns.load(std::memory_order_relaxed)),
                             static_cast<int>(s_ptp_offset_dbg_n.load(std::memory_order_relaxed)));
#endif
#if NTP_BASIC_T3_TX_COMPENSATION && NTP_HW_TX_TIMESTAMPS
                    ESP_LOGI(TAG, "Basic T3 TX delay: v4 %d ns (%lu) v6 %d ns (%lu)",
                             static_cast<int>(s_tx_delay[0][0].delay_ns.load(std::memory_order_relaxed)),
                             static_cast<unsigned long>(s_tx_delay[0][0].samples.load(std::memory_order_relaxed)),
                             static_cast<int>(s_tx_delay[1][0].delay_ns.load(std::memory_order_relaxed)),
                             static_cast<unsigned long>(s_tx_delay[1][0].samples.load(std::memory_order_relaxed)));
#endif
                }
            }
            (void)resid_us; // only read by the debug log
        }

        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(PPS_Discipline);
    }
}
