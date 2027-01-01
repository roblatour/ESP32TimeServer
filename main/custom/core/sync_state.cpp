// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS/PPS synchronization state machine and the lock-free snapshot used by the NTP fast path.
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "ESP32TimeServerSettings.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

SemaphoreHandle_t s_time_mutex = nullptr;

SemaphoreHandle_t s_sync_state_mutex = nullptr;

std::atomic<bool> s_time_setting_in_progress{false};

std::atomic<bool> s_time_has_been_set{false};

std::atomic<uint64_t> s_ntp_reference_time_64{0};

std::atomic<bool> s_ntp_reference_valid{false};

std::atomic<time_t> s_last_synchronized_and_disciplined{0};

std::atomic<time_t> s_last_gnss_unsynchronized{0};

std::atomic<time_t> s_last_pps_undisciplined{0};

static std::atomic<bool> s_historical_gnss_fault_active{false};

static std::atomic<bool> s_historical_pps_fault_active{false};

std::atomic<bool> s_gnss_locked{false};

std::atomic<int64_t> s_gnss_lock_started_us{0};

std::atomic<int64_t> s_gnss_locked_total_us{0};

std::atomic<bool> s_pps_discipline_active{false};

bool has_sync_fault(const sync_faults_t &faults)
{
    return faults.pps_missing || faults.gnss_invalid || faults.sanity_mismatch || faults.sync_stale;
}

static sync_state_t s_sync_state{};

std::atomic<uint32_t> s_ntp_sync_state_sequence{0};

static portMUX_TYPE s_ntp_sync_state_mux = portMUX_INITIALIZER_UNLOCKED;

std::atomic<int64_t> s_ntp_last_successful_sync_us{0};

std::atomic<int64_t> s_ntp_last_gnss_valid_us{0};

std::atomic<int64_t> s_ntp_last_pps_seen_us{0};

std::atomic<bool> s_ntp_pps_active{false};

std::atomic<bool> s_ntp_gnss_timing_valid{false};

std::atomic<bool> s_ntp_pps_missing{false};

std::atomic<bool> s_ntp_gnss_invalid{false};

std::atomic<bool> s_ntp_sanity_mismatch{false};

std::atomic<bool> s_ntp_sync_stale{false};

// GNSS sync is stale after three missed refresh intervals; the interval is live, so read it per use.
int64_t sync_stale_after_us()
{
    return static_cast<int64_t>(periodicGNSSRefreshEveryThisNumberOfMinutes) * 60LL * 1000000LL * 3LL;
}

static void refresh_sync_state_locked(sync_state_t *state, int64_t now_us)
{
    if (state == nullptr)
        return;

    bool sync_stale = state->last_successful_sync_us > 0 && (now_us - state->last_successful_sync_us) > sync_stale_after_us();
    bool pps_missing = s_time_has_been_set.load() && !state->pps_active;
    bool gnss_missing = s_time_has_been_set.load() && (!state->gnss_timing_valid ||
                                                       state->last_gnss_valid_us == 0 ||
                                                       (now_us - state->last_gnss_valid_us) > Gnss_Validity_Timeout_Us);

    state->faults.sync_stale = sync_stale;
    state->faults.gnss_invalid = gnss_missing;
    state->faults.pps_missing = pps_missing;

    if (debugEnabled)
    {
        if (gnss_missing)
            ESP_LOGE(TAG, "GNSS invalid - GNSS missing.");
    }
}

static void publish_ntp_sync_state_locked(const sync_state_t &state)
{
    // seqlock writer (always called with s_sync_state_mutex held): odd sequence while the values change.
    // The critical section keeps an interrupt-woken reply task on this core from preempting the writer while
    // the sequence is odd; otherwise the reader exhausts its retries and replies unsynchronised (stratum 16).
    taskENTER_CRITICAL(&s_ntp_sync_state_mux);
    s_ntp_sync_state_sequence.fetch_add(1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release); // the data stores must not move before the odd sequence
    s_ntp_last_successful_sync_us.store(state.last_successful_sync_us, std::memory_order_relaxed);
    s_ntp_last_gnss_valid_us.store(state.last_gnss_valid_us, std::memory_order_relaxed);
    s_ntp_last_pps_seen_us.store(state.last_pps_seen_us, std::memory_order_relaxed);
    s_ntp_pps_active.store(state.pps_active, std::memory_order_relaxed);
    s_ntp_gnss_timing_valid.store(state.gnss_timing_valid, std::memory_order_relaxed);
    s_ntp_pps_missing.store(state.faults.pps_missing, std::memory_order_relaxed);
    s_ntp_gnss_invalid.store(state.faults.gnss_invalid, std::memory_order_relaxed);
    s_ntp_sanity_mismatch.store(state.faults.sanity_mismatch, std::memory_order_relaxed);
    s_ntp_sync_stale.store(state.faults.sync_stale, std::memory_order_relaxed);
    s_ntp_sync_state_sequence.fetch_add(1, std::memory_order_release);
    taskEXIT_CRITICAL(&s_ntp_sync_state_mux);
}

void sync_state_note_attempt()
{
    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.last_sync_attempt_us = esp_timer_get_time();
        refresh_sync_state_locked(&s_sync_state, s_sync_state.last_sync_attempt_us);
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

void sync_state_note_pps_edge(int64_t edge_us)
{
    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.last_pps_seen_us = edge_us;
        s_sync_state.pps_active = true;
        refresh_sync_state_locked(&s_sync_state, edge_us);
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

void sync_state_note_pps_timeout(int64_t now_us)
{
    if (mqttEnabled && mqttHistoricalReportingEnabled)
    {
        if (s_time_has_been_set.load() && !s_historical_pps_fault_active.exchange(true))
            s_last_pps_undisciplined.store(utc_now());
    }

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.pps_active = false;
        refresh_sync_state_locked(&s_sync_state, now_us);
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

static void set_gnss_lock_state(bool valid)
{
    int64_t now_us = esp_timer_get_time();
    bool previous = s_gnss_locked.exchange(valid);
    if (previous == valid)
        return;

    if (valid)
    {
        s_gnss_lock_started_us.store(now_us);
    }
    else
    {
        int64_t lock_started_us = s_gnss_lock_started_us.exchange(0);
        if (lock_started_us > 0 && now_us > lock_started_us)
            s_gnss_locked_total_us.fetch_add(now_us - lock_started_us);
    }
}

void sync_state_note_gnss_validity(bool valid)
{
    set_gnss_lock_state(valid);

    if (mqttEnabled && mqttHistoricalReportingEnabled)
    {
        if (!valid && s_time_has_been_set.load() && !s_historical_gnss_fault_active.exchange(true))
            s_last_gnss_unsynchronized.store(utc_now());
    }

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        int64_t now_us = esp_timer_get_time();
        s_sync_state.gnss_timing_valid = valid;
        if (valid)
            s_sync_state.last_gnss_valid_us = now_us;
        refresh_sync_state_locked(&s_sync_state, now_us);
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

uint32_t sync_state_note_failure(const sync_faults_t &faults, time_t update_delta)
{
    uint32_t failure_count = 0;

    if (faults.gnss_invalid)
        set_gnss_lock_state(false);

    if (mqttEnabled && mqttHistoricalReportingEnabled)
    {
        if (s_time_has_been_set.load())
        {
            if (faults.gnss_invalid && !s_historical_gnss_fault_active.exchange(true))
                s_last_gnss_unsynchronized.store(utc_now());
            if (faults.pps_missing && !s_historical_pps_fault_active.exchange(true))
                s_last_pps_undisciplined.store(utc_now());
        }
    }

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.last_sync_delta_seconds = update_delta;
        s_sync_state.consecutive_sync_failures++;
        s_sync_state.faults.pps_missing = s_sync_state.faults.pps_missing || faults.pps_missing;
        s_sync_state.faults.gnss_invalid = s_sync_state.faults.gnss_invalid || faults.gnss_invalid;
        s_sync_state.faults.sanity_mismatch = s_sync_state.faults.sanity_mismatch || faults.sanity_mismatch;
        s_sync_state.faults.sync_stale = s_sync_state.faults.sync_stale || faults.sync_stale;
        refresh_sync_state_locked(&s_sync_state, esp_timer_get_time());
        publish_ntp_sync_state_locked(s_sync_state);
        failure_count = s_sync_state.consecutive_sync_failures;
        xSemaphoreGive(s_sync_state_mutex);
    }

    return failure_count;
}

uint32_t sync_state_note_sanity_retry(time_t update_delta)
{
    uint32_t failure_count = 0;

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.last_sync_delta_seconds = update_delta;
        s_sync_state.consecutive_sync_failures++;
        s_sync_state.consecutive_sanity_failures++;
        refresh_sync_state_locked(&s_sync_state, esp_timer_get_time());
        publish_ntp_sync_state_locked(s_sync_state);
        failure_count = s_sync_state.consecutive_sanity_failures;
        xSemaphoreGive(s_sync_state_mutex);
    }

    return failure_count;
}

void sync_state_clear_sanity_failures()
{
    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.consecutive_sanity_failures = 0;
        refresh_sync_state_locked(&s_sync_state, esp_timer_get_time());
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

void sync_state_reset_failure_counters()
{
    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.consecutive_sync_failures = 0;
        s_sync_state.consecutive_sanity_failures = 0;
        refresh_sync_state_locked(&s_sync_state, esp_timer_get_time());
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

void sync_state_note_success(time_t update_delta)
{
    set_gnss_lock_state(true);

    if (mqttEnabled && mqttHistoricalReportingEnabled)
    {
        bool recovery_completed = s_historical_gnss_fault_active.exchange(false) ||
                                  s_historical_pps_fault_active.exchange(false);
        if (s_last_synchronized_and_disciplined.load() == 0 || recovery_completed)
            s_last_synchronized_and_disciplined.store(utc_now());
    }

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_sync_state.last_successful_sync_us = esp_timer_get_time();
        s_sync_state.gnss_timing_valid = true;
        s_sync_state.last_gnss_valid_us = s_sync_state.last_successful_sync_us;
        s_sync_state.last_sync_delta_seconds = update_delta;
        s_sync_state.consecutive_sync_failures = 0;
        s_sync_state.consecutive_sanity_failures = 0;
        s_sync_state.faults = {};
        refresh_sync_state_locked(&s_sync_state, s_sync_state.last_successful_sync_us);
        publish_ntp_sync_state_locked(s_sync_state);
        xSemaphoreGive(s_sync_state_mutex);
    }
}

sync_state_t get_sync_state_snapshot()
{
    sync_state_t snapshot{};

    if (xSemaphoreTake(s_sync_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        refresh_sync_state_locked(&s_sync_state, esp_timer_get_time());
        publish_ntp_sync_state_locked(s_sync_state);
        snapshot = s_sync_state;
        xSemaphoreGive(s_sync_state_mutex);
    }

    return snapshot;
}

// Both candidates of the first synchronisation have to agree: their labels have to advance by exactly the number of
// seconds between their PPS edges (a wrongly labelled edge is detected here)
bool first_sync_candidates_are_plausible(const sync_candidate_t &first_candidate, const sync_candidate_t &second_candidate)
{
    const time_t label_delta = second_candidate.candidate_time - first_candidate.candidate_time;
    const int64_t edge_delta_us = second_candidate.pps_release_time_us - first_candidate.pps_release_time_us;
    const int64_t edge_delta_s = (edge_delta_us + 500000LL) / 1000000LL;
    return label_delta >= 1 && label_delta <= 3 && static_cast<int64_t>(label_delta) == edge_delta_s &&
           llabs(edge_delta_us - edge_delta_s * 1000000LL) < 100000LL;
}
