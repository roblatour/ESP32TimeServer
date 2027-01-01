// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// GNSS/PPS synchronization state machine and the lock-free snapshot used by the NTP fast path.
#pragma once

#include <atomic>
#include "custom/ntp_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

extern SemaphoreHandle_t s_time_mutex;
extern SemaphoreHandle_t s_sync_state_mutex;
extern std::atomic<bool> s_time_setting_in_progress;
extern std::atomic<bool> s_time_has_been_set;
extern std::atomic<uint64_t> s_ntp_reference_time_64;
extern std::atomic<bool> s_ntp_reference_valid;
extern std::atomic<time_t> s_last_synchronized_and_disciplined;
extern std::atomic<time_t> s_last_gnss_unsynchronized;
extern std::atomic<time_t> s_last_pps_undisciplined;
extern std::atomic<bool> s_gnss_locked;
extern std::atomic<int64_t> s_gnss_lock_started_us;
extern std::atomic<int64_t> s_gnss_locked_total_us;
extern std::atomic<bool> s_pps_discipline_active;
struct sync_faults_t
{
    bool pps_missing = false;
    bool gnss_invalid = false;
    bool sanity_mismatch = false;
    bool sync_stale = false;
};

bool has_sync_fault(const sync_faults_t &faults);

struct sync_state_t
{
    int64_t last_successful_sync_us = 0;
    int64_t last_sync_attempt_us = 0;
    int64_t last_pps_seen_us = 0;
    time_t last_sync_delta_seconds = 0;
    uint32_t consecutive_sync_failures = 0;
    uint32_t consecutive_sanity_failures = 0;
    bool pps_active = false;
    bool gnss_timing_valid = false;
    int64_t last_gnss_valid_us = 0;
    sync_faults_t faults{};
};

struct sync_candidate_t
{
    time_t candidate_time = 0;
    bool use_pps_alignment = false;
    bool used_nmea_fallback = false;
    int64_t pps_release_time_us = 0;
    sync_faults_t failures{};
};

extern std::atomic<uint32_t> s_ntp_sync_state_sequence;
// Readers spin only while a writer on the other core is inside its short critical section.
static constexpr size_t Ntp_Sync_State_Read_Attempts = 1000;

extern std::atomic<int64_t> s_ntp_last_successful_sync_us;
extern std::atomic<int64_t> s_ntp_last_gnss_valid_us;
extern std::atomic<int64_t> s_ntp_last_pps_seen_us;
extern std::atomic<bool> s_ntp_pps_active;
extern std::atomic<bool> s_ntp_gnss_timing_valid;
extern std::atomic<bool> s_ntp_pps_missing;
extern std::atomic<bool> s_ntp_gnss_invalid;
extern std::atomic<bool> s_ntp_sanity_mismatch;
extern std::atomic<bool> s_ntp_sync_stale;
int64_t sync_stale_after_us();

static constexpr int64_t Gnss_Validity_Timeout_Us = 3500000LL;
void sync_state_note_attempt();

void sync_state_note_pps_edge(int64_t edge_us);

void sync_state_note_pps_timeout(int64_t now_us);

void sync_state_note_gnss_validity(bool valid);

uint32_t sync_state_note_failure(const sync_faults_t &faults, time_t update_delta);

uint32_t sync_state_note_sanity_retry(time_t update_delta);

void sync_state_clear_sanity_failures();

void sync_state_reset_failure_counters();

void sync_state_note_success(time_t update_delta);

sync_state_t get_sync_state_snapshot();

bool first_sync_candidates_are_plausible(const sync_candidate_t &first_candidate, const sync_candidate_t &second_candidate);
