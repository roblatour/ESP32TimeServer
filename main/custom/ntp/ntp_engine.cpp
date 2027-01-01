// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Hardware-timestamped NTP fast path: frame validation, admission, reply building and transmit.
#include "custom/ntp/ntp_engine.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/determine_stack_sizes.h"
#include "custom/internet_checksum.h"
#include "custom/webui/webui.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold = 0;

static constexpr uint64_t NTP_ADMISSION_TOKEN_SCALE = 1000000ULL;

// While Live Action is open, each admission costs 10/9 tokens, reducing the threshold by 10% without rescaling
// the admission deadline.
static constexpr uint64_t NTP_LIVE_ACTION_ADMISSION_TOKEN_SCALE = (NTP_ADMISSION_TOKEN_SCALE * 10 + 8) / 9;

static constexpr uint64_t NTP_EPOCH_OFFSET = 2208988800ULL;

// Precision announced in NTP replies: resolution of the software clock (the EMAC time stamps have 40 ns steps)
static constexpr int8_t NTP_PRECISION_EXPONENT = LOCAL_TIMEBASE_PRECISION_EXPONENT;

std::atomic<int64_t> s_last_ntp_timing_drop_us{0};

std::atomic<int64_t> s_last_ntp_software_reply_us{0};

std::atomic<bool> s_hardware_ntp_accepting{false};

std::atomic<bool> s_ntp_external_responses_enabled{false};

std::atomic<int64_t> s_last_hardware_ntp_response_us{0};

std::atomic<int64_t> s_last_ntp_input_us{0};

std::atomic<int64_t> s_first_ntp_input_us{0};

std::atomic<int64_t> s_last_ntp_response_us{0};

std::atomic<int64_t> s_last_load_shedding_us{0};

static std::atomic<uint64_t> s_ntp_admission_deadline{0};

std::atomic<uint32_t> s_ntp_input_count{0};

std::atomic<bool> s_ntp_shed_during_period{false};

SemaphoreHandle_t s_hardware_ntp_transmit_mutex = nullptr;

bool ntp_load_shedding_active()
{
    const int64_t last_shedding_us = s_last_load_shedding_us.load(std::memory_order_relaxed);
    return last_shedding_us > 0 && esp_timer_get_time() - last_shedding_us < 1500000LL;
}

static void record_ntp_input(int64_t now_us)
{
    s_ntp_input_count.fetch_add(1, std::memory_order_relaxed);
    s_last_ntp_input_us.store(now_us, std::memory_order_relaxed);
    int64_t first_input_us = 0;
    s_first_ntp_input_us.compare_exchange_strong(first_input_us, now_us, std::memory_order_relaxed);
}

static void record_ntp_load_shedding(int64_t now_us)
{
    s_ntp_shed_during_period.store(true, std::memory_order_relaxed);
    s_last_load_shedding_us.store(now_us, std::memory_order_relaxed);
}

bool admit_ntp_request()
{
    const int64_t now_us = esp_timer_get_time();
    record_ntp_input(now_us);

    // Scaled virtual time preserves fractional request intervals (including 8,500/s).
    const uint64_t now_scaled = static_cast<uint64_t>(now_us) * NTP_Requests_Per_Second_Load_Shedding_Threshold;
    const uint64_t token = webui::live_action_active(now_us) ? NTP_LIVE_ACTION_ADMISSION_TOKEN_SCALE
                                                             : NTP_ADMISSION_TOKEN_SCALE;
    const uint64_t latest_admission = now_scaled + (NTP_ADMISSION_BURST_REQUESTS - 1) * token;
    uint64_t current = s_ntp_admission_deadline.load(std::memory_order_relaxed);
    for (;;)
    {
        const uint64_t base = std::max(current, now_scaled);
        if (NTP_Requests_Per_Second_Load_Shedding_Threshold == 0 || base > latest_admission)
        {
            record_ntp_load_shedding(now_us);
            return false;
        }
        const uint64_t next = base + token;
        if (s_ntp_admission_deadline.compare_exchange_weak(current, next, std::memory_order_relaxed))
            return true;
    }
}

bool format_socket_address(const struct sockaddr_storage &address, char *buffer, size_t buffer_size)
{
    if (buffer_size == 0)
        return false;

    const void *source = nullptr;
    if (address.ss_family == AF_INET)
        source = &reinterpret_cast<const struct sockaddr_in *>(&address)->sin_addr;
    else if (address.ss_family == AF_INET6)
        source = &reinterpret_cast<const struct sockaddr_in6 *>(&address)->sin6_addr;
    else
    {
        buffer[0] = '\0';
        return false;
    }

    return inet_ntop(address.ss_family, source, buffer, buffer_size) != nullptr;
}

std::atomic<uint32_t> s_ntp_requests_this_second{0};

std::atomic<uint32_t> s_ntp_valid_requests{0};

std::atomic<uint32_t> s_ntp_invalid_requests{0};

std::atomic<uint32_t> s_ntp_authenticated_valid_requests{0};

std::atomic<uint32_t> s_ntp_authenticated_invalid_requests{0};

std::atomic<uint32_t> s_ntp_unauthenticated_valid_requests{0};

std::atomic<uint32_t> s_ntp_unauthenticated_invalid_requests{0};

std::atomic<uint32_t> s_ntp_responses{0};

std::atomic<uint32_t> s_ntp_responses_synchronized_and_disciplined{0};

std::atomic<uint32_t> s_ntp_responses_gnss_unsynchronized{0};

std::atomic<uint32_t> s_ntp_responses_pps_undisciplined{0};

static inline uint64_t ntp64_from_unix_ns(int64_t unix_ns)
{
    const uint64_t sec = NTP_EPOCH_OFFSET + static_cast<uint64_t>(unix_ns / 1000000000LL);
    const uint64_t rem = static_cast<uint64_t>(unix_ns % 1000000000LL);
    return (sec << 32) | ((rem << 32) / 1000000000ULL);
}

static uint64_t ntp64_from_tai_ns(int64_t tai_ns)
{
    const auto leap = s_leap_state.read();
    if (!leap.fresh(esp_timer_get_time()))
        return 0;
    if (tai_ns <= 0)
        return 0;
    return ntp64_from_unix_ns(leap.to_utc_ns(tai_ns));
}

static int64_t get_disciplined_time_in_tai_ns()
{
    int64_t tai_ns = 0;
    if (!model_ns_at(local_now_ns(), tai_ns) || tai_ns <= 0)
        return 0;
    return tai_ns;
}

uint64_t get_disciplined_time_in_ntp64_format()
{
    const int64_t tai_ns = get_disciplined_time_in_tai_ns();
    return tai_ns > 0 ? ntp64_from_tai_ns(tai_ns) : 0;
}

uint64_t get_current_time_in_ntp64_format()
{
    const uint64_t disciplined_time = get_disciplined_time_in_ntp64_format();
    if (disciplined_time != 0)
        return disciplined_time;
    // Fallback (model not valid yet): system clock with drift compensation
    struct timeval now{};
    gettimeofday(&now, nullptr);

    int64_t tai_ns = static_cast<int64_t>(now.tv_sec) * 1000000000LL +
                     static_cast<int64_t>(now.tv_usec) * 1000LL;

    if (s_clock_comp_valid.load(std::memory_order_acquire))
    {
        const int64_t elapsed_us = esp_timer_get_time() - s_clock_anchor_us.load(std::memory_order_relaxed);
        if (elapsed_us > 0 && elapsed_us < 3600000000LL)
        {
            const int64_t corr_ns = elapsed_us * static_cast<int64_t>(s_clock_ppb.load(std::memory_order_relaxed)) / 1000000LL;
            tai_ns -= corr_ns;
        }
    }
    return ntp64_from_tai_ns(tai_ns);
}

void write_ntp_timestamp(uint8_t *reply, size_t offset, uint64_t timestamp)
{
    reply[offset + 0] = static_cast<uint8_t>((timestamp >> 56) & 0xFF);
    reply[offset + 1] = static_cast<uint8_t>((timestamp >> 48) & 0xFF);
    reply[offset + 2] = static_cast<uint8_t>((timestamp >> 40) & 0xFF);
    reply[offset + 3] = static_cast<uint8_t>((timestamp >> 32) & 0xFF);
    reply[offset + 4] = static_cast<uint8_t>((timestamp >> 24) & 0xFF);
    reply[offset + 5] = static_cast<uint8_t>((timestamp >> 16) & 0xFF);
    reply[offset + 6] = static_cast<uint8_t>((timestamp >> 8) & 0xFF);
    reply[offset + 7] = static_cast<uint8_t>(timestamp & 0xFF);
}

// Shared GNSS/PPS reference state. Holdover starts as soon as locked qualification is lost, while its duration
// remains counted from Gnss_Validity_Timeout_Us after the last accepted PPS; 0 disables holdover.
ntp_reply_status_t get_timing_reference_status(int64_t holdover_duration_us, const char **reason,
                                                      bool ntp_software_timestamps)
{
    if (reason != nullptr)
        *reason = nullptr;
    const auto leap = s_leap_state.read();
    if (!leap.fresh(esp_timer_get_time()))
    {
        if (reason != nullptr)
            *reason = "leap_stale";
        return {};
    }
    if (s_timescale_requalification_required.load(std::memory_order_acquire))
    {
        if (reason != nullptr)
            *reason = "requalification_required";
        return {};
    }
    const uint8_t leap_indicator = leap.leap_indicator(static_cast<int64_t>(time(nullptr)));
    for (size_t attempt = 0; attempt < Ntp_Sync_State_Read_Attempts; ++attempt)
    {
        uint32_t sequence_before = s_ntp_sync_state_sequence.load(std::memory_order_acquire);
        if ((sequence_before & 1U) != 0)
            continue;

        int64_t last_successful_sync_us = s_ntp_last_successful_sync_us.load(std::memory_order_relaxed);
        int64_t last_gnss_valid_us = s_ntp_last_gnss_valid_us.load(std::memory_order_relaxed);
        int64_t last_pps_us = s_ntp_last_pps_seen_us.load(std::memory_order_relaxed);
        bool pps_active = s_ntp_pps_active.load(std::memory_order_relaxed);
        bool gnss_timing_valid = s_ntp_gnss_timing_valid.load(std::memory_order_relaxed);
        sync_faults_t faults{
            s_ntp_pps_missing.load(std::memory_order_relaxed),
            s_ntp_gnss_invalid.load(std::memory_order_relaxed),
            s_ntp_sanity_mismatch.load(std::memory_order_relaxed),
            s_ntp_sync_stale.load(std::memory_order_relaxed)};

        std::atomic_thread_fence(std::memory_order_acquire); // the data loads must not move after the second sequence load
        if (sequence_before != s_ntp_sync_state_sequence.load(std::memory_order_relaxed))
            continue;

        int64_t now_us = esp_timer_get_time();
        bool gnss_recent = gnss_timing_valid && last_gnss_valid_us > 0 &&
                           (now_us - last_gnss_valid_us) <= Gnss_Validity_Timeout_Us;
        bool sync_stale = last_successful_sync_us > 0 &&
                          (now_us - last_successful_sync_us) > sync_stale_after_us();
        bool gnss_synchronized = gnss_recent && !sync_stale && !faults.gnss_invalid;
        const int64_t pps_age_us = now_us - last_pps_us;
        const bool pps_recent = last_pps_us > 0 && pps_age_us >= 0 && pps_age_us <= Gnss_Validity_Timeout_Us;
        bool stratum_one = s_time_has_been_set.load(std::memory_order_acquire) &&
                           !s_time_setting_in_progress.load(std::memory_order_acquire) &&
                           !has_sync_fault(faults) && pps_active && pps_recent && gnss_synchronized &&
                           s_ntp_reference_valid.load(std::memory_order_acquire) &&
                           (!ntp_software_timestamps || s_model_valid.load(std::memory_order_acquire));

        if (stratum_one)
            return {leap_indicator, 1, "GPS", true, gnss_synchronized, pps_active};
        const int64_t holdover_used_us =
            pps_age_us > Gnss_Validity_Timeout_Us ? pps_age_us - Gnss_Validity_Timeout_Us : 0;
        const bool holdover = holdover_duration_us > 0 &&
                              s_time_has_been_set.load(std::memory_order_acquire) &&
                              !s_time_setting_in_progress.load(std::memory_order_acquire) &&
                              last_pps_us > 0 && pps_age_us >= 0 &&
                              holdover_used_us <= holdover_duration_us &&
                              last_gnss_valid_us > 0 &&
                              last_pps_us - last_gnss_valid_us <= Gnss_Validity_Timeout_Us &&
                              !faults.sanity_mismatch && !faults.sync_stale && !sync_stale &&
                              s_model_valid.load(std::memory_order_acquire) &&
                              s_model_rate_valid.load(std::memory_order_acquire) &&
                              s_ntp_reference_valid.load(std::memory_order_acquire) &&
                              (ntp_software_timestamps || !s_ptp_clock_ready.load(std::memory_order_acquire) ||
                               s_ptp_comp_valid.load(std::memory_order_acquire));
        if (holdover)
        {
            const uint32_t growth = static_cast<uint32_t>(
                (pps_age_us * ntpHoldoverDispersionPpm.load() * 65536LL + 999999999999LL) / 1000000000000LL);
            return {leap_indicator, 1, "GPS", true, false, false, true, NTP_ROOT_DISPERSION + growth};
        }
        if (reason != nullptr)
        {
            if (holdover_duration_us <= 0)
                *reason = "holdover_disabled";
            else if (!s_time_has_been_set.load(std::memory_order_acquire))
                *reason = "time_not_set";
            else if (s_time_setting_in_progress.load(std::memory_order_acquire))
                *reason = "time_setting_in_progress";
            else if (last_pps_us <= 0)
                *reason = "pps_missing";
            else if (pps_age_us < 0)
                *reason = "pps_age_negative";
            else if (holdover_used_us > holdover_duration_us)
                *reason = "holdover_expired";
            else if (last_gnss_valid_us <= 0 ||
                     last_pps_us - last_gnss_valid_us > Gnss_Validity_Timeout_Us)
                *reason = "pps_not_gnss_qualified";
            else if (faults.sanity_mismatch)
                *reason = "sanity_fault";
            else if (faults.sync_stale || sync_stale)
                *reason = "sync_stale";
            else if (!s_model_valid.load(std::memory_order_acquire))
                *reason = "model_invalid";
            else if (!s_model_rate_valid.load(std::memory_order_acquire))
                *reason = "model_rate_invalid";
            else if (!s_ntp_reference_valid.load(std::memory_order_acquire))
                *reason = "reference_invalid";
            else if (!ntp_software_timestamps && s_ptp_clock_ready.load(std::memory_order_acquire) &&
                     !s_ptp_comp_valid.load(std::memory_order_acquire))
                *reason = "ptp_comp_invalid";
            else
                *reason = "unqualified";
        }
        return {3, 16, "INIT", false, gnss_synchronized, pps_active};
    }

    if (reason != nullptr)
        *reason = "sync_state_unavailable";
    return {};
}

void log_timing_state_transition(const char *transport, int64_t holdover_duration_us, int8_t &previous_state,
                                        bool ntp_software_timestamps)
{
    if (debugEnabled)
    {
        const char *reason = nullptr;
        const ntp_reply_status_t status = get_timing_reference_status(holdover_duration_us, &reason, ntp_software_timestamps);
        const int8_t state = status.stratum != 1 ? 2 : (status.holdover ? 1 : 0);
        if (state == previous_state)
            return;

        const int64_t now_us = esp_timer_get_time();
        const int64_t last_gnss_valid_us = s_ntp_last_gnss_valid_us.load(std::memory_order_relaxed);
        const int64_t last_pps_us = s_ntp_last_pps_seen_us.load(std::memory_order_relaxed);
        const auto leap = s_leap_state.read();
        const int64_t gnss_age_us = last_gnss_valid_us > 0 ? now_us - last_gnss_valid_us : -1;
        const int64_t pps_age_us = last_pps_us > 0 ? now_us - last_pps_us : -1;
        const int64_t pps_minus_gnss_us = last_pps_us > 0 && last_gnss_valid_us > 0
                                              ? last_pps_us - last_gnss_valid_us
                                              : -1;
        const int64_t leap_age_us = leap.updated_us > 0 ? now_us - leap.updated_us : -1;
        const char *states[] = {"locked", "holdover", "unqualified"};

        ESP_LOGW(TAG,
                 "Timing %s: %s -> %s gnss_age=%lldms pps_age=%lldms pps_minus_gnss=%lldms pps_active=%d gnss_valid=%d sanity=%d stale=%d model=%d rate=%d comp=%d ref=%d leap_fresh=%d leap_age=%lldms reason=%s",
                 transport, previous_state < 0 ? "unknown" : states[previous_state], states[state],
                 static_cast<long long>(gnss_age_us / 1000), static_cast<long long>(pps_age_us / 1000),
                 static_cast<long long>(pps_minus_gnss_us / 1000),
                 s_ntp_pps_active.load(std::memory_order_relaxed),
                 s_ntp_gnss_timing_valid.load(std::memory_order_relaxed),
                 s_ntp_sanity_mismatch.load(std::memory_order_relaxed),
                 s_ntp_sync_stale.load(std::memory_order_relaxed),
                 s_model_valid.load(std::memory_order_acquire),
                 s_model_rate_valid.load(std::memory_order_acquire),
                 s_ptp_comp_valid.load(std::memory_order_acquire),
                 s_ntp_reference_valid.load(std::memory_order_acquire),
                 leap.fresh(now_us), static_cast<long long>(leap_age_us / 1000),
                 reason == nullptr ? "-" : reason);
        previous_state = state;
    }
    else
    {
        (void)transport;
        (void)holdover_duration_us;
        (void)previous_state;
        (void)ntp_software_timestamps;
    }
}

ntp_reply_status_t get_ntp_reply_status()
{
    return get_timing_reference_status(ntpHoldoverDurationUs, nullptr, true);
}

bool gnss_timing_currently_valid()
{
    for (size_t attempt = 0; attempt < Ntp_Sync_State_Read_Attempts; ++attempt)
    {
        const uint32_t sequence = s_ntp_sync_state_sequence.load(std::memory_order_acquire);
        if ((sequence & 1U) != 0)
            continue;
        const bool valid = s_ntp_gnss_timing_valid.load(std::memory_order_relaxed);
        const int64_t last_valid_us = s_ntp_last_gnss_valid_us.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        if (sequence == s_ntp_sync_state_sequence.load(std::memory_order_relaxed))
        {
            const int64_t age_us = esp_timer_get_time() - last_valid_us;
            return valid && last_valid_us > 0 && age_us >= 0 && age_us <= Gnss_Validity_Timeout_Us;
        }
    }
    return false;
}

static constexpr uint8_t NTP_REPLY_TEMPLATE[NTP_PACKET_SIZE] = {
    0, 0, 4, static_cast<uint8_t>(NTP_PRECISION_EXPONENT),
    0, 0, 0, 0,
    0, 0, 0, static_cast<uint8_t>(NTP_ROOT_DISPERSION)};

void build_ntp_reply(const uint8_t *request, uint8_t *reply, uint8_t version, uint64_t receive_time,
                            const ntp_reply_status_t &status, bool software_receive_time)
{
    // Software T2 is sampled in task context, not at ingress. Account for that uncertainty in
    // both the socket path and the Ethernet software fallback, in addition to any holdover growth.
    static constexpr int8_t SOFTWARE_PRECISION_EXPONENT = -10; // about 1 ms
    static constexpr uint32_t SOFTWARE_DISPERSION = 64;        // 2^-10 s in NTP short format
    memcpy(reply, NTP_REPLY_TEMPLATE, sizeof(NTP_REPLY_TEMPLATE));

    reply[0] = static_cast<uint8_t>((status.leap_indicator << 6) | (version << 3) | 4);
    reply[1] = status.stratum;
    reply[2] = request[2];
    if (software_receive_time)
        reply[3] = static_cast<uint8_t>(SOFTWARE_PRECISION_EXPONENT);
    const uint32_t dispersion = software_receive_time
                                    ? std::min<uint32_t>(status.root_dispersion, UINT32_MAX - SOFTWARE_DISPERSION) + SOFTWARE_DISPERSION
                                    : status.root_dispersion;
    reply[8] = static_cast<uint8_t>(dispersion >> 24);
    reply[9] = static_cast<uint8_t>(dispersion >> 16);
    reply[10] = static_cast<uint8_t>(dispersion >> 8);
    reply[11] = static_cast<uint8_t>(dispersion);
    memcpy(reply + 12, status.reference_id, 4);

    if (status.reference_time_valid)
        write_ntp_timestamp(reply, 16, s_ntp_reference_time_64.load(std::memory_order_acquire));

    memcpy(reply + 24, request + 40, 8);
    write_ntp_timestamp(reply, 32, receive_time);
}

static constexpr size_t ETH_HEADER_SIZE = 14;

static constexpr size_t IPV4_HEADER_SIZE = 20;

static constexpr size_t IPV6_HEADER_SIZE = 40;

static constexpr size_t UDP_HEADER_SIZE = 8;

static constexpr size_t RAW_NTP_FRAME_SIZE = ETH_HEADER_SIZE + IPV4_HEADER_SIZE + UDP_HEADER_SIZE + NTP_MAX_PACKET_SIZE;

static constexpr size_t RAW_IPV6_NTP_FRAME_SIZE = ETH_HEADER_SIZE + IPV6_HEADER_SIZE + UDP_HEADER_SIZE + NTP_MAX_PACKET_SIZE;

static_assert(HARDWARE_NTP_REQUEST_QUEUE_DEPTH >= HARDWARE_NTP_REQUEST_BUFFER_COUNT);

static constexpr size_t HARDWARE_NTP_REQUEST_BUFFER_SIZE = ETH_HEADER_SIZE + IPV6_HEADER_SIZE + 60 + UDP_HEADER_SIZE + NTP_MAX_PACKET_SIZE;

static constexpr uint32_t HARDWARE_NTP_TRANSMIT_RETRY_COUNT = 3;

static constexpr uint32_t HARDWARE_NTP_TRANSMIT_RETRY_DELAY_US = 10;

QueueHandle_t s_hardware_ntp_request_queue = nullptr;

QueueHandle_t s_hardware_ntp_request_buffer_queue = nullptr;

TaskHandle_t s_ntp_cache_purge_task_handle = nullptr;

TaskHandle_t s_hardware_ntp_server_task_handle = nullptr;

static uint8_t s_hardware_ntp_request_buffers[HARDWARE_NTP_REQUEST_BUFFER_COUNT][HARDWARE_NTP_REQUEST_BUFFER_SIZE]{};

bool initialize_hardware_ntp_request_buffers()
{
    for (size_t index = 0; index < HARDWARE_NTP_REQUEST_BUFFER_COUNT; ++index)
    {
        uint8_t *buffer = s_hardware_ntp_request_buffers[index];
        if (xQueueSend(s_hardware_ntp_request_buffer_queue, &buffer, 0) != pdTRUE)
            return false;
    }
    return true;
}

static void release_hardware_ntp_request_buffer(uint8_t *buffer)
{
    if (buffer != nullptr && s_hardware_ntp_request_buffer_queue != nullptr)
        xQueueSend(s_hardware_ntp_request_buffer_queue, &buffer, 0);
}

void deinitialize_hardware_ntp_server()
{
    s_hardware_ntp_accepting.store(false, std::memory_order_release);
    if (s_hardware_ntp_server_task_handle != nullptr)
    {
        vTaskDelete(s_hardware_ntp_server_task_handle);
        s_hardware_ntp_server_task_handle = nullptr;
    }
    if (s_ntp_cache_purge_task_handle != nullptr)
    {
        vTaskDelete(s_ntp_cache_purge_task_handle);
        s_ntp_cache_purge_task_handle = nullptr;
    }
    if (s_hardware_ntp_request_queue != nullptr)
    {
        vQueueDelete(s_hardware_ntp_request_queue);
        s_hardware_ntp_request_queue = nullptr;
    }
    if (s_hardware_ntp_request_buffer_queue != nullptr)
    {
        vQueueDelete(s_hardware_ntp_request_buffer_queue);
        s_hardware_ntp_request_buffer_queue = nullptr;
    }
    if (s_hardware_ntp_transmit_mutex != nullptr)
    {
        vSemaphoreDelete(s_hardware_ntp_transmit_mutex);
        s_hardware_ntp_transmit_mutex = nullptr;
    }
    ntp_cache_deinit();
}

// One's complement sum (not folded, not inverted) of a byte range, added to sum
static uint32_t ones_complement_add(uint32_t sum, const uint8_t *data, size_t length)
{
    return net_packet::add(sum, data, length);
}

static uint16_t ones_complement_fold(uint32_t sum)
{
    return net_packet::fold(sum);
}

static uint16_t internet_checksum(const uint8_t *data, size_t length)
{
    return static_cast<uint16_t>(~ones_complement_fold(ones_complement_add(0, data, length)));
}

// One's complement sum of the UDP pseudo header (source, destination, protocol, UDP length)
static uint32_t udp_pseudo_header_sum(const uint8_t *source, const uint8_t *destination, size_t address_length, size_t udp_length)
{
    return net_packet::udp_pseudo_sum(source, destination, address_length, udp_length);
}

// true if the UDP checksum of a received datagram is correct (for IPv4 a checksum of 0 means "not used")
static bool udp_checksum_is_valid(const uint8_t *source, const uint8_t *destination, size_t address_length,
                                  const uint8_t *udp, size_t udp_length)
{
    if (address_length == 4 && udp[6] == 0 && udp[7] == 0)
        return true;
    const uint32_t sum = ones_complement_add(udp_pseudo_header_sum(source, destination, address_length, udp_length), udp, udp_length);
    return ones_complement_fold(sum) == 0xFFFFU;
}

int64_t tai_ns_from_hardware_timestamp(const eth_mac_time_t &timestamp)
{
    if (timestamp.nanoseconds >= 1000000000U)
        return 0;

#if PTP_FREE_RUNNING
    // Remove the estimated offset of the disciplined PTP clock (see ptp_servo_update)
    if (s_ptp_comp_valid.load(std::memory_order_acquire))
    {
        const int64_t ptp_ns = static_cast<int64_t>(timestamp.seconds) * 1000000000LL +
                               static_cast<int64_t>(timestamp.nanoseconds);
        int64_t offset_ns = 0;
        if (ptp_map_offset_at(ptp_ns, offset_ns))
        {
            const int64_t unix_ns = ptp_ns - offset_ns;
            if (unix_ns > 0)
                return unix_ns;
        }
    }
#else
    // Map the PTP clock to true time exactly like the model clock (same oscillator as esp_timer):
    // remove the measured offset of the last write and the drift since the last PPS edge
    if (s_ptp_comp_valid.load(std::memory_order_acquire))
    {
        int64_t anchor_ns = 0;
        int64_t offset_ns = 0;
        if (!ptp_comp_read(anchor_ns, offset_ns))
            return 0;
        const int64_t ptp_ns = static_cast<int64_t>(timestamp.seconds) * 1000000000LL +
                               static_cast<int64_t>(timestamp.nanoseconds);
        const int64_t el = ptp_ns - offset_ns - anchor_ns; // time since the PPS edge in oscillator units
        if (el > -1000000000LL && el <= 3603500000000LL)
        {
            const int64_t unix_ns = anchor_ns + el - (el * static_cast<int64_t>(s_clock_ppb.load(std::memory_order_relaxed))) / 1000000000LL;
            if (unix_ns > 0)
                return unix_ns;
        }
    }
#endif
    return 0;
}

static uint64_t ntp64_from_hardware_timestamp(const eth_mac_time_t &timestamp)
{
    const int64_t unix_ns = tai_ns_from_hardware_timestamp(timestamp);
    return unix_ns > 0 ? ntp64_from_tai_ns(unix_ns) : 0;
}

// The EMAC stamps a received frame at its start-of-frame delimiter, but NTP receive time stamps belong at the end of
// the reception (RFC 9769, section 1; chrony and software time stamps do the same). The time the frame takes on the
// link is therefore added. frame_length is the Ethernet frame from the destination MAC address to the end of the UDP
// datagram, without the frame check sequence.
static uint64_t ntp_hardware_receive_time(const eth_mac_time_t &timestamp, size_t frame_length, bool &software_receive_time)
{
    static constexpr size_t ETHERNET_FCS_SIZE = 4;
    software_receive_time = false;
    const int64_t start_of_frame_ns = tai_ns_from_hardware_timestamp(timestamp);
    if (start_of_frame_ns > 0)
    {
        const int64_t frame_duration_ns = static_cast<int64_t>(frame_length + ETHERNET_FCS_SIZE) *
                                          s_eth_byte_time_ns.load(std::memory_order_relaxed);
        const uint64_t hardware_time = ntp64_from_tai_ns(start_of_frame_ns + frame_duration_ns);
        if (hardware_time != 0)
            return hardware_time;
    }

    const uint64_t software_time = get_disciplined_time_in_ntp64_format();
    if (software_time == 0)
    {
        s_last_ntp_timing_drop_us.store(esp_timer_get_time(), std::memory_order_relaxed);
        return 0;
    }

    software_receive_time = true;
    return software_time;
}

bool timestamp_is_valid(const eth_mac_time_t *timestamp)
{
    return timestamp != nullptr && timestamp->nanoseconds < 1000000000U &&
           (timestamp->seconds != 0 || timestamp->nanoseconds != 0);
}

static std::atomic<uint32_t> s_hw_tx_timestamp_failures{0};

std::atomic<bool> s_hw_tx_timestamp_recovery_requested{false};

void record_hw_tx_timestamp_result(bool valid)
{
    if (valid)
    {
        s_hw_tx_timestamp_failures.store(0, std::memory_order_relaxed);
        s_hw_tx_timestamp_recovery_requested.store(false, std::memory_order_release);
    }
    else if (s_hw_tx_timestamp_failures.fetch_add(1, std::memory_order_relaxed) + 1 >= 5 &&
             !s_hw_tx_timestamp_recovery_requested.exchange(true, std::memory_order_acq_rel))
    {
        TIMING_LOGW(TAG, "Repeated hardware TX timestamp failures; Ethernet recovery requested");
    }
}

// Transmits a complete Ethernet frame. If possible the EMAC returns the hardware TX time stamp, converted
// to NTP format with the same drift compensation as T2. *tx_time_ntp64 stays 0 if no usable time stamp exists.
static esp_err_t transmit_with_hw_timestamp(esp_eth_handle_t handle, uint8_t *frame, size_t length, uint64_t *tx_time_ntp64)
{
    if (tx_time_ntp64 != nullptr)
        *tx_time_ntp64 = 0;

#if NTP_HW_TX_TIMESTAMPS
    if (!s_ptp_clock_ready.load(std::memory_order_acquire))
        return ESP_ERR_INVALID_STATE;

    eth_mac_time_t tx_timestamp{};
    esp_err_t result = esp_eth_transmit_ctrl_vargs(handle, &tx_timestamp, 2, frame, static_cast<uint32_t>(length));

    if (result == ESP_OK)
    {
        bool usable_timestamp = false;
        if (timestamp_is_valid(&tx_timestamp))
        {
            struct timespec now_ptp{};
            if (clock_gettime(CLOCK_PTP_SYSTEM, &now_ptp) == 0)
            {
                const int64_t now_ns = static_cast<int64_t>(now_ptp.tv_sec) * 1000000000LL + now_ptp.tv_nsec;
                const int64_t tx_ns = static_cast<int64_t>(tx_timestamp.seconds) * 1000000000LL + tx_timestamp.nanoseconds;
                const int64_t age_ns = now_ns - tx_ns;
                if (age_ns > -2000000LL && age_ns < 100000000LL)
                {
                    usable_timestamp = true;
                    if (tx_time_ntp64 != nullptr)
                        *tx_time_ntp64 = ntp64_from_hardware_timestamp(tx_timestamp);
                }
            }
        }
        record_hw_tx_timestamp_result(usable_timestamp);
        return result;
    }

    if (result == ESP_ERR_NO_MEM)
        return result; // the caller retries

    record_hw_tx_timestamp_result(false);
    return result;
#else
    return esp_eth_transmit(handle, frame, length);
#endif
}

#if NTP_BASIC_T3_TX_COMPENSATION && NTP_HW_TX_TIMESTAMPS
tx_delay_estimate_t s_tx_delay[2][2];         // [0 = IPv4, 1 = IPv6][0 = unauthenticated, 1 = authenticated]

static constexpr uint32_t tx_delay_min_samples = 16; // compensate only after this many samples

static constexpr int32_t tx_delay_max_ns = 500000;   // plausible range of a sample

static constexpr int32_t tx_delay_ewma_shift = 5;    // running mean with weight 1/32

// Apply the delay before UTC conversion: addition in NTP format is wrong across a leap.
static uint64_t compensate_basic_t3(uint64_t t3, int64_t tai_ns, bool ipv6, bool authenticated)
{
    const tx_delay_estimate_t &estimate = s_tx_delay[ipv6 ? 1 : 0][authenticated ? 1 : 0];
    if (estimate.samples.load(std::memory_order_relaxed) < tx_delay_min_samples)
        return t3;
    const int64_t delay_ns = estimate.delay_ns.load(std::memory_order_relaxed);
    return ntp64_from_tai_ns(tai_ns + delay_ns);
}

// Called by the hardware NTP task (only writer) with the uncompensated software T3 and the hardware TX time stamp
static void update_tx_delay_estimate(bool ipv6, bool authenticated, uint64_t software_t3, uint64_t hardware_t3)
{
    if (software_t3 == 0 || hardware_t3 == 0)
        return;
    const int64_t difference = static_cast<int64_t>(hardware_t3 - software_t3); // 32.32 fixed point
    if (difference < 0 || difference > 4294967LL)                               // 0 .. 1 ms (also avoids an overflow below)
        return;
    const int64_t sample_ns = (difference * 1000000000LL) >> 32;
    if (sample_ns < 0 || sample_ns > tx_delay_max_ns)
        return;

    tx_delay_estimate_t &estimate = s_tx_delay[ipv6 ? 1 : 0][authenticated ? 1 : 0];
    const uint32_t n = estimate.samples.load(std::memory_order_relaxed);
    const int32_t current = estimate.delay_ns.load(std::memory_order_relaxed);
    int32_t updated;
    if (n < (1u << tx_delay_ewma_shift))
        updated = static_cast<int32_t>((static_cast<int64_t>(current) * n + sample_ns) / (n + 1)); // plain mean at the start
    else
        updated = static_cast<int32_t>(current + ((sample_ns - current) >> tx_delay_ewma_shift));
    estimate.delay_ns.store(updated, std::memory_order_relaxed);
    if (n < UINT32_MAX)
        estimate.samples.store(n + 1, std::memory_order_relaxed);
}

#else
static inline uint64_t compensate_basic_t3(uint64_t t3, int64_t, bool, bool) { return t3; }

static inline void update_tx_delay_estimate(bool, bool, uint64_t, uint64_t) {}

#endif
static bool is_ipv4_ntp_request(const uint8_t *frame, uint32_t length, size_t *ip_offset, size_t *udp_offset)
{
    if (frame == nullptr || length < ETH_HEADER_SIZE + IPV4_HEADER_SIZE + UDP_HEADER_SIZE + NTP_PACKET_SIZE || frame[12] != 0x08 || frame[13] != 0x00)
        return false;

    const size_t ipv4_offset = ETH_HEADER_SIZE;
    const uint8_t version_ihl = frame[ipv4_offset];
    const size_t header_length = static_cast<size_t>(version_ihl & 0x0F) * 4;
    if ((version_ihl >> 4) != 4 || header_length < IPV4_HEADER_SIZE || length < ETH_HEADER_SIZE + header_length + UDP_HEADER_SIZE + NTP_PACKET_SIZE)
        return false;
    if (frame[ipv4_offset + 9] != IPPROTO_UDP)
        return false;

    // Fragments (MF set or fragment offset != 0) are left to lwIP, which reassembles them
    const uint16_t fragment_field = static_cast<uint16_t>((frame[ipv4_offset + 6] << 8) | frame[ipv4_offset + 7]);
    if ((fragment_field & 0x3FFFU) != 0)
        return false;

    // The IP total length has to cover the UDP datagram and has to fit into the frame (Ethernet padding is ignored)
    const size_t total_length = static_cast<size_t>((frame[ipv4_offset + 2] << 8) | frame[ipv4_offset + 3]);
    if (total_length < header_length + UDP_HEADER_SIZE + NTP_PACKET_SIZE || ipv4_offset + total_length > length)
        return false;

    // Header checksum (a correct header sums up to 0xFFFF)
    if (internet_checksum(frame + ipv4_offset, header_length) != 0)
        return false;

    const size_t udp_header_offset = ipv4_offset + header_length;
    const uint16_t udp_length = static_cast<uint16_t>((frame[udp_header_offset + 4] << 8) | frame[udp_header_offset + 5]);
    const uint16_t destination_port = static_cast<uint16_t>((frame[udp_header_offset + 2] << 8) | frame[udp_header_offset + 3]);
    if (destination_port != NTP_PORT || udp_length < UDP_HEADER_SIZE + NTP_PACKET_SIZE ||
        udp_length > UDP_HEADER_SIZE + NTP_MAX_PACKET_SIZE || udp_length != total_length - header_length)
        return false;

    *ip_offset = ipv4_offset;
    *udp_offset = udp_header_offset;
    return true;
}

static bool is_ipv6_extension_header(uint8_t next_header)
{
    return next_header == 0 || next_header == 43 || next_header == 60 || next_header == 135 || next_header == 51;
}

static bool is_ipv6_ntp_request(const uint8_t *frame, uint32_t length, size_t *ip_offset, size_t *udp_offset)
{
    if (frame == nullptr || length < ETH_HEADER_SIZE + IPV6_HEADER_SIZE + UDP_HEADER_SIZE + NTP_PACKET_SIZE || frame[12] != 0x86 || frame[13] != 0xDD)
        return false;

    const size_t ipv6_offset = ETH_HEADER_SIZE;
    if ((frame[ipv6_offset] >> 4) != 6)
        return false;

    const size_t payload_length = static_cast<size_t>((frame[ipv6_offset + 4] << 8) | frame[ipv6_offset + 5]);
    const size_t payload_end = ipv6_offset + IPV6_HEADER_SIZE + payload_length;
    if (payload_end > length)
        return false;

    uint8_t next_header = frame[ipv6_offset + 6];
    size_t offset = ipv6_offset + IPV6_HEADER_SIZE;
    for (size_t count = 0; is_ipv6_extension_header(next_header); ++count)
    {
        if (count == 8 || offset + 2 > payload_end)
            return false;
        const size_t extension_length = next_header == 51
                                            ? static_cast<size_t>(frame[offset + 1] + 2) * 4
                                            : static_cast<size_t>(frame[offset + 1] + 1) * 8;
        if (extension_length < 8 || offset + extension_length > payload_end)
            return false;
        next_header = frame[offset];
        offset += extension_length;
    }

    if (next_header != IPPROTO_UDP || offset + UDP_HEADER_SIZE + NTP_PACKET_SIZE > payload_end)
        return false;

    const uint16_t udp_length = static_cast<uint16_t>((frame[offset + 4] << 8) | frame[offset + 5]);
    const uint16_t destination_port = static_cast<uint16_t>((frame[offset + 2] << 8) | frame[offset + 3]);
    if (destination_port != NTP_PORT || udp_length < UDP_HEADER_SIZE + NTP_PACKET_SIZE ||
        udp_length > UDP_HEADER_SIZE + NTP_MAX_PACKET_SIZE ||
        offset + udp_length != payload_end)
        return false;

    *ip_offset = ipv6_offset;
    *udp_offset = offset;
    return true;
}

// Additional checks for the raw (hardware time stamped) NTP path. The reply is built by swapping the addresses of
// the request, so only well-formed unicast requests to this device are answered there. Everything else is handed
// to lwIP, which applies its own rules (broadcast requests, fragments, foreign addresses, ...).
static bool hardware_ntp_frame_is_acceptable(const uint8_t *frame, bool ipv4, size_t ip_offset, size_t udp_offset)
{
    // Ethernet: destination must be our unicast address (no broadcast / multicast), the source must be unicast
    // (the reply is sent to it)
    if ((frame[0] & 0x01) != 0 || (frame[6] & 0x01) != 0)
        return false;

    // UDP: source port 0 cannot be answered
    if (frame[udp_offset] == 0 && frame[udp_offset + 1] == 0)
        return false;

    const size_t udp_length = static_cast<size_t>((frame[udp_offset + 4] << 8) | frame[udp_offset + 5]);

    if (ipv4)
    {
        const uint8_t *source = frame + ip_offset + 12;
        const uint8_t *destination = frame + ip_offset + 16;

        // Destination must be the assigned IPv4 address (the reply uses it as its source address)
        uint32_t destination_be = 0;
        memcpy(&destination_be, destination, sizeof(destination_be));
        const uint32_t own_be = s_own_ipv4_address_be.load(std::memory_order_relaxed);
        if (own_be == 0 || destination_be != own_be)
            return false;

        // Source must be a plausible unicast address: not 0.0.0.0/8, 127.0.0.0/8, multicast, reserved or broadcast,
        // and not our own address (that cannot arrive from the wire)
        if (source[0] == 0 || source[0] == 127 || source[0] >= 224)
            return false;
        uint32_t source_be = 0;
        memcpy(&source_be, source, sizeof(source_be));
        if (source_be == own_be || source_be == s_own_ipv4_broadcast_be.load(std::memory_order_relaxed))
            return false;

        return udp_checksum_is_valid(source, destination, 4, frame + udp_offset, udp_length);
    }

    const uint8_t *source = frame + ip_offset + 8;
    const uint8_t *destination = frame + ip_offset + 24;
    static constexpr uint8_t unspecified[16] = {};
    static constexpr uint8_t loopback[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};

    // Destination must not be multicast (ff00::/8): the reply would use it as its source address
    if (destination[0] == 0xFF)
        return false;
    const uint32_t sequence = s_own_ipv6_sequence.load(std::memory_order_acquire);
    if ((sequence & 1U) != 0)
        return false;
    const uint32_t count = s_own_ipv6_count.load(std::memory_order_acquire);
    bool own_destination = false;
    for (uint32_t index = 0; index < count; ++index)
    {
        uint32_t address[4];
        for (size_t word = 0; word < 4; ++word)
            address[word] = s_own_ipv6_addresses[index][word].load(std::memory_order_relaxed);
        own_destination = own_destination || memcmp(destination, address, sizeof(address)) == 0;
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    if (!own_destination || sequence != s_own_ipv6_sequence.load(std::memory_order_relaxed))
        return false;
    // Source must be unicast: not multicast, unspecified or loopback
    if (source[0] == 0xFF || memcmp(source, unspecified, 16) == 0 || memcmp(source, loopback, 16) == 0)
        return false;

    // The UDP checksum is mandatory for IPv6
    if (frame[udp_offset + 6] == 0 && frame[udp_offset + 7] == 0)
        return false;
    return udp_checksum_is_valid(source, destination, 16, frame + udp_offset, udp_length);
}

static bool is_internal_ntp_ipv4_address(const struct in_addr &address)
{
    if (address.s_addr == htonl(INADDR_LOOPBACK))
        return true;

    const network_address_snapshot_t addresses = get_network_address_snapshot();
    struct in_addr assigned_address{};
    return addresses.ipv4[0] != '\0' && inet_pton(AF_INET, addresses.ipv4, &assigned_address) == 1 &&
           address.s_addr == assigned_address.s_addr;
}

static bool is_internal_ntp_ipv6_address(const struct in6_addr &address)
{
    struct in6_addr loopback_address{};
    if (inet_pton(AF_INET6, "::1", &loopback_address) == 1 &&
        memcmp(&address, &loopback_address, sizeof(address)) == 0)
        return true;

    const network_address_snapshot_t addresses = get_network_address_snapshot();
    struct in6_addr assigned_address{};
    return addresses.ipv6[0] != '\0' && inet_pton(AF_INET6, addresses.ipv6, &assigned_address) == 1 &&
           memcmp(&address, &assigned_address, sizeof(address)) == 0;
}

bool is_internal_ntp_client(const struct sockaddr_storage &address)
{
    if (address.ss_family == AF_INET)
        return is_internal_ntp_ipv4_address(reinterpret_cast<const struct sockaddr_in *>(&address)->sin_addr);
    if (address.ss_family == AF_INET6)
        return is_internal_ntp_ipv6_address(reinterpret_cast<const struct sockaddr_in6 *>(&address)->sin6_addr);
    return false;
}

// UDP checksum for an outgoing IPv6 datagram (the checksum field in udp must be 0)
static uint16_t ipv6_udp_checksum(const uint8_t *source, const uint8_t *destination, const uint8_t *udp, size_t udp_length)
{
    const uint32_t sum = ones_complement_add(udp_pseudo_header_sum(source, destination, 16, udp_length), udp, udp_length);
    const uint16_t checksum = static_cast<uint16_t>(~ones_complement_fold(sum));
    return checksum == 0 ? 0xFFFF : checksum;
}

static esp_err_t process_hardware_ntp_request(esp_eth_handle_t handle, uint8_t *frame, uint32_t length, void *netif, void *info)
{
    size_t ip_offset = 0;
    size_t udp_offset = 0;
    const eth_mac_time_t *rx_timestamp = static_cast<const eth_mac_time_t *>(info);
    if (!ntpServerEnabled || !is_ipv4_ntp_request(frame, length, &ip_offset, &udp_offset) || !timestamp_is_valid(rx_timestamp))
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    const eth_mac_time_t receive_timestamp = *rx_timestamp;
    const uint8_t *request = frame + udp_offset + UDP_HEADER_SIZE;
    const uint8_t version = (request[0] >> 3) & 0x07;
    const uint8_t mode = request[0] & 0x07;
    if (version < 3 || version > 4 || mode != 3)
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    const size_t request_length = static_cast<size_t>((frame[udp_offset + 4] << 8) | frame[udp_offset + 5]) - UDP_HEADER_SIZE;
    uint32_t authentication_key_id = 0;
    const ntp_auth_result_t authentication_result =
        ntpAuthenticationEnabled ? ntp_auth_verify_request(request, request_length, version, &authentication_key_id) : ntp_auth_result_t::unauthenticated;
    if (authentication_result != ntp_auth_result_t::unauthenticated && authentication_result != ntp_auth_result_t::valid)
    {
        if (mqttEnabled)
        {
            s_ntp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            if (version == 4 && authentication_result != ntp_auth_result_t::authentication_required)
                s_ntp_authenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            else
                s_ntp_unauthenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
        }
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }
    const bool authenticated_request = authentication_result == ntp_auth_result_t::valid;

    const uint32_t client_ip = (static_cast<uint32_t>(frame[ip_offset + 12]) << 24) |
                               (static_cast<uint32_t>(frame[ip_offset + 13]) << 16) |
                               (static_cast<uint32_t>(frame[ip_offset + 14]) << 8) |
                               frame[ip_offset + 15];
    const uint16_t client_port = static_cast<uint16_t>((frame[udp_offset] << 8) | frame[udp_offset + 1]);
    ntp_client_record_t client_record{};
    if (!ntp_cache_find(client_ip,
                        read_ntp_timestamp(request, 32) != read_ntp_timestamp(request, 40) ? read_ntp_timestamp(request, 24) : 0,
                        &client_record))
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    bool software_receive_time = false;
    const uint64_t receive_time =
        ntp_hardware_receive_time(receive_timestamp, udp_offset + UDP_HEADER_SIZE + request_length, software_receive_time);
    if (receive_time == 0)
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }
    if (mqttEnabled)
    {
        struct sockaddr_storage source_address{};
        auto *source_ipv4_address = reinterpret_cast<struct sockaddr_in *>(&source_address);
        source_ipv4_address->sin_family = AF_INET;
        source_ipv4_address->sin_port = htons(client_port);
        memcpy(&source_ipv4_address->sin_addr, frame + ip_offset + 12, sizeof(source_ipv4_address->sin_addr));
        s_ntp_valid_requests.fetch_add(1, std::memory_order_relaxed);
        if (authenticated_request)
            s_ntp_authenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
        else
            s_ntp_unauthenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
        mqtt_enqueue_ntp_request(source_address);
    }
    uint8_t reply[NTP_MAX_PACKET_SIZE] = {};
    const ntp_reply_status_t status = get_ntp_reply_status();
    if (mqttEnabled)
    {
        if (status.gnss_synchronized && status.pps_disciplined)
            s_ntp_responses_synchronized_and_disciplined.fetch_add(1, std::memory_order_relaxed);
        if (!status.gnss_synchronized)
            s_ntp_responses_gnss_unsynchronized.fetch_add(1, std::memory_order_relaxed);
        if (!status.pps_disciplined)
            s_ntp_responses_pps_undisciplined.fetch_add(1, std::memory_order_relaxed);
    }
    build_ntp_reply(request, reply, version, receive_time, status, software_receive_time);

    const uint64_t client_receive_timestamp =
        (static_cast<uint64_t>(request[32]) << 56) | (static_cast<uint64_t>(request[33]) << 48) |
        (static_cast<uint64_t>(request[34]) << 40) | (static_cast<uint64_t>(request[35]) << 32) |
        (static_cast<uint64_t>(request[36]) << 24) | (static_cast<uint64_t>(request[37]) << 16) |
        (static_cast<uint64_t>(request[38]) << 8) | request[39];
    const uint64_t client_origin_timestamp =
        (static_cast<uint64_t>(request[24]) << 56) | (static_cast<uint64_t>(request[25]) << 48) |
        (static_cast<uint64_t>(request[26]) << 40) | (static_cast<uint64_t>(request[27]) << 32) |
        (static_cast<uint64_t>(request[28]) << 24) | (static_cast<uint64_t>(request[29]) << 16) |
        (static_cast<uint64_t>(request[30]) << 8) | request[31];
    const uint64_t client_transmit_timestamp =
        (static_cast<uint64_t>(request[40]) << 56) | (static_cast<uint64_t>(request[41]) << 48) |
        (static_cast<uint64_t>(request[42]) << 40) | (static_cast<uint64_t>(request[43]) << 32) |
        (static_cast<uint64_t>(request[44]) << 24) | (static_cast<uint64_t>(request[45]) << 16) |
        (static_cast<uint64_t>(request[46]) << 8) | request[47];
    const uint64_t previous_t2 = client_record.prev_t2;
    const uint64_t previous_t3 = client_record.prev_t3;
    const bool interleaved_reply = previous_t2 != 0 &&
                                   client_receive_timestamp != client_transmit_timestamp &&
                                   client_origin_timestamp == previous_t2;
    if (interleaved_reply)
    {
        write_ntp_timestamp(reply, 24, client_receive_timestamp);
        write_ntp_timestamp(reply, 40, previous_t3);
    }

    uint8_t response_frame[RAW_NTP_FRAME_SIZE] = {};
    memcpy(response_frame, frame + 6, 6);
    memcpy(response_frame + 6, frame, 6);
    response_frame[12] = 0x08;
    response_frame[13] = 0x00;
    uint8_t *ip = response_frame + ETH_HEADER_SIZE;
    ip[0] = 0x45;
    ip[2] = 0;
    ip[3] = IPV4_HEADER_SIZE + UDP_HEADER_SIZE + NTP_PACKET_SIZE;
    ip[8] = 64;
    ip[9] = IPPROTO_UDP;
    memcpy(ip + 12, frame + ip_offset + 16, 4);
    memcpy(ip + 16, frame + ip_offset + 12, 4);
    const uint16_t checksum = internet_checksum(ip, IPV4_HEADER_SIZE);
    ip[10] = static_cast<uint8_t>(checksum >> 8);
    ip[11] = static_cast<uint8_t>(checksum);
    uint8_t *udp = ip + IPV4_HEADER_SIZE;
    udp[0] = 0;
    udp[1] = static_cast<uint8_t>(NTP_PORT);
    udp[2] = frame[udp_offset];
    udp[3] = frame[udp_offset + 1];
    udp[4] = 0;
    udp[5] = UDP_HEADER_SIZE + NTP_PACKET_SIZE;
    memcpy(udp + UDP_HEADER_SIZE, reply, NTP_PACKET_SIZE);

    uint64_t own_transmit_time = 0; // T3 as written into a basic mode response (compensated)
    uint64_t raw_transmit_time = 0; // clock reading before the transmit call
    uint64_t hardware_transmit_time = 0;
    esp_err_t result = ESP_ERR_INVALID_STATE;
    if (s_hardware_ntp_accepting.load(std::memory_order_acquire) &&
        s_hardware_ntp_transmit_mutex != nullptr)
    {
        if (xSemaphoreTake(s_hardware_ntp_transmit_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (ntpServerEnabled && s_hardware_ntp_accepting.load(std::memory_order_acquire))
            {
                for (uint32_t attempt = 0; ntpServerEnabled && attempt < HARDWARE_NTP_TRANSMIT_RETRY_COUNT; ++attempt)
                {
                    const int64_t transmit_tai_ns = get_disciplined_time_in_tai_ns();
                    raw_transmit_time = transmit_tai_ns > 0 ? ntp64_from_tai_ns(transmit_tai_ns) : 0;
                    if (raw_transmit_time == 0)
                    {
                        s_last_ntp_timing_drop_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                        break;
                    }
                    own_transmit_time = compensate_basic_t3(raw_transmit_time, transmit_tai_ns, false, authenticated_request);
                    if (!interleaved_reply)
                    {
                        write_ntp_timestamp(reply, 40, own_transmit_time);
                    }

                    size_t reply_length = NTP_PACKET_SIZE;
                    if (authenticated_request && !ntp_auth_append_response(reply, sizeof(reply), &reply_length, authentication_key_id))
                        break;
                    ip[2] = static_cast<uint8_t>((IPV4_HEADER_SIZE + UDP_HEADER_SIZE + reply_length) >> 8);
                    ip[3] = static_cast<uint8_t>(IPV4_HEADER_SIZE + UDP_HEADER_SIZE + reply_length);
                    ip[10] = 0;
                    ip[11] = 0;
                    const uint16_t refreshed_ip_checksum = internet_checksum(ip, IPV4_HEADER_SIZE);
                    ip[10] = static_cast<uint8_t>(refreshed_ip_checksum >> 8);
                    ip[11] = static_cast<uint8_t>(refreshed_ip_checksum);
                    udp[4] = static_cast<uint8_t>((UDP_HEADER_SIZE + reply_length) >> 8);
                    udp[5] = static_cast<uint8_t>(UDP_HEADER_SIZE + reply_length);
                    memcpy(udp + UDP_HEADER_SIZE, reply, reply_length);

                    result = transmit_with_hw_timestamp(handle, response_frame, ETH_HEADER_SIZE + IPV4_HEADER_SIZE + UDP_HEADER_SIZE + reply_length, &hardware_transmit_time);
                    if (result != ESP_ERR_NO_MEM)
                        break;
                    esp_rom_delay_us(HARDWARE_NTP_TRANSMIT_RETRY_DELAY_US);
                }
            }
            xSemaphoreGive(s_hardware_ntp_transmit_mutex);
        }
    }
    if (result == ESP_OK)
    {
        const uint64_t cached_transmit_time = NTP_HW_TX_TIMESTAMPS ? hardware_transmit_time : own_transmit_time;
        if (cached_transmit_time != 0)
            ntp_cache_update(client_ip, receive_time, cached_transmit_time);
        update_tx_delay_estimate(false, authenticated_request, raw_transmit_time, hardware_transmit_time);
        const int64_t response_us = esp_timer_get_time();
        if (cached_transmit_time != 0)
            s_last_hardware_ntp_response_us.store(response_us, std::memory_order_release);
        if (software_receive_time)
            s_last_ntp_software_reply_us.store(response_us, std::memory_order_relaxed);
        s_last_ntp_response_us.store(response_us, std::memory_order_relaxed);
        if (mqttEnabled)
        {
            s_ntp_responses.fetch_add(1, std::memory_order_relaxed);
        }
    }

    webui::note_ntp_client(AF_INET, frame + ip_offset + 12, status.stratum);
    release_hardware_ntp_request_buffer(frame);
    return result;
}

uint64_t read_ntp_timestamp(const uint8_t *packet, size_t offset)
{
    return (static_cast<uint64_t>(packet[offset]) << 56) |
           (static_cast<uint64_t>(packet[offset + 1]) << 48) |
           (static_cast<uint64_t>(packet[offset + 2]) << 40) |
           (static_cast<uint64_t>(packet[offset + 3]) << 32) |
           (static_cast<uint64_t>(packet[offset + 4]) << 24) |
           (static_cast<uint64_t>(packet[offset + 5]) << 16) |
           (static_cast<uint64_t>(packet[offset + 6]) << 8) |
           static_cast<uint64_t>(packet[offset + 7]);
}

static esp_err_t process_hardware_ipv6_ntp_request(esp_eth_handle_t handle, uint8_t *frame, uint32_t length, void *netif, void *info)
{
    size_t ip_offset = 0;
    size_t udp_offset = 0;
    const eth_mac_time_t *rx_timestamp = static_cast<const eth_mac_time_t *>(info);
    if (!ntpServerEnabled || !is_ipv6_ntp_request(frame, length, &ip_offset, &udp_offset) || !timestamp_is_valid(rx_timestamp))
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    const eth_mac_time_t receive_timestamp = *rx_timestamp;
    const uint8_t *request = frame + udp_offset + UDP_HEADER_SIZE;
    const uint8_t version = (request[0] >> 3) & 0x07;
    const uint8_t mode = request[0] & 0x07;
    if (version < 3 || version > 4 || mode != 3)
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    const size_t request_length = static_cast<size_t>((frame[udp_offset + 4] << 8) | frame[udp_offset + 5]) - UDP_HEADER_SIZE;
    uint32_t authentication_key_id = 0;
    const ntp_auth_result_t authentication_result =
        ntpAuthenticationEnabled ? ntp_auth_verify_request(request, request_length, version, &authentication_key_id) : ntp_auth_result_t::unauthenticated;
    if (authentication_result != ntp_auth_result_t::unauthenticated && authentication_result != ntp_auth_result_t::valid)
    {
        if (mqttEnabled)
        {
            s_ntp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            if (version == 4 && authentication_result != ntp_auth_result_t::authentication_required)
                s_ntp_authenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            else
                s_ntp_unauthenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
        }
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }
    const bool authenticated_request = authentication_result == ntp_auth_result_t::valid;

    struct in6_addr client_ip{};
    memcpy(&client_ip, frame + ip_offset + 8, sizeof(client_ip));
    const uint16_t client_port = static_cast<uint16_t>((frame[udp_offset] << 8) | frame[udp_offset + 1]);
    ntp_client_record_ipv6_t client_record{};
    if (!ntp_cache_find_ipv6(&client_ip,
                             read_ntp_timestamp(request, 32) != read_ntp_timestamp(request, 40) ? read_ntp_timestamp(request, 24) : 0,
                             &client_record))
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }

    bool software_receive_time = false;
    const uint64_t receive_time =
        ntp_hardware_receive_time(receive_timestamp, udp_offset + UDP_HEADER_SIZE + request_length, software_receive_time);
    if (receive_time == 0)
    {
        release_hardware_ntp_request_buffer(frame);
        return ESP_OK;
    }
    if (mqttEnabled)
    {
        struct sockaddr_storage source_address{};
        auto *source_ipv6_address = reinterpret_cast<struct sockaddr_in6 *>(&source_address);
        source_ipv6_address->sin6_family = AF_INET6;
        source_ipv6_address->sin6_port = htons(client_port);
        source_ipv6_address->sin6_scope_id = esp_netif_get_netif_impl_index(static_cast<esp_netif_t *>(netif));
        source_ipv6_address->sin6_addr = client_ip;
        s_ntp_valid_requests.fetch_add(1, std::memory_order_relaxed);
        if (authenticated_request)
            s_ntp_authenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
        else
            s_ntp_unauthenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
        mqtt_enqueue_ntp_request(source_address);
    }
    uint8_t reply[NTP_MAX_PACKET_SIZE] = {};
    const ntp_reply_status_t status = get_ntp_reply_status();
    if (mqttEnabled)
    {
        if (status.gnss_synchronized && status.pps_disciplined)
            s_ntp_responses_synchronized_and_disciplined.fetch_add(1, std::memory_order_relaxed);
        if (!status.gnss_synchronized)
            s_ntp_responses_gnss_unsynchronized.fetch_add(1, std::memory_order_relaxed);
        if (!status.pps_disciplined)
            s_ntp_responses_pps_undisciplined.fetch_add(1, std::memory_order_relaxed);
    }
    build_ntp_reply(request, reply, version, receive_time, status, software_receive_time);

    const uint64_t client_receive_timestamp = read_ntp_timestamp(request, 32);
    const uint64_t client_origin_timestamp = read_ntp_timestamp(request, 24);
    const uint64_t client_transmit_timestamp = read_ntp_timestamp(request, 40);
    const bool interleaved_reply = client_record.prev_t2 != 0 &&
                                   client_receive_timestamp != client_transmit_timestamp &&
                                   client_origin_timestamp == client_record.prev_t2;
    if (interleaved_reply)
    {
        write_ntp_timestamp(reply, 24, client_receive_timestamp);
        write_ntp_timestamp(reply, 40, client_record.prev_t3);
    }

    uint8_t response_frame[RAW_IPV6_NTP_FRAME_SIZE] = {};
    memcpy(response_frame, frame + 6, 6);
    memcpy(response_frame + 6, frame, 6);
    response_frame[12] = 0x86;
    response_frame[13] = 0xDD;
    uint8_t *ip = response_frame + ETH_HEADER_SIZE;
    ip[0] = 0x60;
    ip[5] = UDP_HEADER_SIZE + NTP_PACKET_SIZE;
    ip[6] = IPPROTO_UDP;
    ip[7] = 64;
    memcpy(ip + 8, frame + ip_offset + 24, 16);
    memcpy(ip + 24, frame + ip_offset + 8, 16);
    uint8_t *udp = ip + IPV6_HEADER_SIZE;
    udp[1] = static_cast<uint8_t>(NTP_PORT);
    udp[2] = frame[udp_offset];
    udp[3] = frame[udp_offset + 1];
    udp[5] = UDP_HEADER_SIZE + NTP_PACKET_SIZE;
    memcpy(udp + UDP_HEADER_SIZE, reply, NTP_PACKET_SIZE);
    const uint16_t checksum = ipv6_udp_checksum(ip + 8, ip + 24, udp, UDP_HEADER_SIZE + NTP_PACKET_SIZE);
    udp[6] = static_cast<uint8_t>(checksum >> 8);
    udp[7] = static_cast<uint8_t>(checksum);

    uint64_t own_transmit_time = 0; // T3 as written into a basic mode response (compensated)
    uint64_t raw_transmit_time = 0; // clock reading before the transmit call
    uint64_t hardware_transmit_time = 0;
    esp_err_t result = ESP_ERR_INVALID_STATE;
    if (s_hardware_ntp_accepting.load(std::memory_order_acquire) && s_hardware_ntp_transmit_mutex != nullptr &&
        xSemaphoreTake(s_hardware_ntp_transmit_mutex, portMAX_DELAY) == pdTRUE)
    {
        if (ntpServerEnabled && s_hardware_ntp_accepting.load(std::memory_order_acquire))
        {
            for (uint32_t attempt = 0; ntpServerEnabled && attempt < HARDWARE_NTP_TRANSMIT_RETRY_COUNT; ++attempt)
            {
                const int64_t transmit_tai_ns = get_disciplined_time_in_tai_ns();
                raw_transmit_time = transmit_tai_ns > 0 ? ntp64_from_tai_ns(transmit_tai_ns) : 0;
                if (raw_transmit_time == 0)
                {
                    s_last_ntp_timing_drop_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                    break;
                }
                own_transmit_time = compensate_basic_t3(raw_transmit_time, transmit_tai_ns, true, authenticated_request);
                if (!interleaved_reply)
                {
                    write_ntp_timestamp(reply, 40, own_transmit_time);
                }
                size_t reply_length = NTP_PACKET_SIZE;
                if (authenticated_request && !ntp_auth_append_response(reply, sizeof(reply), &reply_length, authentication_key_id))
                    break;
                ip[4] = static_cast<uint8_t>((UDP_HEADER_SIZE + reply_length) >> 8);
                ip[5] = static_cast<uint8_t>(UDP_HEADER_SIZE + reply_length);
                udp[4] = static_cast<uint8_t>((UDP_HEADER_SIZE + reply_length) >> 8);
                udp[5] = static_cast<uint8_t>(UDP_HEADER_SIZE + reply_length);
                memcpy(udp + UDP_HEADER_SIZE, reply, reply_length);
                udp[6] = 0;
                udp[7] = 0;
                const uint16_t refreshed_checksum = ipv6_udp_checksum(ip + 8, ip + 24, udp, UDP_HEADER_SIZE + reply_length);
                udp[6] = static_cast<uint8_t>(refreshed_checksum >> 8);
                udp[7] = static_cast<uint8_t>(refreshed_checksum);
                result = transmit_with_hw_timestamp(handle, response_frame, ETH_HEADER_SIZE + IPV6_HEADER_SIZE + UDP_HEADER_SIZE + reply_length, &hardware_transmit_time);
                if (result != ESP_ERR_NO_MEM)
                    break;
                esp_rom_delay_us(HARDWARE_NTP_TRANSMIT_RETRY_DELAY_US);
            }
        }
        xSemaphoreGive(s_hardware_ntp_transmit_mutex);
    }
    if (result == ESP_OK)
    {
        const uint64_t cached_transmit_time = NTP_HW_TX_TIMESTAMPS ? hardware_transmit_time : own_transmit_time;
        if (cached_transmit_time != 0)
            ntp_cache_update_ipv6(&client_ip, receive_time, cached_transmit_time);
        update_tx_delay_estimate(true, authenticated_request, raw_transmit_time, hardware_transmit_time);
        const int64_t response_us = esp_timer_get_time();
        if (cached_transmit_time != 0)
            s_last_hardware_ntp_response_us.store(response_us, std::memory_order_release);
        if (software_receive_time)
            s_last_ntp_software_reply_us.store(response_us, std::memory_order_relaxed);
        s_last_ntp_response_us.store(response_us, std::memory_order_relaxed);
        if (mqttEnabled)
        {
            s_ntp_responses.fetch_add(1, std::memory_order_relaxed);
        }
    }

    webui::note_ntp_client(AF_INET6, &client_ip, status.stratum);
    release_hardware_ntp_request_buffer(frame);
    return result;
}

// True while an enabled service is serving from holdover; drives the [H] status indicator.
bool time_service_holdover_active()
{
    if (ntpServerEnabled && get_ntp_reply_status().holdover)
        return true;
    return (ptpL2ServerEnabled && ptp_time_qualified(ptpL2HoldoverDurationUs) &&
            get_timing_reference_status(ptpL2HoldoverDurationUs).holdover) ||
           (ptpL3ServerEnabled && ptp_time_qualified(ptpL3UdpHoldoverDurationUs) &&
            get_timing_reference_status(ptpL3UdpHoldoverDurationUs).holdover);
}

esp_err_t ntp_ethernet_input(esp_eth_handle_t handle, uint8_t *frame, uint32_t length, void *netif, void *info)
{
    s_ethernet_rx_frames.fetch_add(1, std::memory_order_relaxed);
    if (ptpL2ServerEnabled && ptp_l2_receive_frame(frame, length, static_cast<const eth_mac_time_t *>(info)))
    {
        free(frame);
        return ESP_OK;
    }
    if (ptpL3ServerEnabled && ptp_l3_udp_receive_frame(frame, length, static_cast<const eth_mac_time_t *>(info)))
    {
        free(frame);
        return ESP_OK;
    }
    // L2-only operation has no lwIP interface; release all non-PTP traffic here.
    if (netif == nullptr)
    {
        free(frame);
        return ESP_OK;
    }
    if (!ntpServerEnabled)
        return esp_netif_receive(static_cast<esp_netif_t *>(netif), frame, length, nullptr);
    size_t ip_offset = 0;
    size_t udp_offset = 0;
    const eth_mac_time_t *rx_timestamp = static_cast<const eth_mac_time_t *>(info);
    const bool ipv4_request = is_ipv4_ntp_request(frame, length, &ip_offset, &udp_offset);
    const bool ipv6_request = !ipv4_request && is_ipv6_ntp_request(frame, length, &ip_offset, &udp_offset);
    if ((!ipv4_request && !ipv6_request) || (ipv4_request && !IPV4_ENABLED) || (ipv6_request && !IPV6_ENABLED))
        return esp_netif_receive(static_cast<esp_netif_t *>(netif), frame, length, nullptr);
    const uint8_t *request = frame + udp_offset + UDP_HEADER_SIZE;
    const uint8_t version = (request[0] >> 3) & 0x07;
    const uint8_t mode = request[0] & 0x07;
    if (version < 3 || version > 4 || mode != 3)
    {
        return esp_netif_receive(static_cast<esp_netif_t *>(netif), frame, length, nullptr);
    }

    // Broadcast / multicast, foreign destination addresses, invalid sources and bad checksums: leave it to lwIP
    if (!hardware_ntp_frame_is_acceptable(frame, ipv4_request, ip_offset, udp_offset))
        return esp_netif_receive(static_cast<esp_netif_t *>(netif), frame, length, nullptr);

    // Requests of this device to itself (loopback, own address) never arrive through the EMAC, they take the lwIP
    // loopback path to ntp_server_task. Therefore no address lookup is needed here (this runs for every NTP frame).
    if (!s_ntp_external_responses_enabled.load(std::memory_order_acquire))
    {
        free(frame);
        return ESP_OK;
    }

    if (!timestamp_is_valid(rx_timestamp))
    {
        record_ntp_input(esp_timer_get_time());
        free(frame);
        return ESP_OK;
    }

    if (mqttEnabled)
    {
        s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
    }
    if (!admit_ntp_request())
    {
        free(frame);
        return ESP_OK;
    }
    const eth_mac_time_t receive_timestamp = *rx_timestamp;
    if (!s_hardware_ntp_accepting.load(std::memory_order_acquire) || s_hardware_ntp_request_queue == nullptr ||
        s_hardware_ntp_request_buffer_queue == nullptr)
    {
        free(frame);
    }
    else
    {
        uint8_t *request_buffer = nullptr;
        if (length > HARDWARE_NTP_REQUEST_BUFFER_SIZE)
        {
            free(frame);
            return ESP_OK;
        }
        if (xQueueReceive(s_hardware_ntp_request_buffer_queue, &request_buffer, 0) != pdTRUE)
        {
            record_ntp_load_shedding(esp_timer_get_time());
            free(frame);
            return ESP_OK;
        }
        memcpy(request_buffer, frame, length);
        free(frame);

        const hardware_ntp_request_t ntp_request{handle, request_buffer, length, static_cast<esp_netif_t *>(netif), receive_timestamp};
        if (xQueueSend(s_hardware_ntp_request_queue, &ntp_request, 0) != pdTRUE)
        {
            record_ntp_load_shedding(esp_timer_get_time());
            release_hardware_ntp_request_buffer(request_buffer);
        }
    }
    return ESP_OK;
}

void ntp_cache_purge_task(void *parameter)
{
    (void)parameter;
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(60000));
        ntp_cache_purge_expired();

        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(NTP_Cache_Purge);
    }
}

// Handles NTP requests from IPv4 sources using Ethernet hardware timestamps to provide high-precision, GNSS-disciplined time responses.
// If the hardware timestamp is not available or valid, the request will be handled by the standard NTP server (ntp_server_task).
void hardware_ntp_server_task(void *parameter)
{
    (void)parameter;
    hardware_ntp_request_t ntp_request{};
    for (;;)
    {
        if (xQueueReceive(s_hardware_ntp_request_queue, &ntp_request, portMAX_DELAY) == pdTRUE)
        {
            if (!ntpServerEnabled)
                release_hardware_ntp_request_buffer(ntp_request.frame);
            else if (ntp_request.frame[12] == 0x86 && ntp_request.frame[13] == 0xDD && IPV6_ENABLED)
                process_hardware_ipv6_ntp_request(ntp_request.handle, ntp_request.frame, ntp_request.length,
                                                  ntp_request.netif, &ntp_request.rx_timestamp);
            else if (IPV4_ENABLED)
                process_hardware_ntp_request(ntp_request.handle, ntp_request.frame, ntp_request.length,
                                             ntp_request.netif, &ntp_request.rx_timestamp);
            else
                release_hardware_ntp_request_buffer(ntp_request.frame);
            if (calculateStackSizesEnabled)
                report_current_task_stack_usage(Hardware_NTP_Server);
        }
    }
}

void finish_ntp_request_rate_second()
{
    if (mqttEnabled)
    {
        const uint32_t requests_this_second = s_ntp_requests_this_second.exchange(0, std::memory_order_relaxed);
        webui::note_ntp_rate(requests_this_second);
        uint32_t most_requests_per_second = s_ntp_most_requests_per_second.load(std::memory_order_relaxed);
        while (most_requests_per_second < requests_this_second &&
               !s_ntp_most_requests_per_second.compare_exchange_weak(most_requests_per_second, requests_this_second,
                                                                     std::memory_order_relaxed, std::memory_order_relaxed))
        {
        }
    }
    else
    {
        webui::finish_ntp_sample_second();
    }
}
