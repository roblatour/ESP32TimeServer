// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP shared state, message building and transmit helpers used by the L2 and L3 services.
#include "custom/ptp/ptp_common.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/net/ethernet.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/timing/clock_model.h"
#include "custom/webui/timing_settings.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

std::atomic<bool> s_ptp_clock_ready{false};

std::atomic<uint32_t> s_ptp_clock_generation{0};

std::atomic<uint8_t> s_ptp_service_active{0}; // bit 0: L2; bit 1: UDP (either family)

portMUX_TYPE s_ptp_followers_mux = portMUX_INITIALIZER_UNLOCKED;

ptp::FollowerTable<PTP_FOLLOWER_CAPACITY, MQTT_PTP_CLIENT_REPORT_LIMIT> s_ptp_followers(ptpL2FollowerTimeoutSeconds * 1000000LL);

static void ptp_clear_followers()
{
    portENTER_CRITICAL(&s_ptp_followers_mux);
    s_ptp_followers.clear();
    portEXIT_CRITICAL(&s_ptp_followers_mux);
}

void ptp_invalidate_service()
{
    s_ptp_clock_generation.fetch_add(2, std::memory_order_acq_rel);
    s_ptp_service_active.store(false, std::memory_order_release);
    ptp_clear_followers();
}

static_assert(MAX_HOLDOVER_DURATION_US - Gnss_Validity_Timeout_Us == webui::ntp_holdover_limit_us);

static_assert(MAX_HOLDOVER_DURATION_US - Gnss_Validity_Timeout_Us == webui::ptp_l2_holdover_limit_us);

// Longest holdover of the selected PTP services; set once at startup before the PTP services start.

uint8_t s_ptp_source_mac[6]{};

uint8_t s_ptp_identity[8]{};

std::atomic<uint32_t> s_ptp_queue_drops{0};

std::atomic<uint32_t> s_ptp_tx_timestamp_misses{0};

std::atomic<uint32_t> s_ptp_delay_responses{0};

std::atomic<uint32_t> s_ptp_valid_requests{0};

std::atomic<uint32_t> s_ptp_invalid_requests{0};

std::atomic<uint32_t> s_ptp_authentication_rejections{0};

std::atomic<uint32_t> s_ptp_rx_timestamp_misses{0};

void ptp_write_u16(uint8_t *destination, uint16_t value)
{
    destination[0] = static_cast<uint8_t>(value >> 8);
    destination[1] = static_cast<uint8_t>(value);
}

bool ptp_write_timestamp(uint8_t *destination, const eth_mac_time_t &timestamp)
{
    if (!s_leap_state.read().fresh(esp_timer_get_time()))
        return false;
    if (!timestamp_is_valid(&timestamp))
        return false;
    const int64_t unix_ns = tai_ns_from_hardware_timestamp(timestamp);
    if (unix_ns <= 0)
        return false;
    const uint64_t seconds = static_cast<uint64_t>(unix_ns / 1000000000LL);
    const uint32_t nanoseconds = static_cast<uint32_t>(unix_ns % 1000000000LL);
    for (size_t i = 0; i < 6; ++i)
        destination[i] = static_cast<uint8_t>(seconds >> (8 * (5 - i)));
    for (size_t i = 0; i < 4; ++i)
        destination[6 + i] = static_cast<uint8_t>(nanoseconds >> (8 * (3 - i)));
    return true;
}

// Two-step Sync originTimestamp: IEEE 1588 permits an approximate value, and some followers (Windows W32Time) use a
// zero placeholder as a real sample. Follow_Up still carries the precise egress timestamp.
void ptp_write_sync_origin(uint8_t *destination)
{
    timespec raw{};
    if (clock_gettime(CLOCK_PTP_SYSTEM, &raw) != 0 || raw.tv_sec < 0)
        return;
    eth_mac_time_t now{};
    now.seconds = static_cast<uint32_t>(raw.tv_sec);
    now.nanoseconds = static_cast<uint32_t>(raw.tv_nsec);
    ptp_write_timestamp(destination, now);
}

// Each PTP transport passes its own holdover limit. Holdover keeps the PHC on its learned rate (PTP servo
// holdover); service stops when that transport's limit expires or any other qualification is lost.
bool ptp_time_qualified(int64_t holdover_duration_us)
{
    const ntp_reply_status_t status = get_timing_reference_status(holdover_duration_us);
    if (!s_leap_state.read().fresh(esp_timer_get_time()) ||
        s_timescale_requalification_required.load(std::memory_order_acquire) ||
        !s_ethernet_connected.load(std::memory_order_acquire) ||
        !s_ptp_clock_ready.load(std::memory_order_acquire) ||
        s_ethernet_recovery_in_progress.load(std::memory_order_acquire) ||
        status.stratum != 1)
        return false;

    return s_model_valid.load(std::memory_order_acquire) &&
           s_model_rate_valid.load(std::memory_order_acquire) &&
           s_ptp_comp_valid.load(std::memory_order_acquire);
}

// True while at least one enabled PTP transport may serve under its own holdover limit.
bool ptp_any_transport_time_qualified()
{
    return (ptpL2ServerEnabled && ptp_time_qualified(ptpL2HoldoverDurationUs)) ||
           (ptpL3ServerEnabled && ptp_time_qualified(ptpL3UdpHoldoverDurationUs));
}

void ptp_build_message(uint8_t *message, uint8_t type, uint16_t sequence, uint16_t message_size,
                              uint8_t domain, int8_t sync_interval, int8_t announce_interval,
                              const ptp::MasterDataset &dataset, bool authenticated)
{
    memset(message, 0, message_size);
    message[0] = type;
    message[1] = authenticated ? 0x12 : 0x02;
    ptp_write_u16(message + 2, message_size);
    message[4] = domain;
    if (type == 0)
        message[6] = 0x02;
    if (type == 11)
    {
        // Locked and holdover use the same quality (default class 248, accuracy and variance unknown): no
        // calibrated locked-state claim exists, so holdover never advertises better than the PHC estimate
        // supports and the BMCA dataset does not change when holdover starts or ends.
        message[47] = dataset.priority1;
        message[48] = dataset.clock_class;
        message[49] = dataset.clock_accuracy;
        ptp_write_u16(message + 50, dataset.variance);
        message[52] = dataset.priority2;
        memcpy(message + 53, dataset.identity, sizeof(dataset.identity));
        message[63] = 0x20; // GPS; traceability flags remain clear pending physical verification.
        const auto leap = s_leap_state.read();
        const int64_t tai = static_cast<int64_t>(time(nullptr));
        if (leap.fresh(esp_timer_get_time()))
        {
            message[7] = static_cast<uint8_t>(0x0c | leap.leap_indicator(tai));
            ptp_write_u16(message + 44, static_cast<uint16_t>(leap.utc_offset(tai)));
        }
    }
    memcpy(message + 20, s_ptp_identity, 8);
    ptp_write_u16(message + 28, 1);
    ptp_write_u16(message + 30, sequence);
    message[32] = authenticated || type == 0 ? 0 : type == 8 ? 2
                                               : type == 9   ? 3
                                                             : 5;
    message[33] = type == 0 || type == 8 ? sync_interval : type == 11 ? announce_interval
                                                                      : 0x7f;
}

bool ptp_transmit_raw(uint8_t *frame, uint32_t frame_size, eth_mac_time_t *timestamp,
                             bool (*policy_current)())
{
    if (!s_ethernet_connected.load(std::memory_order_acquire) ||
        !s_ptp_clock_ready.load(std::memory_order_acquire) ||
        s_ethernet_recovery_in_progress.load(std::memory_order_acquire))
        return false;
    if (xSemaphoreTake(s_hardware_ntp_transmit_mutex, pdMS_TO_TICKS(20)) != pdTRUE)
        return false;
    const bool ready = s_ptp_clock_ready.load(std::memory_order_acquire) &&
                       !s_ethernet_recovery_in_progress.load(std::memory_order_acquire) &&
                       (policy_current == nullptr || policy_current());
    const esp_err_t result = ready
                                 ? esp_eth_transmit_ctrl_vargs(s_eth_handle, timestamp, 2, frame, frame_size)
                                 : ESP_ERR_INVALID_STATE;
    xSemaphoreGive(s_hardware_ntp_transmit_mutex);
    if (result != ESP_OK)
        TIMING_LOGW(TAG, "PTP transmit failed: %s", esp_err_to_name(result));
    return result == ESP_OK;
}
