// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP shared state, message building and transmit helpers used by the L2 and L3 services.
#pragma once

#include "ESP32TimeServerSettings.h"
#include "custom/ptp_followers.h"
#include "custom/ptp_l2_protocol.h"
#include "esp_eth_clock.h"
#include "custom/core/sync_state.h"
#include "freertos/FreeRTOS.h"

extern std::atomic<bool> s_ptp_clock_ready;
extern std::atomic<uint32_t> s_ptp_clock_generation;
extern std::atomic<uint8_t> s_ptp_service_active;
extern portMUX_TYPE s_ptp_followers_mux;
// Sized for every PTP service the firmware can select at startup: L2 plus L3 UDP on IPv4 and IPv6.
static constexpr size_t PTP_FOLLOWER_CAPACITY = ptpL2FollowerCapacity + ptpL3UdpFollowerCapacity * 2;

extern ptp::FollowerTable<PTP_FOLLOWER_CAPACITY, MQTT_PTP_CLIENT_REPORT_LIMIT> s_ptp_followers;
void ptp_invalidate_service();

static constexpr int64_t MAX_HOLDOVER_DURATION_US = 3600LL * 1000000LL;
extern uint8_t s_ptp_source_mac[6];
extern uint8_t s_ptp_identity[8];
extern std::atomic<uint32_t> s_ptp_queue_drops;
extern std::atomic<uint32_t> s_ptp_tx_timestamp_misses;
extern std::atomic<uint32_t> s_ptp_delay_responses;
extern std::atomic<uint32_t> s_ptp_valid_requests;
extern std::atomic<uint32_t> s_ptp_invalid_requests;
extern std::atomic<uint32_t> s_ptp_authentication_rejections;
extern std::atomic<uint32_t> s_ptp_rx_timestamp_misses;
void ptp_write_u16(uint8_t *destination, uint16_t value);

bool ptp_write_timestamp(uint8_t *destination, const eth_mac_time_t &timestamp);

void ptp_write_sync_origin(uint8_t *destination);

class ptp_clock_lock_t
{
public:
    ptp_clock_lock_t() : locked(xSemaphoreTake(s_time_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {}
    ~ptp_clock_lock_t()
    {
        if (locked)
            xSemaphoreGive(s_time_mutex);
    }
    ptp_clock_lock_t(const ptp_clock_lock_t &) = delete;
    ptp_clock_lock_t &operator=(const ptp_clock_lock_t &) = delete;
    const bool locked;
};

bool ptp_time_qualified(int64_t holdover_duration_us);

bool ptp_any_transport_time_qualified();

void ptp_build_message(uint8_t *message, uint8_t type, uint16_t sequence, uint16_t message_size,
                              uint8_t domain, int8_t sync_interval, int8_t announce_interval,
                              const ptp::MasterDataset &dataset, bool authenticated);

bool ptp_transmit_raw(uint8_t *frame, uint32_t frame_size, eth_mac_time_t *timestamp,
                             bool (*policy_current)() = nullptr);
