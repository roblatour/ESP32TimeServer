// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Hardware-timestamped NTP fast path: frame validation, admission, reply building and transmit.
#pragma once

#include <atomic>
#include "custom/ntp_auth.h"
#include "custom/ntp_cache.h"
#include "custom/native_ote.h"
#include "esp_eth_clock.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_netif.h"

extern uint32_t NTP_Requests_Per_Second_Load_Shedding_Threshold;
static constexpr uint32_t NTP_ADMISSION_BURST_REQUESTS = 8;
static constexpr uint16_t NTP_PORT = 123;
static constexpr size_t NTP_PACKET_SIZE = 48;
static constexpr size_t NTP_MAX_PACKET_SIZE = NTP_PACKET_SIZE + NTP_AUTH_TRAILER_SIZE;
// NTP_PRECISION_EXPONENT is defined after the local timebase (it follows its resolution)
static constexpr uint32_t NTP_ROOT_DISPERSION = 2; // NTP short format, 1/65536 s per unit: 2 = 30.5 us (served at stratum 1 with active PPS only)

extern std::atomic<int64_t> s_last_ntp_timing_drop_us;
extern std::atomic<int64_t> s_last_ntp_software_reply_us;
extern std::atomic<bool> s_hardware_ntp_accepting;
extern std::atomic<bool> s_ntp_external_responses_enabled;
extern std::atomic<int64_t> s_last_hardware_ntp_response_us;
extern std::atomic<int64_t> s_last_ntp_input_us;
extern std::atomic<int64_t> s_first_ntp_input_us;
extern std::atomic<int64_t> s_last_ntp_response_us;
extern std::atomic<int64_t> s_last_load_shedding_us;
extern std::atomic<uint32_t> s_ntp_input_count;
extern std::atomic<bool> s_ntp_shed_during_period;
extern SemaphoreHandle_t s_hardware_ntp_transmit_mutex;
bool ntp_load_shedding_active();

bool admit_ntp_request();

bool format_socket_address(const struct sockaddr_storage &address, char *buffer, size_t buffer_size);

extern std::atomic<uint32_t> s_ntp_requests_this_second;
extern std::atomic<uint32_t> s_ntp_valid_requests;
extern std::atomic<uint32_t> s_ntp_invalid_requests;
extern std::atomic<uint32_t> s_ntp_authenticated_valid_requests;
extern std::atomic<uint32_t> s_ntp_authenticated_invalid_requests;
extern std::atomic<uint32_t> s_ntp_unauthenticated_valid_requests;
extern std::atomic<uint32_t> s_ntp_unauthenticated_invalid_requests;
extern std::atomic<uint32_t> s_ntp_responses;
extern std::atomic<uint32_t> s_ntp_responses_synchronized_and_disciplined;
extern std::atomic<uint32_t> s_ntp_responses_gnss_unsynchronized;
extern std::atomic<uint32_t> s_ntp_responses_pps_undisciplined;
uint64_t get_disciplined_time_in_ntp64_format();

uint64_t get_current_time_in_ntp64_format();

void write_ntp_timestamp(uint8_t *reply, size_t offset, uint64_t timestamp);

struct ntp_reply_status_t
{
    uint8_t leap_indicator = 3;
    uint8_t stratum = 16;
    const char *reference_id = "INIT";
    bool reference_time_valid = false;
    bool gnss_synchronized = false;
    bool pps_disciplined = false;
    bool holdover = false;
    uint32_t root_dispersion = NTP_ROOT_DISPERSION;
};

ntp_reply_status_t get_timing_reference_status(int64_t holdover_duration_us, const char **reason = nullptr,
                                                      bool ntp_software_timestamps = false);

void log_timing_state_transition(const char *transport, int64_t holdover_duration_us, int8_t &previous_state,
                                        bool ntp_software_timestamps = false);

ntp_reply_status_t get_ntp_reply_status();

bool gnss_timing_currently_valid();

void build_ntp_reply(const uint8_t *request, uint8_t *reply, uint8_t version, uint64_t receive_time,
                            const ntp_reply_status_t &status, bool software_receive_time = false);

static constexpr size_t HARDWARE_NTP_REQUEST_BUFFER_COUNT = 64; // Do not increase this value, larger pools caused unacceptable internal/DMA-memory pressure
static constexpr size_t HARDWARE_NTP_REQUEST_QUEUE_DEPTH = HARDWARE_NTP_REQUEST_BUFFER_COUNT;
struct hardware_ntp_request_t
{
    esp_eth_handle_t handle;
    uint8_t *frame;
    uint32_t length;
    esp_netif_t *netif;
    eth_mac_time_t rx_timestamp;
};

extern QueueHandle_t s_hardware_ntp_request_queue;
extern QueueHandle_t s_hardware_ntp_request_buffer_queue;
extern TaskHandle_t s_ntp_cache_purge_task_handle;
extern TaskHandle_t s_hardware_ntp_server_task_handle;
bool initialize_hardware_ntp_request_buffers();

void deinitialize_hardware_ntp_server();

int64_t tai_ns_from_hardware_timestamp(const eth_mac_time_t &timestamp);

bool timestamp_is_valid(const eth_mac_time_t *timestamp);

#ifndef NTP_HW_TX_TIMESTAMPS
// Set to 0 to send NTP responses without requesting a hardware TX time stamp from the EMAC.
#define NTP_HW_TX_TIMESTAMPS 1

#endif
extern std::atomic<bool> s_hw_tx_timestamp_recovery_requested;
void record_hw_tx_timestamp_result(bool valid);

// ---- Transmit time compensation for basic mode responses ----
// In basic mode T3 has to be written into the packet before it is sent, so it is read from the model clock just
// before the transmit call. The real transmit instant is later by the time needed for the rest of the packet
// (checksum, MAC with authentication) and the EMAC DMA. The hardware TX time stamp of every response measures this
// delay; its running mean is added to the T3 of later basic mode responses. Separate estimates are kept for
// IPv4 / IPv6 and with / without authentication, because these paths take different times.
// Interleaved responses are not affected (their T3 is the hardware TX time stamp itself).
// 1 = compensate, 0 = T3 is the clock reading before the transmit call (previous behaviour)
#define NTP_BASIC_T3_TX_COMPENSATION 1

#if NTP_BASIC_T3_TX_COMPENSATION && NTP_HW_TX_TIMESTAMPS
struct tx_delay_estimate_t
{
    std::atomic<int32_t> delay_ns{0}; // running mean of hardware TX time - software T3
    std::atomic<uint32_t> samples{0};
};

extern tx_delay_estimate_t s_tx_delay[2][2];
#endif
bool is_internal_ntp_client(const struct sockaddr_storage &address);

uint64_t read_ntp_timestamp(const uint8_t *packet, size_t offset);

bool time_service_holdover_active();

esp_err_t ntp_ethernet_input(esp_eth_handle_t handle, uint8_t *frame, uint32_t length, void *netif, void *info);

void ntp_cache_purge_task(void *parameter);

void hardware_ntp_server_task(void *parameter);

void finish_ntp_request_rate_second();
