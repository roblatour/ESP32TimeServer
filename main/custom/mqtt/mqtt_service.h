// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT client lifecycle, NTP request telemetry and publishing.
#pragma once

#include "ESP32TimeServerSettings.h"
#include "custom/ptp_followers.h"
#include "custom/mqtt_runtime_settings.h"
#include "mqtt_client.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// The report buffer is sized from the client limits in ESP32TimeServerSettings.h. The host regression suite
// builds a worst-case report (every counter at its maximum, every NTP client IPv6, every PTP MAC) and fails if
// it does not fit, so new report fields that outgrow MQTT_REPORT_BASE_BYTES are caught there.
static constexpr size_t MQTT_REPORT_BASE_BYTES = 2304;     // excludes NTP and PTP client lists

static constexpr size_t MQTT_NTP_CLIENT_RECORD_BYTES = 82; // ,{"address":"<45-character IPv6>","requests":4294967295}
// Live reporting can enable either client list, so retain capacity for both.
static constexpr bool MQTT_NTP_CLIENTS_REPORTED = true;

static constexpr size_t MQTT_NTP_CLIENT_LIMIT = MQTT_NTP_CLIENTS_REPORTED ? MQTT_NTP_CLIENT_REPORT_LIMIT : 1;
static constexpr size_t MQTT_PTP_REPORT_BYTES = ptp::follower_report_capacity(MQTT_PTP_CLIENT_REPORT_LIMIT);
static constexpr size_t MQTT_REPORT_BUFFER_SIZE = MQTT_REPORT_BASE_BYTES +
                                                  (MQTT_NTP_CLIENTS_REPORTED ? MQTT_NTP_CLIENT_REPORT_LIMIT * MQTT_NTP_CLIENT_RECORD_BYTES : 0) +
                                                  MQTT_PTP_REPORT_BYTES + 1;

static constexpr uint32_t MQTT_QUEUED_PUBLISH_DELAY_MS = 50;
struct mqtt_client_request_t
{
    sa_family_t address_family = AF_UNSPEC;
    uint8_t address[sizeof(struct in6_addr)] = {};
    uint32_t requests = 0;
};

extern SemaphoreHandle_t s_mqtt_stats_mutex;
extern QueueHandle_t s_mqtt_ntp_event_queue;
extern esp_mqtt_client_handle_t s_mqtt_client;
extern std::atomic<bool> s_mqtt_setup_failed;
extern std::atomic<bool> s_mqtt_connected;
extern std::atomic<bool> s_mqtt_has_connected;
extern std::atomic<int64_t> s_mqtt_disconnected_since_us;
extern std::atomic<int> s_mqtt_restart_publish_id;
extern std::atomic<bool> s_mqtt_restart_publish_completed;
extern std::atomic<uint32_t> s_pps_pulses;
extern std::atomic<uint32_t> s_ntp_telemetry_events_dropped;
extern std::atomic<uint8_t> s_satellite_count;
extern std::atomic<uint8_t> s_satellite_min;
extern std::atomic<uint8_t> s_satellite_max;
void mqtt_note_satellite_count(uint8_t satellites);

extern std::atomic<int64_t> s_eth_link_connected_us;
extern std::atomic<int64_t> s_eth_link_up_total_us;
extern std::atomic<bool> s_mqtt_client_table_overflown;
extern size_t s_mqtt_client_count;
extern int64_t s_mqtt_last_link_up_us;
extern SemaphoreHandle_t s_mqtt_report_mutex;
extern mqtt_client_request_t s_mqtt_clients[MQTT_NTP_CLIENT_LIMIT];
extern std::atomic<uint32_t> s_ntp_most_requests_per_second;
extern char s_mqtt_report_topic[128];
extern bool s_mqtt_report_retain;
extern mqtt_runtime::Settings s_mqtt_settings;
bool mqtt_runtime_snapshot(mqtt_runtime::Settings &out);

bool mqtt_policy_current();

void format_time_to_ISO8601(time_t value, char *output, size_t output_size);

void mqtt_enqueue_ntp_request(const struct sockaddr_storage &source_address);

void mqtt_note_ethernet_disconnected();

bool mqtt_publish_report(const char *payload, size_t length);

#if TIME_SERVER_BOARD_HAS_TF_CARD
void mqtt_log_tf_directory(const char *path);

#endif
void setup_mqtt();
