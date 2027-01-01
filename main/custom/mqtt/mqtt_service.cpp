// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT client lifecycle, NTP request telemetry and publishing.
#include "custom/mqtt/mqtt_service.h"
#include "ESP32TimeServerSettings.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_report.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include <dirent.h>
#include <string>
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "custom/webui/device_settings.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr uint32_t MQTTFrequencyOfKeepAliveRequest = 30; // in seconds (do not raise above 30

static_assert(MQTT_NTP_CLIENT_REPORT_LIMIT >= 1 && MQTT_NTP_CLIENT_REPORT_LIMIT <= 4096,
              "MQTT_NTP_CLIENT_REPORT_LIMIT must be between 1 and 4096");

static_assert(MQTT_PTP_CLIENT_REPORT_LIMIT <= 1024, "MQTT_PTP_CLIENT_REPORT_LIMIT must not exceed 1024");

static_assert(MQTT_PTP_CLIENT_REPORT_LIMIT >= PTP_FOLLOWER_CAPACITY,
              "MQTT_PTP_CLIENT_REPORT_LIMIT must cover every PTP transport follower capacity");

static_assert(MQTT_RAM_QUEUE_BYTES % 4 == 0, "MQTT_RAM_QUEUE_BYTES must be a multiple of 4");

static_assert(mqtt_queue::ReportQueue<MQTT_RAM_QUEUE_BYTES>::record_bytes(MQTT_REPORT_BUFFER_SIZE) <= MQTT_RAM_QUEUE_BYTES,
              "MQTT_RAM_QUEUE_BYTES must hold at least one largest report; raise it or lower the MQTT client report limits");

static constexpr size_t MQTT_NTP_EVENT_QUEUE_DEPTH = 256;

static constexpr size_t MQTT_NTP_EVENT_BATCH_LIMIT = 128;

struct mqtt_ntp_event_t
{
    uint8_t address_family = 0;
    uint8_t reserved[3]{};
    uint8_t address[sizeof(struct in6_addr)]{};
};

static_assert(sizeof(mqtt_ntp_event_t) == 20);

SemaphoreHandle_t s_mqtt_stats_mutex = nullptr;

QueueHandle_t s_mqtt_ntp_event_queue = nullptr;

esp_mqtt_client_handle_t s_mqtt_client = nullptr;

std::atomic<bool> s_mqtt_setup_failed{false};

std::atomic<bool> s_mqtt_connected{false};

std::atomic<bool> s_mqtt_has_connected{false};

std::atomic<int64_t> s_mqtt_disconnected_since_us{0};

std::atomic<int> s_mqtt_restart_publish_id{-1};

std::atomic<bool> s_mqtt_restart_publish_completed{false};

std::atomic<uint32_t> s_pps_pulses{0};

std::atomic<uint32_t> s_ntp_telemetry_events_dropped{0};

std::atomic<uint8_t> s_satellite_count{0};

std::atomic<uint8_t> s_satellite_min{UINT8_MAX};

std::atomic<uint8_t> s_satellite_max{0};

void mqtt_note_satellite_count(uint8_t satellites)
{
    s_satellite_count.store(satellites, std::memory_order_relaxed);

    uint8_t minimum = s_satellite_min.load(std::memory_order_relaxed);
    while (satellites < minimum &&
           !s_satellite_min.compare_exchange_weak(minimum, satellites, std::memory_order_relaxed, std::memory_order_relaxed))
    {
    }

    uint8_t maximum = s_satellite_max.load(std::memory_order_relaxed);
    while (satellites > maximum &&
           !s_satellite_max.compare_exchange_weak(maximum, satellites, std::memory_order_relaxed, std::memory_order_relaxed))
    {
    }
}

std::atomic<int64_t> s_eth_link_connected_us{0};

std::atomic<int64_t> s_eth_link_up_total_us{0};

std::atomic<bool> s_mqtt_client_table_overflown{false};

size_t s_mqtt_client_count = 0;

int64_t s_mqtt_last_link_up_us = 0;

SemaphoreHandle_t s_mqtt_report_mutex = nullptr;

mqtt_client_request_t s_mqtt_clients[MQTT_NTP_CLIENT_LIMIT]{};

std::atomic<uint32_t> s_ntp_most_requests_per_second{0};

static char s_mqtt_uri[64] = "";

char s_mqtt_report_topic[128] = "";

bool s_mqtt_report_retain = MQTTBrokerRetain != 0;

static char s_mqtt_status_topic[128] = "";

// Only the MQTT owner changes this snapshot, while holding s_mqtt_report_mutex.
mqtt_runtime::Settings s_mqtt_settings;

bool mqtt_runtime_snapshot(mqtt_runtime::Settings &out)
{
    webui::MqttSettings snapshot;
    if (!webui::mqtt_settings_snapshot(snapshot))
        return false;
    out.broker = snapshot.device.mqtt_broker;
    out.topic = snapshot.device.mqtt_topic;
    out.username = snapshot.secrets.values[static_cast<size_t>(webui::SecretField::mqtt_username)];
    out.password = snapshot.secrets.values[static_cast<size_t>(webui::SecretField::mqtt_password)];
    out.generation = snapshot.generation;
    out.report_seconds = snapshot.report_seconds;
    out.ntp_client_limit = snapshot.ntp_client_limit;
    out.port = snapshot.device.mqtt_port;
    out.qos = static_cast<uint8_t>(snapshot.qos);
    out.retain = snapshot.device.mqtt_retain;
    out.enabled = (snapshot.features & webui::feature_mqtt) != 0;
    out.clients = (snapshot.features & webui::feature_mqtt_client_reporting) != 0;
    out.memory = (snapshot.features & webui::feature_mqtt_memory_reporting) != 0;
    out.historical = (snapshot.features & webui::feature_mqtt_historical_reporting) != 0;
    out.distinguish_authenticated = (snapshot.features & webui::feature_mqtt_distinguish_authenticated) != 0;
    return true;
}

bool mqtt_policy_current()
{
    webui::MqttSettings snapshot;
    return webui::mqtt_settings_snapshot(snapshot) && snapshot.generation == s_mqtt_settings.generation &&
           (snapshot.features & webui::feature_mqtt) != 0;
}

void format_time_to_ISO8601(time_t value, char *output, size_t output_size)
{
    // Returns local time using the ISO-8601 time format = for example 2026-08-25T21:57:14-0400
    // ISO 8601 is an international standard for formatting dates and times from largest to smallest unit
    // concluding with an offset indicating how many hours and minutes that specific time is ahead of or behind GMT/UTC.
    // YYYY-MM-DDTHH:mm:ss—Z

    if (value <= 0)
    {
        if (output_size > 0)
            output[0] = '\0';
        return;
    }

    struct tm local_tm{};
    char zone[8]{};
    if (!webui::local_time(value, local_tm, zone, sizeof(zone), true))
    {
        if (output_size > 0)
            output[0] = '\0';
        return;
    }
    if (output_size < 25 || strlen(zone) != 5 || (zone[0] != '+' && zone[0] != '-') ||
        zone[1] < '0' || zone[1] > '9' || zone[2] < '0' || zone[2] > '9' ||
        zone[3] < '0' || zone[3] > '9' || zone[4] < '0' || zone[4] > '9')
    {
        if (output_size > 0)
            output[0] = '\0';
        TIMING_LOGW(TAG, "MQTT local timestamp formatting failed");
        return;
    }
    const unsigned year = static_cast<unsigned>(local_tm.tm_year + 1900) % 10000u;
    const unsigned month = static_cast<unsigned>(local_tm.tm_mon + 1) % 100u;
    const unsigned day = static_cast<unsigned>(local_tm.tm_mday) % 100u;
    const unsigned hour = static_cast<unsigned>(local_tm.tm_hour) % 24u;
    const unsigned minute = static_cast<unsigned>(local_tm.tm_min) % 60u;
    const unsigned second = static_cast<unsigned>(local_tm.tm_sec) % 61u;
    if (snprintf(output, 20, "%04u-%02u-%02uT%02u:%02u:%02u", year, month, day, hour, minute, second) != 19)
    {
        output[0] = '\0';
        TIMING_LOGW(TAG, "MQTT local timestamp formatting failed");
        return;
    }
    memcpy(output + 19, zone, 6);
}

void mqtt_enqueue_ntp_request(const struct sockaddr_storage &source_address)
{
    if (ntp_load_shedding_active() || s_mqtt_ntp_event_queue == nullptr)
    {
        s_ntp_telemetry_events_dropped.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    mqtt_ntp_event_t event{};
    if (source_address.ss_family == AF_INET)
    {
        event.address_family = static_cast<uint8_t>(AF_INET);
        memcpy(event.address, &reinterpret_cast<const struct sockaddr_in *>(&source_address)->sin_addr,
               sizeof(struct in_addr));
    }
    else if (source_address.ss_family == AF_INET6)
    {
        event.address_family = static_cast<uint8_t>(AF_INET6);
        memcpy(event.address, &reinterpret_cast<const struct sockaddr_in6 *>(&source_address)->sin6_addr,
               sizeof(struct in6_addr));
    }
    else
    {
        s_ntp_telemetry_events_dropped.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    if (xQueueSend(s_mqtt_ntp_event_queue, &event, 0) != pdTRUE)
        s_ntp_telemetry_events_dropped.fetch_add(1, std::memory_order_relaxed);
}

static void mqtt_note_ntp_request(const mqtt_ntp_event_t &event)
{
    const sa_family_t address_family = static_cast<sa_family_t>(event.address_family);
    const size_t address_size = address_family == AF_INET ? sizeof(struct in_addr) : address_family == AF_INET6 ? sizeof(struct in6_addr)
                                                                                                                : 0;
    if (address_size == 0)
        return;

    if (s_mqtt_stats_mutex == nullptr || xSemaphoreTake(s_mqtt_stats_mutex, portMAX_DELAY) != pdTRUE)
        return;

    if (mqttClientReportingEnabled)
    {

        for (size_t index = 0; index < s_mqtt_client_count; index++)
        {
            if (s_mqtt_clients[index].address_family == address_family &&
                memcmp(s_mqtt_clients[index].address, event.address, address_size) == 0)
            {
                s_mqtt_clients[index].requests++;
                xSemaphoreGive(s_mqtt_stats_mutex);
                return;
            }
        }

        if (s_mqtt_client_count < MQTT_NTP_CLIENT_LIMIT)
        {
            mqtt_client_request_t &client = s_mqtt_clients[s_mqtt_client_count];
            client.address_family = address_family;
            memcpy(client.address, event.address, address_size);
            client.requests = 1;
            s_mqtt_client_count++;
            xSemaphoreGive(s_mqtt_stats_mutex);
            return;
        }

        if (debugEnabled)
        {
            if (!s_mqtt_client_table_overflown)
            {
                char address_text[IP_ADDRESS_TEXT_SIZE] = "";
                struct sockaddr_storage source_address{};
                source_address.ss_family = address_family;
                if (address_family == AF_INET)
                    memcpy(&reinterpret_cast<struct sockaddr_in *>(&source_address)->sin_addr,
                           event.address, address_size);
                else
                    memcpy(&reinterpret_cast<struct sockaddr_in6 *>(&source_address)->sin6_addr,
                           event.address, address_size);
                format_socket_address(source_address, address_text, sizeof(address_text));
                ESP_LOGW(TAG, "Client table has overflowed, request for %s not recorded.", address_text);
            }
        }

        s_mqtt_client_table_overflown = true;
    }

    xSemaphoreGive(s_mqtt_stats_mutex);
}

void mqtt_note_ethernet_disconnected()
{
    int64_t connected_since_us = s_eth_link_connected_us.exchange(0);
    if (connected_since_us > 0)
        s_eth_link_up_total_us.fetch_add(esp_timer_get_time() - connected_since_us);
}

static void mqtt_event_handler(void *arguments, esp_event_base_t base, int32_t event_id, void *event_data)
{
    (void)arguments;
    (void)base;
    if (event_id == MQTT_EVENT_CONNECTED)
    {
        s_mqtt_connected.store(true);
        s_mqtt_has_connected.store(true);
        s_mqtt_disconnected_since_us.store(0);
    }
    else if (event_id == MQTT_EVENT_DISCONNECTED || event_id == MQTT_EVENT_ERROR)
    {
        s_mqtt_connected.store(false);
        if (s_mqtt_has_connected.load() && s_mqtt_disconnected_since_us.load() == 0)
            s_mqtt_disconnected_since_us.store(esp_timer_get_time());
    }
    else if (event_id == MQTT_EVENT_PUBLISHED)
    {
        auto *event = static_cast<esp_mqtt_event_t *>(event_data);
        if (event != nullptr && event->msg_id == s_mqtt_restart_publish_id.load())
            s_mqtt_restart_publish_completed.store(true);
    }
}

bool mqtt_publish_report(const char *payload, size_t length)
{
    if (!mqttEnabled || !s_mqtt_connected.load() || s_mqtt_client == nullptr || !mqtt_policy_current())
        return false;

    return esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, static_cast<int>(length), s_mqtt_settings.qos, s_mqtt_report_retain) >= 0;
}

// Do not reserve the restart payload on the MQTT owner's stack during periodic reports.
[[gnu::noinline]]
static bool mqtt_publish_pending_restart_notification()
{
    if (!s_mqtt_connected.load() || !mqtt_policy_current())
        return false;

    char payload[512] = "";
    nvs_handle_t handle = 0;
    if (nvs_open(restart_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
        return false;

    size_t payload_size = sizeof(payload);
    esp_err_t result = nvs_get_str(handle, restart_NVS_KEY_PENDING, payload, &payload_size);
    if (result == ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return false;
    }
    if (result != ESP_OK)
    {
        nvs_close(handle);
        return false;
    }

    bool delivered_or_queued = false;
    if (s_mqtt_settings.qos == 0)
    {
        delivered_or_queued = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, 0, s_mqtt_settings.qos, s_mqtt_report_retain) >= 0;
    }
    else
    {
        s_mqtt_restart_publish_id.store(-1);
        s_mqtt_restart_publish_completed.store(false);
        int message_id = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, 0, s_mqtt_settings.qos, s_mqtt_report_retain);
        if (message_id >= 0)
        {
            s_mqtt_restart_publish_id.store(message_id);
            TickType_t wait_started = xTaskGetTickCount();
            while (!s_mqtt_restart_publish_completed.load() && s_mqtt_connected.load() &&
                   (xTaskGetTickCount() - wait_started) < pdMS_TO_TICKS(MQTT_RESTART_PUBLISH_TIMEOUT_MS))
                vTaskDelay(pdMS_TO_TICKS(10));
        }
        delivered_or_queued = s_mqtt_restart_publish_completed.load();
        s_mqtt_restart_publish_id.store(-1);
        if (!delivered_or_queued)
            delivered_or_queued = mqtt_enqueue_report(payload);
    }

    if (delivered_or_queued)
    {
        result = nvs_erase_key(handle, restart_NVS_KEY_PENDING);
        if (result == ESP_OK)
            result = nvs_commit(handle);
    }
    nvs_close(handle);
    return delivered_or_queued && result == ESP_OK;
}

// Retained TF reports are bound to a destination across reboot. Missing legacy
// bindings are deliberately not trusted after an upgrade.
// Keep TF binding/purge scratch out of the report-formatting call chain.
[[gnu::noinline]]
static void mqtt_prepare_destination_queue(bool changed)
{
    if (changed)
        TIMING_LOGW(TAG, "MQTT destination changed; discarding queued reports for the previous destination");
    if (changed && s_mqtt_ram_queue != nullptr)
    {
        while (s_mqtt_ram_queue->count() > 0)
        {
            s_mqtt_ram_queue->pop();
            ++s_mqtt_queued_messages_discarded;
        }
        s_mqtt_queued_messages_count.store(0);
    }
    if (!s_tf_queue_available.load())
        return;

    constexpr char binding_path[] = "/tfcard/Queue/destination.txt";
    char expected[192]{};
    snprintf(expected, sizeof(expected), "%s\n%u\n%s\n", s_mqtt_settings.broker.data(),
             static_cast<unsigned>(s_mqtt_settings.port), s_mqtt_settings.topic.data());
    char binding[sizeof(expected)]{};
    FILE *file = fopen(binding_path, "rb");
    bool matches = false;
    if (file != nullptr)
    {
        const size_t read = fread(binding, 1, sizeof(binding), file);
        matches = read == strlen(expected) && memcmp(binding, expected, read) == 0;
        if (fclose(file) != 0)
            matches = false;
    }
    if (!changed && matches)
        return;

    // Leave the old binding intact unless all stale reports have been removed.
    // A failed/partial purge falls back to RAM; reboot retries the mismatch.
    bool cleaned = true;
    DIR *directory = opendir(TF_QUEUE_DIRECTORY);
    if (directory == nullptr)
        cleaned = false;
    else
    {
        unsigned removed = 0, examined = 0;
        errno = 0;
        while (dirent *entry = readdir(directory))
        {
            if (++examined > 256)
            {
                cleaned = false;
                break;
            }
            if (strlen(entry->d_name) != 12 || entry->d_name[0] != 'R' || entry->d_name[8] != '.')
                continue;
            bool queue_name = true;
            for (size_t index = 1; index < 12; ++index)
            {
                if (index == 8)
                    continue;
                const char c = entry->d_name[index];
                if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')))
                {
                    queue_name = false;
                    break;
                }
            }
            if (!queue_name)
                continue;
            char path[128]{};
            snprintf(path, sizeof(path), "%s/%.12s", TF_QUEUE_DIRECTORY, entry->d_name);
            if (removed >= 128 || unlink(path) != 0)
            {
                cleaned = false;
                break;
            }
            ++removed;
            ++s_mqtt_queued_messages_discarded;
            errno = 0;
        }
        const bool read_ok = errno == 0;
        if (closedir(directory) != 0 || !read_ok)
            cleaned = false;
    }
    if (cleaned)
    {
        mqtt_tf_queue_snapshot_t remaining;
        cleaned = mqtt_tf_queue_files(remaining) && remaining.count == 0;
    }
    if (cleaned)
    {
        file = fopen(binding_path, "wb");
        if (file == nullptr)
            cleaned = false;
        else
        {
            cleaned = fwrite(expected, 1, strlen(expected), file) == strlen(expected);
            if (fflush(file) != 0 || fsync(fileno(file)) != 0)
                cleaned = false;
            if (fclose(file) != 0)
                cleaned = false;
        }
    }
    s_mqtt_queued_messages_count.store(0);
    if (!cleaned)
        mqtt_fallback_from_tf();
    TIMING_LOGW(TAG, "MQTT destination queue reset; stale reports discarded%s",
                cleaned ? "" : "; TF quarantined, using RAM");
}

// Called only by the MQTT owner, under s_mqtt_report_mutex. Stop drains callbacks
// before replacing the buffers used by the last will and credentials.
static bool mqtt_start_connection()
{
    snprintf(s_mqtt_uri, sizeof(s_mqtt_uri), "mqtt://%s:%u", s_mqtt_settings.broker.data(),
             static_cast<unsigned>(s_mqtt_settings.port));
    snprintf(s_mqtt_report_topic, sizeof(s_mqtt_report_topic), "%s/report", s_mqtt_settings.topic.data());
    snprintf(s_mqtt_status_topic, sizeof(s_mqtt_status_topic), "%s/status", s_mqtt_settings.topic.data());
    esp_mqtt_client_config_t config{};
    config.broker.address.uri = s_mqtt_uri;
    config.credentials.username = s_mqtt_settings.username.data();
    config.credentials.authentication.password = s_mqtt_settings.password.data();
    config.session.keepalive = MQTTFrequencyOfKeepAliveRequest;
    config.session.last_will.topic = s_mqtt_status_topic;
    config.session.last_will.msg = "offline";
    config.session.last_will.qos = s_mqtt_settings.qos;
    config.session.last_will.retain = 1;
    config.task.priority = 23;
    s_mqtt_client = esp_mqtt_client_init(&config);
    if (s_mqtt_client == nullptr)
        return false;
    if (esp_mqtt_client_register_event(s_mqtt_client, MQTT_EVENT_ANY, mqtt_event_handler, nullptr) != ESP_OK ||
        esp_mqtt_client_start(s_mqtt_client) != ESP_OK)
    {
        esp_mqtt_client_destroy(s_mqtt_client);
        s_mqtt_client = nullptr;
        return false;
    }
    return true;
}

static void mqtt_service_task(void *parameter)
{
    (void)parameter;
    bool previously_connected = false;
    bool policy_applied = false;
    TickType_t next_report = xTaskGetTickCount();
    TickType_t next_retry = next_report;
    for (;;)
    {
        mqtt_runtime::Settings proposal;
        const bool copied = mqtt_runtime_snapshot(proposal);
        xSemaphoreTake(s_mqtt_report_mutex, portMAX_DELAY);
        const TickType_t now = xTaskGetTickCount();
        if (copied && (!policy_applied || proposal.generation != s_mqtt_settings.generation))
        {
            const bool destination_changed = policy_applied && proposal.destination_differs(s_mqtt_settings);
            if (s_mqtt_client != nullptr)
            {
                esp_mqtt_client_stop(s_mqtt_client);
                esp_mqtt_client_destroy(s_mqtt_client);
                s_mqtt_client = nullptr;
            }
            s_mqtt_connected.store(false);
            s_mqtt_has_connected.store(false);
            s_mqtt_disconnected_since_us.store(0);
            s_mqtt_restart_publish_id.store(-1);
            previously_connected = false;
            s_mqtt_settings = proposal;
            s_mqtt_report_retain = proposal.retain;
            policy_applied = true;
            if (destination_changed || s_tf_queue_available.load())
                mqtt_prepare_destination_queue(destination_changed);
            next_report = now + pdMS_TO_TICKS(proposal.report_seconds * 1000UL);
            next_retry = now;
            // Client events from the previous policy must not repopulate a new period.
            xQueueReset(s_mqtt_ntp_event_queue);
            xSemaphoreTake(s_mqtt_stats_mutex, portMAX_DELAY);
            s_mqtt_client_count = 0;
            s_mqtt_client_table_overflown.store(false);
            xSemaphoreGive(s_mqtt_stats_mutex);
            if (proposal.qos > 0 && !s_tf_queue_available.load())
                mqtt_allocate_ram_queue();
        }
        const bool enabled = policy_applied && s_mqtt_settings.enabled && mqttEnabled && !L2_ONLY;
        s_webui_mqtt_report_scheduled.store(enabled, std::memory_order_release);
        s_webui_next_mqtt_report_tick.store(next_report, std::memory_order_relaxed);
        if (enabled && s_mqtt_client == nullptr && static_cast<int32_t>(now - next_retry) >= 0)
        {
            s_mqtt_setup_failed.store(!mqtt_start_connection());
            next_retry = now + pdMS_TO_TICKS(5000);
        }
        mqtt_ntp_event_t event{};
        for (size_t count = 0; s_mqtt_ntp_event_queue != nullptr && count < MQTT_NTP_EVENT_BATCH_LIMIT &&
                               xQueueReceive(s_mqtt_ntp_event_queue, &event, 0) == pdTRUE;
             ++count)
        {
            if (enabled)
                mqtt_note_ntp_request(event);
        }

        bool connected = enabled && s_mqtt_connected.load();
        if (connected && !previously_connected)
            esp_mqtt_client_publish(s_mqtt_client, s_mqtt_status_topic, "online", 0, s_mqtt_settings.qos, 1);
        previously_connected = connected;

        const bool report_due = enabled && static_cast<int32_t>(now - next_report) >= 0;
        if ((connected || report_due) && mqtt_policy_current())
        {
            if (connected)
                mqtt_publish_pending_restart_notification();

            if (connected && s_mqtt_queued_messages_count.load() > 0)
                mqtt_send_queued_messages();

            if (report_due)
            {
                char *payload = nullptr;
                size_t length = 0;
                if (mqtt_build_report_alloc(&payload, &length))
                {
                    if (!mqtt_publish_report(payload, length))
                        mqtt_enqueue_report(payload);
                    heap_caps_free(payload);
                }
                next_report = now + pdMS_TO_TICKS(s_mqtt_settings.report_seconds * 1000UL);
                s_webui_next_mqtt_report_tick.store(next_report, std::memory_order_relaxed);
            }
        }
        xSemaphoreGive(s_mqtt_report_mutex);
        vTaskDelay(pdMS_TO_TICKS(MQTT_QUEUED_PUBLISH_DELAY_MS));

        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(MQTT_Service);
    }
}

#if TIME_SERVER_BOARD_HAS_TF_CARD
void mqtt_log_tf_directory(const char *path)
{
    if (debugEnabled)
    {
        DIR *directory = opendir(path);
        if (directory == nullptr)
            return;
        dirent *entry = nullptr;
        while ((entry = readdir(directory)) != nullptr)
        {
            if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0)
                continue;
            std::string child_path = std::string(path) + "/" + entry->d_name;
            struct stat information{};
            if (stat(child_path.c_str(), &information) != 0)
                continue;
            ESP_LOGI(TAG, "%s", child_path.c_str());
            if (S_ISDIR(information.st_mode))
                mqtt_log_tf_directory(child_path.c_str());
        }
        closedir(directory);
    }
    else
    {
        (void)path;
    }
}

#endif
void setup_mqtt()
{
    webui::set_mqtt_ready(false);
    if (L2_ONLY)
        return;

    // static assertions report the error if the condition is not true at compile time
    static_assert(MQTT_QOS >= 0, "MQTT_QOS must be 0, 1, or 2");
    static_assert(MQTT_QOS <= 2, "MQTT_QOS must be 0, 1, or 2");
    static_assert(MQTTReportingPeriod >= 30 && MQTTReportingPeriod <= 86400);

    s_mqtt_report_mutex = xSemaphoreCreateMutex();
    if (s_mqtt_report_mutex == nullptr)
    {
        s_mqtt_setup_failed.store(true);
        return;
    }

    // Both MQTT and NTP may be enabled after boot.
    s_mqtt_stats_mutex = xSemaphoreCreateMutex();
    s_mqtt_ntp_event_queue = xQueueCreate(MQTT_NTP_EVENT_QUEUE_DEPTH, sizeof(mqtt_ntp_event_t));
    if (s_mqtt_stats_mutex == nullptr || s_mqtt_ntp_event_queue == nullptr)
    {
        s_mqtt_setup_failed.store(true);
        return;
    }
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "MQTT setup. Keep alive set at %u seconds", MQTTFrequencyOfKeepAliveRequest);
    }
    if (xTaskCreatePinnedToCore(mqtt_service_task, "mqtt_service", MQTT_Service_Task_Stack_Size, nullptr, 5, nullptr, 0) != pdPASS)
        s_mqtt_setup_failed.store(true);
    else
        webui::set_mqtt_ready(true);
}
