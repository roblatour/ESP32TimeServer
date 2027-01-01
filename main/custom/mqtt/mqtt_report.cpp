// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT JSON report snapshot and rendering.
#include "custom/mqtt/mqtt_report.h"
#include "custom/core/sync_state.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static uint32_t gnss_locked_seconds_this_period()
{
    static int64_t previous_total_us = 0;
    int64_t total_us = s_gnss_locked_total_us.load();
    int64_t lock_started_us = s_gnss_lock_started_us.load();

    if (s_gnss_locked.load() && lock_started_us > 0)
    {
        int64_t now_us = esp_timer_get_time();
        if (now_us > lock_started_us)
            total_us += now_us - lock_started_us;
    }

    int64_t period_us = total_us - previous_total_us;
    previous_total_us = total_us;
    if (period_us <= 0)
        return 0;

    return static_cast<uint32_t>(period_us / 1000000LL);
}

// Appends formatted text to a report buffer. Unlike "len += snprintf(...)" it never moves len past the end of the
// buffer (snprintf returns the length it would have written, which made the next call write out of bounds).
// A length equal to payload_size marks failure; callers must not publish the partial JSON.
static size_t json_append(char *payload, size_t payload_size, size_t len, const char *format, ...)
{
    if (payload == nullptr)
    {
        va_list arguments;
        va_start(arguments, format);
        const int written = vsnprintf(nullptr, 0, format, arguments);
        va_end(arguments);
        if (written < 0 || static_cast<size_t>(written) > SIZE_MAX - len)
            return SIZE_MAX;
        return len + static_cast<size_t>(written);
    }
    if (len >= payload_size)
        return payload_size;
    va_list arguments;
    va_start(arguments, format);
    const int written = vsnprintf(payload + len, payload_size - len, format, arguments);
    va_end(arguments);
    if (written < 0)
        return payload_size;
    const size_t end = len + static_cast<size_t>(written);
    return end >= payload_size ? payload_size : end;
}

using mqtt_follower_snapshot_t = decltype(s_ptp_followers.snapshot_and_reset(0));

struct mqtt_report_snapshot_t
{
    uint32_t queued_messages = 0;
    uint32_t queued_messages_discarded = 0;
    mqtt_follower_snapshot_t follower_snapshot{};
    uint32_t most_requests_per_second = 0;
    bool load_shedding_this_period = false;
    char publishing_date_and_time[25]{};
    char last_synchronized_and_disciplined[25]{};
    char last_gnss_unsynchronized[25]{};
    char last_pps_undisciplined[25]{};
    int64_t link_up_us = 0;
    uint8_t satellite_min = 0;
    uint8_t satellite_max = 0;
    uint8_t satellite_count = 0;
    bool ethernet_connected = false;
    bool gnss_locked = false;
    bool gnss_timing_valid = false;
    bool gnss_valid = false;
    bool sync_fresh = false;
    bool sanity_matched = false;
    bool pps_active = false;
    bool pps_discipline_active = false;
    bool pps_synchronized = false;
    unsigned long uptime = 0;
    uint32_t malloc_cap_dma = 0;
    uint32_t free_heap = 0;
    uint32_t minimum_free_heap = 0;
    uint32_t largest_free_8bit_block = 0;
    uint32_t pps_pulses = 0;
    uint32_t gnss_locked_seconds = 0;
    uint32_t authenticated_valid = 0;
    uint32_t authenticated_invalid = 0;
    uint32_t unauthenticated_valid = 0;
    uint32_t unauthenticated_invalid = 0;
    uint32_t telemetry_dropped = 0;
    uint32_t synchronized_responses = 0;
    uint32_t gnss_unsynchronized_responses = 0;
    uint32_t pps_undisciplined_responses = 0;
    size_t client_count = 0;
    bool clients_overflown = false;
    bool clients_locked = false;
};

static mqtt_report_snapshot_t *mqtt_capture_report_snapshot()
{
    void *storage = mqtt_allocate_queue_storage(sizeof(mqtt_report_snapshot_t));
    if (storage == nullptr)
    {
        TIMING_LOGW(TAG, "Insufficient safe heap to capture MQTT report; report not published");
        return nullptr;
    }
    auto *captured = new (storage) mqtt_report_snapshot_t{};
    auto &snapshot = *captured;
    snapshot.queued_messages = static_cast<uint32_t>(s_mqtt_queued_messages_count.load());
    snapshot.queued_messages_discarded = s_mqtt_queued_messages_discarded;
    s_mqtt_queued_messages_discarded = 0;
    const bool ptp_active = ptp_any_transport_time_qualified() && s_ptp_service_active.load(std::memory_order_acquire);
    portENTER_CRITICAL(&s_ptp_followers_mux);
    if (!ptp_active)
        s_ptp_followers.clear();
    s_ptp_followers.snapshot_and_reset(esp_timer_get_time(), snapshot.follower_snapshot);
    portEXIT_CRITICAL(&s_ptp_followers_mux);
    snapshot.most_requests_per_second = s_ntp_most_requests_per_second.exchange(0, std::memory_order_relaxed);
    snapshot.load_shedding_this_period = s_ntp_shed_during_period.exchange(false, std::memory_order_relaxed);

    format_time_to_ISO8601(utc_now(), snapshot.publishing_date_and_time, sizeof(snapshot.publishing_date_and_time));
    format_time_to_ISO8601(s_last_synchronized_and_disciplined.load(), snapshot.last_synchronized_and_disciplined,
                           sizeof(snapshot.last_synchronized_and_disciplined));
    format_time_to_ISO8601(s_last_gnss_unsynchronized.load(), snapshot.last_gnss_unsynchronized,
                           sizeof(snapshot.last_gnss_unsynchronized));
    format_time_to_ISO8601(s_last_pps_undisciplined.load(), snapshot.last_pps_undisciplined,
                           sizeof(snapshot.last_pps_undisciplined));

    int64_t link_up_total_us = s_eth_link_up_total_us.load();
    int64_t connected_since_us = s_eth_link_connected_us.load();
    if (connected_since_us > 0)
        link_up_total_us += esp_timer_get_time() - connected_since_us;
    snapshot.link_up_us = link_up_total_us - s_mqtt_last_link_up_us;
    s_mqtt_last_link_up_us = link_up_total_us;

    snapshot.satellite_min = s_satellite_min.exchange(UINT8_MAX);
    snapshot.satellite_max = s_satellite_max.exchange(0);
    if (snapshot.satellite_min == UINT8_MAX)
    {
        snapshot.satellite_min = s_satellite_count.load();
        snapshot.satellite_max = snapshot.satellite_min;
    }
    snapshot.satellite_count = s_satellite_count.load();
    snapshot.ethernet_connected = s_ethernet_connected.load();
    snapshot.gnss_locked = s_gnss_locked.load();
    snapshot.gnss_timing_valid = s_ntp_gnss_timing_valid.load();
    snapshot.gnss_valid = !s_ntp_gnss_invalid.load();
    snapshot.sync_fresh = !s_ntp_sync_stale.load();
    snapshot.sanity_matched = !s_ntp_sanity_mismatch.load();
    snapshot.pps_active = s_ntp_pps_active.load();
    snapshot.pps_discipline_active = s_pps_discipline_active.load();
    snapshot.pps_synchronized = !s_ntp_pps_missing.load();
    snapshot.uptime = static_cast<unsigned long>(esp_timer_get_time() / 1000000LL);
    if (s_mqtt_settings.memory)
    {
        snapshot.malloc_cap_dma = heap_caps_get_free_size(MALLOC_CAP_DMA);
        snapshot.free_heap = esp_get_free_heap_size();
        snapshot.minimum_free_heap = esp_get_minimum_free_heap_size();
        snapshot.largest_free_8bit_block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    }
    snapshot.pps_pulses = s_pps_pulses.exchange(0);
    snapshot.gnss_locked_seconds = gnss_locked_seconds_this_period();

    if (ntpServerEnabled)
    {
        snapshot.authenticated_valid = s_ntp_authenticated_valid_requests.exchange(0);
        snapshot.authenticated_invalid = s_ntp_authenticated_invalid_requests.exchange(0);
        snapshot.unauthenticated_valid = s_ntp_unauthenticated_valid_requests.exchange(0);
        snapshot.unauthenticated_invalid = s_ntp_unauthenticated_invalid_requests.exchange(0);
        s_ntp_valid_requests.exchange(0);
        s_ntp_invalid_requests.exchange(0);
        snapshot.telemetry_dropped = s_ntp_telemetry_events_dropped.exchange(0);
        snapshot.synchronized_responses = s_ntp_responses_synchronized_and_disciplined.exchange(0);
        snapshot.gnss_unsynchronized_responses = s_ntp_responses_gnss_unsynchronized.exchange(0);
        snapshot.pps_undisciplined_responses = s_ntp_responses_pps_undisciplined.exchange(0);

        if (s_mqtt_settings.clients && xSemaphoreTake(s_mqtt_stats_mutex, portMAX_DELAY) == pdTRUE)
        {
            std::sort(s_mqtt_clients, s_mqtt_clients + s_mqtt_client_count,
                      [](const mqtt_client_request_t &left, const mqtt_client_request_t &right)
                      {
                          auto address_family_order = [](sa_family_t address_family)
                          {
                              if (address_family == AF_INET)
                                  return 0;
                              if (address_family == AF_INET6)
                                  return 1;
                              return 2;
                          };
                          int left_order = address_family_order(left.address_family);
                          int right_order = address_family_order(right.address_family);
                          if (left_order != right_order)
                              return left_order < right_order;
                          size_t address_size = left.address_family == AF_INET ? sizeof(struct in_addr) : sizeof(struct in6_addr);
                          return memcmp(left.address, right.address, address_size) < 0;
                      });
            snapshot.client_count = s_mqtt_client_count;
            snapshot.clients_locked = true;
        }
        snapshot.clients_overflown = s_mqtt_client_table_overflown.exchange(false);
    }
    return captured;
}

static void mqtt_release_report_snapshot(mqtt_report_snapshot_t *snapshot)
{
    if (snapshot->clients_locked)
    {
        s_mqtt_client_count = 0;
        xSemaphoreGive(s_mqtt_stats_mutex);
    }
    snapshot->~mqtt_report_snapshot_t();
    heap_caps_free(snapshot);
}

static bool mqtt_render_report(char *payload, size_t payload_size, size_t *output_length,
                               const mqtt_report_snapshot_t &snapshot)
{
    const uint32_t queued_messages = snapshot.queued_messages;
    const uint32_t queued_messages_discarded = snapshot.queued_messages_discarded;
    const auto &follower_snapshot = snapshot.follower_snapshot;
    size_t len = 0;

    len = json_append(payload, payload_size, len, "{");

    len = json_append(payload, payload_size, len, "\"current\":{");
    len = json_append(payload, payload_size, len, "\"time\":\"%s\",", snapshot.publishing_date_and_time);
    len = json_append(payload, payload_size, len, "\"uptime\":%lu,", snapshot.uptime);
    len = json_append(payload, payload_size, len, "\"ethernet_up\":%s,", snapshot.ethernet_connected ? "true" : "false");

    // to make this easy on the user - the following have been simplified for reporting so the user sees true when things are ok and false when they are not
    const bool current_gnss_locked = snapshot.gnss_locked;             // Indicates whether GNSS currently has a satellite lock
    const bool current_gnss_timing_valid = snapshot.gnss_timing_valid; // Tracks if GNSS timing data is valid
    const bool current_gnss_valid = snapshot.gnss_valid;               // Signals GNSS timing missing, expired, or unusable
    const bool current_sync_fresh = snapshot.sync_fresh;               // Shows if last successful sync is too old
    const bool current_sanity_matched = snapshot.sanity_matched;       // Marks detected mismatch between GNSS time and sanity checks
    bool current_gnss_ok = current_gnss_locked && current_gnss_timing_valid && current_gnss_valid && current_sync_fresh && current_sanity_matched;

    len = json_append(payload, payload_size, len, "\"gnss_synchronized\":%s,", current_gnss_ok ? "true" : "false");
    if (!current_gnss_ok)
    {
        len = json_append(payload, payload_size, len, "\"gnss_synchronized_indicators\":{");
        len = json_append(payload, payload_size, len, "\"locked\":%s,", current_gnss_locked ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"timing\":%s,", current_gnss_timing_valid ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"gnss_valid\":%s,", current_gnss_valid ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"sync_fresh\":%s,", current_sync_fresh ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"sanity_check_passed\":%s", current_sanity_matched ? "true" : "false");
        len = json_append(payload, payload_size, len, "},");
    }

    // to make this easy on the user - the following have been simplified for reporting so the user sees true when things are ok and false when they are not
    const bool current_pps_active = snapshot.pps_active;                       // Is PPS present right now?
    const bool current_pps_discipline_active = snapshot.pps_discipline_active; // Is the PPS disciplining algorithm engaged?
    const bool current_pps_synchronized = snapshot.pps_synchronized;           // Is PPS missing in a way that constitutes a synchronization fault?
    const bool current_pps_ok = current_pps_active && current_pps_discipline_active && current_pps_synchronized;

    len = json_append(payload, payload_size, len, "\"pps_disciplined\":%s,", current_pps_ok ? "true" : "false");
    if (!current_pps_ok)
    {
        len = json_append(payload, payload_size, len, "\"pps_disciplined_indicators\":{");
        len = json_append(payload, payload_size, len, "\"pps_signals_present\":%s,", current_pps_active ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"discipline_active\":%s,", current_pps_discipline_active ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"pps_synchronized\":%s", current_pps_synchronized ? "true" : "false");
        len = json_append(payload, payload_size, len, "},");
    }

    len = json_append(payload, payload_size, len, "\"satellites\":%u", (unsigned int)snapshot.satellite_count);

    if (s_mqtt_settings.memory)
    {
        len = json_append(payload, payload_size, len, ",");
        len = json_append(payload, payload_size, len, "\"memory\":{");
        // len = json_append(payload, payload_size, len, "\"malloc_cap_8bit\":%lu,", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_8BIT));
        // len = json_append(payload, payload_size, len, "\"malloc_cap_32bit\":%lu,", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_32BIT));
        // len = json_append(payload, payload_size, len, "\"malloc_cap_internal\":%lu,", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        len = json_append(payload, payload_size, len, "\"malloc_cap_dma\":%lu,", (unsigned long)snapshot.malloc_cap_dma);
        // len = json_append(payload, payload_size, len, "\"malloc_cap_spiram\":%lu,", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        // len = json_append(payload, payload_size, len, "\"malloc_cap_default\":%lu,", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_DEFAULT));
        len = json_append(payload, payload_size, len, "\"free_heap\":%lu,", (unsigned long)snapshot.free_heap);
        len = json_append(payload, payload_size, len, "\"minimum_free_heap\":%lu,", (unsigned long)snapshot.minimum_free_heap);
        len = json_append(payload, payload_size, len, "\"largest_free_8bit_block\":%lu", (unsigned long)snapshot.largest_free_8bit_block);
        len = json_append(payload, payload_size, len, "}},");
    }
    else
    {
        len = json_append(payload, payload_size, len, "},");
    }

    if (s_mqtt_settings.qos > 0)
    {
        len = json_append(payload, payload_size, len, "\"queued_messages\":{");
        len = json_append(payload, payload_size, len, "\"held\":%lu,", (unsigned long)queued_messages);
        len = json_append(payload, payload_size, len, "\"discarded\":%lu", (unsigned long)queued_messages_discarded);
        len = json_append(payload, payload_size, len, "},");
    };

    len = json_append(payload, payload_size, len, "\"this_period\":{");
    len = json_append(payload, payload_size, len, "\"ethernet_up_secs\":%lld,", (long long)(snapshot.link_up_us / 1000000LL));
    len = json_append(payload, payload_size, len, "\"pps_pulses\":%lu,", (unsigned long)snapshot.pps_pulses);
    len = json_append(payload, payload_size, len, "\"gnss_locked_secs\":%lu,", (unsigned long)snapshot.gnss_locked_seconds);
    len = json_append(payload, payload_size, len, "\"satellites\":{");
    len = json_append(payload, payload_size, len, "\"min\":%u,", (unsigned int)snapshot.satellite_min);
    len = json_append(payload, payload_size, len, "\"max\":%u", (unsigned int)snapshot.satellite_max);
    len = json_append(payload, payload_size, len, "}");
    if (ntpServerEnabled)
    {
        len = json_append(payload, payload_size, len, ",\"ntp\":{");
        len = json_append(payload, payload_size, len, "\"requests\":{");
        if (s_mqtt_settings.distinguish_authenticated && ntpAuthenticationEnabled)
        {
            len = json_append(payload, payload_size, len, "\"authenticated\":{\"valid\":%lu,\"invalid\":%lu},",
                              (unsigned long)snapshot.authenticated_valid, (unsigned long)snapshot.authenticated_invalid);
            len = json_append(payload, payload_size, len, "\"unauthenticated\":{\"valid\":%lu,\"invalid\":%lu},",
                              (unsigned long)snapshot.unauthenticated_valid, (unsigned long)snapshot.unauthenticated_invalid);
        }
        else
        {
            len = json_append(payload, payload_size, len, "\"valid\":%lu,",
                              (unsigned long)(snapshot.authenticated_valid + snapshot.unauthenticated_valid));
            len = json_append(payload, payload_size, len, "\"invalid\":%lu,",
                              (unsigned long)(snapshot.authenticated_invalid + snapshot.unauthenticated_invalid));
        }

        len = json_append(payload, payload_size, len, "\"load_shedding\":%s,",
                          snapshot.load_shedding_this_period ? "true" : "false");
        len = json_append(payload, payload_size, len, "\"telemetry_dropped\":%lu,", (unsigned long)snapshot.telemetry_dropped);
        len = json_append(payload, payload_size, len, "\"max_per_second\":%lu", (unsigned long)snapshot.most_requests_per_second);
        len = json_append(payload, payload_size, len, "},");
        len = json_append(payload, payload_size, len, "\"responses\":{");
        len = json_append(payload, payload_size, len, "\"synchronized_and_disciplined\":%lu,", (unsigned long)snapshot.synchronized_responses);
        len = json_append(payload, payload_size, len, "\"gnss_unsynchronized\":%lu,", (unsigned long)snapshot.gnss_unsynchronized_responses);
        len = json_append(payload, payload_size, len, "\"pps_undisciplined\":%lu", (unsigned long)snapshot.pps_undisciplined_responses);
        len = json_append(payload, payload_size, len, "}");

        if (s_mqtt_settings.clients)
        {
            len = json_append(payload, payload_size, len, ",\"clients\":[");
            bool first_client = true;
            for (size_t index = 0; index < snapshot.client_count &&
                                   index < s_mqtt_settings.ntp_client_limit &&
                                   (payload == nullptr || len < payload_size);
                 index++)
            {
                struct sockaddr_storage address{};
                address.ss_family = s_mqtt_clients[index].address_family;
                if (address.ss_family == AF_INET)
                    memcpy(&reinterpret_cast<struct sockaddr_in *>(&address)->sin_addr, s_mqtt_clients[index].address, sizeof(struct in_addr));
                else if (address.ss_family == AF_INET6)
                    memcpy(&reinterpret_cast<struct sockaddr_in6 *>(&address)->sin6_addr, s_mqtt_clients[index].address, sizeof(struct in6_addr));
                else
                    continue;

                char address_text[IP_ADDRESS_TEXT_SIZE] = "";
                if (!format_socket_address(address, address_text, sizeof(address_text)))
                    continue;
                len = json_append(payload, payload_size, len, "%s{\"address\":\"%s\",\"requests\":%lu}",
                                  first_client ? "" : ",", address_text,
                                  static_cast<unsigned long>(s_mqtt_clients[index].requests));
                first_client = false;
            }
            len = json_append(payload, payload_size, len, "],");
            len = json_append(payload, payload_size, len, "\"clients_overflown\":%s",
                              snapshot.clients_overflown ? "true" : "false");
        }
        len = json_append(payload, payload_size, len, "}");
    }
    if (ptpL2ServerEnabled || ptpL3ServerEnabled)
    {
        len = json_append(payload, payload_size, len, ",");
        if (payload == nullptr)
        {
            const int written = ptp::format_follower_report(nullptr, 0, follower_snapshot);
            if (written < 0 || static_cast<size_t>(written) > SIZE_MAX - len)
                len = SIZE_MAX;
            else
                len += static_cast<size_t>(written);
        }
        else if (len < payload_size)
        {
            const int written = ptp::format_follower_report(payload + len, payload_size - len, follower_snapshot);
            if (written < 0 || static_cast<size_t>(written) >= payload_size - len)
                len = payload_size;
            else
                len += static_cast<size_t>(written);
        }
    }

    if (s_mqtt_settings.historical)
    {
        len = json_append(payload, payload_size, len, "},");
        len = json_append(payload, payload_size, len, "\"historical\":{");
        len = json_append(payload, payload_size, len, "\"gnss_receiver_last\":{");
        len = json_append(payload, payload_size, len, "\"synchronized_and_disciplined\":\"%s\",", snapshot.last_synchronized_and_disciplined);
        len = json_append(payload, payload_size, len, "\"gnss_unsynchronized\":\"%s\",", snapshot.last_gnss_unsynchronized);
        len = json_append(payload, payload_size, len, "\"pps_undisciplined\":\"%s\"", snapshot.last_pps_undisciplined);
        len = json_append(payload, payload_size, len, "}");
    }

    len = json_append(payload, payload_size, len, "}");
    len = json_append(payload, payload_size, len, "}");

    if (payload != nullptr && len >= payload_size)
    {
        if (payload_size != 0)
            payload[0] = '\0';
        TIMING_LOGW(TAG, "MQTT report exceeds the buffer or formatting failed; report not published");
        return false;
    }
    if (output_length != nullptr)
        *output_length = len;
    if (debugEnabled && payload != nullptr)
    {
        ESP_LOGI(TAG, "Published:");
        ESP_LOGI(TAG, "%s", payload);
    }
    return true;
}

[[maybe_unused]] static bool mqtt_build_report(char *payload, size_t payload_size)
{
    auto *snapshot = mqtt_capture_report_snapshot();
    if (snapshot == nullptr)
        return false;
    const bool built = mqtt_render_report(payload, payload_size, nullptr, *snapshot);
    mqtt_release_report_snapshot(snapshot);
    return built;
}

bool mqtt_build_report_alloc(char **payload, size_t *payload_length)
{
    if (payload == nullptr || payload_length == nullptr)
        return false;
    *payload = nullptr;
    *payload_length = 0;

    auto *snapshot = mqtt_capture_report_snapshot();
    if (snapshot == nullptr)
        return false;
    size_t required = 0;
    const bool measured = mqtt_render_report(nullptr, 0, &required, *snapshot);
    if (!measured || required >= MQTT_REPORT_BUFFER_SIZE || required == SIZE_MAX)
    {
        mqtt_release_report_snapshot(snapshot);
        TIMING_LOGW(TAG, "MQTT report length is invalid or exceeds the configured maximum");
        return false;
    }

    char *buffer = static_cast<char *>(mqtt_allocate_queue_storage(required + 1));
    if (buffer == nullptr)
    {
        mqtt_release_report_snapshot(snapshot);
        TIMING_LOGW(TAG, "Insufficient safe heap to allocate MQTT report; report not published");
        return false;
    }
    size_t written = 0;
    const bool built = mqtt_render_report(buffer, required + 1, &written, *snapshot) && written == required;
    mqtt_release_report_snapshot(snapshot);
    if (!built)
    {
        heap_caps_free(buffer);
        TIMING_LOGW(TAG, "MQTT report changed size during rendering; report not published");
        return false;
    }
    *payload = buffer;
    *payload_length = written;
    return true;
}

// Callers hold s_mqtt_report_mutex.
void mqtt_publish_final_report()
{
    if (!s_mqtt_connected.load() || !mqtt_policy_current())
        return;

    char *payload = nullptr;
    size_t length = 0;
    if (!mqtt_build_report_alloc(&payload, &length))
        return;

    s_mqtt_restart_publish_id.store(-1);
    s_mqtt_restart_publish_completed.store(false);
    int message_id = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, static_cast<int>(length),
                                             s_mqtt_settings.qos, s_mqtt_report_retain);
    if (message_id < 0)
    {
        heap_caps_free(payload);
        return;
    }

    s_mqtt_restart_publish_id.store(message_id);
    TickType_t wait_started = xTaskGetTickCount();
    TickType_t wait_timeout = pdMS_TO_TICKS(MQTT_RESTART_PUBLISH_TIMEOUT_MS);
    while (!s_mqtt_restart_publish_completed.load() && (xTaskGetTickCount() - wait_started) < wait_timeout)
        vTaskDelay(pdMS_TO_TICKS(10));

    s_mqtt_restart_publish_id.store(-1);
    heap_caps_free(payload);
}
