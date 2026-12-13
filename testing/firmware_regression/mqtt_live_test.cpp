#include <array>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <string>
#include "..\..\main\custom\mqtt_runtime_settings.h"
using TickType_t = uint32_t;
using SemaphoreHandle_t = void *;
using QueueHandle_t = void *;
using esp_mqtt_client_handle_t = void *;
using sa_family_t = uint16_t;
constexpr sa_family_t AF_INET = 2, AF_INET6 = 10;
struct in_addr { uint8_t bytes[4]; };
struct in6_addr { uint8_t bytes[16]; };
struct sockaddr_in { sa_family_t sin_family; uint16_t port; in_addr sin_addr; };
struct sockaddr_in6 { sa_family_t sin6_family; uint16_t port; uint32_t flow; in6_addr sin6_addr; };
struct sockaddr_storage { sa_family_t ss_family; uint8_t bytes[126]; };
struct mqtt_ntp_event_t;
constexpr int pdTRUE = 1, pdPASS = 1, ESP_OK = 0, MQTT_EVENT_ANY = 0, MQTT_QOS = 1;
constexpr uint32_t portMAX_DELAY = UINT32_MAX;
constexpr uint32_t MQTTFrequencyOfKeepAliveRequest = 30, MQTT_QUEUED_PUBLISH_DELAY_MS = 50;
constexpr size_t MQTT_NTP_EVENT_BATCH_LIMIT = 128, MQTT_NTP_EVENT_QUEUE_DEPTH = 256;
constexpr size_t MQTT_Service_Task_Stack_Size = 4096;
constexpr uint32_t MQTTReportingPeriod = 900;
constexpr bool calculateStackSizesEnabled = false;
enum TaskToPinToCore_t { MQTT_Service };
static void report_current_task_stack_usage(TaskToPinToCore_t) {}
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_LOGI(...) ((void)0)
#define TIMING_LOGW(...) ((void)0)
static bool L2_ONLY = false;
static const char *TAG = "mqtt-test";
static SemaphoreHandle_t s_mqtt_report_mutex = nullptr, s_mqtt_stats_mutex = nullptr;
static QueueHandle_t s_mqtt_ntp_event_queue = nullptr;
static esp_mqtt_client_handle_t s_mqtt_client = nullptr;
static mqtt_runtime::Settings s_mqtt_settings, requested;
static std::atomic<bool> s_mqtt_connected{false}, s_mqtt_has_connected{false};
static std::atomic<bool> s_mqtt_setup_failed{false}, s_webui_mqtt_report_scheduled{false};
static std::atomic<bool> s_mqtt_client_table_overflown{false}, s_tf_queue_available{false};
static std::atomic<uint32_t> s_ntp_telemetry_events_dropped{0};
static bool load_shedding = false;
static std::atomic<int64_t> s_mqtt_disconnected_since_us{0};
static std::atomic<int> s_mqtt_restart_publish_id{-1};
static std::atomic<uint32_t> s_webui_next_mqtt_report_tick{0};
static std::atomic<size_t> s_mqtt_queued_messages_count{0};
static size_t s_mqtt_client_count = 0;
static char s_mqtt_uri[64], s_mqtt_report_topic[128], s_mqtt_status_topic[128], s_mqtt_payload[64];
static bool s_mqtt_report_retain = false, ready = false, fail_init = false;
static bool fail_queue = false, fail_task = false, fail_local_time = false;
static const char *local_zone = "-0500";
static unsigned mutex_calls = 0, fail_mutex_at = 0;
static uint32_t now = 0;
static unsigned starts = 0, stops = 0, destroys = 0, allocations = 0, reports = 0, tasks = 0;
static unsigned iteration = 0;
static size_t created_queue_depth = 0, created_queue_item_size = 0;
static std::array<uint8_t, 20> last_queued_event{};
static unsigned queued_events = 0;
static std::string broker, username, password, topic;
struct esp_mqtt_client_config_t
{
    struct { struct { const char *uri; } address; } broker;
    struct { const char *username; struct { const char *password; } authentication; } credentials;
    struct { uint32_t keepalive; struct { const char *topic, *msg; int qos, retain; } last_will; } session;
    struct { int priority; } task;
};
static void mqtt_event_handler(void *, const char *, int, void *) {}
static void *esp_mqtt_client_init(const esp_mqtt_client_config_t *config)
{
    if (fail_init) return nullptr;
    broker = config->broker.address.uri;
    username = config->credentials.username;
    password = config->credentials.authentication.password;
    topic = config->session.last_will.topic;
    return reinterpret_cast<void *>(1);
}
static int esp_mqtt_client_register_event(void *, int, decltype(&mqtt_event_handler), void *) { return ESP_OK; }
static int esp_mqtt_client_start(void *) { ++starts; s_mqtt_connected = true; return ESP_OK; }
static int esp_mqtt_client_stop(void *) { ++stops; return ESP_OK; }
static int esp_mqtt_client_destroy(void *) { ++destroys; return ESP_OK; }
static int esp_mqtt_client_publish(void *, const char *, const char *, int, int, bool) { return 1; }
static bool mqtt_allocate_ram_queue() { ++allocations; return true; }
static bool mqtt_build_report(char *, size_t) { ++reports; return true; }
static bool mqtt_build_report_alloc(char **payload, size_t *length)
{
    ++reports;
    *payload = nullptr;
    *length = 0;
    return false;
}
static void heap_caps_free(void *) {}
static bool mqtt_publish_report(const char *, size_t) { return true; }
static bool mqtt_enqueue_report(const char *) { return true; }
static void mqtt_publish_pending_restart_notification() {}
static void mqtt_send_queued_messages() {}
static void mqtt_note_ntp_request(const mqtt_ntp_event_t &) {}
static bool ntp_load_shedding_active() { return load_shedding; }
static int xSemaphoreTake(void *, uint32_t) { return pdTRUE; }
static int xSemaphoreGive(void *) { return pdTRUE; }
static void *xSemaphoreCreateMutex()
{
    return ++mutex_calls == fail_mutex_at ? nullptr : reinterpret_cast<void *>(1);
}
static void *xQueueCreate(size_t depth, size_t item_size)
{
    created_queue_depth = depth;
    created_queue_item_size = item_size;
    return fail_queue ? nullptr : reinterpret_cast<void *>(1);
}
static int xQueueReceive(void *, void *, int) { return 0; }
static int xQueueSend(void *queue, const void *event, uint32_t wait)
{
    assert(queue == s_mqtt_ntp_event_queue && wait == 0);
    std::memcpy(last_queued_event.data(), event, last_queued_event.size());
    ++queued_events;
    return pdTRUE;
}
static void xQueueReset(void *) {}
static int xTaskCreatePinnedToCore(void (*)(void *), const char *, size_t, void *, int, void *, int)
{ ++tasks; return fail_task ? 0 : pdPASS; }
static TickType_t xTaskGetTickCount() { return now; }
namespace webui
{
void set_mqtt_ready(bool value) { ready = value; }
bool local_time(std::time_t, std::tm &out, char *zone, size_t capacity, bool numeric_offset)
{
    assert(numeric_offset);
    if (fail_local_time)
        return false;
    out.tm_year = 126; out.tm_mon = 11; out.tm_mday = 6;
    out.tm_hour = 15; out.tm_min = 56; out.tm_sec = 30;
    std::snprintf(zone, capacity, "%s", local_zone);
    return true;
}
}
static bool mqtt_runtime_snapshot(mqtt_runtime::Settings &out) { out = requested; return true; }
static bool mqtt_policy_current() { return requested.enabled && requested.generation == s_mqtt_settings.generation; }
static unsigned destination_resets = 0;
static void mqtt_prepare_destination_queue(bool changed) { if (changed) ++destination_resets; }
static void vTaskDelay(uint32_t delay)
{
    now += delay;
    ++iteration;
    if (iteration == 1)
    {
        assert(starts == 0 && !s_webui_mqtt_report_scheduled);
        requested.enabled = true; mqttEnabled = true; ++requested.generation;
    }
    else if (iteration == 2)
    {
        assert(starts == 1 && s_webui_mqtt_report_scheduled);
        requested.broker[0] = 'b'; requested.username[0] = 'u'; requested.password[0] = 'p';
        requested.topic[0] = 't'; requested.port = 1884; requested.qos = 2;
        requested.report_seconds = 1; requested.retain = false; ++requested.generation;
    }
    else if (iteration == 3)
    {
        assert(starts == 2 && stops == 1 && destroys == 1 && allocations == 1);
        assert(destination_resets == 1);
        assert(broker == "mqtt://b:1884" && username == "u" && password == "p" && topic == "t/status");
        assert(!s_mqtt_report_retain && s_mqtt_settings.qos == 2);
        // A rapid off/on pair is observable even though the final enable bit is unchanged.
        requested.generation += 2;
    }
    else if (iteration == 4)
    {
        assert(starts == 3 && stops == 2);
        requested.enabled = false; mqttEnabled = false; ++requested.generation;
    }
    else if (iteration == 5)
    {
        assert(stops == 3 && s_mqtt_client == nullptr && !s_webui_mqtt_report_scheduled);
        requested.enabled = true; mqttEnabled = true; ++requested.generation; fail_init = true;
    }
    else if (iteration == 6)
    {
        assert(s_mqtt_setup_failed && s_mqtt_client == nullptr);
        fail_init = false; now += 5000;
    }
    else if (iteration == 7)
    {
        assert(starts == 4 && !s_mqtt_setup_failed);
        throw std::runtime_error("done");
    }
}
#include "mqtt_owner_under_test.h"
int main()
{
    mqttEnabled = false;
    requested.broker[0] = 'a';
    requested.report_seconds = 60;
    setup_mqtt();
    assert(ready && tasks == 1 && s_mqtt_stats_mutex != nullptr && s_mqtt_ntp_event_queue != nullptr);
    assert(created_queue_depth == MQTT_NTP_EVENT_QUEUE_DEPTH && created_queue_item_size == 20);
    sockaddr_in ipv4{AF_INET, 0, {{192, 0, 2, 17}}};
    sockaddr_storage source{};
    std::memcpy(&source, &ipv4, sizeof(ipv4));
    mqtt_enqueue_ntp_request(source);
    mqtt_ntp_event_t event{};
    std::memcpy(&event, last_queued_event.data(), sizeof(event));
    assert(queued_events == 1 && event.address_family == AF_INET);
    assert(std::memcmp(event.address, ipv4.sin_addr.bytes, sizeof(ipv4.sin_addr.bytes)) == 0);
    sockaddr_in6 ipv6{AF_INET6, 0, 0, {{0x20, 1, 0xdb, 8}}};
    std::memcpy(&source, &ipv6, sizeof(ipv6));
    mqtt_enqueue_ntp_request(source);
    std::memcpy(&event, last_queued_event.data(), sizeof(event));
    assert(queued_events == 2 && event.address_family == AF_INET6);
    assert(std::memcmp(event.address, ipv6.sin6_addr.bytes, sizeof(ipv6.sin6_addr.bytes)) == 0);
    try { mqtt_service_task(nullptr); } catch (const std::runtime_error &) {}
    assert(iteration == 7);
    L2_ONLY = true;
    setup_mqtt();
    assert(!ready && tasks == 1);
    L2_ONLY = false; fail_mutex_at = mutex_calls + 1;
    setup_mqtt();
    assert(!ready && tasks == 1);
    fail_mutex_at = mutex_calls + 2;
    setup_mqtt();
    assert(!ready && tasks == 1 && s_mqtt_stats_mutex == nullptr);
    fail_mutex_at = 0; fail_queue = true;
    setup_mqtt();
    assert(!ready && tasks == 1 && s_mqtt_ntp_event_queue == nullptr);
    fail_queue = false; fail_task = true;
    setup_mqtt();
    assert(!ready);
    char time[25] = "unchanged";
    format_time_to_ISO8601(1, time, sizeof(time));
    assert(std::strcmp(time, "2026-12-06T15:56:30-0500") == 0);
    fail_local_time = true;
    format_time_to_ISO8601(1, time, sizeof(time));
    assert(time[0] == '\0');
    char guard = 'x';
    format_time_to_ISO8601(1, &guard, 0);
    assert(guard == 'x');
    fail_local_time = false;
    local_zone = "EST";
    format_time_to_ISO8601(1, time, sizeof(time));
    assert(time[0] == '\0');
    local_zone = "-0500";
    std::memset(time, 'x', sizeof(time));
    format_time_to_ISO8601(1, time, sizeof(time) - 1);
    assert(time[0] == '\0' && time[24] == 'x');
    std::puts("PASS: MQTT retained owner, live reconnect, coherent credentials, rapid cycles, disabled state and retries");
}
