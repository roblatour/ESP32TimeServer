// Drives the real MQTT owner task and setup in main/custom/mqtt/mqtt_service.cpp through live policy changes.
// vTaskDelay advances the fake tick count, applies the next WebUI policy and ends the task after the last step.
#include <array>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <string>
#include "custom/mqtt/mqtt_service.cpp"

static webui::MqttSettings requested;
static bool ready = false, fail_init = false, fail_queue = false, fail_task = false, fail_local_time = false;
static const char *local_zone = "-0500";
static unsigned mutex_calls = 0, fail_mutex_at = 0;
static TickType_t now = 0;
static unsigned starts = 0, stops = 0, destroys = 0, allocations = 0, tasks = 0, iteration = 0;
static size_t created_queue_depth = 0, created_queue_item_size = 0;
static std::array<uint8_t, sizeof(mqtt_ntp_event_t)> last_queued_event{};
static unsigned queued_events = 0;
static std::string broker, username, password, topic;
static int handle_token = 0;

template <typename Handle>
static Handle fake_handle()
{
    return reinterpret_cast<Handle>(&handle_token);
}

esp_mqtt_client_handle_t esp_mqtt_client_init(const esp_mqtt_client_config_t *config)
{
    if (fail_init)
        return nullptr;
    broker = config->broker.address.uri;
    username = config->credentials.username;
    password = config->credentials.authentication.password;
    topic = config->session.last_will.topic;
    return fake_handle<esp_mqtt_client_handle_t>();
}
esp_err_t esp_mqtt_client_register_event(esp_mqtt_client_handle_t, esp_mqtt_event_id_t, esp_event_handler_t, void *)
{
    return ESP_OK;
}
esp_err_t esp_mqtt_client_start(esp_mqtt_client_handle_t)
{
    ++starts;
    s_mqtt_connected = true;
    return ESP_OK;
}
esp_err_t esp_mqtt_client_stop(esp_mqtt_client_handle_t)
{
    ++stops;
    return ESP_OK;
}
esp_err_t esp_mqtt_client_destroy(esp_mqtt_client_handle_t)
{
    ++destroys;
    return ESP_OK;
}
int esp_mqtt_client_publish(esp_mqtt_client_handle_t, const char *, const char *, int, int, int) { return 1; }
// The TF card is never available here; these keep the generated fakes free of the host dirent type.
DIR *opendir(const char *) { return nullptr; }
dirent *readdir(DIR *) { return nullptr; }
int closedir(DIR *) { return 0; }
esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *) { return ESP_FAIL; }
bool mqtt_allocate_ram_queue()
{
    ++allocations;
    return true;
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
SemaphoreHandle_t xSemaphoreCreateMutex()
{
    return ++mutex_calls == fail_mutex_at ? nullptr : fake_handle<SemaphoreHandle_t>();
}
QueueHandle_t xQueueCreate(UBaseType_t depth, UBaseType_t item_size)
{
    created_queue_depth = depth;
    created_queue_item_size = item_size;
    return fail_queue ? nullptr : fake_handle<QueueHandle_t>();
}
BaseType_t xQueueSend(QueueHandle_t queue, const void *event, TickType_t wait)
{
    assert(queue == s_mqtt_ntp_event_queue && wait == 0);
    std::memcpy(last_queued_event.data(), event, last_queued_event.size());
    ++queued_events;
    return pdTRUE;
}
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *,
                                   BaseType_t)
{
    ++tasks;
    return fail_task ? pdFAIL : pdPASS;
}
TickType_t xTaskGetTickCount() { return now; }
namespace webui
{
void set_mqtt_ready(bool value) { ready = value; }
bool mqtt_settings_snapshot(MqttSettings &out)
{
    out = requested;
    return true;
}
bool local_time(std::time_t, std::tm &out, char *zone, size_t capacity, bool numeric_offset)
{
    assert(numeric_offset);
    if (fail_local_time)
        return false;
    out.tm_year = 126;
    out.tm_mon = 11;
    out.tm_mday = 6;
    out.tm_hour = 15;
    out.tm_min = 56;
    out.tm_sec = 30;
    std::snprintf(zone, capacity, "%s", local_zone);
    return true;
}
}

static void set_enabled(bool enabled)
{
    requested.features = enabled ? webui::feature_mqtt : 0;
    mqttEnabled = enabled;
}

void vTaskDelay(TickType_t delay)
{
    now += delay;
    ++iteration;
    if (iteration == 1)
    {
        assert(starts == 0 && !s_webui_mqtt_report_scheduled && allocations == 0);
        set_enabled(true);
        ++requested.generation;
    }
    else if (iteration == 2)
    {
        assert(starts == 1 && s_webui_mqtt_report_scheduled);
        requested.device.mqtt_broker[0] = 'b';
        requested.secrets.values[static_cast<size_t>(webui::SecretField::mqtt_username)][0] = 'u';
        requested.secrets.values[static_cast<size_t>(webui::SecretField::mqtt_password)][0] = 'p';
        requested.device.mqtt_topic[0] = 't';
        requested.device.mqtt_port = 1884;
        requested.qos = 2;
        requested.report_seconds = 1;
        requested.device.mqtt_retain = false;
        ++requested.generation;
    }
    else if (iteration == 3)
    {
        assert(starts == 2 && stops == 1 && destroys == 1 && allocations == 1);
        // The destination change discarded the report queued for the previous broker.
        assert(s_mqtt_queued_messages_discarded == 1 && s_mqtt_ram_queue->count() == 0);
        assert(broker == "mqtt://b:1884" && username == "u" && password == "p" && topic == "t/status");
        assert(!s_mqtt_report_retain && s_mqtt_settings.qos == 2);
        // A rapid off/on pair is observable even though the final enable bit is unchanged.
        requested.generation += 2;
    }
    else if (iteration == 4)
    {
        assert(starts == 3 && stops == 2 && s_mqtt_queued_messages_discarded == 1);
        set_enabled(false);
        ++requested.generation;
    }
    else if (iteration == 5)
    {
        assert(stops == 3 && s_mqtt_client == nullptr && !s_webui_mqtt_report_scheduled);
        set_enabled(true);
        ++requested.generation;
        fail_init = true;
    }
    else if (iteration == 6)
    {
        assert(s_mqtt_setup_failed && s_mqtt_client == nullptr);
        fail_init = false;
        now += 5000;
    }
    else if (iteration == 7)
    {
        assert(starts == 4 && !s_mqtt_setup_failed);
        throw std::runtime_error("done");
    }
}

int main()
{
    set_enabled(false);
    requested.device.mqtt_broker[0] = 'a';
    requested.report_seconds = 60;
    requested.qos = 0;
    static mqtt_ram_queue_t queue;
    uint32_t dropped = 0;
    assert(queue.push("old", 3, dropped));
    s_mqtt_ram_queue = &queue;
    setup_mqtt();
    assert(ready && tasks == 1 && s_mqtt_stats_mutex != nullptr && s_mqtt_ntp_event_queue != nullptr);
    assert(created_queue_depth == MQTT_NTP_EVENT_QUEUE_DEPTH && created_queue_item_size == 20);
    sockaddr_in ipv4{};
    ipv4.sin_family = AF_INET;
    const uint8_t ipv4_address[] = {192, 0, 2, 17};
    std::memcpy(&ipv4.sin_addr, ipv4_address, sizeof(ipv4_address));
    sockaddr_storage source{};
    std::memcpy(&source, &ipv4, sizeof(ipv4));
    mqtt_enqueue_ntp_request(source);
    mqtt_ntp_event_t event{};
    std::memcpy(&event, last_queued_event.data(), sizeof(event));
    assert(queued_events == 1 && event.address_family == AF_INET);
    assert(std::memcmp(event.address, ipv4_address, sizeof(ipv4_address)) == 0);
    sockaddr_in6 ipv6{};
    ipv6.sin6_family = AF_INET6;
    const uint8_t ipv6_address[16] = {0x20, 1, 0xdb, 8};
    std::memcpy(&ipv6.sin6_addr, ipv6_address, sizeof(ipv6_address));
    std::memcpy(&source, &ipv6, sizeof(ipv6));
    mqtt_enqueue_ntp_request(source);
    std::memcpy(&event, last_queued_event.data(), sizeof(event));
    assert(queued_events == 2 && event.address_family == AF_INET6);
    assert(std::memcmp(event.address, ipv6_address, sizeof(ipv6_address)) == 0);
    try
    {
        mqtt_service_task(nullptr);
    }
    catch (const std::runtime_error &)
    {
    }
    assert(iteration == 7);
    L2_ONLY = true;
    setup_mqtt();
    assert(!ready && tasks == 1);
    L2_ONLY = false;
    fail_mutex_at = mutex_calls + 1;
    setup_mqtt();
    assert(!ready && tasks == 1);
    fail_mutex_at = mutex_calls + 2;
    setup_mqtt();
    assert(!ready && tasks == 1 && s_mqtt_stats_mutex == nullptr);
    fail_mutex_at = 0;
    fail_queue = true;
    setup_mqtt();
    assert(!ready && tasks == 1 && s_mqtt_ntp_event_queue == nullptr);
    fail_queue = false;
    fail_task = true;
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
    s_mqtt_ram_queue = nullptr;
    std::puts("PASS: MQTT retained owner, live reconnect, coherent credentials, rapid cycles, disabled state and retries");
}