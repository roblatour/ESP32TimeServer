#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

#define MQTT_ENABLED 0
#define pdMS_TO_TICKS(ms) (ms)
using esp_err_t = int;
using esp_timer_handle_t = void *;
static constexpr esp_err_t ESP_OK = 0;
struct esp_timer_create_args_t
{
    void (*callback)(void *);
    const char *name;
};
static constexpr const char *TAG = "test";
static esp_err_t s_create_result = ESP_OK, s_start_result = ESP_OK;
static void (*s_callback)(void *) = nullptr;
static uint64_t s_deadline_us = 0;
static unsigned s_start_calls = 0, s_restarts = 0, s_logs = 0;
static int s_timer = 0;
static bool s_armed = false;
template <typename... Args>
static void test_log(const char *, const char *, Args...) { ++s_logs; }
#define ESP_LOGI(...) test_log(__VA_ARGS__)
#define ESP_LOGW(...) test_log(__VA_ARGS__)
#define ESP_LOGE(...) test_log(__VA_ARGS__)
static const char *esp_err_to_name(esp_err_t) { return "injected timer error"; }
static esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer)
{
    assert(std::strcmp(args->name, "restart_deadline") == 0);
    s_callback = args->callback;
    *timer = &s_timer;
    return s_create_result;
}
static esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout_us)
{
    assert(timer == &s_timer);
    ++s_start_calls;
    s_deadline_us = timeout_us;
    s_armed = s_start_result == ESP_OK;
    return s_start_result;
}
[[maybe_unused]] static void vTaskDelay(uint32_t) { assert(s_armed); }
// The MQTT restart notification is always compiled; this fixture runs with MQTT disabled at runtime.
#include <atomic>
using TickType_t = uint32_t;
using SemaphoreHandle_t = void *;
using nvs_handle_t = uint32_t;
static constexpr int pdTRUE = 1, MQTT_QOS = 1, NVS_READWRITE = 1;
#include "mqtt_runtime_fixture.h"
static constexpr uint32_t MQTT_RESTART_LOCK_TIMEOUT_MS = 1, MQTT_RESTART_PUBLISH_TIMEOUT_MS = 1;
static constexpr const char *restart_NVS_NAMESPACE = "restart", *restart_NVS_KEY_PENDING = "pending";
static SemaphoreHandle_t s_mqtt_report_mutex = nullptr;
static void *s_mqtt_client = nullptr;
static const char *s_mqtt_report_topic = "test";
static bool s_mqtt_report_retain = false;
static std::atomic<bool> s_mqtt_connected{false}, s_mqtt_restart_publish_completed{false};
static std::atomic<int> s_mqtt_restart_publish_id{-1};
static int xSemaphoreTake(SemaphoreHandle_t, uint32_t)
{
    assert(false);
    return 0;
}
static int xSemaphoreGive(SemaphoreHandle_t)
{
    assert(false);
    return 0;
}
static TickType_t xTaskGetTickCount()
{
    assert(false);
    return 0;
}
static void mqtt_publish_final_report() { assert(false); }
static bool mqtt_enqueue_report(const char *)
{
    assert(false);
    return false;
}
static int esp_mqtt_client_publish(void *, const char *, const char *, int, int, bool)
{
    assert(false);
    return -1;
}
static esp_err_t nvs_open(const char *, int, nvs_handle_t *)
{
    assert(false);
    return ESP_OK;
}
static esp_err_t nvs_set_str(nvs_handle_t, const char *, const char *)
{
    assert(false);
    return ESP_OK;
}
static esp_err_t nvs_commit(nvs_handle_t)
{
    assert(false);
    return ESP_OK;
}
static void nvs_close(nvs_handle_t) { assert(false); }
struct Restart
{
};
static void esp_restart()
{
    ++s_restarts;
    throw Restart{};
}
#include "restart_under_test.h"

static void request_restart()
{
    try
    {
        controlled_restart("test");
    }
    catch (const Restart &)
    {
        return;
    }
    assert(false);
}
int main()
{
    request_restart();
    assert(s_armed && s_deadline_us == 5000000ULL && s_start_calls == 1 && s_restarts == 1);
    assert(s_logs == (debugEnabled ? 2U : 1U));
    try
    {
        s_callback(nullptr);
    }
    catch (const Restart &)
    {
    }
    assert(s_restarts == 2);
    s_create_result = 1;
    s_armed = false;
    request_restart();
    assert(s_start_calls == 1 && s_restarts == 3);
    s_create_result = ESP_OK;
    s_start_result = 1;
    request_restart();
    assert(s_start_calls == 2 && !s_armed && s_restarts == 4);
    std::puts("PASS: five-second restart deadline, independent reset callback, immediate reset on timer failure");
}
