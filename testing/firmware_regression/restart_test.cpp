// Exercises the real controlled restart deadline in main/custom/core/system.cpp.
#include <cassert>
#include <cstring>
#include "custom/core/system.cpp"

static esp_err_t s_create_result = ESP_OK, s_start_result = ESP_OK;
static esp_timer_cb_t s_callback = nullptr;
static uint64_t s_deadline_us = 0;
static unsigned s_start_calls = 0, s_restarts = 0, s_logs = 0;
static const esp_timer_handle_t s_timer = reinterpret_cast<esp_timer_handle_t>(uintptr_t{0x1000});
static bool s_armed = false;
void esp_log_write(esp_log_level_t, const char *, const char *, ...) { ++s_logs; }
const char *esp_err_to_name(esp_err_t) { return "injected timer error"; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer)
{
    assert(std::strcmp(args->name, "restart_deadline") == 0);
    s_callback = args->callback;
    *timer = s_timer;
    return s_create_result;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout_us)
{
    assert(timer == s_timer);
    ++s_start_calls;
    s_deadline_us = timeout_us;
    s_armed = s_start_result == ESP_OK;
    return s_start_result;
}
void vTaskDelay(TickType_t) { assert(s_armed); }
// The MQTT restart notification is always compiled; this fixture runs with MQTT disabled at runtime.
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t)
{
    assert(false);
    return pdFALSE;
}
int esp_mqtt_client_publish(esp_mqtt_client_handle_t, const char *, const char *, int, int, int)
{
    assert(false);
    return -1;
}
esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *)
{
    assert(false);
    return ESP_FAIL;
}
struct Restart
{
};
void esp_restart()
{
    ++s_restarts;
    throw Restart{};
}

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
    mqttEnabled = false;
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
    s_create_result = ESP_FAIL;
    s_armed = false;
    request_restart();
    assert(s_start_calls == 1 && s_restarts == 3);
    s_create_result = ESP_OK;
    s_start_result = ESP_FAIL;
    request_restart();
    assert(s_start_calls == 2 && !s_armed && s_restarts == 4);
    std::puts("PASS: five-second restart deadline, independent reset callback, immediate reset on timer failure");
}
