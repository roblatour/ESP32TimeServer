#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "custom/app/runtime_config.h"
#include "custom/app/startup.h"
#include "custom/app_metadata.h"
#include "custom/core/board.h"
#include "custom/core/system.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/mqtt/mqtt_storage.h"
#include "custom/net/network_addresses.h"
#include "custom/timing/pps_capture.h"
#include "custom/webui/network_settings.h"
#include "custom/webui/timing_settings.h"
#include "custom/webui/webui.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_private/esp_psram_extram.h"
#include "esp_psram.h"
#include "freertos/task.h"
#include "nvs_flash.h"

// Console setup failures must stop startup, as they do on the device.
#undef ESP_ERROR_CHECK
#define ESP_ERROR_CHECK(expression) assert((expression) == ESP_OK)

#define TAG startup_TAG
#include "custom/app/startup.cpp"
#undef TAG
#include "../../main/main.cpp"

static std::vector<std::string> s_silenced_log_tags;
void esp_log_level_set(const char *tag, esp_log_level_t level)
{
    if (level == ESP_LOG_NONE)
        s_silenced_log_tags.emplace_back(tag);
}

static std::vector<std::string> s_events;
static std::vector<std::string> s_console_messages;
static esp_err_t s_nvs_error = ESP_OK, s_ota_error = ESP_OK, s_mark_error = ESP_OK, s_console_error = ESP_OK;
static esp_err_t s_psram_init_error = ESP_OK, s_psram_heap_error = ESP_OK;
static unsigned s_logs = 0, s_console_calls = 0, s_mark_calls = 0;
static unsigned s_psram_inits = 0, s_psram_tests = 0, s_psram_adds = 0, s_psram_malloc_enables = 0;
static bool s_nvs_passed = false, s_null_running = false;
static bool s_psram_initialized = false, s_psram_test_ok = true;
static uart_port_t s_console_port = UART_NUM_1;
static uint32_t s_console_baud = 0;
static esp_partition_t s_running;
static esp_ota_img_states_t s_ota_state = ESP_OTA_IMG_VALID;
static int s_current_task;

const char *esp_err_to_name(esp_err_t) { return "mock error"; }
void esp_log_write(esp_log_level_t, const char *, const char *format, ...)
{
    ++s_logs;
    char message[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    s_console_messages.emplace_back(message);
}
const app_metadata_t *get_app_metadata()
{
    static const app_metadata_t meta{"Startup test", "0", "Copyright", "MIT", "", "", "", ""};
    s_events.emplace_back("console");
    return &meta;
}
void vTaskDelay(TickType_t) {}

esp_err_t nvs_flash_init()
{
    s_events.emplace_back("nvs-init");
    return s_nvs_error;
}
esp_err_t uart_set_baudrate(uart_port_t port, uint32_t baud)
{
    ++s_console_calls;
    s_console_port = port;
    s_console_baud = baud;
    return s_console_error;
}
bool esp_psram_is_initialized()
{
    s_events.emplace_back("psram");
    return s_psram_initialized;
}
esp_err_t esp_psram_init()
{
    ++s_psram_inits;
    if (s_psram_init_error == ESP_OK)
        s_psram_initialized = true;
    return s_psram_init_error;
}
bool esp_psram_extram_test()
{
    ++s_psram_tests;
    return s_psram_test_ok;
}
esp_err_t esp_psram_extram_add_to_heap_allocator()
{
    ++s_psram_adds;
    return s_psram_heap_error;
}
#if CONFIG_SPIRAM
void heap_caps_malloc_extmem_enable(size_t threshold)
{
    assert(threshold == CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL);
    ++s_psram_malloc_enables;
}
#endif
const esp_partition_t *esp_ota_get_running_partition()
{
    s_events.emplace_back("ota");
    return s_null_running ? nullptr : &s_running;
}
esp_err_t esp_ota_get_state_partition(const esp_partition_t *partition, esp_ota_img_states_t *state)
{
    assert(partition == &s_running);
    *state = s_ota_state;
    return s_ota_error;
}
esp_err_t esp_ota_mark_app_valid_cancel_rollback()
{
    ++s_mark_calls;
    return s_mark_error;
}

bool L2_ONLY = true, IPV4_ENABLED = false, IPV6_ENABLED = false;
mqtt_runtime::Settings s_mqtt_settings;
std::atomic<bool> s_tf_queue_available{false};
mqtt_ram_queue_t *s_mqtt_ram_queue = nullptr;

static bool s_boot_access_enabled = true, s_external_switch_requested = false;
static unsigned s_webui_starts = 0;
static void (*s_ote_service_callback)() = nullptr;
static int s_ptp_holdover_supported = -1;
static webui::NetworkSettings s_network;
static webui::TimingSettings s_timing;
bool webui::boot_access_enabled() { return s_boot_access_enabled; }
bool webui::external_switch_requested() { return s_external_switch_requested; }
bool webui::load_boot_settings(bool) { return false; }
uint8_t webui::effective_ip_mode() { return 0; }
const webui::TimingSettings &webui::effective_timing() { return s_timing; }
const webui::NetworkSettings &webui::effective_network() { return s_network; }
void webui::set_ptp_holdover_supported(bool supported) { s_ptp_holdover_supported = supported ? 1 : 0; }
void webui::set_ote_service_callback(void (*callback)()) { s_ote_service_callback = callback; }
void webui::start(bool, int, esp_netif_obj *(*)(), Status (*)(), std::time_t (*)(),
                  size_t (*)(int64_t &, ptp::ActiveFollower *, size_t), void (*)(std::time_t, char *, size_t, bool),
                  uint32_t, void (*)(const char *))
{
    ++s_webui_starts;
}

void apply_webui_time_service_settings() { s_events.emplace_back("webui-settings"); }
void apply_webui_feature_settings() { s_events.emplace_back("webui-features"); }
void check_NTP_and_PTP_settings() { s_events.emplace_back("settings"); }
int check_feature_settings(bool)
{
    s_events.emplace_back("features");
    return -1;
}
uint32_t validate_board_configuration()
{
    s_events.emplace_back("board");
    return 103;
}
void setup_pps_input() { s_events.emplace_back("pps"); }
void setup_mqtt_tf_queue() { s_events.emplace_back("tf"); }
// The real setup_NVS_storage loads saved calibration only when NVS initialized.
void load_pps_isr_latency_from_nvs()
{
    s_events.emplace_back("nvs-storage");
    s_nvs_passed = true;
}
TaskHandle_t xTaskGetCurrentTaskHandle() { return reinterpret_cast<TaskHandle_t>(&s_current_task); }
bool start_ethernet_setup_task(TaskHandle_t task) { return task == reinterpret_cast<TaskHandle_t>(&s_current_task); }
void setup_the_gnss() { s_events.emplace_back("gnss"); }
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t timeout)
{
    // The Ethernet setup task notifies twice, so each wait consumes one notification.
    assert(clear == pdFALSE && timeout == portMAX_DELAY);
    s_events.emplace_back("ethernet-wait");
    return 1;
}
void setup_for_ote_updates() { s_events.emplace_back("ote"); }

static void test_nvs()
{
    for (const esp_err_t error : {ESP_ERR_NVS_NO_FREE_PAGES, ESP_ERR_NVS_NEW_VERSION_FOUND, ESP_FAIL})
    {
        s_nvs_error = error;
        const unsigned logs = s_logs;
        assert(!initialize_nvs_storage() && s_logs > logs);
    }
    s_nvs_error = ESP_OK;
    assert(initialize_nvs_storage());
    std::puts("PASS: explicit NVS initialization and non-destructive failure handling");
}

static void test_console()
{
    const unsigned calls = s_console_calls;
    assert(configure_console() == ESP_OK);
#if CONFIG_ESP_CONSOLE_UART
    assert(s_console_calls == calls + 1 && s_console_port == UART_NUM_0);
    assert(s_console_baud == static_cast<uint32_t>(serialMonitorSpeed));
    s_console_error = ESP_FAIL;
    assert(configure_console() == ESP_FAIL);
    s_console_error = ESP_OK;
#else
    assert(s_console_calls == calls);
#endif
    std::puts("PASS: configured native console selection does not use GNSS UART1");
}

static void test_opening_messages()
{
    const auto print_banner = [](bool configuration_ready)
    {
        s_console_messages.clear();
        write_opening_messages_to_the_console(configuration_ready);
    };
    const auto expect_message = [](const char *message)
    {
        assert(std::find(s_console_messages.begin(), s_console_messages.end(), message) != s_console_messages.end());
    };

    L2_ONLY = false;
    mqttEnabled = true;
    s_mqtt_settings.enabled = true;
    mqttUseTFCard = true;
    s_boot_access_enabled = false;
    print_banner(true);
    expect_message("WebUI access mode: Disabled");
    expect_message("Debug: Disabled");
    expect_message("TF card MQTT queue: Disabled (MQTT QoS 0)");

    s_boot_access_enabled = true;
    s_external_switch_requested = true;
    s_mqtt_settings.qos = 2;
    mqttUseTFCard = false;
    int ram_queue = 0;
    s_mqtt_ram_queue = reinterpret_cast<mqtt_ram_queue_t *>(&ram_queue);
    print_banner(true);
    expect_message("WebUI access mode: Controlled by external switch");
    expect_message("TF card MQTT queue: Disabled by configuration; using RAM queue");

    mqttUseTFCard = true;
    s_mqtt_ram_queue = nullptr;
    print_banner(false);
    expect_message("WebUI access mode: Disabled");
    expect_message("TF card MQTT queue: Unavailable or startup checks failed; RAM queue unavailable");

    s_external_switch_requested = false;
    s_tf_queue_available = true;
    print_banner(true);
    expect_message("WebUI access mode: Enabled");
    expect_message("TF card MQTT queue: Enabled; startup FAT32 and read/write checks passed");

    mqttEnabled = false;
    s_mqtt_settings = {};
    s_tf_queue_available = false;
    std::puts("PASS: startup banner reports boot WebUI mode, debug, and effective MQTT queue status");
}

static void test_psram()
{
#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT
#if CONFIG_SPIRAM_USE_MALLOC
    constexpr unsigned malloc_enables_per_add = 1;
#else
    constexpr unsigned malloc_enables_per_add = 0;
#endif
    s_psram_initialized = false;
    initialize_delayed_psram();
    assert(s_psram_inits == 1 && s_psram_tests == 1 && s_psram_adds == 1 &&
           s_psram_malloc_enables == malloc_enables_per_add);
    initialize_delayed_psram();
    assert(s_psram_inits == 1 && s_psram_tests == 2 && s_psram_adds == 2 &&
           s_psram_malloc_enables == 2 * malloc_enables_per_add);
    s_psram_initialized = false;
    s_psram_init_error = ESP_FAIL;
    unsigned logs = s_logs;
    initialize_delayed_psram();
    assert(s_logs == logs + 1 && s_psram_adds == 2);
    s_psram_init_error = ESP_OK;
    s_psram_test_ok = false;
    logs = s_logs;
    initialize_delayed_psram();
    assert(s_logs == logs + 1 && s_psram_adds == 2);
    logs = s_logs;
    initialize_delayed_psram();
    assert(s_logs == logs + 1 && s_psram_adds == 2);
    s_psram_test_ok = true;
    s_psram_heap_error = ESP_FAIL;
    logs = s_logs;
    initialize_delayed_psram();
    assert(s_logs == logs + 1 && s_psram_adds == 3 && s_psram_malloc_enables == 2 * malloc_enables_per_add);
    s_psram_heap_error = ESP_OK;
#else
    initialize_delayed_psram();
    assert(s_psram_inits == 0 && s_psram_adds == 0);
#endif
    std::puts("PASS: delayed PSRAM initialization and failure handling");
}

static void test_rollback()
{
#if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    s_ota_state = ESP_OTA_IMG_VALID;
    s_ota_error = ESP_ERR_NOT_SUPPORTED;
    confirm_ota_image_is_good();
    assert(s_mark_calls == 0);
    s_ota_error = ESP_OK;
    confirm_ota_image_is_good();
    assert(s_mark_calls == 0);
    s_ota_state = ESP_OTA_IMG_PENDING_VERIFY;
    confirm_ota_image_is_good();
    assert(s_mark_calls == 1);
    s_mark_error = ESP_FAIL;
    unsigned logs = s_logs;
    confirm_ota_image_is_good();
    assert(s_mark_calls == 2 && s_logs == logs + 1);
    s_mark_error = ESP_OK;
    s_ota_error = ESP_FAIL;
    logs = s_logs;
    confirm_ota_image_is_good();
    assert(s_mark_calls == 2 && s_logs == logs + 1);
    s_ota_error = ESP_OK;
    s_null_running = true;
    logs = s_logs;
    confirm_ota_image_is_good();
    assert(s_logs == logs + 1);
    s_null_running = false;
#else
    confirm_ota_image_is_good();
    assert(s_mark_calls == 0);
#endif
    std::puts("PASS: native OTA pending-image confirmation and explicit errors");
}

static void test_startup_order()
{
    s_events.clear();
    s_nvs_error = ESP_OK;
    s_ota_error = ESP_OK;
    s_ota_state = ESP_OTA_IMG_VALID;
    s_psram_initialized = false;
    const unsigned webui_starts = s_webui_starts;
    s_silenced_log_tags.clear();
    app_main();
    assert(s_webui_starts == webui_starts + 1);
    assert(s_ote_service_callback == OTE_update_listener_callback);
    // Without debugEnabled, startup silences the HTTPS server's transport logs before anything else runs.
    assert((s_silenced_log_tags == std::vector<std::string>{"esp_https_server", "esp-tls-mbedtls", "httpd"}));
    assert(s_ptp_holdover_supported == 1);
    assert(!L2_ONLY && IPV4_ENABLED && IPV6_ENABLED);
    assert(s_events.size() >= 10 && s_events[0] == "pps");
    size_t index = 1;
#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT
    assert(s_events[index++] == "psram");
#endif
#if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    assert(s_events[index++] == "ota");
#endif
    assert(s_events[index++] == "nvs-init");
    // Runtime time-service and feature settings are validated after saved settings load and before any service starts.
    assert(s_events[index++] == "webui-settings");
    assert(s_events[index++] == "webui-features");
    assert(s_events[index++] == "settings");
    assert(s_events[index++] == "tf");
    assert(s_events[index++] == "console");
    assert(s_events[index++] == "nvs-storage" && s_nvs_passed);
    // Feature-switch and board checks run immediately before the WebUI starts.
    assert(s_events[index++] == "features");
    assert(s_events[index++] == "board");
    // GNSS waits only for the Ethernet driver and hardware clock, not for the network connection;
    // network-dependent services still wait for the connection.
    assert(s_events[index++] == "ethernet-wait");
    assert(s_events[index++] == "gnss");
    assert(s_events[index++] == "ethernet-wait");
    assert(s_events[index] == "ote");

    s_nvs_error = ESP_ERR_NVS_NO_FREE_PAGES;
    s_nvs_passed = false;
    s_console_messages.clear();
    app_main();
    assert(!s_nvs_passed);
    assert(std::find(s_console_messages.begin(), s_console_messages.end(),
                     "NVS initialization failed. GNSS module settings persistence is unavailable.") != s_console_messages.end());
    std::puts("PASS: early PPS registration and NVS-before-user startup ordering");
}

int main()
{
    test_nvs();
    test_console();
    test_opening_messages();
    test_psram();
    test_rollback();
    test_startup_order();
}
