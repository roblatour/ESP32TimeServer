#include <algorithm>
#include <atomic>
#include <cassert>
#include <cctype>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#define RGB_LED_MODULE 1
#define pdMS_TO_TICKS(ms) (ms)
#define TIMING_LOGI(...) do {} while (0)
#define TIMING_LOGW(...) do {} while (0)
static std::vector<std::string> s_logs;
static void log_message(const char *, const char *format, ...)
{
    char text[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    s_logs.emplace_back(text);
}
#define ESP_LOGI(...) log_message(__VA_ARGS__)
#define ESP_LOGW(...) log_message(__VA_ARGS__)
#define ESP_ERROR_CHECK(result) assert((result) == 0)

#include "webui_host_stub.h"

static const char *TAG = "startup-test";
static const char *HostName = "";
static bool IPV4_ENABLED = true, IPV6_ENABLED = true, L2_ONLY = false, webUIEnabled = true;
static std::atomic<bool> s_ntp_external_responses_enabled{false}, s_ntp_server_ready{true};
static std::atomic<bool> s_ptp_l2_worker_ready{false}, s_ptp_l3_udp_worker_ready{false};
static std::atomic<bool> s_open_for_business_message_written{false};
static void *s_hardware_ntp_server_task_handle = &s_ntp_server_ready;
struct network_address_snapshot_t
{
    char ipv4[16] = "192.168.1.198";
    char ipv6[46] = "FDAC:1111:2222:1:EAF6:AFF:FEE8:14F5";
};
static int log_active_ethernet_mac() { return 0; }
static void refresh_network_ipv6_addresses() {}
static void log_network_ipv6_addresses() {}
static network_address_snapshot_t get_network_address_snapshot() { return {}; }
static std::time_t utc_now() { return 0; }
static void format_time_to_ISO8601(std::time_t, char *output, size_t size)
{
    std::snprintf(output, size, "%s", "2026-12-09T14:55:32-0500");
}

static constexpr int lcdColumns = 20;
static constexpr uint32_t gnss_Startup_Qualification_Duration_Ms = 15000;
static constexpr uint32_t gnss_Startup_Qualification_PPS_Edges = 10;
static constexpr int64_t gnss_Startup_Min_PPS_Interval_Us = 800000;
static constexpr int64_t gnss_Startup_Max_PPS_Interval_Us = 1200000;
static std::atomic<bool> s_gnss_pps_startup_qualification_in_progress{false};
struct PpsCaptureEvent
{
    int64_t approximate_edge_us = 0;
};

enum class Scenario { jitter, invalid_gnss, missing_pps, slow_queries };
static Scenario s_scenario;
static int64_t s_now_us;
static int64_t s_last_delivered_edge;
static uint32_t s_queries;
static std::vector<std::string> s_messages;

static int64_t esp_timer_get_time()
{
    assert(s_now_us < 90000000);
    return s_now_us;
}

static void display_line(uint8_t, const char *text)
{
    assert(std::string(text) != "Dwelling for 0 secs");
    s_messages.emplace_back(text);
}

static void vTaskDelay(uint32_t ms)
{
    s_now_us += static_cast<int64_t>(ms) * 1000;
}

static bool current_gnss_timing_is_valid()
{
    ++s_queries;
    s_now_us += (s_queries % 2 == 0) ? 300000 : 10000;
    if (s_scenario == Scenario::slow_queries && s_now_us < 20000000)
        s_now_us += 1500000;
    return s_scenario != Scenario::invalid_gnss ||
           s_now_us < 15500000 || s_now_us >= 20000000;
}

static void clear_pps_events()
{
    s_last_delivered_edge = s_now_us / 1000000 * 1000000;
}

static bool wait_for_pps_capture_event(PpsCaptureEvent *event, uint32_t)
{
    if (s_scenario == Scenario::missing_pps &&
        s_now_us >= 13000000 && s_now_us < 22000000)
        return false;
    const int64_t latest_edge = s_now_us / 1000000 * 1000000;
    if (latest_edge <= s_last_delivered_edge)
        return false;
    event->approximate_edge_us = latest_edge;
    s_last_delivered_edge = latest_edge;
    return true;
}

static void log_webui_certificate_expiry() {}

#include "startup_under_test.h"

int main()
{
    const std::string names[] = {"ESP32TimeServer198", "A", std::string(63, 'Z')};
    const std::string lowercase_names[] = {"esp32timeserver198", "a", std::string(63, 'z')};
    for (size_t i = 0; i < 3; ++i)
    {
        const std::string &name = names[i];
        std::string host = name;
        HostName = host.c_str();
        for (const bool enabled : {false, true})
        {
            webUIEnabled = enabled;
            s_logs.clear();
            write_open_for_business_messages_to_the_console();
            const std::string expected = "To access the Web User Interface browse to https://" + lowercase_names[i] + ".local";
            assert((std::find(s_logs.begin(), s_logs.end(), expected) != s_logs.end()) == enabled);
            assert(std::count_if(s_logs.begin(), s_logs.end(), [](const std::string &line) {
                return line.find("To access the Web User Interface") == 0;
            }) == (enabled ? 1 : 0));
            assert(std::find(s_logs.begin(), s_logs.end(), "Host name: " + name) != s_logs.end());
            assert(host == name);
        }
    }
    std::puts("PASS: startup WebUI URL uses the complete lowercase hostname for short and maximum-length names");

    for (Scenario scenario : {Scenario::jitter, Scenario::invalid_gnss,
                              Scenario::missing_pps, Scenario::slow_queries})
    {
        s_scenario = scenario;
        s_now_us = 1000000;
        s_queries = 0;
        s_messages.clear();
        assert(wait_for_gnss_startup_qualification());
        assert(!s_gnss_pps_startup_qualification_in_progress.load());
        assert(s_now_us >= 16000000);
        if (scenario == Scenario::jitter)
            assert(s_now_us < 18000000);
        if (scenario == Scenario::invalid_gnss)
        {
            assert(s_now_us >= 35000000);
            assert(std::find(s_messages.begin(), s_messages.end(), "Timing invalid") != s_messages.end());
            assert(std::find(s_messages.begin(), s_messages.end(), "Checking GNSS") != s_messages.end());
        }
        if (scenario == Scenario::missing_pps)
            assert(s_now_us >= 31000000);
        if (scenario == Scenario::slow_queries)
            assert(s_now_us >= 20000000);
    }
    std::puts("PASS: GNSS startup polling jitter, invalid timing, missing PPS, slow queries and LCD progress");
}
