#include <algorithm>
#include <atomic>
#include <cassert>
#include <cctype>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include "custom/app/startup.h"
#include "custom/timing/pps_capture.h"
#include "custom/ui/lcd.h"
#include "custom/webui/network_settings.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "custom/gnss/gnss_startup.cpp"

static std::vector<std::string> s_logs;
void esp_log_write(esp_log_level_t, const char *, const char *format, ...)
{
    char text[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    s_logs.emplace_back(text);
}

static webui::NetworkSettings s_network;
const webui::NetworkSettings &webui::effective_network() { return s_network; }

enum class Scenario { jitter, invalid_gnss, missing_pps, slow_queries };
static Scenario s_scenario;
static int64_t s_now_us;
static int64_t s_last_delivered_edge;
static uint32_t s_queries;
static std::vector<std::string> s_messages;

extern "C" int64_t esp_timer_get_time(void)
{
    assert(s_now_us < 90000000);
    return s_now_us;
}

void display_line(uint8_t, const char *text, bool)
{
    assert(std::string(text) != "Dwelling for 0 secs");
    s_messages.emplace_back(text);
}

void vTaskDelay(TickType_t ms)
{
    s_now_us += static_cast<int64_t>(ms) * 1000;
}

bool current_gnss_timing_is_valid()
{
    ++s_queries;
    s_now_us += (s_queries % 2 == 0) ? 300000 : 10000;
    if (s_scenario == Scenario::slow_queries && s_now_us < 20000000)
        s_now_us += 1500000;
    return s_scenario != Scenario::invalid_gnss ||
           s_now_us < 15500000 || s_now_us >= 20000000;
}

void clear_pps_events()
{
    s_last_delivered_edge = s_now_us / 1000000 * 1000000;
}

bool wait_for_pps_capture_event(PpsCaptureEvent *event, TickType_t)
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

int main()
{
    const std::string names[] = {"ESP32TimeServer198", "A", std::string(63, 'Z')};
    const std::string lowercase_names[] = {"esp32timeserver198", "a", std::string(63, 'z')};
    for (size_t i = 0; i < 3; ++i)
    {
        const std::string &name = names[i];
        std::string host = name;
        std::snprintf(s_network.values[static_cast<size_t>(webui::NetworkField::host)].data(),
                      s_network.values[0].size(), "%s", host.c_str());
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
