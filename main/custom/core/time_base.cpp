// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Time-base utilities: uptime, TAI/UTC leap handling, civil date conversion and timing log macros.
#include "custom/core/time_base.h"
#include "custom/webui/webui.h"
#include "esp_timer.h"

uint32_t uptime_ms()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

// The system clock, PPS model and PHC run in continuous TAI. Convert only at UTC consumers.
timescale::LeapState s_leap_state;

std::atomic<bool> s_timescale_requalification_required{true};

time_t utc_now()
{
    const time_t tai = time(nullptr);
    const auto leap = s_leap_state.read();
    return leap.valid ? static_cast<time_t>(leap.to_utc_ns(static_cast<int64_t>(tai) * 1000000000LL) / 1000000000LL) : 0;
}

void format_local_date_time(time_t utc_time, char *date_string, size_t date_size, char *time_string, size_t time_size)
{
    const auto [hour_24, padded_hour, time_zone] = webui::effective_display_format();
    struct tm local_tm{};
    char zone[8] = "";
    if (!webui::local_time(utc_time, local_tm, time_zone ? zone : nullptr, sizeof(zone)))
    {
        snprintf(date_string, date_size, "Unavailable");
        snprintf(time_string, time_size, "Unavailable");
        return;
    }

    // The values are limited to their field widths so that the compiler can prove the output length
    // (with -O2 GCC reports a possible truncation otherwise, and -Werror=all makes that an error)
    const unsigned int year = static_cast<unsigned int>(local_tm.tm_year + 1900) % 10000u;
    const unsigned int month = static_cast<unsigned int>(local_tm.tm_mon + 1) % 100u;
    const unsigned int day = static_cast<unsigned int>(local_tm.tm_mday) % 100u;
    snprintf(date_string, date_size, "%04u-%02u-%02u", year, month, day);

    unsigned int hour_value = static_cast<unsigned int>(local_tm.tm_hour) % 24u;
    if (!hour_24)
    {
        hour_value %= 12;
        if (hour_value == 0)
            hour_value = 12;
    }

    const unsigned int minute = static_cast<unsigned int>(local_tm.tm_min) % 60u;
    const unsigned int second = static_cast<unsigned int>(local_tm.tm_sec) % 61u; // 60 = leap second
    const char *hour_format = padded_hour ? "%02u:%02u:%02u" : "%u:%02u:%02u";
    int len = snprintf(time_string, time_size, hour_format, hour_value, minute, second);

    if (!hour_24 && len >= 0 && static_cast<size_t>(len) < time_size)
        len += snprintf(time_string + len, time_size - len, " %s", local_tm.tm_hour < 12 ? "AM" : "PM");

    if (time_zone && zone[0] != '\0' && len >= 0 && static_cast<size_t>(len) < time_size)
        snprintf(time_string + len, time_size - len, " %s", zone);
}

void get_uptime(char *buffer, size_t buffer_size)
{
    uint64_t total_seconds = static_cast<uint64_t>(esp_timer_get_time() / 1000000ULL);
    uint64_t days = total_seconds / 86400ULL;
    total_seconds %= 86400ULL;
    uint64_t hours = total_seconds / 3600ULL;
    total_seconds %= 3600ULL;
    uint64_t minutes = total_seconds / 60ULL;
    uint64_t seconds = total_seconds % 60ULL;
    snprintf(buffer, buffer_size, "%llu %02llu:%02llu:%02llu", days, hours, minutes, seconds);
}

static int64_t days_from_civil(int year, unsigned month, unsigned day)
{
    year -= month <= 2;
    const int era = (year >= 0 ? year : year - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(year - era * 400);
    const unsigned doy = (153U * (month + (month > 2 ? static_cast<unsigned>(-3) : 9U)) + 2U) / 5U + day - 1U;
    const unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return static_cast<int64_t>(era) * 146097LL + static_cast<int64_t>(doe) - 719468LL;
}

time_t epoch_from_utc(int year, int month, int day, int hour, int minute, int second)
{
    int64_t days = days_from_civil(year, static_cast<unsigned>(month), static_cast<unsigned>(day));
    int64_t seconds = days * 86400LL + hour * 3600LL + minute * 60LL + second;
    return static_cast<time_t>(seconds);
}
