// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Time-base utilities: uptime, TAI/UTC leap handling, civil date conversion and timing log macros.
#pragma once

#include "custom/leap_seconds.h"
#include "ESP32TimeServerSettings.h"
#include "esp_log.h"

uint32_t uptime_ms();

extern timescale::LeapState s_leap_state;
extern std::atomic<bool> s_timescale_requalification_required;
time_t utc_now();

#define TIMING_LOGI(...)           \
    do                             \
    {                              \
        if (debugEnabled)          \
            ESP_LOGI(__VA_ARGS__); \
    } while (0)

#define TIMING_LOGW(...)           \
    do                             \
    {                              \
        if (debugEnabled)          \
            ESP_LOGW(__VA_ARGS__); \
    } while (0)

#define TIMING_LOGE(...)           \
    do                             \
    {                              \
        if (debugEnabled)          \
            ESP_LOGE(__VA_ARGS__); \
    } while (0)

void format_local_date_time(time_t utc_time, char *date_string, size_t date_size, char *time_string, size_t time_size);

void get_uptime(char *buffer, size_t buffer_size);

time_t epoch_from_utc(int year, int month, int day, int hour, int minute, int second);
