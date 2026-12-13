// ESP32 Time Server
// Copyright Rob Latour, 2026
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#include "ntp_cache.h"
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define NTP_CACHE_ACTIVE_FLAG UINT32_C(0x80000000)
#define NTP_CACHE_MILLISECONDS_MASK UINT32_C(0x7fffffff)
#define NTP_CACHE_TIMEOUT_MILLISECONDS_IPV4 CACHE_TIMEOUT_MS_IPV4
#define NTP_CACHE_TIMEOUT_MILLISECONDS_IPV6 CACHE_TIMEOUT_MS_IPV6

typedef struct
{
    uint64_t prev_t2;
    uint64_t prev_t3;
    uint32_t client_ip;
    uint32_t last_seen_active;
} ntp_cache_ipv4_record_t;

typedef struct
{
    uint64_t prev_t2;
    uint64_t prev_t3;
    struct in6_addr client_ip;
    uint32_t last_seen_active;
} ntp_cache_ipv6_record_t;

_Static_assert(sizeof(ntp_cache_ipv4_record_t) == 24, "IPv4 NTP cache record layout changed");
_Static_assert(sizeof(ntp_cache_ipv6_record_t) == 40, "IPv6 NTP cache record layout changed");

static ntp_cache_ipv4_record_t s_compact_ipv4_records[MAX_TRACKED_CLIENTS_IPV4];
static ntp_cache_ipv6_record_t s_compact_ipv6_records[MAX_TRACKED_CLIENTS_IPV6];
static SemaphoreHandle_t s_mutex;

static int64_t current_time_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static uint32_t current_time_milliseconds(void)
{
    return (uint32_t)current_time_ms() & NTP_CACHE_MILLISECONDS_MASK;
}

static uint32_t elapsed_milliseconds(uint32_t now, uint32_t then)
{
    return (now - then) & NTP_CACHE_MILLISECONDS_MASK;
}

bool ntp_cache_init(void)
{
    if (s_mutex != NULL)
        return true;
    memset(s_compact_ipv4_records, 0, sizeof(s_compact_ipv4_records));
    memset(s_compact_ipv6_records, 0, sizeof(s_compact_ipv6_records));
    s_mutex = xSemaphoreCreateMutex();
    return s_mutex != NULL;
}

void ntp_cache_deinit(void)
{
    if (s_mutex != NULL)
    {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
    }
}

bool ntp_cache_find(uint32_t ip, uint64_t origin, ntp_client_record_t *record)
{
    if (s_mutex == NULL || record == NULL || xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    memset(record, 0, sizeof(*record));
    size_t match = MAX_TRACKED_CLIENTS_IPV4;
    const int64_t now_ms = current_time_ms();
    const uint32_t now = current_time_milliseconds();
    for (size_t i = 0; origin != 0 && i < MAX_TRACKED_CLIENTS_IPV4; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv4_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) != 0 &&
            s_compact_ipv4_records[i].client_ip == ip &&
            s_compact_ipv4_records[i].prev_t2 == origin &&
            elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK) <= NTP_CACHE_TIMEOUT_MILLISECONDS_IPV4)
        {
            if (match != MAX_TRACKED_CLIENTS_IPV4)
            {
                // Ambiguous cookies must fall back to basic mode, never another client's T3.
                xSemaphoreGive(s_mutex);
                return true;
            }
            match = i;
        }
    }
    if (match != MAX_TRACKED_CLIENTS_IPV4)
    {
        const ntp_cache_ipv4_record_t *const cached = &s_compact_ipv4_records[match];
        record->client_ip = cached->client_ip;
        record->prev_t2 = cached->prev_t2;
        record->prev_t3 = cached->prev_t3;
        record->last_seen_ms = now_ms -
                               (int64_t)elapsed_milliseconds(now, cached->last_seen_active & NTP_CACHE_MILLISECONDS_MASK);
        record->is_active = true;
        s_compact_ipv4_records[match].last_seen_active &= NTP_CACHE_MILLISECONDS_MASK;
    }
    xSemaphoreGive(s_mutex);
    return true;
}

bool ntp_cache_update(uint32_t ip, uint64_t t2, uint64_t t3)
{
    if (s_mutex == NULL || xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    size_t selected = 0;
    uint32_t oldest_age = 0;
    const uint32_t now = current_time_milliseconds();
    for (size_t i = 0; i < MAX_TRACKED_CLIENTS_IPV4; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv4_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) == 0)
        {
            selected = i;
            break;
        }
        const uint32_t age = elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK);
        if (age > oldest_age)
        {
            selected = i;
            oldest_age = age;
        }
    }
    s_compact_ipv4_records[selected] = (ntp_cache_ipv4_record_t){
        .prev_t2 = t2, .prev_t3 = t3, .client_ip = ip,
        .last_seen_active = now | NTP_CACHE_ACTIVE_FLAG};
    xSemaphoreGive(s_mutex);
    return true;
}

bool ntp_cache_find_ipv6(const struct in6_addr *ip, uint64_t origin, ntp_client_record_ipv6_t *record)
{
    if (s_mutex == NULL || ip == NULL || record == NULL || xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    memset(record, 0, sizeof(*record));
    size_t match = MAX_TRACKED_CLIENTS_IPV6;
    const int64_t now_ms = current_time_ms();
    const uint32_t now = current_time_milliseconds();
    for (size_t i = 0; origin != 0 && i < MAX_TRACKED_CLIENTS_IPV6; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv6_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) != 0 &&
            memcmp(&s_compact_ipv6_records[i].client_ip, ip, sizeof(*ip)) == 0 &&
            s_compact_ipv6_records[i].prev_t2 == origin &&
            elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK) <= NTP_CACHE_TIMEOUT_MILLISECONDS_IPV6)
        {
            if (match != MAX_TRACKED_CLIENTS_IPV6)
            {
                xSemaphoreGive(s_mutex);
                return true;
            }
            match = i;
        }
    }
    if (match != MAX_TRACKED_CLIENTS_IPV6)
    {
        const ntp_cache_ipv6_record_t *const cached = &s_compact_ipv6_records[match];
        record->client_ip = cached->client_ip;
        record->prev_t2 = cached->prev_t2;
        record->prev_t3 = cached->prev_t3;
        record->last_seen_ms = now_ms -
                               (int64_t)elapsed_milliseconds(now, cached->last_seen_active & NTP_CACHE_MILLISECONDS_MASK);
        record->is_active = true;
        s_compact_ipv6_records[match].last_seen_active &= NTP_CACHE_MILLISECONDS_MASK;
    }
    xSemaphoreGive(s_mutex);
    return true;
}

bool ntp_cache_update_ipv6(const struct in6_addr *ip, uint64_t t2, uint64_t t3)
{
    if (s_mutex == NULL || ip == NULL || xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    size_t selected = 0;
    uint32_t oldest_age = 0;
    const uint32_t now = current_time_milliseconds();
    for (size_t i = 0; i < MAX_TRACKED_CLIENTS_IPV6; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv6_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) == 0)
        {
            selected = i;
            break;
        }
        const uint32_t age = elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK);
        if (age > oldest_age)
        {
            selected = i;
            oldest_age = age;
        }
    }
    s_compact_ipv6_records[selected] = (ntp_cache_ipv6_record_t){
        .prev_t2 = t2, .prev_t3 = t3, .client_ip = *ip,
        .last_seen_active = now | NTP_CACHE_ACTIVE_FLAG};
    xSemaphoreGive(s_mutex);
    return true;
}

void ntp_cache_purge_expired(void)
{
    if (s_mutex == NULL || xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE)
        return;

    const uint32_t now = current_time_milliseconds();
    for (size_t i = 0; i < MAX_TRACKED_CLIENTS_IPV4; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv4_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) != 0 &&
            elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK) > NTP_CACHE_TIMEOUT_MILLISECONDS_IPV4)
            memset(&s_compact_ipv4_records[i], 0, sizeof(s_compact_ipv4_records[i]));
    }
    for (size_t i = 0; i < MAX_TRACKED_CLIENTS_IPV6; ++i)
    {
        const uint32_t last_seen_active = s_compact_ipv6_records[i].last_seen_active;
        if ((last_seen_active & NTP_CACHE_ACTIVE_FLAG) != 0 &&
            elapsed_milliseconds(now, last_seen_active & NTP_CACHE_MILLISECONDS_MASK) > NTP_CACHE_TIMEOUT_MILLISECONDS_IPV6)
            memset(&s_compact_ipv6_records[i], 0, sizeof(s_compact_ipv6_records[i]));
    }
    xSemaphoreGive(s_mutex);
}
