// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Selected and owned IPv4/IPv6 address bookkeeping.
#pragma once

#include <atomic>
#include "custom/ntp_cache.h"
#include "custom/native_ote.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

static constexpr size_t IP_ADDRESS_TEXT_SIZE = INET6_ADDRSTRLEN;
extern SemaphoreHandle_t s_network_address_mutex;
enum class ipv6_address_priority_t : uint8_t
{
    none,
    link_local,
    unique_local,
    global_unicast
};

extern std::atomic<uint32_t> s_own_ipv4_address_be;
extern std::atomic<uint32_t> s_own_ipv4_broadcast_be;
extern std::atomic<uint32_t> s_own_ipv6_sequence;
extern std::atomic<uint32_t> s_own_ipv6_count;
extern std::atomic<uint32_t> s_own_ipv6_addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES][4];
struct network_address_snapshot_t
{
    char selected[IP_ADDRESS_TEXT_SIZE];
    char ipv4[INET_ADDRSTRLEN];
    char ipv6[IP_ADDRESS_TEXT_SIZE];
    ipv6_address_priority_t ipv6_priority;
};

extern bool L2_ONLY;
extern bool IPV4_ENABLED;
extern bool IPV6_ENABLED;
bool has_usable_network_address(EventBits_t event_bits);

network_address_snapshot_t get_network_address_snapshot();

void clear_network_addresses();

void set_network_ipv4_address(const esp_ip4_addr_t &address, const esp_ip4_addr_t &netmask);

void clear_network_ipv4_address();

bool set_network_ipv6_address(const esp_ip6_addr_t &address);

void refresh_network_ipv6_addresses();

void log_network_ipv6_addresses();
