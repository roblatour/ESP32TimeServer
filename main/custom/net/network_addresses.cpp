// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Selected and owned IPv4/IPv6 address bookkeeping.
#include "custom/net/network_addresses.h"
#include "custom/net/ethernet.h"
#include <algorithm>
#include "ESP32TimeServerSettings.h"
#include "custom/webui/network_settings.h"
#include "esp_log.h"
#include "lwip/sockets.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

SemaphoreHandle_t s_network_address_mutex = nullptr;

static_assert(PreferIPvX == 0 || PreferIPvX == 1 || PreferIPvX == 2 || PreferIPvX == 4 || PreferIPvX == 6 || PreferIPvX == 7 || PreferIPvX == 8 || PreferIPvX == 9,
              "PreferIPvX must be 0, 1, 2, 4, 6, 7, 8, or 9");

static char s_ip_address[IP_ADDRESS_TEXT_SIZE] = "";

static char s_ipv4_address[INET_ADDRSTRLEN] = "";

static char s_ipv6_address[IP_ADDRESS_TEXT_SIZE] = "";

static ipv6_address_priority_t s_ipv6_address_priority = ipv6_address_priority_t::none;

// Assigned IPv4 address in network byte order (0 = none); read lock-free by the hardware NTP path
std::atomic<uint32_t> s_own_ipv4_address_be{0};

std::atomic<uint32_t> s_own_ipv4_broadcast_be{0};

std::atomic<uint32_t> s_own_ipv6_sequence{0};

std::atomic<uint32_t> s_own_ipv6_count{0};

std::atomic<uint32_t> s_own_ipv6_addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES][4]{};

bool L2_ONLY = PreferIPvX == 7;

bool IPV4_ENABLED = !L2_ONLY && PreferIPvX != 2;

bool IPV6_ENABLED = !L2_ONLY && PreferIPvX != 1;

bool has_usable_network_address(EventBits_t event_bits)
{
    const auto PreferIPvX = webui::effective_ip_mode();
    if (L2_ONLY)
        return (event_bits & ETH_CONNECTED_BIT) != 0;
    if (PreferIPvX == 1)
        return (event_bits & ETH_GOT_IP_BIT) != 0;
    if (PreferIPvX == 2)
        return (event_bits & ETH_GOT_ROUTABLE_IP6_BIT) != 0;
    return (event_bits & (ETH_GOT_IP_BIT | ETH_GOT_ROUTABLE_IP6_BIT)) != 0;
}

static void update_selected_ip_address_locked()
{
    const auto PreferIPvX = webui::effective_ip_mode();
    const bool has_ipv4 = s_ipv4_address[0] != '\0';
    const bool has_ipv6 = s_ipv6_address[0] != '\0';

    const char *selected_address = "";
    if (PreferIPvX == 1)
        selected_address = s_ipv4_address;
    else if (PreferIPvX == 2)
        selected_address = s_ipv6_address;
    else if (PreferIPvX == 4)
        selected_address = has_ipv4 ? s_ipv4_address : s_ipv6_address;
    else if (PreferIPvX == 6)
        selected_address = has_ipv6 ? s_ipv6_address : s_ipv4_address;
    else if (strcmp(s_ip_address, s_ipv4_address) == 0 && has_ipv4)
        selected_address = s_ipv4_address;
    else if (strcmp(s_ip_address, s_ipv6_address) == 0 && has_ipv6)
        selected_address = s_ipv6_address;
    else
        selected_address = has_ipv4 ? s_ipv4_address : s_ipv6_address;

    snprintf(s_ip_address, sizeof(s_ip_address), "%s", selected_address);
}

network_address_snapshot_t get_network_address_snapshot()
{
    network_address_snapshot_t snapshot{};
    if (s_network_address_mutex != nullptr && xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) == pdTRUE)
    {
        snprintf(snapshot.selected, sizeof(snapshot.selected), "%s", s_ip_address);
        snprintf(snapshot.ipv4, sizeof(snapshot.ipv4), "%s", s_ipv4_address);
        snprintf(snapshot.ipv6, sizeof(snapshot.ipv6), "%s", s_ipv6_address);
        snapshot.ipv6_priority = s_ipv6_address_priority;
        xSemaphoreGive(s_network_address_mutex);
    }
    return snapshot;
}

void clear_network_addresses()
{
    if (s_network_address_mutex == nullptr || xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) != pdTRUE)
        return;

    s_ip_address[0] = '\0';
    s_ipv4_address[0] = '\0';
    s_ipv6_address[0] = '\0';
    s_ipv6_address_priority = ipv6_address_priority_t::none;
    s_own_ipv4_address_be.store(0, std::memory_order_relaxed);
    s_own_ipv4_broadcast_be.store(0, std::memory_order_relaxed);
    s_own_ipv6_count.store(0, std::memory_order_release);
    xSemaphoreGive(s_network_address_mutex);
}

void set_network_ipv4_address(const esp_ip4_addr_t &address, const esp_ip4_addr_t &netmask)
{
    if (s_network_address_mutex == nullptr || xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) != pdTRUE)
        return;

    snprintf(s_ipv4_address, sizeof(s_ipv4_address), IPSTR, IP2STR(&address));
    s_own_ipv4_address_be.store(address.addr, std::memory_order_relaxed);
    s_own_ipv4_broadcast_be.store(address.addr | ~netmask.addr, std::memory_order_relaxed);
    update_selected_ip_address_locked();
    xSemaphoreGive(s_network_address_mutex);
}

void clear_network_ipv4_address()
{
    if (s_network_address_mutex == nullptr || xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) != pdTRUE)
        return;

    s_ipv4_address[0] = '\0';
    s_own_ipv4_address_be.store(0, std::memory_order_relaxed);
    s_own_ipv4_broadcast_be.store(0, std::memory_order_relaxed);
    update_selected_ip_address_locked();
    xSemaphoreGive(s_network_address_mutex);
}

static ipv6_address_priority_t get_ipv6_address_priority(const struct in6_addr &address)
{
    if ((address.s6_addr[0] & 0xE0) == 0x20)
        return ipv6_address_priority_t::global_unicast;
    if ((address.s6_addr[0] & 0xFE) == 0xFC)
        return ipv6_address_priority_t::unique_local;
    return ipv6_address_priority_t::link_local;
}

bool set_network_ipv6_address(const esp_ip6_addr_t &address)
{
    struct in6_addr parsed_address{};
    memcpy(&parsed_address, address.addr, sizeof(parsed_address));
    const ipv6_address_priority_t priority = get_ipv6_address_priority(parsed_address);
    const bool is_routable = priority >= ipv6_address_priority_t::unique_local;

    char text_address[IP_ADDRESS_TEXT_SIZE] = "";
    if (inet_ntop(AF_INET6, &parsed_address, text_address, sizeof(text_address)) == nullptr)
        return false;

    if (s_network_address_mutex == nullptr || xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) != pdTRUE)
        return false;

    if (priority >= s_ipv6_address_priority)
    {
        snprintf(s_ipv6_address, sizeof(s_ipv6_address), "%s", text_address);
        s_ipv6_address_priority = priority;
        update_selected_ip_address_locked();
    }
    xSemaphoreGive(s_network_address_mutex);
    return is_routable;
}

void refresh_network_ipv6_addresses()
{
    if (!IPV6_ENABLED || s_eth_netif == nullptr)
        return;

    esp_ip6_addr_t addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES]{};
    const int address_count = esp_netif_get_all_ip6(s_eth_netif, addresses);
    if (s_network_address_mutex != nullptr && xSemaphoreTake(s_network_address_mutex, portMAX_DELAY) == pdTRUE)
    {
        s_own_ipv6_sequence.fetch_add(1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        const uint32_t count = static_cast<uint32_t>(std::clamp(address_count, 0, CONFIG_LWIP_IPV6_NUM_ADDRESSES));
        for (uint32_t index = 0; index < count; ++index)
            for (size_t word = 0; word < 4; ++word)
                s_own_ipv6_addresses[index][word].store(addresses[index].addr[word], std::memory_order_relaxed);
        s_own_ipv6_count.store(count, std::memory_order_relaxed);
        s_own_ipv6_sequence.fetch_add(1, std::memory_order_release);
        xSemaphoreGive(s_network_address_mutex);
    }
    bool routable_address_acquired = false;
    for (int index = 0; index < address_count; ++index)
        routable_address_acquired = set_network_ipv6_address(addresses[index]) || routable_address_acquired;

    if (address_count > 0)
        xEventGroupSetBits(s_net_event_group, ETH_GOT_IP6_BIT);
    if (routable_address_acquired)
        xEventGroupSetBits(s_net_event_group, ETH_GOT_ROUTABLE_IP6_BIT);
}

void log_network_ipv6_addresses()
{
    if (!IPV6_ENABLED || s_eth_netif == nullptr)
        return;

    esp_ip6_addr_t addresses[CONFIG_LWIP_IPV6_NUM_ADDRESSES]{};
    const int address_count = esp_netif_get_all_ip6(s_eth_netif, addresses);
    if (address_count == 0)
    {
        ESP_LOGW(TAG, "Ethernet IPv6 candidates: none");
        return;
    }

    for (int index = 0; index < address_count; ++index)
    {
        struct in6_addr address{};
        memcpy(&address, addresses[index].addr, sizeof(address));
        char text_address[IP_ADDRESS_TEXT_SIZE] = "";
        if (inet_ntop(AF_INET6, &address, text_address, sizeof(text_address)) == nullptr)
            continue;

        const char *type = "link-local";
        switch (get_ipv6_address_priority(address))
        {
        case ipv6_address_priority_t::global_unicast:
            type = "global-unicast";
            break;
        case ipv6_address_priority_t::unique_local:
            type = "unique-local";
            break;
        default:
            break;
        }
        ESP_LOGI(TAG, "Ethernet IPv6 candidate: %s (%s)", text_address, type);
    }
}
