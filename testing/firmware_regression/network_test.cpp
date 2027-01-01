// Exercises the real Ethernet driver startup, event handlers, static IP configuration and startup readiness wait in
// main/custom/net/ethernet.cpp against recorded ESP-IDF network stack calls.
#include <cassert>
#include <stdexcept>
#include <string>
#include <vector>
#include "esp_err.h"

// ESP_ERROR_CHECK aborts on the device; here a failure becomes an exception the test can observe.
static void check_idf_result(esp_err_t result)
{
    if (result != ESP_OK)
        throw std::runtime_error("IDF error");
}
#undef ESP_ERROR_CHECK
#define ESP_ERROR_CHECK(result) check_idf_result(result)

#include "custom/net/ethernet.cpp"

static esp_netif_t *const s_netif = reinterpret_cast<esp_netif_t *>(uintptr_t{0x1000});
static esp_netif_t *const s_other_netif = reinterpret_cast<esp_netif_t *>(uintptr_t{0x2000});
static const esp_eth_handle_t s_driver_handle = reinterpret_cast<esp_eth_handle_t>(uintptr_t{0x3000});
static const esp_eth_handle_t s_other_handle = reinterpret_cast<esp_eth_handle_t>(uintptr_t{0x4000});

esp_event_base_t const ETH_EVENT = "eth";
esp_event_base_t const IP_EVENT = "ip";
bool L2_ONLY = false;
bool IPV4_ENABLED = true;
bool IPV6_ENABLED = true;
std::atomic<bool> s_mqtt_has_connected{true};
std::atomic<bool> s_mqtt_connected{false};
std::atomic<int64_t> s_eth_link_connected_us{0};
std::atomic<int64_t> s_mqtt_disconnected_since_us{0};

int64_t esp_timer_get_time() { return 123456; }

static EventBits_t s_bits = 0;
static int s_ipv4_updates = 0, s_ipv6_updates = 0, s_ipv4_clears = 0, s_clears = 0;
static int s_mqtt_disconnects = 0, s_linklocal_requests = 0;
static bool s_routable = false, s_netif_up = false;
struct registered_ethernet_handler_t
{
    int32_t event;
    esp_event_handler_t handler;
    void *argument;
};
static std::vector<registered_ethernet_handler_t> s_ethernet_handlers;
static void dispatch_ethernet_event(int32_t event, esp_eth_handle_t *handle)
{
    for (const auto &entry : s_ethernet_handlers)
        if (entry.event == event || entry.event == ESP_EVENT_ANY_ID)
            entry.handler(entry.argument, ETH_EVENT, event, handle);
}
// Stands for the ESP-IDF netif glue, which brings the interface up before later handlers run.
static void netif_ethernet_event_handler(void *, esp_event_base_t, int32_t event, void *data)
{
    if (*static_cast<esp_eth_handle_t *>(data) != s_eth_handle)
        return;
    if (event == ETHERNET_EVENT_CONNECTED)
        s_netif_up = true;
    else if (event == ETHERNET_EVENT_DISCONNECTED || event == ETHERNET_EVENT_STOP)
        s_netif_up = false;
}
EventBits_t xEventGroupSetBits(EventGroupHandle_t, EventBits_t bits) { return s_bits |= bits; }
EventBits_t xEventGroupClearBits(EventGroupHandle_t, EventBits_t bits)
{
    const EventBits_t previous = s_bits;
    s_bits &= ~bits;
    return previous;
}
static int s_ipv6_refreshes = 0, s_waits = 0, s_bits_arrive_after_waits = 0;
static EventBits_t s_arriving_bits = 0;
EventBits_t xEventGroupGetBits(EventGroupHandle_t) { return s_bits; }
// Each wait stands for one 100 ms poll; scripted bits arrive after a set number of polls.
EventBits_t xEventGroupWaitBits(EventGroupHandle_t, EventBits_t bits, BaseType_t, BaseType_t, TickType_t ticks)
{
    if (++s_waits == s_bits_arrive_after_waits)
        s_bits |= s_arriving_bits;
    if (s_waits > 1000 || (ticks == portMAX_DELAY && (s_bits & bits) == 0))
        throw std::runtime_error("startup still waiting");
    assert(ticks == portMAX_DELAY || ticks == pdMS_TO_TICKS(100));
    return s_bits & bits;
}
static uint8_t s_ip_mode = 0;
static webui::NetworkSettings s_network{};
namespace webui
{
uint8_t effective_ip_mode() { return s_ip_mode; }
const NetworkSettings &effective_network() { return s_network; }
}
static void set_network(webui::NetworkField field, const char *text)
{
    assert(webui::assign_network_value(s_network, static_cast<size_t>(field), text, std::strlen(text)));
}
esp_err_t esp_netif_create_ip6_linklocal(esp_netif_t *netif)
{
    assert(netif != nullptr && netif == s_eth_netif && s_netif_up);
    ++s_linklocal_requests;
    return ESP_OK;
}
void refresh_network_ipv6_addresses() { ++s_ipv6_refreshes; }
void mqtt_note_ethernet_disconnected() { ++s_mqtt_disconnects; }
void clear_network_addresses() { ++s_clears; }
void clear_network_ipv4_address() { ++s_ipv4_clears; }
void set_network_ipv4_address(const esp_ip4_addr_t &, const esp_ip4_addr_t &) { ++s_ipv4_updates; }
bool set_network_ipv6_address(const esp_ip6_addr_t &)
{
    ++s_ipv6_updates;
    return s_routable;
}
static std::vector<std::string> s_configuration_calls;
static uint32_t s_dns_addresses[2]{};
static esp_err_t s_dhcp_result = ESP_OK;
esp_err_t esp_netif_str_to_ip4(const char *text, esp_ip4_addr_t *address)
{
    if (std::strcmp(text, "invalid") == 0 || text[0] == '\0')
        return ESP_FAIL;
    address->addr = std::strcmp(text, "192.0.2.53") == 0 ? 53 : std::strcmp(text, "192.0.2.54") == 0 ? 54
                                                                                                     : 1;
    return ESP_OK;
}
esp_err_t esp_netif_dhcpc_stop(esp_netif_t *)
{
    s_configuration_calls.emplace_back("stop_dhcp");
    return s_dhcp_result;
}
esp_err_t esp_netif_set_ip_info(esp_netif_t *, const esp_netif_ip_info_t *)
{
    s_configuration_calls.emplace_back("set_ip");
    return ESP_OK;
}
esp_err_t esp_netif_set_dns_info(esp_netif_t *, esp_netif_dns_type_t which, esp_netif_dns_info_t *info)
{
    assert(info->ip.type == ESP_IPADDR_TYPE_V4);
    if (info->ip.u_addr.ip4.addr == 0)
        return ESP_FAIL;
    s_configuration_calls.emplace_back(which == ESP_NETIF_DNS_MAIN ? "dns_main" : "dns_backup");
    s_dns_addresses[which] = info->ip.u_addr.ip4.addr;
    return ESP_OK;
}
static std::vector<std::string> s_stack_calls;
esp_err_t esp_netif_init()
{
    s_stack_calls.emplace_back("init");
    return ESP_OK;
}
esp_netif_t *esp_netif_new(const esp_netif_config_t *)
{
    s_stack_calls.emplace_back("new");
    return s_netif;
}
esp_eth_netif_glue_handle_t esp_eth_new_netif_glue(esp_eth_handle_t)
{
    s_stack_calls.emplace_back("glue");
    s_ethernet_handlers.push_back({ESP_EVENT_ANY_ID, netif_ethernet_event_handler, nullptr});
    return reinterpret_cast<esp_eth_netif_glue_handle_t>(uintptr_t{0x5000});
}
esp_err_t esp_netif_attach(esp_netif_t *, esp_netif_iodriver_handle)
{
    s_stack_calls.emplace_back("attach");
    return ESP_OK;
}
esp_err_t esp_netif_set_hostname(esp_netif_t *, const char *)
{
    s_stack_calls.emplace_back("hostname");
    return ESP_OK;
}
esp_err_t esp_event_handler_register(esp_event_base_t base, int32_t event, esp_event_handler_t handler, void *argument)
{
    if (base == ETH_EVENT)
    {
        s_stack_calls.emplace_back("eth_handler");
        s_ethernet_handlers.push_back({event, handler, argument});
    }
    else
        s_stack_calls.emplace_back("ip_handler");
    return ESP_OK;
}
esp_eth_mac_t *esp_eth_mac_new_esp32(const eth_esp32_emac_config_t *, const eth_mac_config_t *)
{
    static esp_eth_mac_t mac{};
    return &mac;
}
esp_eth_phy_t *esp_eth_phy_new_generic(const eth_phy_config_t *)
{
    static esp_eth_phy_t phy{};
    return &phy;
}
static bool s_driver_started = false;
static unsigned int s_active_mac_reports = 0;
esp_err_t esp_eth_driver_install(const esp_eth_config_t *, esp_eth_handle_t *handle)
{
    s_driver_started = false;
    s_stack_calls.emplace_back("driver_install");
    *handle = s_driver_handle;
    return ESP_OK;
}
esp_err_t esp_eth_start(esp_eth_handle_t handle)
{
    assert(handle == s_eth_handle);
    assert(s_ethernet_handlers.size() == (L2_ONLY ? 1u : 2u));
    s_stack_calls.emplace_back("driver_start");
    s_driver_started = true;
    return ESP_OK;
}
// The active MAC is read (and logged) only once the driver has started.
esp_err_t esp_eth_ioctl(esp_eth_handle_t handle, esp_eth_io_cmd_t command, void *data)
{
    assert(handle == s_eth_handle);
    if (command != ETH_CMD_G_MAC_ADDR)
        return ESP_ERR_NOT_SUPPORTED;
    assert(s_driver_started);
    ++s_active_mac_reports;
    std::memset(data, 0x02, 6);
    return ESP_OK;
}
esp_err_t esp_eth_update_input_path_info(
    esp_eth_handle_t,
    esp_err_t (*input)(esp_eth_handle_t, uint8_t *, uint32_t, void *, void *),
    void *netif)
{
    assert(input == ntp_ethernet_input && netif == nullptr);
    s_stack_calls.emplace_back("l2_input");
    return ESP_OK;
}

int main()
{
    start_ethernet_driver();
    assert(s_active_mac_reports == 1);
    esp_eth_handle_t handle = s_eth_handle, other = s_other_handle;
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &other);
    assert(!s_ethernet_connected && s_bits == 0);
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_ethernet_connected && s_bits == ETH_CONNECTED_BIT);
    assert(s_linklocal_requests == 1 && s_mqtt_disconnected_since_us == 123456);
    assert((s_stack_calls == std::vector<std::string>{
                                 "driver_install", "init", "new", "glue", "attach", "hostname",
                                 "ip_handler", "ip_handler", "ip_handler", "eth_handler", "driver_start"}));

    ip_event_got_ip_t ip{};
    ip.esp_netif = s_other_netif;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_ETH_GOT_IP, &ip);
    assert(s_ipv4_updates == 0);
    ip.esp_netif = s_eth_netif;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_ETH_GOT_IP, &ip);
    assert(s_ipv4_updates == 1 && s_ipv4_ever_acquired && (s_bits & ETH_GOT_IP_BIT));
    IPV4_ENABLED = false;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_ETH_GOT_IP, &ip);
    assert(s_ipv4_updates == 1);
    IPV4_ENABLED = true;

    ip_event_got_ip6_t ip6{};
    ip6.esp_netif = s_other_netif;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_GOT_IP6, &ip6);
    assert(s_ipv6_updates == 0);
    ip6.esp_netif = s_eth_netif;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_GOT_IP6, &ip6);
    assert(s_ipv6_updates == 1 && (s_bits & ETH_GOT_IP6_BIT) && !(s_bits & ETH_GOT_ROUTABLE_IP6_BIT));
    s_routable = true;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_GOT_IP6, &ip6);
    assert(s_bits & ETH_GOT_ROUTABLE_IP6_BIT);
    IPV6_ENABLED = false;
    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_GOT_IP6, &ip6);
    assert(s_ipv6_updates == 2);

    ethernet_ip_event_handler(nullptr, nullptr, IP_EVENT_ETH_LOST_IP, &ip);
    assert(!(s_bits & ETH_GOT_IP_BIT) && (s_bits & ETH_GOT_ROUTABLE_IP6_BIT) && s_ipv4_clears == 1);
    dispatch_ethernet_event(ETHERNET_EVENT_DISCONNECTED, &handle);
    assert(!s_ethernet_connected && s_bits == 0 && s_clears == 1 && s_mqtt_disconnects == 1);
    assert(s_last_physical_link_down_us == 123456);
    s_last_physical_link_down_us = 0;
    s_ethernet_recovery_in_progress = true;
    dispatch_ethernet_event(ETHERNET_EVENT_DISCONNECTED, &handle);
    assert(s_last_physical_link_down_us == 0);
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_linklocal_requests == 1 && s_ethernet_connected);
    IPV6_ENABLED = true;
    dispatch_ethernet_event(ETHERNET_EVENT_DISCONNECTED, &handle);
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_netif_up && s_linklocal_requests == 2);
    dispatch_ethernet_event(ETHERNET_EVENT_STOP, &handle);
    assert(!s_ethernet_connected && s_bits == 0);

    assert(!configure_static_ip() && s_configuration_calls.empty());
    set_network(webui::NetworkField::ipv4, "invalid");
    assert(!configure_static_ip() && s_configuration_calls.empty());
    set_network(webui::NetworkField::ipv4, "192.0.2.4");
    set_network(webui::NetworkField::gateway, "192.0.2.1");
    set_network(webui::NetworkField::subnet, "255.255.255.0");
    set_network(webui::NetworkField::primary_dns, "invalid");
    assert(!configure_static_ip() && s_configuration_calls.empty());
    set_network(webui::NetworkField::primary_dns, "");
    set_network(webui::NetworkField::secondary_dns, "invalid");
    assert(!configure_static_ip() && s_configuration_calls.empty());
    set_network(webui::NetworkField::secondary_dns, "");
    assert(configure_static_ip());
    assert((s_configuration_calls == std::vector<std::string>{"stop_dhcp", "set_ip"}));
    for (const bool primary : {false, true})
    {
        for (const bool secondary : {false, true})
        {
            s_configuration_calls.clear();
            s_dns_addresses[0] = s_dns_addresses[1] = 0;
            set_network(webui::NetworkField::primary_dns, primary ? "192.0.2.53" : "");
            set_network(webui::NetworkField::secondary_dns, secondary ? "192.0.2.54" : "");
            assert(configure_static_ip());
            std::vector<std::string> expected{"stop_dhcp", "set_ip"};
            if (primary)
                expected.emplace_back("dns_main");
            if (secondary)
                expected.emplace_back("dns_backup");
            assert(s_configuration_calls == expected);
            assert(s_dns_addresses[0] == (primary ? 53u : 0u));
            assert(s_dns_addresses[1] == (secondary ? 54u : 0u));
        }
    }
    const std::vector<std::string> expected{"stop_dhcp", "set_ip", "dns_main", "dns_backup"};
    s_configuration_calls.clear();
    s_dhcp_result = ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED;
    assert(configure_static_ip() && s_configuration_calls == expected);
    s_dhcp_result = ESP_FAIL;
    try
    {
        configure_static_ip();
        assert(false);
    }
    catch (const std::runtime_error &)
    {
    }

    s_dhcp_result = ESP_OK;
    s_configuration_calls.clear();
    s_stack_calls.clear();
    s_ethernet_handlers.clear();
    s_eth_netif = nullptr;
    start_ethernet_driver();
    assert(s_eth_netif == s_netif && s_active_mac_reports == 2);
    assert((s_stack_calls == std::vector<std::string>{
                                 "driver_install", "init", "new", "glue", "attach", "hostname",
                                 "ip_handler", "ip_handler", "ip_handler", "eth_handler", "driver_start"}));
    assert(s_configuration_calls == expected);
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_netif_up && s_linklocal_requests == 3);
    dispatch_ethernet_event(ETHERNET_EVENT_DISCONNECTED, &handle);

    L2_ONLY = true;
    IPV4_ENABLED = IPV6_ENABLED = false;
    s_stack_calls.clear();
    s_ethernet_handlers.clear();
    s_configuration_calls.clear();
    s_eth_netif = nullptr;
    start_ethernet_driver();
    assert(s_eth_netif == nullptr && s_active_mac_reports == 3);
    assert((s_stack_calls == std::vector<std::string>{
                                 "driver_install", "l2_input", "eth_handler", "driver_start"}));
    assert(s_configuration_calls.empty());
    s_linklocal_requests = 0;
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_ethernet_connected && s_bits == ETH_CONNECTED_BIT && s_linklocal_requests == 0);
    dispatch_ethernet_event(ETHERNET_EVENT_DISCONNECTED, &handle);
    assert(!s_ethernet_connected && s_bits == 0);
    dispatch_ethernet_event(ETHERNET_EVENT_CONNECTED, &handle);
    assert(s_bits == ETH_CONNECTED_BIT && s_linklocal_requests == 0 && s_configuration_calls.empty());

    const auto startup_waits = [](uint8_t mode, bool l2_only, EventBits_t initial, EventBits_t arriving, int after)
    {
        s_ip_mode = mode;
        L2_ONLY = l2_only;
        s_bits = initial;
        s_arriving_bits = arriving;
        s_bits_arrive_after_waits = after;
        s_waits = s_ipv6_refreshes = 0;
        try
        {
            wait_for_startup_ethernet_readiness();
            return true;
        }
        catch (const std::runtime_error &)
        {
            return false;
        }
    };
    // No cable: never open, however long PPS has been disciplined (the old routable-IPv6 timeout escaped here).
    for (const uint8_t mode : {0, 1, 2, 4, 6, 8, 9})
        assert(!startup_waits(mode, false, 0, 0, 0) && s_ipv6_refreshes == 0);
    // Link up without any address keeps waiting; a link-local IPv6 address is sufficient where IPv6 is enabled.
    assert(!startup_waits(0, false, ETH_CONNECTED_BIT, 0, 0) && s_ipv6_refreshes > 300);
    assert(startup_waits(0, false, ETH_CONNECTED_BIT, ETH_GOT_IP6_BIT, 2) && s_waits == 2);
    assert(startup_waits(2, false, ETH_CONNECTED_BIT, ETH_GOT_IP6_BIT, 2));
    assert(startup_waits(6, false, ETH_CONNECTED_BIT, ETH_GOT_IP_BIT, 2));
    // IPv4-only needs IPv4.
    assert(!startup_waits(1, false, ETH_CONNECTED_BIT | ETH_GOT_IP6_BIT, 0, 0));
    assert(startup_waits(1, false, ETH_CONNECTED_BIT, ETH_GOT_IP_BIT, 3) && s_waits == 3);
    // L2-only needs only the link.
    assert(!startup_waits(7, true, 0, 0, 0));
    assert(startup_waits(7, true, ETH_CONNECTED_BIT, 0, 0) && s_waits == 1);
    L2_ONLY = false;
    std::puts("PASS: native Ethernet events, static-IP ordering and optional primary/secondary DNS combinations");
    std::puts("PASS: IPv6 link-local creation follows netif link-up with DHCP, static IPv4 and reconnection");
    std::puts("PASS: L2 attaches only raw Ethernet input; no IP stack, DHCP, static IP, DNS or IPv6 link-local");
    std::puts("PASS: Startup needs an acquired address in an enabled IP version (LLA counts); L2-only needs the link");
}
