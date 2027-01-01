// Exercises the real MQTT report snapshot and JSON rendering in main/custom/mqtt/mqtt_report.cpp.
// Arguments: <ntp> <ptp L2> <ptp L3> <details>; the spec checks the printed report snapshots.
#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <vector>

#include "custom/mqtt/mqtt_report.cpp"

static int64_t s_now_us = 1000000;
int64_t esp_timer_get_time() { return s_now_us; }
time_t utc_now() { return 1792598400; }
size_t heap_caps_get_free_size(uint32_t) { return UINT32_MAX; }
size_t heap_caps_get_largest_free_block(uint32_t) { return UINT32_MAX; }
uint32_t esp_get_free_heap_size() { return UINT32_MAX; }
uint32_t esp_get_minimum_free_heap_size() { return UINT32_MAX; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
static unsigned allocations = 0, live_allocations = 0, fail_allocation_at = 0;
void *mqtt_allocate_queue_storage(size_t size)
{
    if (++allocations == fail_allocation_at)
        return nullptr;
    void *memory = std::malloc(size);
    assert(memory != nullptr);
    ++live_allocations;
    return memory;
}
void heap_caps_free(void *memory)
{
    assert(memory != nullptr && live_allocations > 0);
    --live_allocations;
    std::free(memory);
}
void format_time_to_ISO8601(time_t, char *out, size_t capacity)
{
    std::snprintf(out, capacity, "2026-10-21T12:00:00+0000");
}
// Longest possible text for each family.
bool format_socket_address(const struct sockaddr_storage &address, char *out, size_t capacity)
{
    std::snprintf(out, capacity, "%s", address.ss_family == AF_INET ? "255.255.255.255" : "ffff:ffff:ffff:ffff:ffff:ffff:255.255.255.255");
    return true;
}
static bool s_qualified = true;
bool ptp_any_transport_time_qualified() { return s_qualified; }
ptp::FollowerTable<PTP_FOLLOWER_CAPACITY, MQTT_PTP_CLIENT_REPORT_LIMIT> s_ptp_followers(ptpL2FollowerTimeoutSeconds * 1000000LL);

static void metrics_set_maximum()
{
    for (std::atomic<uint32_t> *counter :
         {&s_ntp_most_requests_per_second, &s_pps_pulses, &s_ntp_authenticated_valid_requests,
          &s_ntp_authenticated_invalid_requests, &s_ntp_unauthenticated_valid_requests,
          &s_ntp_unauthenticated_invalid_requests, &s_ntp_valid_requests, &s_ntp_invalid_requests,
          &s_ntp_telemetry_events_dropped, &s_ntp_responses_synchronized_and_disciplined,
          &s_ntp_responses_gnss_unsynchronized, &s_ntp_responses_pps_undisciplined})
        counter->store(UINT32_MAX);
}

static size_t report(size_t capacity, bool expected, bool print = true)
{
    std::vector<char> buffer(capacity + 32, '~');
    assert(mqtt_build_report(buffer.data(), capacity) == expected);
    assert(std::all_of(buffer.begin() + static_cast<ptrdiff_t>(capacity), buffer.end(),
                       [](char value) { return value == '~'; }));
    if (expected && print)
        std::puts(buffer.data());
    else if (!expected && capacity > 0)
        assert(buffer[0] == '\0');
    return expected ? std::strlen(buffer.data()) : 0;
}

static void observe_report_limit_followers()
{
    const uint8_t identity[10]{};
    for (unsigned i = 0; i < MQTT_PTP_CLIENT_REPORT_LIMIT + 36; ++i)
    {
        const uint8_t mac[6] = {0xff, 0xff, 0xff, 0xff, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i)};
        s_ptp_followers.observe(0, identity, s_now_us, mac);
    }
}

static void fill_clients(size_t count, sa_family_t family, uint32_t requests)
{
    s_mqtt_client_count = MQTT_NTP_CLIENTS_REPORTED ? count : 0;
    for (size_t i = 0; i < s_mqtt_client_count; ++i)
    {
        s_mqtt_clients[i] = {family, {}, requests};
        s_mqtt_clients[i].address[0] = static_cast<uint8_t>(i >> 8);
        s_mqtt_clients[i].address[1] = static_cast<uint8_t>(i);
    }
}

// Every counter at its maximum and every optional block present, so the measured size bounds real reports.
static void set_worst_case_state()
{
    metrics_set_maximum();
    s_ethernet_connected = false;
    s_gnss_locked = false;
    s_ntp_gnss_timing_valid = false;
    s_ntp_pps_active = false;
    s_pps_discipline_active = false;
    s_mqtt_queued_messages_count = UINT32_MAX;
    s_mqtt_queued_messages_discarded = UINT32_MAX;
    s_satellite_count = UINT8_MAX;
    s_eth_link_up_total_us = 4294967295LL * 1000000LL;
    s_mqtt_last_link_up_us = 0;
    s_now_us = 4294967295LL * 1000000LL;
    if (ntpServerEnabled && s_mqtt_settings.clients)
        s_mqtt_client_table_overflown = true;
}

int main(int argc, char **argv)
{
    assert(argc == 5);
    const bool ntp = std::atoi(argv[1]) != 0, l2 = std::atoi(argv[2]) != 0, l3 = std::atoi(argv[3]) != 0;
    const bool details = std::atoi(argv[4]) != 0;
    const bool ptp_enabled = l2 || l3;
    ntpServerEnabled = ntp;
    ptpL2ServerEnabled = l2;
    ptpL3ServerEnabled = l3;
    ntpAuthenticationEnabled = true;
    s_mqtt_settings.enabled = true;
    s_mqtt_settings.clients = details;
    s_mqtt_settings.memory = details;
    s_mqtt_settings.historical = details;
    s_mqtt_settings.distinguish_authenticated = true;
    s_mqtt_settings.qos = 1;
    s_mqtt_settings.ntp_client_limit = 4096;

    // The owner snapshot is independent of later edits to an input proposal.
    mqtt_runtime::Settings proposal = s_mqtt_settings;
    proposal.memory = !proposal.memory;
    proposal.topic[0] = 'x';
    assert(s_mqtt_settings.connection_differs(proposal));
    assert(s_mqtt_settings.topic[0] == '\0');
    s_ethernet_connected = true;
    s_ptp_service_active = 1;
    s_gnss_locked = true;
    s_ntp_gnss_timing_valid = true;
    s_ntp_pps_active = true;
    s_pps_discipline_active = true;
    for (unsigned i = 0; i < PTP_FOLLOWER_CAPACITY + 1; ++i)
    {
        uint8_t identity[10]{};
        identity[0] = static_cast<uint8_t>(i);
        s_ptp_followers.observe(0, identity, s_now_us, identity);
    }
    s_mqtt_client_count = std::min<size_t>(2, MQTT_NTP_CLIENT_LIMIT);
    if (s_mqtt_client_count > 0)
        s_mqtt_clients[0] = {AF_INET6, {}, 9};
    if (s_mqtt_client_count > 1)
        s_mqtt_clients[1] = {AF_INET, {}, 7};
    report(MQTT_REPORT_BUFFER_SIZE, true);
    report(MQTT_REPORT_BUFFER_SIZE, true);
    s_now_us += 30000000;
    report(MQTT_REPORT_BUFFER_SIZE, true);
    const uint8_t identity[10]{};
    s_ptp_followers.observe(0, identity, s_now_us, identity);
    s_qualified = false;
    report(MQTT_REPORT_BUFFER_SIZE, true);
    s_qualified = true;

    // A typical report: ten IPv4 clients.
    observe_report_limit_followers();
    fill_clients(10, AF_INET, 1000);
    const size_t typical = report(MQTT_REPORT_BUFFER_SIZE, true);
    if (!ptp_enabled)
        assert(typical < 2048);

    // Full client lists of the longest addresses.
    observe_report_limit_followers();
    fill_clients(MQTT_NTP_CLIENT_LIMIT, AF_INET6, UINT32_MAX);
    report(MQTT_REPORT_BUFFER_SIZE, true);

    set_worst_case_state();
    fill_clients(0, AF_INET6, 0);
    s_ptp_followers.clear();
    const size_t base = report(MQTT_REPORT_BUFFER_SIZE, true, false);
    assert(base + 1 <= MQTT_REPORT_BASE_BYTES + (ptp_enabled ? ptp::FOLLOWER_REPORT_HEADER_BYTES : 0));

    set_worst_case_state();
    observe_report_limit_followers();
    fill_clients(MQTT_NTP_CLIENT_LIMIT, AF_INET6, UINT32_MAX);
    const size_t worst = report(MQTT_REPORT_BUFFER_SIZE, true, false);
    assert(worst - base <= (MQTT_NTP_CLIENTS_REPORTED ? MQTT_NTP_CLIENT_REPORT_LIMIT * MQTT_NTP_CLIENT_RECORD_BYTES : 0) +
                               (ptp_enabled ? MQTT_PTP_CLIENT_REPORT_LIMIT * ptp::FOLLOWER_REPORT_RECORD_BYTES : 0));
    assert(mqtt_queue::ReportQueue<MQTT_RAM_QUEUE_BYTES>::record_bytes(worst) <= MQTT_RAM_QUEUE_BYTES);
    std::fprintf(stderr, "worst-case report %zu bytes (base %zu) in a %zu-byte buffer\n", worst, base, MQTT_REPORT_BUFFER_SIZE);

    for (size_t capacity : {size_t(0), size_t(1), size_t(2), size_t(32), size_t(128)})
        report(capacity, false);

    mqttClientReportingEnabled = true;
    s_mqtt_settings.clients = true;
    s_mqtt_settings.memory = false;
    s_mqtt_settings.historical = false;
    s_mqtt_settings.qos = 0;
    s_mqtt_settings.ntp_client_limit = 1;
    ntpServerEnabled = true;
    fill_clients(2, AF_INET, 1);
    std::vector<char> live_report(MQTT_REPORT_BUFFER_SIZE);
    assert(mqtt_build_report(live_report.data(), live_report.size()));
    assert(std::strstr(live_report.data(), "\"memory\"") == nullptr);
    assert(std::strstr(live_report.data(), "\"historical\"") == nullptr);
    assert(std::strstr(live_report.data(), "\"queued_messages\"") == nullptr);
    const char *first = std::strstr(live_report.data(), "\"address\"");
    assert(first != nullptr && std::strstr(first + 1, "\"address\"") == nullptr);
    s_mqtt_settings.memory = true;
    s_mqtt_settings.historical = true;
    s_mqtt_settings.qos = 2;
    assert(mqtt_build_report(live_report.data(), live_report.size()));
    assert(std::strstr(live_report.data(), "\"memory\"") != nullptr);
    assert(std::strstr(live_report.data(), "\"historical\"") != nullptr);
    assert(std::strstr(live_report.data(), "\"queued_messages\"") != nullptr);

    s_mqtt_settings.clients = true;
    s_mqtt_settings.memory = true;
    s_mqtt_settings.historical = true;
    s_mqtt_settings.qos = 1;
    ntpServerEnabled = true;
    s_ptp_service_active = 1;
    fill_clients(3, AF_INET6, 1234);
    observe_report_limit_followers();
    auto *snapshot = mqtt_capture_report_snapshot();
    assert(snapshot != nullptr);
    size_t measured = 0;
    assert(mqtt_render_report(nullptr, 0, &measured, *snapshot));
    std::vector<char> measured_report(measured + 1);
    size_t written = 0;
    assert(mqtt_render_report(measured_report.data(), measured_report.size(), &written, *snapshot));
    assert(written == measured && std::strlen(measured_report.data()) == measured);
    mqtt_release_report_snapshot(snapshot);

    char *allocated_report = nullptr;
    size_t allocated_length = 0;
    assert(mqtt_build_report_alloc(&allocated_report, &allocated_length));
    assert(allocated_report != nullptr && std::strlen(allocated_report) == allocated_length);
    assert(live_allocations == 1);
    heap_caps_free(allocated_report);
    assert(live_allocations == 0);

    s_mqtt_queued_messages_discarded = 17;
    fill_clients(3, AF_INET6, 1234);
    fail_allocation_at = allocations + 1;
    assert(!mqtt_build_report_alloc(&allocated_report, &allocated_length));
    assert(allocated_report == nullptr && allocated_length == 0 && live_allocations == 0);
    assert(s_mqtt_queued_messages_discarded == 17 && s_mqtt_client_count == 3);

    fail_allocation_at = allocations + 2;
    assert(!mqtt_build_report_alloc(&allocated_report, &allocated_length));
    assert(allocated_report == nullptr && allocated_length == 0 && live_allocations == 0);
    assert(s_mqtt_client_count == 0);
    fail_allocation_at = 0;
    assert(mqtt_build_report_alloc(&allocated_report, &allocated_length));
    heap_caps_free(allocated_report);
    assert(live_allocations == 0);
}