// Exercises the real Ethernet ingress path (ntp_ethernet_input) and NTP admission in main/custom/ntp/ntp_engine.cpp
// with genuine IPv4 and IPv6 NTP request frames.
#include <cassert>
#include <crtdbg.h>
#include <initializer_list>
#include <vector>
#include "ESP32TimeServerSettings.h"
#include "custom/internet_checksum.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"

static esp_netif_t *const s_netif = reinterpret_cast<esp_netif_t *>(uintptr_t{0x1000});
static int64_t s_now_us = 0;
int64_t esp_timer_get_time() { return s_now_us; }
static unsigned s_sleep_calls = 0;
void vTaskDelay(TickType_t ticks)
{
    ++s_sleep_calls;
    s_now_us += static_cast<int64_t>(ticks) * 1000;
}
namespace webui
{
bool live_action_active(int64_t) { return false; }
}

static int s_buffer_queue, s_request_queue;
static uint8_t s_request_buffer[512]{};
static uint32_t s_received_freed = 0, s_enqueued = 0, s_forwarded = 0, s_pool_returns = 0;
static bool s_pool_available = true, s_queue_available = true;
static bool s_timed_worker = false;
static uint32_t s_pending = 0, s_completed = 0, s_peak_pending = 0, s_pool_pressure_drops = 0;
static int64_t s_next_completion_us = 0;
static void drain_worker(int64_t now_us)
{
    while (s_pending > 0 && s_next_completion_us <= now_us)
    {
        --s_pending;
        ++s_completed;
        s_next_completion_us += 100;
    }
}
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait)
{
    assert(queue == s_hardware_ntp_request_buffer_queue && wait == 0);
    if (s_timed_worker && s_pending == 64)
    {
        ++s_pool_pressure_drops;
        return pdFALSE;
    }
    *static_cast<uint8_t **>(item) = s_request_buffer;
    return s_pool_available ? pdTRUE : pdFALSE;
}
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait)
{
    assert(wait == 0);
    if (queue == s_hardware_ntp_request_buffer_queue)
    {
        assert(*static_cast<uint8_t *const *>(item) == s_request_buffer);
        ++s_pool_returns;
        return pdTRUE;
    }
    assert(queue == s_hardware_ntp_request_queue);
    assert(static_cast<const hardware_ntp_request_t *>(item)->frame == s_request_buffer);
    if (!s_queue_available)
        return pdFALSE;
    ++s_enqueued;
    if (s_timed_worker)
    {
        if (s_pending == 0)
            s_next_completion_us = s_now_us + 100;
        ++s_pending;
        if (s_pending > s_peak_pending)
            s_peak_pending = s_pending;
    }
    return pdTRUE;
}

// Received frames are heap buffers that ntp_ethernet_input either frees or hands to lwIP; the debug CRT reports
// every free of the frame under test.
static void *s_frame_in_flight = nullptr;
static bool s_forwarding = false;
static int count_frame_frees(int type, void *data, size_t, int, long, const unsigned char *, int)
{
    if (type == _HOOK_FREE && data != nullptr && data == s_frame_in_flight && !s_forwarding)
        ++s_received_freed;
    return 1;
}
esp_err_t esp_netif_receive(esp_netif_t *netif, void *buffer, size_t, void *)
{
    assert(netif == s_netif);
    ++s_forwarded;
    s_forwarding = true;
    free(buffer);
    s_forwarding = false;
    return ESP_OK;
}

static uint32_t s_ptp_l2_frames = 0, s_ptp_l3_frames = 0;
bool ptp_l2_receive_frame(const uint8_t *frame, uint32_t, const eth_mac_time_t *)
{
    if (frame[12] != 0x88 || frame[13] != 0xF7)
        return false;
    ++s_ptp_l2_frames;
    return true;
}
bool ptp_l3_udp_receive_frame(const uint8_t *frame, uint32_t, const eth_mac_time_t *)
{
    static constexpr uint8_t ptp_primary_mac[6] = {0x01, 0x00, 0x5E, 0x00, 0x01, 0x81};
    if (std::memcmp(frame, ptp_primary_mac, 6) != 0 || frame[12] != 0x08 || frame[13] != 0x00)
        return false;
    ++s_ptp_l3_frames;
    return true;
}

static constexpr uint8_t own_mac[6] = {0x02, 0, 0, 0, 0, 0x10}, client_mac[6] = {0x02, 0, 0, 0, 0, 0x02};
static constexpr uint8_t own_ipv4[4] = {192, 168, 1, 10}, client_ipv4[4] = {192, 168, 1, 2};
static constexpr uint8_t own_ipv6[16] = {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10};
static constexpr uint8_t client_ipv6[16] = {0x20, 0x01, 0x0d, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02};
static constexpr size_t udp_length = 8 + NTP_PACKET_SIZE;

static void put16(uint8_t *at, size_t value)
{
    at[0] = static_cast<uint8_t>(value >> 8);
    at[1] = static_cast<uint8_t>(value);
}

static void ethernet_header(std::vector<uint8_t> &frame, const uint8_t *destination, uint16_t type)
{
    std::memcpy(frame.data(), destination, 6);
    std::memcpy(frame.data() + 6, client_mac, 6);
    put16(frame.data() + 12, type);
}

static void udp_ntp_request(uint8_t *udp, const uint8_t *source, const uint8_t *destination, size_t address_length)
{
    put16(udp, 12345);
    put16(udp + 2, NTP_PORT);
    put16(udp + 4, udp_length);
    udp[8] = 0x23; // NTPv4 client request
    uint16_t checksum = static_cast<uint16_t>(
        ~net_packet::fold(net_packet::udp_sum(source, destination, address_length, udp, udp_length)));
    put16(udp + 6, checksum == 0 ? 0xFFFF : checksum);
}

static std::vector<uint8_t> ntp_request_frame(uint8_t family)
{
    if (family == 4)
    {
        std::vector<uint8_t> frame(14 + 20 + udp_length);
        ethernet_header(frame, own_mac, 0x0800);
        uint8_t *ip = frame.data() + 14;
        ip[0] = 0x45;
        put16(ip + 2, 20 + udp_length);
        ip[8] = 64;
        ip[9] = IPPROTO_UDP;
        std::memcpy(ip + 12, client_ipv4, 4);
        std::memcpy(ip + 16, own_ipv4, 4);
        put16(ip + 10, net_packet::checksum(ip, 20));
        udp_ntp_request(ip + 20, client_ipv4, own_ipv4, 4);
        return frame;
    }
    std::vector<uint8_t> frame(14 + 40 + udp_length);
    ethernet_header(frame, own_mac, 0x86DD);
    uint8_t *ip = frame.data() + 14;
    ip[0] = 0x60;
    put16(ip + 4, udp_length);
    ip[6] = IPPROTO_UDP;
    ip[7] = 64;
    std::memcpy(ip + 8, client_ipv6, 16);
    std::memcpy(ip + 24, own_ipv6, 16);
    udp_ntp_request(ip + 40, client_ipv6, own_ipv6, 16);
    return frame;
}

static std::vector<uint8_t> control_frame()
{
    std::vector<uint8_t> frame(60);
    ethernet_header(frame, own_mac, 0x0806); // ARP
    return frame;
}

static esp_err_t input(const std::vector<uint8_t> &frame, esp_netif_t *netif = s_netif)
{
    eth_mac_time_t timestamp{1, 0};
    auto *copy = static_cast<uint8_t *>(malloc(frame.size()));
    assert(copy != nullptr);
    std::memcpy(copy, frame.data(), frame.size());
    s_frame_in_flight = copy;
    const esp_err_t result = ntp_ethernet_input(nullptr, copy, static_cast<uint32_t>(frame.size()), netif, &timestamp);
    s_frame_in_flight = nullptr;
    return result;
}

// The admission deadline is private to the engine; each case starts on a later epoch where it has already passed.
static int64_t s_epoch_us = 0;
static int64_t reset()
{
    s_epoch_us += 1000000000;
    s_now_us = s_epoch_us;
    s_ntp_input_count = s_ethernet_rx_frames = s_ntp_requests_this_second = 0;
    s_last_load_shedding_us = s_last_ntp_input_us = s_first_ntp_input_us = 0;
    s_ntp_shed_during_period = false;
    s_received_freed = s_enqueued = s_forwarded = s_pool_returns = s_sleep_calls = 0;
    s_pool_available = s_queue_available = true;
    s_timed_worker = false;
    s_pending = s_completed = s_peak_pending = s_pool_pressure_drops = 0;
    s_next_completion_us = 0;
    s_ptp_l2_frames = s_ptp_l3_frames = 0;
    return s_epoch_us;
}

// Services are selected at runtime, so one image must route each frame type by the current flags.
static void test_runtime_service_routing()
{
    std::vector<uint8_t> frame(80);
    reset();
    ntpServerEnabled = false;
    ptpL2ServerEnabled = true;
    ptpL3ServerEnabled = false;
    // L2-only: no lwIP interface, so non-PTP traffic is released and PTP frames are consumed.
    assert(input(frame, nullptr) == ESP_OK);
    assert(s_received_freed == 1 && s_ptp_l2_frames == 0 && s_forwarded == 0);
    frame[12] = 0x88;
    frame[13] = 0xF7;
    assert(input(frame, nullptr) == ESP_OK);
    assert(s_received_freed == 2 && s_ptp_l2_frames == 1 && s_forwarded == 0 && s_ethernet_rx_frames == 2);
    // A disabled L2 service must not consume PTP frames; with NTP disabled an NTP request goes to lwIP.
    ptpL2ServerEnabled = false;
    assert(input(frame) == ESP_OK);
    assert(s_ptp_l2_frames == 1 && s_forwarded == 1);
    assert(input(ntp_request_frame(4)) == ESP_OK);
    assert(s_forwarded == 2 && s_enqueued == 0 && s_ntp_input_count == 0);
    // L3 UDP frames reach the L3 service only while it is enabled.
    std::vector<uint8_t> l3(80);
    ethernet_header(l3, std::vector<uint8_t>{0x01, 0x00, 0x5E, 0x00, 0x01, 0x81}.data(), 0x0800);
    assert(input(l3) == ESP_OK);
    assert(s_ptp_l3_frames == 0 && s_forwarded == 3);
    ptpL3ServerEnabled = true;
    assert(input(l3) == ESP_OK);
    assert(s_ptp_l3_frames == 1 && s_forwarded == 3 && s_received_freed == 3);
    ntpServerEnabled = true;
    ptpL3ServerEnabled = false;
    std::puts("PASS: runtime NTP, PTP L2 and PTP L3 UDP Multicast enable flags route ingress frames");
}

int main()
{
    _CrtSetAllocHook(count_frame_frees);
    NTP_Requests_Per_Second_Load_Shedding_Threshold = 10000;
    IPV4_ENABLED = IPV6_ENABLED = true;
    ptpL2ServerEnabled = ptpL3ServerEnabled = false;
    ntpServerEnabled = true;
    s_ntp_external_responses_enabled = true;
    s_hardware_ntp_accepting = true;
    s_hardware_ntp_request_queue = reinterpret_cast<QueueHandle_t>(&s_request_queue);
    s_hardware_ntp_request_buffer_queue = reinterpret_cast<QueueHandle_t>(&s_buffer_queue);
    uint32_t own_be;
    std::memcpy(&own_be, own_ipv4, 4);
    s_own_ipv4_address_be = own_be;
    const uint8_t broadcast[4] = {192, 168, 1, 255};
    std::memcpy(&own_be, broadcast, 4);
    s_own_ipv4_broadcast_be = own_be;
    for (size_t word = 0; word < 4; ++word)
    {
        uint32_t value;
        std::memcpy(&value, own_ipv6 + word * 4, 4);
        s_own_ipv6_addresses[0][word] = value;
    }
    s_own_ipv6_count = 1;
    s_own_ipv6_sequence = 0;

    test_runtime_service_routing();
    for (const uint8_t family : {uint8_t{4}, uint8_t{6}})
    {
        const auto frame = ntp_request_frame(family);
        for (uint32_t offered : {9000U, 10000U, 11000U, 13000U, 50000U})
        {
            const int64_t epoch = reset();
            constexpr uint32_t seconds = 5;
            for (uint32_t i = 0; i < offered * seconds; ++i)
            {
                s_now_us = epoch + static_cast<int64_t>(i) * 1000000 / offered;
                const int64_t arrival_us = s_now_us;
                assert(input(frame) == ESP_OK);
                assert(s_sleep_calls == 0 && s_now_us == arrival_us);
            }
            const uint32_t expected = (offered < 10000 ? offered : 10000) * seconds +
                                      (offered > 10000 ? NTP_ADMISSION_BURST_REQUESTS - 1 : 0);
            assert(s_enqueued == expected);
            assert(s_ntp_input_count == offered * seconds && s_received_freed == offered * seconds);
            assert(s_ntp_shed_during_period == (offered > 10000));
            assert(ntp_load_shedding_active() == (offered > 10000));
            assert(input(control_frame()) == ESP_OK);
            assert(s_forwarded == 1 && s_sleep_calls == 0);
        }
    }
    const auto frame = ntp_request_frame(4);
    reset();
    assert(input(frame, nullptr) == ESP_OK);
    assert(s_received_freed == 1 && s_forwarded == 0 && s_enqueued == 0 && s_ntp_input_count == 0);
    reset();
    s_pool_available = false;
    assert(input(frame) == ESP_OK);
    assert(s_received_freed == 1 && s_enqueued == 0 && s_sleep_calls == 0);
    assert(s_ntp_shed_during_period && ntp_load_shedding_active());
    reset();
    s_queue_available = false;
    assert(input(frame) == ESP_OK);
    assert(s_received_freed == 1 && s_enqueued == 0 && s_pool_returns == 1 && s_sleep_calls == 0);
    assert(s_ntp_shed_during_period && ntp_load_shedding_active());
    for (uint32_t offered : {10000U, 11000U, 13000U, 50000U})
    {
        const int64_t epoch = reset();
        s_timed_worker = true;
        for (uint32_t cycle = 0; cycle < 5; ++cycle)
        {
            const int64_t start_us = epoch + static_cast<int64_t>(cycle) * 15000000;
            for (uint32_t i = 0; i < offered * 5; ++i)
            {
                s_now_us = start_us + static_cast<int64_t>(i) * 1000000 / offered;
                drain_worker(s_now_us);
                assert(input(frame) == ESP_OK);
            }
            drain_worker(start_us + 15000000);
            if (s_pool_pressure_drops != 0)
            {
                std::printf("Timed 10k/s worker at %u offered: peak=%u, pool drops=%u\n",
                            offered, s_peak_pending, s_pool_pressure_drops);
                std::fflush(stdout);
            }
            assert(s_pool_pressure_drops == 0 && s_peak_pending <= NTP_ADMISSION_BURST_REQUESTS);
            assert(s_completed >= 50000 * (cycle + 1) && s_pending == 0);
            assert(s_completed <= (50000 + NTP_ADMISSION_BURST_REQUESTS - 1) * (cycle + 1));
        }
        assert(s_sleep_calls == 0);
    }
    std::puts("PASS: bounded ingress at 9k/10k/11k/13k/50k, timed 10k/s worker with no pool saturation, control frames and full queues");
}
