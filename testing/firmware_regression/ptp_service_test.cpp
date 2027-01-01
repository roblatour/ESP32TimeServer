#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <span>
#include <vector>
#include "ESP32TimeServerSettings.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/determine_stack_sizes.h"
#include "custom/net/ethernet.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp_l2_auth.h"
#include "custom/ptp_l2_protocol.h"
#include "custom/timing/clock_model.h"
#include "custom/webui/key_settings.h"
#include "custom/webui/timing_settings.h"
#include "custom/webui/webui.h"
#include "auth_crypto_fixture.h"
#include "esp_eth.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ptp_service_case.h" // Generated per variant by specs/ptp.js.

#ifndef PTP_L2_AUTHENTICATION_ENABLED
#define PTP_L2_AUTHENTICATION_ENABLED 0
#endif
#ifndef PTP_L2_AUTHENTICATION_REQUIRED
#define PTP_L2_AUTHENTICATION_REQUIRED 0
#endif
#ifndef TEST_INVALID_PTP_KEYS
#define TEST_INVALID_PTP_KEYS 0
#endif
#ifndef TEST_EMPTY_PTP_KEYS
#define TEST_EMPTY_PTP_KEYS 0
#endif
// Authentication is compiled in all firmware builds; PTP_L2_AUTHENTICATION_ENABLED only selects its runtime default.

// With no saved WebUI keys, the effective keys are the key tables selected by this test variant.
static constexpr symmetric_key_t test_ntp_keys[] = {{1, "abcdefghijklmnopqrstuvwxyz123456"}};
static constexpr symmetric_key_t test_ptp_keys[] = {
#if TEST_INVALID_PTP_KEYS == 1
    {1, ""},
#else
    {1, "abcdefghijklmnopqrstuvwxyz123456"}, {2, "123456abcdefghijklmnopqrstuvwxyz"},
#endif
};
static constexpr size_t test_ptp_key_count = TEST_EMPTY_PTP_KEYS ? 0 : std::size(test_ptp_keys);
static webui::KeyRing key_ring(std::span<const symmetric_key_t> keys)
{
    webui::KeyRing ring{};
    for (const auto &key : keys.first(std::min(keys.size(), ring.keys.size())))
        ring.keys[ring.count++] = key;
    return ring;
}
namespace webui
{
const KeySettings &effective_keys()
{
    static const KeySettings keys{key_ring(test_ntp_keys),
                                  key_ring({test_ptp_keys, test_ptp_key_count}), 1};
    return keys;
}
std::atomic<uint32_t> host_ptp_active_key{1};
uint32_t effective_ptp_active_key() { return host_ptp_active_key.load(); }
void publish_ptp_active_key(uint32_t id) { host_ptp_active_key.store(id); }
uint32_t stub_service_generations[3]{};
bool stub_ptp_policy_updates[3]{};
static size_t stub_index(Service service) { return service == ntp_service ? 0 : service == ptp_l2_service ? 1 : 2; }
uint32_t service_generation(Service service) { return stub_service_generations[stub_index(service)]; }
bool ptp_policy_update_in_progress(Service service) { return stub_ptp_policy_updates[stub_index(service)]; }
}

timescale::LeapState s_leap_state;
std::atomic<bool> s_timescale_requalification_required{false};
static time_t s_test_tai_seconds = 1700000000;
static time_t test_time(time_t *) { return s_test_tai_seconds; }
static void set_test_leap(int64_t now_us)
{
    s_leap_state.publish({true, 37, 0, 0, now_us});
}

static int64_t s_now_us = 1000000;
int64_t esp_timer_get_time() { return s_now_us; }

struct test_status_t
{
    uint8_t stratum = 1;
    bool holdover = false;
};
static test_status_t s_status;
static int64_t s_requested_holdover_us = -1;
ntp_reply_status_t get_timing_reference_status(int64_t holdover_duration_us, const char **, bool)
{
    s_requested_holdover_us = holdover_duration_us;
    const test_status_t status = s_status.holdover && holdover_duration_us <= 0 ? test_status_t{16, false} : s_status;
    ntp_reply_status_t result{};
    result.stratum = status.stratum;
    result.holdover = status.holdover;
    return result;
}
std::atomic<bool> s_ethernet_connected{true};
std::atomic<bool> s_ethernet_recovery_in_progress{false};
std::atomic<bool> s_model_valid{true}, s_model_rate_valid{true}, s_ptp_comp_valid{true};
esp_eth_handle_t s_eth_handle = reinterpret_cast<esp_eth_handle_t>(1);
SemaphoreHandle_t s_hardware_ntp_transmit_mutex = reinterpret_cast<SemaphoreHandle_t>(1);
SemaphoreHandle_t s_time_mutex = reinterpret_cast<SemaphoreHandle_t>(1);
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
static unsigned s_queue_sends = 0, s_transmits = 0;
static uint8_t s_last_transmit[128]{};
static size_t s_last_transmit_length = 0;
static bool s_queue_full = false;
static std::vector<int64_t> s_transmit_times;
static void (*s_on_transmit)() = nullptr;
bool timestamp_is_valid(const eth_mac_time_t *timestamp)
{
    return timestamp != nullptr && timestamp->seconds != 0 && timestamp->nanoseconds < 1000000000U;
}
int64_t tai_ns_from_hardware_timestamp(const eth_mac_time_t &timestamp)
{
    return static_cast<int64_t>(timestamp.seconds) * 1000000000LL + timestamp.nanoseconds;
}
int clock_gettime(clockid_t, struct timespec *value)
{
    value->tv_sec = 1700000000;
    value->tv_nsec = 10000;
    return 0;
}
BaseType_t xQueueSend(QueueHandle_t, const void *, TickType_t)
{
    ++s_queue_sends;
    return s_queue_full ? 0 : pdTRUE;
}
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t, void *ctrl, uint32_t count, ...)
{
    va_list args;
    va_start(args, count);
    uint8_t *frame = va_arg(args, uint8_t *);
    const uint32_t length = va_arg(args, uint32_t);
    va_end(args);
    auto *timestamp = static_cast<eth_mac_time_t *>(ctrl);
    assert(count == 2 && length >= 60);
    ++s_transmits;
    std::memcpy(s_last_transmit, frame, length);
    s_last_transmit_length = length;
    s_transmit_times.push_back(esp_timer_get_time());
    if (s_on_transmit != nullptr)
        s_on_transmit();
    if (timestamp != nullptr)
        *timestamp = {1700000000U, 1234};
    return ESP_OK;
}

static esp_eth_mac_t s_mac{[](esp_eth_mac_t *, uint8_t *)
                           { return ESP_OK; }};
static unsigned s_task_creations = 0;
esp_err_t esp_eth_ioctl(esp_eth_handle_t, esp_eth_io_cmd_t, void *mac)
{
    const uint8_t source[] = {2, 1, 2, 3, 4, 5};
    std::memcpy(mac, source, sizeof(source));
    return ESP_OK;
}
esp_err_t esp_eth_get_mac_instance(esp_eth_handle_t, esp_eth_mac_t **mac)
{
    *mac = &s_mac;
    return ESP_OK;
}
QueueHandle_t xQueueCreate(UBaseType_t, UBaseType_t) { return reinterpret_cast<QueueHandle_t>(1); }
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *, BaseType_t)
{
    ++s_task_creations;
    return pdPASS;
}
// Announce leap fields come from time(nullptr); the test controls that TAI second.
#define time test_time
#define TAG ptp_common_tag
#include "custom/ptp/ptp_common.cpp"
#undef TAG
#undef time
#include "custom/ptp/ptp_l2_service.cpp"

static bool signed_mode()
{
#if PTP_L2_AUTHENTICATION_ENABLED
    return ptp_l2_auth_available();
#else
    return false;
#endif
}

#if PTP_L2_AUTHENTICATION_ENABLED
static void append_test_authentication(uint8_t *message, size_t capacity, size_t &length)
{
    message[1] = 0x12;
    message[32] = 0;
    if (signed_mode())
    {
        assert(ptp_l2_auth_append(message, capacity, &length));
        return;
    }
    assert(capacity - length >= PTP_L2_AUTH_TLV_SIZE);
    uint8_t *tlv = message + length;
    std::memset(tlv, 0, PTP_L2_AUTH_TLV_SIZE);
    tlv[0] = 0x80;
    tlv[1] = 9;
    tlv[3] = 22;
    tlv[4] = static_cast<uint8_t>(ptpL2AuthenticationSpp.load());
    tlv[9] = 1;
    length += PTP_L2_AUTH_TLV_SIZE;
    ptp_write_u16(message + 2, static_cast<uint16_t>(length));
}
#endif

struct ServiceEvent
{
    int64_t time_us;
    ptp_l2_received_frame_t received{};
    bool deliver = false;
    bool recovery = false;
    bool holdover = false;
    int link = -1; // 0 = disconnect (invalidates the generation), 1 = reconnect
    int ethernet_recovery = -1;
    int enabled = -1;
    bool cycle = false;
    void (*configure)() = nullptr;
    int publishing = -1;
};
struct TaskComplete
{
};
static std::vector<ServiceEvent> s_events;
static size_t s_event_index = 0;

BaseType_t xQueueReceive(QueueHandle_t, void *output, TickType_t)
{
    if (s_event_index == s_events.size())
        throw TaskComplete{};
    const auto &event = s_events[s_event_index++];
    s_now_us = event.time_us;
    s_status.holdover = event.holdover;
    if (event.publishing >= 0)
        webui::stub_ptp_policy_updates[1] = event.publishing != 0;
    if (event.configure != nullptr)
    {
        event.configure();
        ++webui::stub_service_generations[1];
    }
    if (event.enabled >= 0)
    {
        ptpL2ServerEnabled = event.enabled != 0;
        ++webui::stub_service_generations[1];
    }
    if (event.cycle)
        webui::stub_service_generations[1] += 2;
    if (event.recovery)
        s_ptp_clock_generation.fetch_add(2);
    if (event.link >= 0)
    {
        s_ethernet_connected = event.link != 0;
        if (event.link == 0)
            s_ptp_clock_generation.fetch_add(2);
    }
    if (event.ethernet_recovery >= 0)
        s_ethernet_recovery_in_progress = event.ethernet_recovery != 0;
    if (!event.deliver)
        return 0;
    std::memcpy(output, &event.received, sizeof(event.received));
    return pdTRUE;
}

static ServiceEvent announce_event(int64_t now_us, uint16_t sequence, bool sign, bool corrupt = false, uint8_t priority = 127)
{
    ServiceEvent event{now_us};
    event.deliver = true;
    event.received.clock_generation = 2;
    ptp_l2_build_frame(event.received.data, 11, sequence, PTP_L2_ANNOUNCE_SIZE);
    event.received.data[6] = 2;
    uint8_t *message = event.received.data + 14;
    message[20] = 0x10;
    message[47] = priority;
    message[53] = 0x10;
    size_t length = PTP_L2_ANNOUNCE_SIZE;
#if PTP_L2_AUTHENTICATION_ENABLED
    if (sign)
        append_test_authentication(message, sizeof(event.received.data) - 14, length);
#else
    (void)sign;
#endif
    event.received.length = static_cast<uint8_t>(length + 14);
    if (corrupt)
        message[length - 1] ^= 1;
    return event;
}

static ServiceEvent delay_event(int64_t now_us, bool sign = signed_mode(), uint8_t version = 0,
                                const uint8_t *correction = nullptr)
{
    ServiceEvent event{now_us};
    event.deliver = true;
    event.received.clock_generation = 2;
    event.received.timestamp = {1700000000U, 1234};
    ptp_l2_build_frame(event.received.data, 1, 1, PTP_L2_EVENT_SIZE);
    event.received.data[6] = 2;
    uint8_t *message = event.received.data + 14;
    message[20] = 0x30;
    message[1] = version == 0 ? (signed_mode() ? 0x12 : 2) : version;
    message[32] = message[1] == 2 ? 1 : 0;
    if (correction != nullptr)
        std::memcpy(message + 8, correction, 8);
    size_t length = PTP_L2_EVENT_SIZE;
#if PTP_L2_AUTHENTICATION_ENABLED
    if (sign)
        append_test_authentication(message, sizeof(event.received.data) - 14, length);
#else
    (void)sign;
#endif
    event.received.length = static_cast<uint8_t>(std::max(size_t{60}, length + 14));
    return event;
}

static void run_service(std::vector<ServiceEvent> events, bool initially_enabled = true)
{
    s_events = std::move(events);
    s_event_index = 0;
    s_now_us = 0;
    s_transmit_times.clear();
    s_ptp_clock_generation = 2;
    ptpL2ServerEnabled = initially_enabled;
    webui::stub_service_generations[1] = 0;
    webui::stub_ptp_policy_updates[1] = false;
    s_ptp_l2_tx_healthy = true;
    s_ptp_l2_rx_healthy = true;
    s_status = {};
    set_test_leap(0);
    try
    {
        ptp_l2_service_task(nullptr);
        assert(false);
    }
    catch (const TaskComplete &)
    {
        assert(s_event_index == s_events.size());
    }
}

// Ranked startup listening must restart when frames can be received again, not when the outage began: a link
// loss or Ethernet recovery longer than the listening interval must not let the server serve before it has
// requalified a better master that is still announcing.
static void test_listening_after_receive_outage(bool sign)
{
    const auto current = [sign](int64_t now_us, uint16_t sequence)
    {
        auto event = announce_event(now_us, sequence, sign);
        event.received.clock_generation = 4;
        return event;
    };
    ServiceEvent link_down{7000000};
    link_down.link = 0;
    ServiceEvent link_up{20000000};
    link_up.link = 1;
    run_service({{4000000}, announce_event(5000000, 1, sign), announce_event(6000000, 2, sign), link_down, {12000000}, link_up, {20500000}, current(21000000, 3), current(21500000, 4), {25000000}});
    for (const int64_t sent_us : s_transmit_times)
        assert(!PTP_L2_MASTER_SELECTION_ENABLED || sent_us < 20000000);
    assert(!s_ptp_service_active);

    ServiceEvent recovery_start{20000000};
    recovery_start.link = 1;
    recovery_start.ethernet_recovery = 1;
    ServiceEvent recovery_end{26000000};
    recovery_end.ethernet_recovery = 0;
    run_service({{4000000}, announce_event(5000000, 1, sign), announce_event(6000000, 2, sign), link_down, recovery_start, {25000000}, recovery_end, {26500000}, current(27000000, 3), current(27500000, 4), {30000000}});
    for (const int64_t sent_us : s_transmit_times)
        assert(!PTP_L2_MASTER_SELECTION_ENABLED || sent_us < 20000000);
    assert(!s_ptp_service_active);
    s_ethernet_connected = true;
    s_ethernet_recovery_in_progress = false;
}

static void test_service_election()
{
    const bool sign = signed_mode();
    s_ptp_identity[0] = 0x20;
    run_service({{4000000}, announce_event(5000000, 1, sign), announce_event(6000000, 2, sign), {7000000}});
    assert(!s_ptp_service_active);
    for (const int64_t sent_us : s_transmit_times)
        assert(sent_us < (PTP_L2_MASTER_SELECTION_ENABLED ? 6000000 : 5000000));
    const uint32_t old_responses = s_ptp_delay_responses.load();
    run_service({{4000000}, announce_event(5000000, 1, sign), announce_event(6000000, 2, sign), delay_event(7000000), delay_event(17000000)});
    assert(s_ptp_service_active);
    assert(s_ptp_delay_responses.load() == old_responses + 1);
    run_service({{4000000}, announce_event(5000000, 1, sign, false, 129), announce_event(6000000, 2, sign, false, 129), {7000000}});
    assert((s_ptp_service_active.load() != 0) == bool(PTP_L2_MASTER_SELECTION_ENABLED));

#if PTP_L2_AUTHENTICATION_ENABLED
    run_service({{4000000}, announce_event(5000000, 1, true, true), announce_event(6000000, 2, true, true), {7000000}});
    assert(s_ptp_service_active);
    auto invalid_request = delay_event(4500000, true);
    invalid_request.received.data[invalid_request.received.length - 1] ^= 1;
    const uint32_t rejected_responses = s_ptp_delay_responses.load();
    run_service({{4000000}, invalid_request});
    assert(s_ptp_service_active && s_ptp_delay_responses.load() == rejected_responses);
    run_service({{4000000}, announce_event(5000000, 1, false), announce_event(6000000, 2, false), {7000000}});
    assert((s_ptp_service_active.load() != 0) == bool(PTP_L2_AUTHENTICATION_REQUIRED));
#endif

    run_service({{4000000}, announce_event(5000000, 1, sign), announce_event(6000000, 2, sign), {7000000, {}, false, true}, announce_event(8000000, 3, sign), announce_event(10000000, 4, sign), {11000000}});
    assert((s_ptp_service_active.load() != 0) == bool(PTP_L2_MASTER_SELECTION_ENABLED));
    test_listening_after_receive_outage(sign);
    ServiceEvent holdover{4000000};
    holdover.holdover = true;
    ptpL2HoldoverDurationUs = 0;
    run_service({holdover});
    assert(!s_ptp_service_active && s_transmit_times.empty());
    assert(s_status.stratum == 1 && s_status.holdover);
    ptpL2HoldoverDurationUs = 180000000;
    run_service({holdover});
    assert(s_ptp_service_active && !s_transmit_times.empty());
    assert(s_requested_holdover_us == ptpL2HoldoverDurationUs);
}

static void test_linuxptp_delay_exchange()
{
    const uint8_t corrections[][8] = {
        {0, 0, 0, 0, 0, 1, 0x80, 0},
        {0xff, 0xff, 0xff, 0xff, 0xff, 0xfe, 0x80, 0},
    };
    for (const uint8_t version : {uint8_t{2}, uint8_t{0x12}})
    {
        for (const bool sign : {false, true})
        {
            if (sign && (!signed_mode() || version == 2))
                continue;
            const auto request = delay_event(4500000, sign, version);
            uint32_t old_responses = s_ptp_delay_responses.load();
            run_service({{4000000}, request});
            const bool accepted = !PTP_L2_AUTHENTICATION_REQUIRED || sign;
            assert(s_ptp_service_active);
            assert(s_ptp_delay_responses.load() == old_responses + (accepted ? 1U : 0U));
            if (accepted)
            {
                const auto followers = s_ptp_followers.snapshot_and_reset(s_now_us);
                assert(followers.current == 1 && followers.client_count == 1);
                assert(std::memcmp(followers.clients[0].mac, request.received.data + 6, 6) == 0);
                assert(s_last_transmit[14] == 9);
                assert(s_last_transmit[44] == 0 && s_last_transmit[45] == 1);
                assert(std::memcmp(s_last_transmit + 58, request.received.data + 34, 10) == 0);
#if PTP_L2_AUTHENTICATION_ENABLED
                assert(ptp_l2_auth_verify(s_last_transmit + 14, s_last_transmit_length - 14) ==
                       (signed_mode() ? ptp_l2_auth_result_t::valid : ptp_l2_auth_result_t::unauthenticated));
#endif
                for (const auto &correction : corrections)
                {
                    const auto corrected_request = delay_event(4500000, sign, version, correction);
                    run_service({{4000000}, corrected_request});
                    assert(s_ptp_delay_responses.load() == old_responses + 2);
                    assert(std::memcmp(s_last_transmit + 22, correction, sizeof(correction)) == 0);
#if PTP_L2_AUTHENTICATION_ENABLED
                    assert(ptp_l2_auth_verify(s_last_transmit + 14, s_last_transmit_length - 14) ==
                           (signed_mode() ? ptp_l2_auth_result_t::valid : ptp_l2_auth_result_t::unauthenticated));
#endif
                    s_ptp_followers.snapshot_and_reset(s_now_us);
                    ++old_responses;
                }
            }
        }
    }
}

static void test_live_selection()
{
    ServiceEvent enable{8000000};
    enable.enabled = 1;
    run_service({{4000000}, enable, {9000000}, {13000000}}, false);
    assert(!s_transmit_times.empty() && (s_ptp_service_active.load() & 1u) != 0);
    for (const int64_t sent_us : s_transmit_times)
        assert(sent_us >= (PTP_L2_MASTER_SELECTION_ENABLED ? 12000000 : 8000000));
    ServiceEvent disable = delay_event(8000000);
    disable.enabled = 0;
    s_ptp_service_active = 2;
    run_service({{4000000}, delay_event(5000000), disable, {9000000}});
    for (const int64_t sent_us : s_transmit_times)
        assert(sent_us < 8000000);
    assert(s_ptp_service_active == 2 && s_ptp_followers.snapshot_and_reset(s_now_us).current == 0);
    const uint32_t responses = s_ptp_delay_responses;
    ServiceEvent cycle = delay_event(8000000);
    cycle.cycle = true;
    run_service({{4000000}, announce_event(5000000, 1, signed_mode()), announce_event(6000000, 2, signed_mode()), cycle, {9000000}, {13000000}});
    assert(s_ptp_delay_responses == responses);
    assert((s_ptp_service_active.load() & 1u) != 0);
    for (const int64_t sent_us : s_transmit_times)
        assert(!PTP_L2_MASTER_SELECTION_ENABLED || sent_us < 8000000 || sent_us >= 12000000);
    assert(s_ptp_clock_generation == 2);
    s_on_transmit = []
    {
        ptpL2ServerEnabled = false;
        ++webui::stub_service_generations[1];
        s_on_transmit = nullptr;
    };
    run_service({{4000000}, {5000000}});
    assert(!ptpL2ServerEnabled && s_ptp_l2_tx_healthy && s_ptp_l2_rx_healthy && s_ptp_clock_generation == 2);
    s_ptp_service_active = 0;
    std::puts("PASS: live L2 enable/disable, rapid-cycle stale work rejection and fresh election without PHC reset");
}

static void test_live_protocol_settings()
{
    const int domain = ptpL2Domain, sync = ptpL2LogSyncInterval, announce = ptpL2LogAnnounceInterval;
    const int priority1 = ptpL2Priority1, priority2 = ptpL2Priority2;
    const int follower = ptpL2FollowerTimeoutSeconds, foreign = ptpL2ForeignAnnounceTimeoutSeconds;
    const bool ranked = ptpL2MasterSelectionEnabled;
    ServiceEvent change{8000000};
    change.configure = []
    {
        ptpL2Domain = 7;
        ptpL2LogSyncInterval = 2;
        ptpL2LogAnnounceInterval = 3;
        ptpL2Priority1 = 200;
        ptpL2Priority2 = 201;
        ptpL2FollowerTimeoutSeconds = 1;
        ptpL2ForeignAnnounceTimeoutSeconds = 1;
        ptpL2MasterSelectionEnabled = false;
    };
    run_service({{4000000}, change, {9000000}, {12000000}});
    assert(s_ptp_service_active == 1);
    assert(std::count(s_transmit_times.begin(), s_transmit_times.end(), 9000000) == 0);
    assert(std::count(s_transmit_times.begin(), s_transmit_times.end(), 12000000) == 2);
    assert(s_last_transmit[18] == 7 && s_last_transmit[47] == 2);
    uint8_t frame[PTP_L2_TX_FRAME_SIZE]{};
    ptp_l2_build_frame(frame, 11, 1, PTP_L2_ANNOUNCE_SIZE);
    assert(frame[61] == 200 && frame[66] == 201 && frame[47] == 3);
    auto first = announce_event(9000000, 1, signed_mode(), false, 199);
    first.received.service_generation = 1;
    auto second = announce_event(9100000, 2, signed_mode(), false, 199);
    second.received.service_generation = 1;
    run_service({{4000000}, change, first, second, {10200000}});
    assert(s_ptp_service_active == 1); // New one-second foreign timeout, not the boot timeout.
    auto delay = delay_event(9000000);
    delay.received.service_generation = 1;
    run_service({{4000000}, change, delay, {10100000}});
    assert(s_ptp_followers.snapshot_and_reset(s_now_us).current == 0);
    change.configure = []
    {
        ptpL2MasterSelectionEnabled = true;
        ptpL2LogAnnounceInterval = 2;
    };
    run_service({{4000000}, change, {15000000}});
    assert(s_ptp_service_active == 0); // New ranked listening interval is eight seconds.
    run_service({{4000000}, change, {16000000}});
    assert(s_ptp_service_active == 1);
    ServiceEvent publishing = delay_event(8000000);
    publishing.publishing = 1;
    ServiceEvent published{10000000};
    published.publishing = 0;
    const uint32_t responses = s_ptp_delay_responses;
    run_service({{4000000}, publishing, {9000000}, published});
    assert(s_ptp_delay_responses == responses);
    for (const auto time : s_transmit_times)
        assert(time < 8000000 || time >= 10000000);
    ptpL2MasterSelectionEnabled = false;
    s_on_transmit = []
    {
        ptpL2Domain = 8;
        ++webui::stub_service_generations[1];
        s_on_transmit = nullptr;
    };
    run_service({{4000000}});
    assert(s_transmit_times.size() == 1 && s_ptp_l2_tx_healthy);
    ptpL2Domain = domain;
    ptpL2LogSyncInterval = sync;
    ptpL2LogAnnounceInterval = announce;
    ptpL2Priority1 = priority1;
    ptpL2Priority2 = priority2;
    ptpL2FollowerTimeoutSeconds = follower;
    ptpL2ForeignAnnounceTimeoutSeconds = foreign;
    ptpL2MasterSelectionEnabled = ranked;
    std::puts("PASS: live L2 domain, timer cadence, follower/foreign timeout and election reconfiguration");
}

static void test_live_authentication_policy()
{
    if (!ptp_l2_auth_available())
        return;
    const bool enabled = ptpL2AuthenticationEnabled, required = ptpL2AuthenticationRequired;
    const int spp = ptpL2AuthenticationSpp;
    ptpL2AuthenticationEnabled = false;
    ptpL2AuthenticationRequired = false;
    auto request = delay_event(4500000, false);
    const uint32_t before = s_ptp_delay_responses;
    ServiceEvent change{4000000};
    change.configure = []
    {
        ptpL2AuthenticationEnabled = true;
        ptpL2AuthenticationRequired = true;
        ptpL2AuthenticationSpp = 9;
        ptpL2MasterSelectionEnabled = false;
    };
    const bool ranked = ptpL2MasterSelectionEnabled;
    request.received.service_generation = 1;
    run_service({change, request});
    assert(s_ptp_delay_responses == before);
    assert(s_last_transmit[15] == 0x12 && s_last_transmit[s_last_transmit_length - PTP_L2_AUTH_TLV_SIZE + 4] == 9);
    auto signed_request = delay_event(4500000, true);
#if !PTP_L2_AUTHENTICATION_ENABLED
    // The disabled-default variant still prepares keys and can sign after activation.
    uint8_t *message = signed_request.received.data + 14;
    size_t length = 44;
    message[1] = 0x12;
    assert(ptp_l2_auth_append(message, sizeof(signed_request.received.data) - 14, &length));
    signed_request.received.length = static_cast<uint8_t>(length + 14);
#endif
    signed_request.received.service_generation = 1;
    run_service({change, signed_request});
    assert(s_ptp_delay_responses == before + 1);
    ptpL2AuthenticationSpp = spp;
    ptp::ParsedMessage parsed{};
    assert(ptp_l2_parse_received_frame(signed_request.received.data, signed_request.received.length, parsed) ==
           ptp::MessageKind::Invalid);
    ptpL2AuthenticationEnabled = enabled;
    ptpL2AuthenticationRequired = required;
    ptpL2MasterSelectionEnabled = ranked;
    std::puts("PASS: disabled-default authentication activation, live required policy and SPP mismatch rejection");
}

int main()
{
    s_ptp_clock_ready = true;
    s_ptp_clock_generation = 2;
    ptpL2ServerEnabled = true;
    set_test_leap(esp_timer_get_time());
#if PTP_L2_AUTHENTICATION_ENABLED
    if (!ptp_l2_auth_initialize())
    {
        assert(!start_ptp_l2_service() && !start_ptp_l2_service());
        assert(s_task_creations == 0 && !s_ptp_l2_worker_ready && s_ptp_l2_queue == nullptr);
        assert(!ptp_l2_auth_available());
        uint8_t rejected[PTP_L2_TX_FRAME_SIZE]{};
        ptp_l2_build_frame(rejected, 0, 1, PTP_L2_EVENT_SIZE);
        assert(!ptp_l2_transmit(rejected, PTP_L2_EVENT_SIZE, sizeof(rejected)) && s_transmits == 0);
        std::puts("PASS: failed authentication policy never publishes PTP or transmits unsigned");
        return 0;
    }
#endif
    assert(start_ptp_l2_service() && s_task_creations == 1 && s_ptp_l2_worker_ready);
    const unsigned startup_warnings = s_fixture_warning_logs;
    const bool authenticated = signed_mode();
    assert(ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_status.holdover = true;
    assert(ptp_time_qualified(ptpL2HoldoverDurationUs));
    assert(!ptp_time_qualified(0));
    s_status.holdover = false;
    s_status.stratum = 16;
    assert(!ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_status.stratum = 1;
    s_model_rate_valid = false;
    assert(!ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_model_rate_valid = true;
    s_ptp_comp_valid = false;
    assert(!ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_ptp_comp_valid = true;
    uint8_t frame[PTP_L2_TX_FRAME_SIZE]{};
    ptp_l2_build_frame(frame, 0, 0x1234, PTP_L2_EVENT_SIZE);
    assert(frame[12] == 0x88 && frame[13] == 0xf7 && frame[14] == 0);
    assert(frame[20] == 2 && frame[44] == 0x12 && frame[45] == 0x34);
    ptp_l2_build_frame(frame, 8, 0x1234, PTP_L2_EVENT_SIZE);
    assert(frame[14] == 8 && frame[20] == 0 && frame[46] == (authenticated ? 0 : 2));
    ptp_l2_build_frame(frame, 11, 3, PTP_L2_ANNOUNCE_SIZE);
    assert(frame[14] == 11 && frame[17] == 64 && frame[47] == 1);
    assert(frame[21] == 0x0c && frame[58] == 0 && frame[59] == 37);
    for (const int8_t change : {int8_t{1}, int8_t{-1}})
    {
        const timescale::LeapSeconds leap{true, 37, change, 1893456000, esp_timer_get_time()};
        s_leap_state.publish(leap);
        s_test_tai_seconds = leap.event_tai() - 1;
        ptp_l2_build_frame(frame, 11, 3, PTP_L2_ANNOUNCE_SIZE);
        assert(frame[21] == (change > 0 ? 0x0d : 0x0e) && frame[59] == 37);
        ++s_test_tai_seconds;
        ptp_l2_build_frame(frame, 11, 3, PTP_L2_ANNOUNCE_SIZE);
        assert(frame[21] == 0x0c && frame[59] == 37 + change);
    }
    s_timescale_requalification_required = true;
    assert(!ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_timescale_requalification_required = false;
    s_leap_state.publish({});
    assert(!ptp_time_qualified(ptpL2HoldoverDurationUs));
    for (const int64_t utc : {timescale::CONTINUOUS_UTC_START - 1, timescale::CONTINUOUS_UTC_START,
                              timescale::BULLETIN_EXPIRES_UTC + 86400})
    {
        timescale::LeapSeconds policy{};
        assert(timescale::select_leap_seconds(utc, esp_timer_get_time(), {}, {}, policy));
        s_leap_state.publish(policy);
        s_test_tai_seconds = static_cast<time_t>(utc + 37);
        assert(ptp_time_qualified(ptpL2HoldoverDurationUs));
        ptp_l2_build_frame(frame, 11, 3, PTP_L2_ANNOUNCE_SIZE);
        assert(frame[21] == 0x0c && frame[59] == 37);
    }
    set_test_leap(esp_timer_get_time());
    ptp_l2_build_frame(frame, 0, 0x1234, PTP_L2_EVENT_SIZE);
    assert(ptp_l2_transmit(frame, PTP_L2_EVENT_SIZE, sizeof(frame)));
    assert(s_transmits == 1);
#if PTP_L2_AUTHENTICATION_ENABLED
    if (authenticated)
    {
        assert(s_last_transmit_length == 14 + 44 + PTP_L2_AUTH_TLV_SIZE);
        assert(s_last_transmit[15] == 0x12);
        assert(ptp_l2_auth_verify(s_last_transmit + 14, s_last_transmit_length - 14) == ptp_l2_auth_result_t::valid);
    }
#endif
    if (!authenticated)
        assert(s_last_transmit_length == 60 && s_last_transmit[15] == 2);
    s_ethernet_recovery_in_progress = true;
    assert(!ptp_l2_transmit(frame, PTP_L2_EVENT_SIZE, sizeof(frame)));
    assert(s_transmits == 1 && !ptp_time_qualified(ptpL2HoldoverDurationUs));
    s_ethernet_recovery_in_progress = false;
    s_ptp_l2_queue = reinterpret_cast<QueueHandle_t>(1);
    s_ptp_l2_worker_ready = true;
    const eth_mac_time_t timestamp{1700000000U, 1234};
    webui::stub_ptp_policy_updates[1] = true;
    assert(ptp_l2_receive_frame(frame, sizeof(frame), &timestamp) && s_queue_sends == 0);
    frame[13] = 0;
    assert(!ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    frame[13] = 0xf7;
    webui::stub_ptp_policy_updates[1] = false;
    assert(ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    assert(s_queue_sends == 1);
    frame[13] = 0;
    assert(!ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    assert(s_queue_sends == 1);
    frame[13] = 0xf7;
    s_ptp_clock_generation = 3;
    assert(ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    assert(s_queue_sends == 1);
    s_ptp_clock_generation = 4;
    s_ethernet_recovery_in_progress = true;
    assert(ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    assert(s_queue_sends == 1);
    s_ethernet_recovery_in_progress = false;
    s_queue_full = true;
    assert(ptp_l2_receive_frame(frame, sizeof(frame), &timestamp));
    assert(s_ptp_queue_drops == 1);
    assert(ptp_l2_receive_frame(frame, 14, &timestamp));
    assert(s_ptp_queue_drops == 2);
    s_queue_full = false;
    for (const auto &entry : {std::array<size_t, 2>{0, 44}, {8, 44}, {9, 54}, {11, 64}})
    {
        ptp_l2_build_frame(frame, static_cast<uint8_t>(entry[0]), 17, static_cast<uint16_t>(entry[1]));
        const uint8_t legacy_control = entry[0] == 0 ? 0 : entry[0] == 8 ? 2
                                                       : entry[0] == 9   ? 3
                                                                         : 5;
        assert(frame[46] == (authenticated ? 0 : legacy_control));
        assert(frame[15] == (authenticated ? 0x12 : 2));
        assert(ptp_l2_transmit(frame, entry[1], sizeof(frame)));
#if PTP_L2_AUTHENTICATION_ENABLED
        if (authenticated)
            assert(ptp_l2_auth_verify(s_last_transmit + 14, s_last_transmit_length - 14) == ptp_l2_auth_result_t::valid);
#endif
        if (!authenticated)
        {
            assert(s_last_transmit_length == std::max(size_t{60}, entry[1] + 14));
            assert(s_last_transmit[16] == 0 && s_last_transmit[17] == entry[1]);
        }
    }
    for (const uint8_t type : {uint8_t{1}, uint8_t{11}})
    {
        const size_t body = type == 1 ? 44 : 64;
        ptp_l2_build_frame(frame, type, 33, static_cast<uint16_t>(body));
        frame[6] = 2;
        uint8_t *message = frame + 14;
        message[20] = 1;
        message[32] = type == 1 ? 1 : 5;
        if (type == 11)
        {
            message[48] = 248;
            message[53] = 2;
        }
        ptp::ParsedMessage parsed{};
        const auto expected = type == 1 ? ptp::MessageKind::DelayRequest : ptp::MessageKind::Announce;
        assert(ptp_l2_parse_received_frame(frame, std::max(size_t{60}, body + 14), parsed) ==
               (PTP_L2_AUTHENTICATION_REQUIRED ? ptp::MessageKind::Invalid : expected));
#if PTP_L2_AUTHENTICATION_ENABLED
        size_t signed_size = body;
        append_test_authentication(message, sizeof(frame) - 14, signed_size);
        assert(ptp_l2_parse_received_frame(frame, signed_size + 14, parsed) ==
               (authenticated ? expected : ptp::MessageKind::Invalid));
        message[34] ^= 1;
        assert(ptp_l2_parse_received_frame(frame, signed_size + 14, parsed) == ptp::MessageKind::Invalid);
#endif
    }
    assert(s_ptp_authentication_rejections ==
           (PTP_L2_AUTHENTICATION_ENABLED ? (PTP_L2_AUTHENTICATION_REQUIRED ? 2U : 0U) + (authenticated ? 2U : 4U) : 0U));
#if PTP_L2_AUTHENTICATION_ENABLED
    const unsigned transmits = s_transmits;
    s_fixture_crypto_failure = true;
    ptp_l2_build_frame(frame, 0, 1, PTP_L2_EVENT_SIZE);
    assert(ptp_l2_transmit(frame, PTP_L2_EVENT_SIZE, sizeof(frame)) == !authenticated);
    assert(s_transmits == transmits + (authenticated ? 0U : 1U));
    assert(ptp_l2_auth_available() == authenticated && ptp_l2_auth_initialize());
    s_fixture_crypto_failure = false;
#endif
    test_service_election();
    test_live_selection();
    test_linuxptp_delay_exchange();
    test_live_protocol_settings();
    test_live_authentication_policy();
    assert(s_fixture_warning_logs == startup_warnings);
#if PTP_L2_AUTHENTICATION_ENABLED
    assert(s_fixture_init_calls == (authenticated ? 1U : 0U));
    assert(s_fixture_import_calls == (authenticated ? 2U : 0U));
#endif
    std::puts("PASS: PTP wire headers, PPS/holdover qualification, shared TX and bounded recovery-aware ingress");
}
