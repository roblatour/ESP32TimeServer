#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "custom/ntp/ntp_engine.h"
#include "custom/core/sync_state.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/ptp/ptp_servo.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include "custom/determine_stack_sizes.h"
#include "custom/internet_checksum.h"
#include "custom/webui/webui.h"
#include "custom/ntp_auth.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "esp_chip_info.h"

// The leap indicator and utc_now() read the TAI system time through time(), which the test controls.
static time_t s_test_tai_seconds = 1700000000;
static time_t test_time(time_t *) { return s_test_tai_seconds; }
#define time test_time
#define TAG ntp_engine_TAG
#include "custom/ntp/ntp_engine.cpp"
#undef TAG
#include "custom/core/time_base.cpp"
#undef time
#define TAG pps_discipline_TAG
#include "custom/timing/pps_discipline.cpp"
#undef TAG
#define TAG ptp_servo_TAG
#include "custom/ptp/ptp_servo.cpp"
#undef TAG
#define TAG mqtt_report_TAG
#include "custom/mqtt/mqtt_report.cpp"
#undef TAG

static constexpr const char *TAG = "test";
static int64_t s_now_us = 1000000000;
extern "C" int64_t esp_timer_get_time(void) { return s_now_us; }
extern "C" uint64_t esp_timer_impl_get_counter_reg(void) { return static_cast<uint64_t>(s_now_us) * LOCAL_TICKS_PER_US; }
static unsigned s_logs = 0;
void esp_log_write(esp_log_level_t, const char *, const char *, ...) { ++s_logs; }
static void set_test_leap(int64_t now_us) { s_leap_state.publish({true, 37, 0, 0, now_us}); }

static std::map<std::string, std::vector<uint8_t>> s_nvs;
static std::string s_namespace;
static unsigned s_nvs_sets = 0, s_nvs_commits = 0;
static esp_err_t s_nvs_error = ESP_OK;
const char *esp_err_to_name(esp_err_t) { return "injected error"; }
esp_err_t nvs_open(const char *name, nvs_open_mode_t mode, nvs_handle_t *handle)
{
    if (s_nvs_error)
        return s_nvs_error;
    s_namespace = name;
    *handle = 1;
    return mode == NVS_READONLY && s_nvs.count(name) == 0 ? ESP_ERR_NVS_NOT_FOUND : ESP_OK;
}
void nvs_close(nvs_handle_t) {}
esp_err_t nvs_get_blob(nvs_handle_t, const char *, void *data, size_t *length)
{
    if (s_nvs.count(s_namespace) == 0)
        return ESP_ERR_NVS_NOT_FOUND;
    const auto &value = s_nvs.at(s_namespace);
    if (*length < value.size())
        return ESP_ERR_NVS_INVALID_LENGTH;
    std::memcpy(data, value.data(), value.size());
    *length = value.size();
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t, const char *, const void *data, size_t length)
{
    ++s_nvs_sets;
    const auto *bytes = static_cast<const uint8_t *>(data);
    s_nvs[s_namespace] = std::vector<uint8_t>(bytes, bytes + length);
    return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t)
{
    ++s_nvs_commits;
    return ESP_OK;
}

void esp_chip_info(esp_chip_info_t *info) { *info = {}; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
static std::vector<uint8_t> s_sent_ntp_frame;
// The EMAC returns no TX time stamp, so no hardware T3 is mapped.
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t, void *ctrl, uint32_t argc, ...)
{
    assert(argc == 2);
    va_list args;
    va_start(args, argc);
    const auto *frame = va_arg(args, uint8_t *);
    const uint32_t size = va_arg(args, uint32_t);
    va_end(args);
    s_sent_ntp_frame.assign(frame, frame + size);
    *static_cast<eth_mac_time_t *>(ctrl) = {};
    return ESP_OK;
}
// The handlers always compile NTP authentication; this fixture runs with it disabled at runtime.
ntp_auth_result_t ntp_auth_verify_request(const uint8_t *, size_t, uint8_t, uint32_t *)
{
    assert(!ntpAuthenticationEnabled);
    return ntp_auth_result_t::unauthenticated;
}
bool ntp_auth_append_response(uint8_t *, size_t, size_t *, uint32_t)
{
    assert(false);
    return false;
}
// MQTT accounting is always compiled; this fixture runs with MQTT disabled at runtime.
void mqtt_enqueue_ntp_request(const sockaddr_storage &) { assert(false); }

// The PTP clock reads back edge second + s_measured_offset_ns, so the servo measures exactly that offset.
static double s_measured_offset_ns = 0;
static int64_t s_ptp_edge_sec = 1000;
int clock_gettime(clockid_t clock, timespec *now)
{
    assert(clock == CLOCK_PTP_SYSTEM);
    const int64_t ns = s_ptp_edge_sec * 1000000000LL + llround(s_measured_offset_ns);
    now->tv_sec = static_cast<time_t>(ns / 1000000000LL);
    now->tv_nsec = static_cast<long>(ns % 1000000000LL);
    return 0;
}
int clock_settime(clockid_t clock, const timespec *)
{
    assert(clock == CLOCK_PTP_SYSTEM);
    return 0;
}

static void test_cache()
{
    assert(ntp_cache_init());
    ntp_client_record_t v4{};
    in6_addr ip6{}, other6{};
    ip6.s6_addr[0] = 0x20;
    other6.s6_addr[0] = 0x30;
    ntp_client_record_ipv6_t v6{};
    assert(ntp_cache_update(1, 100, 101));
    assert(ntp_cache_update(1, 200, 201));
    assert(ntp_cache_find(1, 0, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find(2, 100, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find(1, 101, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find(1, 100, &v4) && v4.prev_t3 == 101);
    assert(ntp_cache_find(1, 100, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find(1, 200, &v4) && v4.prev_t3 == 201);
    assert(v4.is_active && v4.last_seen_ms > 0);
    assert(ntp_cache_update_ipv6(&ip6, 100, 301));
    assert(ntp_cache_update_ipv6(&ip6, 200, 401));
    assert(ntp_cache_find_ipv6(&other6, 100, &v6) && v6.prev_t2 == 0);
    assert(ntp_cache_find_ipv6(&ip6, 100, &v6) && v6.prev_t3 == 301);
    assert(ntp_cache_find_ipv6(&ip6, 100, &v6) && v6.prev_t2 == 0);
    assert(ntp_cache_find_ipv6(&ip6, 200, &v6) && v6.prev_t3 == 401);
    for (int poll = 1; poll < 5; ++poll)
    {
        assert(ntp_cache_update(1, poll * 100, poll * 100 + 1));
        assert(ntp_cache_find(1, poll * 100, &v4) && v4.prev_t3 == static_cast<uint64_t>(poll * 100 + 1));
    }
    assert(ntp_cache_update(1, 500, 501));
    assert(ntp_cache_update_ipv6(&ip6, 500, 501));
    s_now_us += 1024000000LL;
    assert(ntp_cache_find(1, 500, &v4) && v4.prev_t3 == 501);
    assert(ntp_cache_find_ipv6(&ip6, 500, &v6) && v6.prev_t3 == 501);
    assert(ntp_cache_update(1, 600, 601));
    assert(ntp_cache_update_ipv6(&ip6, 600, 601));
    s_now_us += 1800001000LL;
    assert(ntp_cache_find(1, 600, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find_ipv6(&ip6, 600, &v6) && v6.prev_t2 == 0);
    ntp_cache_purge_expired();
    assert(ntp_cache_update(1, 700, 701) && ntp_cache_update(1, 700, 702));
    assert(ntp_cache_find(1, 700, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_update_ipv6(&ip6, 700, 701) && ntp_cache_update_ipv6(&ip6, 700, 702));
    assert(ntp_cache_find_ipv6(&ip6, 700, &v6) && v6.prev_t2 == 0);
    ntp_cache_deinit();
    assert(ntp_cache_init());
    s_now_us = (static_cast<int64_t>(0x7fffffff) - 500LL) * 1000LL;
    assert(ntp_cache_update(9, 900, 901));
    s_now_us += 2000000LL;
    assert(ntp_cache_find(9, 900, &v4) && v4.prev_t3 == 901);
    ntp_cache_deinit();
    assert(ntp_cache_init());
    for (uint64_t i = 1; i <= MAX_TRACKED_CLIENTS_IPV4 + 1; ++i)
    {
        ++s_now_us;
        assert(ntp_cache_update(1, i, i + 1000));
    }
    assert(ntp_cache_find(1, 1, &v4) && v4.prev_t2 == 0);
    assert(ntp_cache_find(1, MAX_TRACKED_CLIENTS_IPV4 + 1, &v4) && v4.prev_t3 == MAX_TRACKED_CLIENTS_IPV4 + 1001);
    ntp_cache_deinit();
}

static void test_ntp_reply_poll()
{
    uint8_t request[NTP_PACKET_SIZE]{}, reply[NTP_PACKET_SIZE]{};
    const ntp_reply_status_t status{};
    for (const uint8_t version : {uint8_t{3}, uint8_t{4}})
    {
        for (unsigned poll = 0; poll <= 255; ++poll)
        {
            request[2] = static_cast<uint8_t>(poll);
            build_ntp_reply(request, reply, version, 42, status);
            assert(reply[2] == request[2]);
        }
    }
}

static void test_holdover_transition()
{
    s_now_us = 1000000000;
    set_test_leap(s_now_us);
    s_ntp_last_successful_sync_us = s_now_us;
    s_ntp_last_gnss_valid_us = s_now_us;
    s_ntp_last_pps_seen_us = s_now_us;
    s_ntp_pps_active = true;
    s_ntp_gnss_timing_valid = true;
    s_ntp_pps_missing = false;
    s_ntp_gnss_invalid = false;
    s_ntp_sanity_mismatch = false;
    s_ntp_sync_stale = false;
    s_ntp_reference_valid = true;
    s_timescale_requalification_required = false;
    s_model_valid = true;
    s_model_rate_valid = true;
    s_ptp_clock_ready = true;
    s_ptp_comp_valid = true;

    auto status = get_timing_reference_status(180000000);
    assert(status.stratum == 1 && !status.holdover);

    s_ntp_last_gnss_valid_us = s_now_us - 3500001;
    s_ntp_last_pps_seen_us = s_now_us - 1000000;
    status = get_timing_reference_status(180000000);
    assert(status.stratum == 1 && status.holdover);
    const uint32_t early_dispersion = status.root_dispersion;

    s_ntp_pps_active = false;
    status = get_timing_reference_status(180000000);
    assert(status.stratum == 1 && status.holdover);
    assert(get_timing_reference_status(0).stratum == 16);

    s_ntp_pps_active = true;
    s_ntp_last_pps_seen_us = s_now_us - 4500000;
    s_ntp_last_gnss_valid_us = s_ntp_last_pps_seen_us - 1000000;
    assert(get_timing_reference_status(1000000).stratum == 1 &&
           get_timing_reference_status(1000000).holdover);
    s_ntp_last_pps_seen_us -= 1;
    assert(get_timing_reference_status(1000000).stratum == 16);

    s_ntp_last_pps_seen_us = s_now_us - 1000000;
    s_ntp_last_gnss_valid_us = s_now_us - 5000001;
    assert(get_timing_reference_status(180000000).stratum == 16);

    s_ntp_last_pps_seen_us = s_now_us - 3500001;
    s_ntp_last_gnss_valid_us = s_ntp_last_pps_seen_us - 1000000;
    status = get_timing_reference_status(180000000);
    assert(status.stratum == 1 && status.holdover);
    assert(early_dispersion >= NTP_ROOT_DISPERSION &&
           early_dispersion <= status.root_dispersion);
}

static void test_pps_edge_filter()
{
    constexpr uint32_t hz = 80000000;
    pps_edge_filter_t filter;
    assert(classify_pps_edge(filter, 1000000, 1.0, true, true, 1000000, hz, hz).rejection == nullptr);
    for (bool gnss_valid : {false, true})
    {
        filter = {};
        for (int i = 0; i < 6; ++i)
        {
            const auto decision = classify_pps_edge(filter, 1002000, 1.002, true, gnss_valid, 1002000, hz + 160000, hz);
            if (i >= 3 && gnss_valid)
                assert(decision.restart && decision.rejection == nullptr);
            else
                assert(std::strcmp(decision.rejection, "spike") == 0);
            assert(filter.spike_count <= 3);
        }
    }
    filter = {};
    assert(std::strcmp(classify_pps_edge(filter, 5000000, 5, true, false, 5000000, 5 * hz, hz).rejection,
                       "reacquire_no_gnss") == 0);
    for (const int64_t edge_us : {6000000, 7000000, 8002000, 9002000, 10002000})
    {
        const auto decision = classify_pps_edge(filter, edge_us, edge_us * 1e-6, true, true,
                                                edge_us, static_cast<uint32_t>(edge_us * 80), hz);
        if (edge_us == 10002000)
            assert(decision.restart && decision.rejection == nullptr);
        else
            assert(std::strcmp(decision.rejection, "reacquire_inconsistent") == 0);
    }
    assert(pps_phase_correction_allowed(1000, false));
    assert(!pps_phase_correction_allowed(2000, false));
    assert(pps_phase_correction_allowed(2000, true));
}

static void test_ptp_step_suppression()
{
    s_now_us = 1000000000;
    s_ntp_last_gnss_valid_us = s_now_us - Gnss_Validity_Timeout_Us - 1;
    s_ntp_gnss_timing_valid = true; // the flag alone is not enough
    s_ptp_clock_ready = s_ptp_comp_valid = true;
    s_measured_offset_ns = 200000;
    ptp_map_publish(1000000000000LL, 750, 0, 0);
    const uint32_t epoch = s_ptp_epoch;
    for (bool initialized : {false, true})
    {
        s_ptp_servo = {};
        s_ptp_servo.initialized = initialized;
        s_ptp_servo.have_rate = true;
        s_ptp_servo.epoch = epoch;
        s_ptp_servo.last_edge_sec = 999;
        s_ptp_servo.cmd_ppb = 345;
        s_ptp_servo.rejects = 4; // the initialized filter would otherwise coast through the outlier
        ptp_servo_update(1000, static_cast<double>(s_now_us), 0, true);
        int64_t mapped_offset_ns = 0;
        assert(s_ptp_servo.steps_suppressed == 1 && s_ptp_comp_valid && s_ptp_epoch == epoch);
        assert(s_ptp_servo.cmd_ppb == 345 && s_ptp_servo.last_edge_sec == 999);
        assert(ptp_map_offset_at(1000000000000LL, mapped_offset_ns) && mapped_offset_ns == 750);
    }
    s_ntp_last_gnss_valid_us = s_now_us - Gnss_Validity_Timeout_Us;
    ptp_servo_update(1000, static_cast<double>(s_now_us), 0, true);
    assert(s_ptp_epoch == epoch + 1 && !s_ptp_comp_valid);
    s_ptp_comp_valid = true;
}

static void test_ntp_software_receive_fallback()
{
    assert(ntp_cache_init());
    s_now_us = 1000000000;
    set_test_leap(s_now_us);
    model_publish(1000000000, local_now_ns(), 0);
    s_model_rate_valid = true;
    s_ptp_clock_ready = true;
    s_ptp_comp_valid = false;
    s_ntp_last_successful_sync_us = s_ntp_last_gnss_valid_us = s_ntp_last_pps_seen_us = s_now_us;
    s_ntp_pps_active = s_ntp_gnss_timing_valid = true;
    assert(get_ntp_reply_status().stratum == 1 && !get_ntp_reply_status().holdover);
    // A live GNSS refresh change moves the stale threshold (three intervals) at the next reply.
    s_ntp_last_successful_sync_us = s_now_us - 4LL * 60LL * 1000000LL;
    assert(get_ntp_reply_status().stratum == 1);
    periodicGNSSRefreshEveryThisNumberOfMinutes = 1;
    assert(get_ntp_reply_status().stratum == 16);
    periodicGNSSRefreshEveryThisNumberOfMinutes = 5;
    s_ntp_last_successful_sync_us = s_now_us;
    assert(get_ntp_reply_status().stratum == 1);
    s_now_us += Gnss_Validity_Timeout_Us + 1;
    eth_mac_time_t stamp{1000000000, 10};
    const auto holdover = get_ntp_reply_status();
    assert(holdover.stratum == 1 && holdover.holdover && holdover.root_dispersion > NTP_ROOT_DISPERSION);
    assert(get_timing_reference_status(ntpHoldoverDurationUs).stratum == 16); // PTP still needs compensation.
    s_last_ntp_timing_drop_us = 0;
    const auto exchange_packet = [&](bool ipv6)
    {
        uint8_t frame[RAW_IPV6_NTP_FRAME_SIZE]{};
        const size_t ip_size = ipv6 ? IPV6_HEADER_SIZE : IPV4_HEADER_SIZE;
        const size_t udp_size = UDP_HEADER_SIZE + NTP_PACKET_SIZE;
        const uint32_t size = static_cast<uint32_t>(ETH_HEADER_SIZE + ip_size + udp_size);
        uint8_t *const ip = frame + ETH_HEADER_SIZE;
        uint8_t *const udp = ip + ip_size;
        udp[0] = 0xc0;
        udp[3] = NTP_PORT;
        udp[5] = static_cast<uint8_t>(udp_size);
        udp[UDP_HEADER_SIZE] = (4 << 3) | 3;
        udp[UDP_HEADER_SIZE + 47] = 1;
        s_sent_ntp_frame.clear();
        if (ipv6)
        {
            frame[12] = 0x86;
            frame[13] = 0xdd;
            ip[0] = 0x60;
            ip[5] = static_cast<uint8_t>(udp_size);
            ip[6] = IPPROTO_UDP;
            ip[8] = 0x20;
            ip[23] = 2;
            ip[24] = 0x20;
            ip[39] = 3;
            const uint16_t checksum = ipv6_udp_checksum(ip + 8, ip + 24, udp, udp_size);
            udp[6] = static_cast<uint8_t>(checksum >> 8);
            udp[7] = static_cast<uint8_t>(checksum);
            assert(process_hardware_ipv6_ntp_request(nullptr, frame, size, nullptr, &stamp) == ESP_OK);
        }
        else
        {
            frame[12] = 8;
            ip[0] = 0x45;
            ip[3] = static_cast<uint8_t>(ip_size + udp_size);
            ip[9] = IPPROTO_UDP;
            ip[12] = 10;
            ip[15] = 2;
            ip[16] = 10;
            ip[19] = 3;
            const uint16_t checksum = internet_checksum(ip, ip_size);
            ip[10] = static_cast<uint8_t>(checksum >> 8);
            ip[11] = static_cast<uint8_t>(checksum);
            assert(process_hardware_ntp_request(nullptr, frame, size, nullptr, &stamp) == ESP_OK);
        }
        assert(s_sent_ntp_frame.empty() || s_sent_ntp_frame.size() == size);
        return s_sent_ntp_frame.empty() ? nullptr : s_sent_ntp_frame.data() + ETH_HEADER_SIZE + ip_size + UDP_HEADER_SIZE;
    };
    for (bool ipv6 : {false, true})
    {
        // PTP compensation is invalid, so the hardware receive timestamp cannot be mapped: the reply must use the
        // software receive time (precision -10, extra dispersion) without recording a timing drop.
        const uint8_t *reply = exchange_packet(ipv6);
        assert(reply && read_ntp_timestamp(reply, 32) != 0 && read_ntp_timestamp(reply, 40) != 0);
        assert(s_last_ntp_timing_drop_us == 0);
        const uint32_t dispersion = (uint32_t(reply[8]) << 24) | (uint32_t(reply[9]) << 16) |
                                    (uint32_t(reply[10]) << 8) | reply[11];
        assert(reply[1] == 1 && reply[0] >> 6 == holdover.leap_indicator);
        assert(static_cast<int8_t>(reply[3]) == -10 && dispersion == holdover.root_dispersion + 64);

        s_ntp_sanity_mismatch = true;
        reply = exchange_packet(ipv6);
        assert(reply && reply[1] == 16 && reply[0] >> 6 == 3 && s_last_ntp_timing_drop_us == 0);
        s_ntp_sanity_mismatch = false;
    }
    for (const bool ipv6 : {false, true})
    {
        ntpServerEnabled = false;
        assert(exchange_packet(ipv6) == nullptr);
        ntpServerEnabled = true;
        assert(exchange_packet(ipv6) != nullptr);
    }
    std::puts("PASS: live NTP disable/re-enable gates IPv4 and IPv6 hardware replies without restarting");
    s_now_us += timescale::MAX_AGE_US + 1;
    assert(exchange_packet(false) == nullptr && exchange_packet(true) == nullptr);
    assert(s_last_ntp_timing_drop_us == s_now_us);
    s_ptp_comp_valid = true;
    ntp_cache_deinit();
}

static void test_holdover()
{
    s_now_us = 1000000000;
    set_test_leap(s_now_us);
    s_ntp_last_successful_sync_us = s_now_us;
    s_ntp_last_gnss_valid_us = s_now_us;
    s_ntp_last_pps_seen_us = s_now_us;
    s_ntp_pps_active = true;
    s_ntp_gnss_timing_valid = true;
    s_ntp_pps_missing = false;
    s_ntp_gnss_invalid = false;
    s_ntp_sanity_mismatch = false;
    s_ntp_sync_stale = false;
    s_ntp_reference_valid = true;
    s_timescale_requalification_required = false;
    s_model_valid = true;
    s_model_rate_valid = true;
    assert(get_ntp_reply_status().stratum == 1);
    s_now_us += 3500001;
    assert(get_ntp_reply_status().holdover);
    assert(get_timing_reference_status(0).stratum == 16 && !get_timing_reference_status(0).holdover);
    assert(get_timing_reference_status(1).holdover);
    assert(get_timing_reference_status(180000000).holdover);
    s_now_us = 1004500000;
    assert(get_timing_reference_status(1000000).holdover);
    s_now_us = 1004500001;
    assert(get_timing_reference_status(1000000).stratum == 16);
    s_now_us = 1003500001;
    const uint32_t early = get_ntp_reply_status().root_dispersion;
    s_ntp_pps_active = false;
    s_ntp_pps_missing = true;
    s_ntp_gnss_invalid = true;
    s_ntp_gnss_timing_valid = false;
    s_now_us = 1123500000;
    auto status = get_ntp_reply_status();
    assert(status.stratum == 1 && status.holdover && status.root_dispersion > early);
    assert(get_timing_reference_status(60000000).stratum == 16);
    assert(get_timing_reference_status(180000000).holdover);
    uint8_t request[NTP_PACKET_SIZE]{}, reply[NTP_PACKET_SIZE]{};
    build_ntp_reply(request, reply, 4, 42, status);
    const uint32_t dispersion = (uint32_t(reply[8]) << 24) | (uint32_t(reply[9]) << 16) |
                                (uint32_t(reply[10]) << 8) | reply[11];
    assert(dispersion == status.root_dispersion && reply[1] == 1 && reply[0] >> 6 == 0);
    s_now_us = 1123500001;
    assert(get_ntp_reply_status().stratum == 16);
    s_now_us = 1060000000;
    s_model_rate_valid = false;
    assert(get_ntp_reply_status().stratum == 16);
    s_model_rate_valid = true;
    s_ntp_sanity_mismatch = true;
    assert(get_ntp_reply_status().stratum == 16);
    s_ntp_sanity_mismatch = false;
    s_time_setting_in_progress = true;
    assert(get_ntp_reply_status().stratum == 16);
    s_time_setting_in_progress = false;
    s_model_valid = false;
    assert(get_ntp_reply_status().stratum == 16);
    s_model_valid = true;
    s_ntp_last_pps_seen_us = s_now_us;
    s_ntp_last_gnss_valid_us = s_now_us;
    s_ntp_pps_active = true;
    s_ntp_gnss_timing_valid = true;
    s_ntp_pps_missing = false;
    s_ntp_gnss_invalid = false;
    assert(get_ntp_reply_status().stratum == 1 && !get_ntp_reply_status().holdover);
}

static void test_clock_mapping()
{
    model_publish(1700000000, 1000000000, 33000);
    const int64_t saved_now_us = s_now_us;
    s_now_us = 2000000;
    set_test_leap(s_now_us);
    assert(get_disciplined_time_in_ntp64_format() == ntp64_from_unix_ns(1699999963999967000LL));
    int64_t unix_ns = 0;
    assert(model_ns_at(2000000000, unix_ns));
    assert(unix_ns == 1700000000999967000LL);
    assert(model_ns_at(121000000000LL, unix_ns));
    assert(unix_ns == 1700000119996040000LL);
    s_model_seq.fetch_add(1);
    assert(!model_ns_at(2000000000, unix_ns));
    assert(get_disciplined_time_in_ntp64_format() == 0);
    s_model_seq.fetch_add(1);
    model_invalidate();
    assert(!model_ns_at(2000000000, unix_ns));
    assert(get_disciplined_time_in_ntp64_format() == 0);
    s_now_us = saved_now_us;
    ptp_map_publish(10000000000LL, 1000, 33000000, -1000000);
    int64_t offset = 0;
    assert(ptp_map_offset_at(9999900000LL, offset) && offset == 997);
    assert(ptp_map_offset_at(10000000000LL, offset) && offset == 1000);
    assert(ptp_map_offset_at(11000000000LL, offset) && offset == 0);
    s_ptpmap_seq.fetch_add(1);
    assert(!ptp_map_offset_at(11000000000LL, offset));
    s_ptpmap_seq.fetch_add(1);
    const uint64_t stamp = ntp64_from_unix_ns(1700000000500000000LL);
    assert((stamp & 0xffffffffULL) == 0x80000000ULL);
}

static void test_leap_replies()
{
    constexpr int64_t midnight = 1893456000LL;
    const int64_t saved_us = s_now_us;
    s_now_us = 1000000000;
    s_model_valid = s_model_rate_valid = true;
    s_ntp_last_successful_sync_us = s_ntp_last_gnss_valid_us = s_ntp_last_pps_seen_us = s_now_us;
    for (const int8_t change : {int8_t{1}, int8_t{-1}})
    {
        const timescale::LeapSeconds leap{true, 37, change, midnight, s_now_us};
        s_leap_state.publish(leap);
        s_tx_delay[0][0].samples = tx_delay_min_samples;
        for (const int64_t boundary : {leap.event_tai() - 1, leap.event_tai()})
        {
            s_tx_delay[0][0].delay_ns = 300000;
            const int64_t tai_ns = boundary * 1000000000LL - 200000;
            const uint64_t raw = ntp64_from_tai_ns(tai_ns);
            assert(compensate_basic_t3(raw, tai_ns, false, false) ==
                   ntp64_from_unix_ns(leap.to_utc_ns(tai_ns + 300000)));
            const int32_t old_delay = s_tx_delay[0][0].delay_ns;
            update_tx_delay_estimate(false, false, raw, ntp64_from_tai_ns(tai_ns + 300000));
            assert(s_tx_delay[0][0].delay_ns == old_delay ||
                   s_tx_delay[0][0].delay_ns == old_delay - 1);
        }
        s_test_tai_seconds = leap.event_tai() - 1;
        auto status = get_ntp_reply_status();
        assert(status.stratum == 1 && status.leap_indicator == (change > 0 ? 1 : 2));
        uint8_t request[NTP_PACKET_SIZE]{}, reply[NTP_PACKET_SIZE]{};
        build_ntp_reply(request, reply, 4, 42, status);
        assert((reply[0] >> 6) == status.leap_indicator && reply[1] == 1);
        assert(utc_now() == midnight - (change > 0 ? 1 : 2));
        s_now_us += 4000000;
        status = get_ntp_reply_status();
        assert(status.holdover && status.leap_indicator == (change > 0 ? 1 : 2));
        ++s_test_tai_seconds;
        assert(get_ntp_reply_status().leap_indicator == 0 && utc_now() == midnight);
        s_timescale_requalification_required = true;
        assert(get_ntp_reply_status().stratum == 16 && get_ntp_reply_status().leap_indicator == 3);
        s_timescale_requalification_required = false;
        s_now_us = leap.updated_us + timescale::MAX_AGE_US + 1;
        assert(get_ntp_reply_status().stratum == 16 && ntp64_from_tai_ns(leap.event_tai() * 1000000000LL) == 0);
        s_now_us = 1000000000;
    }
    set_test_leap(saved_us);
    s_now_us = saved_us;
}

static void test_frames()
{
    uint8_t frame[90]{};
    frame[0] = 2;
    frame[6] = 4;
    frame[12] = 8;
    auto *ip = frame + ETH_HEADER_SIZE;
    auto *udp = ip + IPV4_HEADER_SIZE;
    ip[0] = 0x45;
    ip[3] = 76;
    ip[9] = IPPROTO_UDP;
    ip[12] = 192;
    ip[13] = 168;
    ip[14] = 1;
    ip[15] = 2;
    ip[16] = 192;
    ip[17] = 168;
    ip[18] = 1;
    ip[19] = 3;
    uint32_t own = 0;
    std::memcpy(&own, ip + 16, sizeof(own));
    s_own_ipv4_address_be = own;
    udp[0] = 0xc0;
    udp[1] = 0x12;
    udp[3] = 123;
    udp[5] = 56;
    const auto checksum = internet_checksum(ip, 20);
    ip[10] = uint8_t(checksum >> 8);
    ip[11] = uint8_t(checksum);
    size_t ip_offset = 0, udp_offset = 0;
    assert(is_ipv4_ntp_request(frame, sizeof(frame), &ip_offset, &udp_offset));
    assert(hardware_ntp_frame_is_acceptable(frame, true, ip_offset, udp_offset));
    frame[0] = 1;
    assert(!hardware_ntp_frame_is_acceptable(frame, true, ip_offset, udp_offset));
    frame[0] = 2;
    ip[6] = 0x20;
    assert(!is_ipv4_ntp_request(frame, sizeof(frame), &ip_offset, &udp_offset));
    ip[6] = 0;
    ip[10] ^= 1;
    assert(!is_ipv4_ntp_request(frame, sizeof(frame), &ip_offset, &udp_offset));

    uint8_t frame6[110]{};
    frame6[0] = 2;
    frame6[6] = 4;
    frame6[12] = 0x86;
    frame6[13] = 0xdd;
    ip = frame6 + ETH_HEADER_SIZE;
    udp = ip + IPV6_HEADER_SIZE;
    ip[0] = 0x60;
    ip[5] = 56;
    ip[6] = IPPROTO_UDP;
    ip[8] = 0x20;
    ip[23] = 2;
    ip[24] = 0x20;
    ip[39] = 3;
    udp[0] = 0xc0;
    udp[1] = 0x12;
    udp[3] = 123;
    udp[5] = 56;
    uint32_t words[4]{};
    std::memcpy(words, ip + 24, sizeof(words));
    for (int i = 0; i < 4; ++i)
        s_own_ipv6_addresses[0][i] = words[i];
    s_own_ipv6_count = 1;
    const auto checksum6 = ipv6_udp_checksum(ip + 8, ip + 24, udp, 56);
    udp[6] = uint8_t(checksum6 >> 8);
    udp[7] = uint8_t(checksum6);
    assert(is_ipv6_ntp_request(frame6, sizeof(frame6), &ip_offset, &udp_offset));
    assert(hardware_ntp_frame_is_acceptable(frame6, false, ip_offset, udp_offset));
    ip[39] = 4;
    assert(!hardware_ntp_frame_is_acceptable(frame6, false, ip_offset, udp_offset));
    ip[39] = 3;
    udp[6] ^= 1;
    assert(!hardware_ntp_frame_is_acceptable(frame6, false, ip_offset, udp_offset));
}

static void test_nvs_and_logging()
{
    int32_t ns = 0;
    assert(!load_latency_calibration("isr_latency", 1, 500, 20000, ns));
    assert(save_latency_calibration("isr_latency", 1, 2500));
    assert(s_nvs_sets == 1 && s_nvs_commits == 1);
    assert(load_latency_calibration("isr_latency", 1, 500, 20000, ns) && ns == 2500);
    for (int boot = 0; boot < 1000; ++boot)
    {
        assert(load_latency_calibration("isr_latency", 1, 500, 20000, ns));
        assert(save_latency_calibration("isr_latency", 1, 2500));
    }
    assert(s_nvs_sets == 1 && s_nvs_commits == 1);
    assert(!load_latency_calibration("isr_latency", 2, 500, 20000, ns));
    assert(save_latency_calibration("isr_latency", 2, 2600));
    assert(s_nvs_sets == 2 && s_nvs_commits == 2);
    s_nvs_error = 99;
    assert(!save_latency_calibration("isr_latency", 2, 2600));
    assert(!load_latency_calibration("isr_latency", 2, 500, 20000, ns));
    s_nvs_error = ESP_OK;
    s_logs = 0;
    TIMING_LOGI(TAG, "info");
    TIMING_LOGW(TAG, "warning");
    TIMING_LOGE(TAG, "error");
    assert(s_logs == (debugEnabled ? 3u : 0u));
    char payload[8]{};
    size_t length = json_append(payload, sizeof(payload), 0, "%s", "1234567");
    assert(length == 7 && payload[7] == '\0');
    length = json_append(payload, sizeof(payload), length, "%s", "8");
    assert(length == sizeof(payload));
    assert(json_append(payload, sizeof(payload), length, "more") == sizeof(payload));
    // A null payload measures the formatted length without writing.
    assert(json_append(nullptr, 0, 0, "empty") == 5);
    assert(json_append(nullptr, 0, 3, "%s", "1234") == 7);
}

static void test_receive_time_end_of_frame()
{
    const int64_t saved_us = s_now_us;
    set_test_leap(s_now_us);
    constexpr int64_t raw_ns = 1700000000000000000LL;
    ptp_map_publish(raw_ns, 1000, 0, 0);
    const eth_mac_time_t stamp{static_cast<uint32_t>(raw_ns / 1000000000LL), 0};
    bool software = true;
    s_eth_byte_time_ns = 0;
    const uint64_t at_start_of_frame = ntp_hardware_receive_time(stamp, 90, software);
    assert(at_start_of_frame != 0 && !software && at_start_of_frame == ntp64_from_tai_ns(raw_ns - 1000));
    // A 90-byte IPv4 NTP frame plus the 4-byte FCS, at 1000, 100 and 10 Mb/s
    for (const uint32_t byte_time_ns : {8u, 80u, 800u})
    {
        s_eth_byte_time_ns = byte_time_ns;
        const uint64_t at_end_of_frame = ntp_hardware_receive_time(stamp, 90, software);
        assert(!software && at_end_of_frame > at_start_of_frame &&
               at_end_of_frame == ntp64_from_tai_ns(raw_ns - 1000 + 94LL * byte_time_ns));
    }
    s_eth_byte_time_ns = 0;
    s_now_us = saved_us;
    set_test_leap(saved_us);
    std::puts("PASS: hardware NTP receive time stamps move to the end of the frame at the link speed");
}

int main()
{
    s_time_has_been_set = true;
    s_ntp_reference_valid = true;
    s_ntp_reference_time_64 = 1234;
    s_timescale_requalification_required = false;
    s_ptp_clock_ready = true;
    s_ptp_comp_valid = true;
    s_ptp_epoch = 7;
    s_hardware_ntp_accepting = true;
    s_hardware_ntp_transmit_mutex = reinterpret_cast<SemaphoreHandle_t>(&s_sent_ntp_frame);
    mqttEnabled = false;
    ntpAuthenticationEnabled = false;
    ntpHoldoverDurationUs = 120000000;
    test_cache();
    test_ntp_reply_poll();
    test_holdover_transition();
    test_pps_edge_filter();
    test_ptp_step_suppression();
    test_ntp_software_receive_fallback();
    std::puts("PASS: PPS edge rejection and reacquisition, PTP step suppression, and IPv4/IPv6 NTP software replies");
    test_holdover();
    test_clock_mapping();
    test_receive_time_end_of_frame();
    test_leap_replies();
    test_frames();
    test_nvs_and_logging();
    std::printf("PASS: cache/NAT/replay/expiry, holdover/boundary/dispersion, clocks, frames, NVS and DEBUG=%d\n", debugEnabled);
}
