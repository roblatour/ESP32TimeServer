#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <iterator>
#include <map>
#include <string>
#include <vector>
#include "custom/gnss_uart.h"
// acquire_sync_candidate and the stationary-mode step after the first synchronisation are static functions of this
// module; the GNSS service, time base and sync state are linked as real modules.
#include "custom/gnss/gnss_time_sync.cpp"

static constexpr uint8_t DYN_MODEL_STATIONARY = 2, DYN_MODEL_UNKNOWN = 255;
static constexpr uint32_t PVT_UART1_RATE_KEY = 0x20910007, DYNAMIC_MODEL_KEY = 0x20110021;

static std::vector<std::string> s_gnss_info_logs, s_gnss_warning_logs;
static bool s_capture_logs = false;

void esp_log_write(esp_log_level_t level, const char *, const char *format, ...)
{
    if (!s_capture_logs)
        return;
    assert(level == ESP_LOG_INFO || level == ESP_LOG_WARN);
    char message[192];
    va_list args;
    va_start(args, format);
    const int length = std::vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    assert(length >= 0 && static_cast<size_t>(length) < sizeof(message));
    (level == ESP_LOG_WARN ? s_gnss_warning_logs : s_gnss_info_logs).emplace_back(message);
}

static gnss::TimeSolution make_pvt()
{
    gnss::TimeSolution pvt{};
    pvt.year = 2026;
    pvt.month = 10;
    pvt.day = 20;
    pvt.hour = 17;
    pvt.fix_type = 3;
    pvt.fix_ok = pvt.date_valid = pvt.time_valid = pvt.fully_resolved = true;
    return pvt;
}

static int64_t s_now_us = 1000000;
static bool s_have_pps = true, s_poll_ok = true, s_late = false;
static bool s_slow_receiver = false;
static bool s_nmea_valid = true, s_nmea_late = false;
static bool s_leap_poll_ok = true;
static int s_nmea_year = 2026, s_nmea_month = 10, s_nmea_day = 20;
static int s_nmea_second_override = -1;
static int s_fraction_case = 0;
static int s_calendar_case = 0;
static bool s_uart_read_failed = false;

// UBX receiver behind the GNSS UART, driven by the host clock. It answers the production gnss::Receiver.
static struct
{
    gnss::TimeSolution packet = make_pvt();
    gnss::LeapInformation leap_packet{0, 0, 3, 2, 2, 18, 0, 0};
    bool automatic = false;
    bool drain_due = false, flushed = false;
    unsigned polls = 0, drains = 0;
    bool stationary_ack = true;
    uint8_t dynamic_model = DYN_MODEL_STATIONARY;
    unsigned model_writes = 0, model_reads = 0;
    std::map<uint32_t, uint32_t> configuration;
    std::vector<uint8_t> command;
    std::deque<std::pair<int64_t, std::vector<uint8_t>>> frames;
    std::deque<uint8_t> rx;
} s_receiver;

static uint32_t read_u32(const uint8_t *bytes)
{
    return static_cast<uint32_t>(bytes[0]) | (static_cast<uint32_t>(bytes[1]) << 8) |
           (static_cast<uint32_t>(bytes[2]) << 16) | (static_cast<uint32_t>(bytes[3]) << 24);
}

static void put_u32(std::vector<uint8_t> &bytes, size_t offset, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i)
        bytes[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

static void queue_frame(uint8_t cls, uint8_t id, const std::vector<uint8_t> &payload, int64_t ready_us)
{
    std::vector<uint8_t> frame = {0xb5, 0x62, cls, id, static_cast<uint8_t>(payload.size()),
                                  static_cast<uint8_t>(payload.size() >> 8)};
    frame.insert(frame.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < frame.size(); ++i)
    {
        a = static_cast<uint8_t>(a + frame[i]);
        b = static_cast<uint8_t>(b + a);
    }
    frame.push_back(a);
    frame.push_back(b);
    auto position = s_receiver.frames.end();
    while (position != s_receiver.frames.begin() && std::prev(position)->first > ready_us)
        --position;
    s_receiver.frames.insert(position, {ready_us, frame});
}

static void release_received_frames()
{
    while (!s_receiver.frames.empty() && s_receiver.frames.front().first <= s_now_us)
    {
        const auto &frame = s_receiver.frames.front().second;
        s_receiver.rx.insert(s_receiver.rx.end(), frame.begin(), frame.end());
        s_receiver.frames.pop_front();
    }
}

// The navigation solution the receiver reports when it is produced at now_us.
static void queue_pvt(int64_t now_us, int64_t ready_us)
{
    auto &packet = s_receiver.packet;
    ++s_receiver.polls;
    packet.second = static_cast<uint8_t>(now_us / 1000000);
    packet.itow = static_cast<uint32_t>(now_us / 1000);
    packet.nano = 0;
    if (s_fraction_case == 1)
    {
        --packet.second;
        packet.nano = 999999990;
    }
    else if (s_fraction_case == 2)
    {
        ++packet.second;
        packet.nano = -999999990;
    }
    if (s_calendar_case != 0)
    {
        packet.year = 2026;
        packet.month = 12;
        packet.day = 31;
        packet.hour = 23;
        packet.minute = 59;
        packet.second = s_calendar_case == 3 ? 58 : s_calendar_case == 4 || s_calendar_case == 6 ? 59 : 60;
        if (s_calendar_case == 2 || s_calendar_case == 7)
        {
            packet.year = 2027;
            packet.month = packet.day = 1;
            packet.hour = packet.minute = packet.second = 0;
        }
        if (s_calendar_case == 6)
            packet.nano = 999999990;
        if (s_calendar_case == 7)
            packet.nano = -999999990;
    }
    std::vector<uint8_t> payload(92, 0);
    put_u32(payload, 0, packet.itow);
    payload[4] = static_cast<uint8_t>(packet.year);
    payload[5] = static_cast<uint8_t>(packet.year >> 8);
    payload[6] = packet.month;
    payload[7] = packet.day;
    payload[8] = packet.hour;
    payload[9] = packet.minute;
    payload[10] = packet.second;
    payload[11] = static_cast<uint8_t>((packet.date_valid ? 1 : 0) | (packet.time_valid ? 2 : 0) |
                                       (packet.fully_resolved ? 4 : 0));
    put_u32(payload, 16, static_cast<uint32_t>(packet.nano));
    payload[20] = packet.fix_type;
    payload[21] = packet.fix_ok ? 1 : 0;
    payload[23] = packet.satellites;
    queue_frame(0x01, 0x07, payload, ready_us);
}

static void respond(const std::vector<uint8_t> &command)
{
    const uint8_t cls = command[2], id = command[3];
    const size_t length = command[4] | (static_cast<size_t>(command[5]) << 8);
    const uint8_t *payload = command.data() + 6;
    if (cls == 0x06 && id == 0x8a)
    {
        assert(length == 9 && payload[1] == 1);
        const uint32_t key = read_u32(payload + 4);
        if (key == DYNAMIC_MODEL_KEY)
        {
            // The receiver acknowledges without changing its model; the readback reports the model in use.
            assert(payload[8] == DYN_MODEL_STATIONARY);
            ++s_receiver.model_writes;
            if (s_receiver.stationary_ack)
                queue_frame(0x05, 0x01, {cls, id}, s_now_us);
            return;
        }
        s_receiver.configuration[key] = payload[8];
        if (key == PVT_UART1_RATE_KEY)
            s_receiver.automatic = payload[8] == 1;
        queue_frame(0x05, 0x01, {cls, id}, s_now_us);
    }
    else if (cls == 0x06 && id == 0x8b)
    {
        assert(length == 8);
        const uint32_t key = read_u32(payload + 4);
        uint32_t value = s_receiver.configuration[key];
        if (key == DYNAMIC_MODEL_KEY)
        {
            assert(s_receiver.model_writes == 1);
            ++s_receiver.model_reads;
            if (s_receiver.dynamic_model == DYN_MODEL_UNKNOWN)
                return;
            value = s_receiver.dynamic_model;
        }
        queue_frame(cls, id, {1, 0, 0, 0, payload[4], payload[5], payload[6], payload[7], static_cast<uint8_t>(value)},
                    s_now_us);
    }
    else if (cls == 0x01 && id == 0x07 && length == 0)
    {
        if (!s_poll_ok)
            return;
        assert(s_receiver.flushed); // Every solution is requested after the pre-edge data was drained.
        s_receiver.flushed = false;
        queue_pvt(s_now_us, s_now_us + (s_slow_receiver ? 1100000 : s_late ? 1000000 : 5000));
    }
    else if (cls == 0x01 && id == 0x26 && length == 0)
    {
        if (!s_leap_poll_ok)
            return;
        const auto &leap = s_receiver.leap_packet;
        std::vector<uint8_t> reply(24, 0);
        put_u32(reply, 0, s_receiver.packet.itow);
        reply[4] = leap.version;
        reply[8] = leap.current_source;
        reply[9] = static_cast<uint8_t>(leap.current_leap_seconds);
        reply[10] = leap.change_source;
        reply[11] = static_cast<uint8_t>(leap.leap_change);
        put_u32(reply, 12, static_cast<uint32_t>(leap.time_to_event));
        reply[23] = leap.valid;
        queue_frame(cls, id, reply, s_now_us);
    }
    else
        assert(false);
}

int64_t esp_timer_get_time() { return s_now_us; }
void vTaskDelay(TickType_t ticks) { s_now_us += static_cast<int64_t>(ticks) * 1000; }

esp_err_t gnss_uart_available(size_t *available)
{
    if (s_receiver.drain_due)
    {
        assert(s_now_us % 1000000 < 1000); // Draining after the 300 ms delay would discard the current solution.
        s_receiver.drain_due = false;
        s_receiver.flushed = true;
        ++s_receiver.drains;
    }
    release_received_frames();
    *available = s_receiver.rx.size();
    return ESP_OK;
}

esp_err_t gnss_uart_read(uint8_t *buffer, size_t length, uint32_t timeout_ms, size_t *bytes_read)
{
    assert(timeout_ms == 0);
    *bytes_read = 0;
    if (s_uart_read_failed)
        return ESP_FAIL;
    release_received_frames();
    while (*bytes_read < length && !s_receiver.rx.empty())
    {
        buffer[(*bytes_read)++] = s_receiver.rx.front();
        s_receiver.rx.pop_front();
    }
    return ESP_OK;
}

esp_err_t gnss_uart_write(const uint8_t *buffer, size_t length, size_t *bytes_written)
{
    auto &command = s_receiver.command;
    command.insert(command.end(), buffer, buffer + length);
    *bytes_written = length;
    if (command.size() >= 6 && command.size() == 8 + command[4] + (static_cast<size_t>(command[5]) << 8))
    {
        respond(command);
        command.clear();
    }
    return ESP_OK;
}

void clear_pps_events() {}
bool wait_for_pps_capture_event(PpsCaptureEvent *event, TickType_t)
{
    s_now_us = (s_now_us / 1000000 + 1) * 1000000;
    event->approximate_edge_us = s_now_us;
    if (s_have_pps && !s_use_nmea_fallback)
    {
        s_receiver.drain_due = true;
        if (s_receiver.automatic && s_poll_ok)
        {
            const int64_t ready_us = s_now_us + (s_slow_receiver ? 1100000 : 100000);
            queue_pvt(ready_us, ready_us);
        }
    }
    return s_have_pps;
}
bool wait_for_nmea_rmc_time(nmea_rmc_time_t *data, uint32_t timeout_ms, bool)
{
    if (!s_nmea_valid)
    {
        s_now_us += static_cast<int64_t>(timeout_ms) * 1000;
        return false;
    }
    *data = {s_nmea_year, s_nmea_month, s_nmea_day, 17,
             static_cast<int>((s_now_us / 60000000) % 60),
             s_nmea_second_override >= 0 ? s_nmea_second_override : static_cast<int>((s_now_us / 1000000) % 60)};
    s_now_us += s_nmea_late ? 1000000 : 100000;
    return true;
}

// MQTT satellite accounting is always compiled; this fixture runs with MQTT disabled at runtime.
void mqtt_note_satellite_count(uint8_t) { assert(false); }

static void set_test_leap(int64_t now_us)
{
    s_leap_state.publish({true, 37, 0, 0, now_us});
}

static void test_stationary_mode_readback()
{
    const int64_t start_us = s_now_us;
    s_capture_logs = true;
    for (const bool acknowledged : {false, true})
    {
        for (const uint8_t model : {DYN_MODEL_STATIONARY, uint8_t{0}, DYN_MODEL_UNKNOWN})
        {
            s_receiver.stationary_ack = acknowledged;
            s_receiver.dynamic_model = model;
            s_receiver.model_writes = s_receiver.model_reads = 0;
            s_gnss_info_logs.clear();
            s_gnss_warning_logs.clear();

            bool first_sync = false;
            configure_stationary_mode_after_first_sync(first_sync);
            assert(s_receiver.model_writes == 0 && s_receiver.model_reads == 0);
            assert(s_gnss_info_logs.empty() && s_gnss_warning_logs.empty());
            first_sync = true;
            const int64_t configure_start_us = s_now_us;
            configure_stationary_mode_after_first_sync(first_sync);
            assert(s_receiver.model_writes == 1 && s_receiver.model_reads == 1);
            assert(!first_sync);
            // Each unanswered request waits for its 1500 ms limit.
            assert(s_now_us - configure_start_us ==
                   (acknowledged ? 0 : 1500000) + (model == DYN_MODEL_UNKNOWN ? 1500000 : 0));
            configure_stationary_mode_after_first_sync(first_sync);
            assert(s_receiver.model_writes == 1 && s_receiver.model_reads == 1);
            assert(s_gnss_info_logs.size() == (model == DYN_MODEL_STATIONARY ? 1U : 0U));
            assert(s_gnss_warning_logs.size() ==
                   (acknowledged ? 0U : 1U) + (model == DYN_MODEL_STATIONARY ? 0U : 1U));
            if (!acknowledged)
                assert(s_gnss_warning_logs.front().find("did not acknowledge") != std::string::npos);
            if (model == DYN_MODEL_STATIONARY)
                assert(s_gnss_info_logs.front().find("confirmed by RAM readback (dynamic model=2)") != std::string::npos);
            else if (model == DYN_MODEL_UNKNOWN)
                assert(s_gnss_warning_logs.back().find("readback failed") != std::string::npos);
            else
                assert(s_gnss_warning_logs.back().find("dynamic model=0 (expected 2)") != std::string::npos);
        }
    }
    s_capture_logs = false;
    s_now_us = start_us;
    std::puts("PASS: stationary-mode RAM readback, ACK-without-change, missing ACK, read failure and first-sync gating");
}

static void test_optional_timels()
{
    s_leap_state.publish({});
    gnss::TimeSolution pvt = make_pvt();
    pvt.itow = 1000;
    auto refresh = [&]() {
        s_now_us += 31000000;
        s_receiver.packet = pvt;
        return refresh_leap_information(pvt);
    };
    s_leap_poll_ok = false;
    assert(refresh() && s_leap_state.read().source == timescale::LeapSource::Bulletin);
    s_now_us += timescale::MAX_AGE_US + 1;
    assert(refresh() && s_leap_state.read().source == timescale::LeapSource::Bulletin);
    pvt.fully_resolved = false;
    assert(!refresh());
    pvt.fully_resolved = true;
    pvt.year = 2027;
    pvt.month = 5;
    pvt.day = 20;
    pvt.hour = pvt.minute = pvt.second = 0;
    s_timescale_requalification_required = false;
    assert(refresh() && s_leap_state.read().source == timescale::LeapSource::ContinuousUtc);
    assert(!s_timescale_requalification_required); // Changing policy source does not step or disqualify the clock.
    s_leap_poll_ok = true;
    auto &data = s_receiver.leap_packet;
    data.valid = 1;
    data.change_source = 0;
    assert(refresh() && s_leap_state.read().source == timescale::LeapSource::ContinuousUtc);
    data.current_leap_seconds = 19;
    assert(!refresh() && !s_leap_state.read().valid && s_timescale_requalification_required);
    s_leap_poll_ok = false;
    assert(!refresh()); // A timeout must not erase the receiver's contradictory offset.
    s_leap_poll_ok = true;
    data.valid = 3;
    data.change_source = 2;
    data.current_leap_seconds = 18;
    assert(refresh());
    data.leap_change = 1;
    data.time_to_event = 86401;
    assert(!refresh()); // A well-formed announcement after the abolition date is a conflict.
    s_leap_poll_ok = false;
    assert(!refresh());
    s_leap_poll_ok = true;
    data.leap_change = 0;
    assert(refresh());
    data.valid = 1;
    data.current_source = 0;
    data.current_leap_seconds = 17;
    assert(refresh() && s_leap_state.read().offset == 37); // Ignore firmware-default offsets.
    std::puts("PASS: optional/incomplete TIMELS, no expiry after continuous UTC, unresolved PVT, sticky offset/event conflicts and recovery");
}

int main()
{
    set_test_leap(s_now_us);
    test_stationary_mode_readback();
    sync_candidate_t first{}, second{};
    assert(acquire_sync_candidate(&first));
    assert(acquire_sync_candidate(&second));
    assert(first.use_pps_alignment && !first.used_nmea_fallback);
    assert(first_sync_candidates_are_plausible(first, second));
    second.candidate_time++;
    assert(!first_sync_candidates_are_plausible(first, second));
    assert(s_receiver.polls == 2 && s_receiver.drains == 2);

    s_fraction_case = 1;
    assert(acquire_sync_candidate(&first));
    s_fraction_case = 0;
    assert(acquire_sync_candidate(&second));
    assert(first_sync_candidates_are_plausible(first, second));
    s_fraction_case = 2;
    assert(acquire_sync_candidate(&first));
    s_fraction_case = 0;
    assert(acquire_sync_candidate(&second));
    assert(first_sync_candidates_are_plausible(first, second));

    s_poll_ok = false;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_poll_ok = true;
    assert(acquire_sync_candidate(&first));
    s_late = true;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_late = false;
    s_slow_receiver = true;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_slow_receiver = false;
    s_receiver.packet.fix_ok = false;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_receiver.packet.fix_ok = true;
    assert(s_gnss.enable_automatic_pvt(1500) == gnss::Status::ok && s_receiver.automatic);
    assert(acquire_sync_candidate(&first));
    assert(acquire_sync_candidate(&second));
    assert(first_sync_candidates_are_plausible(first, second));
    s_slow_receiver = true;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_slow_receiver = false;
    s_poll_ok = false;
    const int64_t timeout_start_us = s_now_us;
    assert(!wait_for_gnss_pvt(50));
    assert(s_now_us - timeout_start_us == 50000);
    s_poll_ok = true;
    s_have_pps = false;
    assert(!acquire_sync_candidate(&first) && first.failures.pps_missing);

    s_have_pps = true;
    const timescale::LeapSeconds insertion{true, 37, 1, 1798761600, s_now_us};
    s_leap_state.publish(insertion);
    s_calendar_case = 1;
    assert(acquire_sync_candidate(&first) && first.candidate_time == 1798761637);
    s_calendar_case = 2;
    assert(acquire_sync_candidate(&second) && second.candidate_time == 1798761638);
    assert(first_sync_candidates_are_plausible(first, second));
    for (const int label : {6, 7})
    {
        s_calendar_case = label;
        assert(acquire_sync_candidate(&first) && first.candidate_time == 1798761637);
    }
    const timescale::LeapSeconds deletion{true, 37, -1, 1798761600, s_now_us};
    s_leap_state.publish(deletion);
    s_calendar_case = 3;
    assert(acquire_sync_candidate(&first) && first.candidate_time == 1798761635);
    s_calendar_case = 2;
    assert(acquire_sync_candidate(&second) && second.candidate_time == 1798761636);
    assert(first_sync_candidates_are_plausible(first, second));
    for (const int label : {4, 5})
    {
        s_calendar_case = label;
        assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    }
    s_receiver.packet.fully_resolved = false;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_receiver.packet.fully_resolved = true;

    s_use_nmea_fallback = true;
    s_leap_state.publish({});
    const unsigned ubx_calls = s_receiver.polls;
    const unsigned ubx_drains = s_receiver.drains;
    assert(current_gnss_timing_is_valid());
    assert(s_leap_state.read().source == timescale::LeapSource::Bulletin);
    assert(acquire_sync_candidate(&first) && first.used_nmea_fallback);
    assert(acquire_sync_candidate(&second) && first_sync_candidates_are_plausible(first, second));
    assert(first.candidate_time == epoch_from_utc(2026, 10, 20, 17,
                                                static_cast<int>((first.pps_release_time_us / 60000000) % 60),
                                                static_cast<int>((first.pps_release_time_us / 1000000) % 60)) + 37);
    s_uart_read_failed = true;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_uart_read_failed = false;
    s_nmea_valid = false;
    assert(!current_gnss_timing_is_valid());
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_nmea_valid = true;
    s_nmea_late = true;
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_nmea_late = false;
    s_have_pps = false;
    assert(!acquire_sync_candidate(&first) && first.failures.pps_missing);
    s_have_pps = true;
    s_nmea_year = 2027;
    s_nmea_month = 5;
    s_nmea_day = 20;
    assert(current_gnss_timing_is_valid());
    assert(s_leap_state.read().source == timescale::LeapSource::ContinuousUtc);
    assert(acquire_sync_candidate(&first) && first.used_nmea_fallback);
    s_nmea_second_override = 60;
    assert(!current_gnss_timing_is_valid());
    assert(!acquire_sync_candidate(&first) && first.failures.gnss_invalid);
    s_nmea_second_override = -1;
    assert(acquire_sync_candidate(&first));
    assert(s_receiver.polls == ubx_calls && s_receiver.drains == ubx_drains);
    test_optional_timels();
    std::puts("PASS: UBX and NMEA/PPS TAI acquisition, deadline/PPS failures, bulletin fallback and continuous-UTC qualification");
}
